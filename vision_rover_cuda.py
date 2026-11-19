import argparse
import os
import threading
import time
import urllib.request

import cv2
import numpy as np
import requests
from flask import Flask, Response, render_template_string, request
from ultralytics import YOLO

# ================= CONTROLADOR CINEMÁTICO ATÓMICO =================
class RobotController:
    def __init__(self, car_ip: str):
        self.car_ip = car_ip
        self.action_url = f"http://{car_ip}/action"
        self.rssi_url = f"http://{car_ip}/rssi"
        self.last_cmd = 'S'
        self.last_speed = -1
        self.last_ratio = -1.0
        self.last_time = 0.0
        self.lock = threading.Lock()
        self.session = requests.Session()

    def send_motion(self, cmd: str, speed_val: int = -1, ratio_val: float = -1.0):
        now = time.time()
        with self.lock:
            is_stop_transition = (cmd == 'S' and self.last_cmd != 'S')
            same_state = (
                cmd == self.last_cmd
                and speed_val == self.last_speed
                and abs(ratio_val - self.last_ratio) < 0.02
            )
            if not is_stop_transition and same_state and (now - self.last_time) < 0.06:
                return
            try:
                params = {"go": cmd}
                if speed_val >= 0:
                    params["speed"] = speed_val
                if ratio_val >= 0.0:
                    params["ratio"] = f"{ratio_val:.2f}"
                self.session.get(self.action_url, params=params, timeout=0.15)
                self.last_cmd = cmd
                self.last_speed = speed_val
                self.last_ratio = ratio_val
                self.last_time = now
            except requests.RequestException:
                pass

    def set_flash(self, flash_val: int):
        try:
            self.session.get(self.action_url, params={"flash": flash_val}, timeout=0.2)
        except requests.RequestException:
            pass

    def get_rssi(self) -> str:
        try:
            r = self.session.get(self.rssi_url, timeout=0.4)
            if r.status_code == 200:
                return r.text.strip()
        except requests.RequestException:
            pass
        return "Desconectado"


# ================= RECEPTOR DE VIDEO DE BAJA LATENCIA =================
class VideoReceiver:
    def __init__(self, stream_url: str):
        self.stream_url = stream_url
        self.latest_raw_jpeg = None
        self.frame_id = 0
        self.condition = threading.Condition()
        self.running = False
        self._thread = None
        self._current_stream = None

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def restart(self):
        self.running = False
        if self._current_stream:
            try:
                self._current_stream.close()
            except Exception:
                pass
        time.sleep(0.15)
        with self.condition:
            self.latest_raw_jpeg = None
            self.condition.notify_all()
        self.start()

    def _capture_loop(self):
        while self.running:
            try:
                self._current_stream = urllib.request.urlopen(self.stream_url, timeout=2.5)
                buffer = b''
                while self.running:
                    chunk = self._current_stream.read(16384)
                    if not chunk:
                        break
                    buffer += chunk
                    if len(buffer) > 65536:
                        buffer = buffer[-16384:]

                    # Toma siempre el JPEG más reciente disponible (drop-oldest) sin decodificar en el hilo TCP
                    b = buffer.rfind(b'\xff\xd9')
                    if b != -1:
                        a = buffer.rfind(b'\xff\xd8', 0, b)
                        if a != -1:
                            jpg = buffer[a:b+2]
                            buffer = buffer[b+2:]
                            if len(jpg) > 1000:
                                with self.condition:
                                    self.latest_raw_jpeg = jpg
                                    self.frame_id += 1
                                    self.condition.notify_all()
            except Exception:
                with self.condition:
                    self.latest_raw_jpeg = None
                    self.condition.notify_all()
                time.sleep(0.3)

    def wait_for_frame(self, last_id: int, timeout: float = 0.4):
        with self.condition:
            if self.frame_id == last_id:
                self.condition.wait(timeout=timeout)
            jpg = self.latest_raw_jpeg
            current_id = self.frame_id
        if jpg is None:
            return current_id, None
        img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return current_id, None
        return current_id, cv2.rotate(img, cv2.ROTATE_180)

    def wait_for_raw_jpeg(self, last_id: int, timeout: float = 0.4):
        with self.condition:
            if self.frame_id == last_id:
                self.condition.wait(timeout=timeout)
            return self.frame_id, self.latest_raw_jpeg

    def stop(self):
        self.running = False
        if self._current_stream:
            try:
                self._current_stream.close()
            except Exception:
                pass
        with self.condition:
            self.condition.notify_all()


# ================= INFERENCIA YOLOv8 =================
class ObjectDetector:
    def __init__(self, model_path: str = "yolov8n.pt", input_size: int = 320):
        import torch
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device_tag = torch.cuda.get_device_name(0) if self.device == 'cuda' else 'CPU'
        print(f"[IA] Dispositivo de aceleración activo: {self.device} ({self.device_tag})")

        self.model = YOLO(model_path)
        self.model.to(self.device)
        self.input_size = input_size
        self.prev_time = time.time()
        self.fps_smooth = 0.0

    def process_frame(self, frame: np.ndarray) -> np.ndarray:
        results = self.model(
            frame,
            imgsz=self.input_size,
            conf=0.45,
            device=self.device,
            verbose=False
        )
        annotated = results[0].plot()

        curr_time = time.time()
        dt = curr_time - self.prev_time
        self.prev_time = curr_time
        instant_fps = (1.0 / dt) if dt > 0 else 0
        self.fps_smooth = (0.85 * self.fps_smooth) + (0.15 * instant_fps)

        cv2.putText(
            annotated,
            f"{self.device_tag} FPS: {self.fps_smooth:.1f}",
            (10, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0),
            2
        )
        return annotated


# ================= SERVIDOR WEB MULTICLIENTE =================
class RobotServer:
    HTML_TEMPLATE = """
    <!DOCTYPE html>
    <html lang="es">
    <head>
      <meta charset="utf-8">
      <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
      <title>Estación de Control Robótico</title>
      <style>
        * {
          box-sizing: border-box;
          -webkit-touch-callout: none;
          -webkit-user-select: none;
          user-select: none;
          touch-action: none;
        }

        html, body {
          width: 100vw;
          height: 100vh;
          height: 100dvh;
          margin: 0;
          padding: 0;
          background: #090a0f;
          color: #eee;
          font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
          overflow: hidden;
          position: fixed;
        }

        #app-grid {
          width: 100%;
          height: 100%;
          display: grid;
          padding: calc(env(safe-area-inset-top) + 4px) calc(env(safe-area-inset-right) + 6px) calc(env(safe-area-inset-bottom) + 4px) calc(env(safe-area-inset-left) + 6px);
          gap: 6px;
        }

        /* ---------------- DISTRIBUCIÓN HORIZONTAL (LANDSCAPE) ---------------- */
        @media (orientation: landscape) {
          #app-grid {
            grid-template-columns: 160px 1fr 160px;
            grid-template-rows: 1fr;
          }
          #panel-left { order: 1; }
          #panel-center { order: 2; }
          #panel-right { order: 3; }

          .video-container {
            display: flex;
            flex-direction: column;
            gap: 6px;
            height: 100%;
            justify-content: center;
            align-items: center;
          }
          .video-box {
            height: 42dvh;
            max-height: 175px;
            aspect-ratio: 1 / 1;
          }
        }

        /* ---------------- DISTRIBUCIÓN VERTICAL (PORTRAIT / CELULAR PARADO) ---------------- */
        @media (orientation: portrait) {
          #app-grid {
            grid-template-columns: 1fr 1fr;
            grid-template-rows: auto 1fr;
            grid-template-areas: 
              "center center"
              "left right";
          }
          #panel-center { grid-area: center; }
          #panel-left { grid-area: left; }
          #panel-right { grid-area: right; }

          .video-container {
            display: flex;
            flex-direction: row; /* En vertical, los 2 videos van uno al lado del otro */
            gap: 6px;
            width: 100%;
            justify-content: center;
            align-items: center;
          }
          .video-box {
            width: 46vw;
            max-width: 175px;
            aspect-ratio: 1 / 1;
          }
        }

        /* Paneles */
        .card-panel {
          background: #12131a;
          border-radius: 12px;
          border: 1px solid #1f212d;
          display: flex;
          flex-direction: column;
          align-items: center;
          justify-content: space-around;
          padding: 6px 4px;
        }

        .header-bar {
          display: flex;
          align-items: center;
          justify-content: space-between;
          width: 95%;
          max-width: 320px;
          margin-bottom: 4px;
        }

        .telemetry-badge {
          background: #1a1c24;
          border: 1px solid #2e3240;
          border-radius: 6px;
          padding: 3px 8px;
          font-size: 11px;
          font-weight: bold;
          color: #30d158;
          white-space: nowrap;
        }

        .btn-restart {
          background: #232736;
          color: #5ac8fa;
          border: 1px solid #3a415a;
          border-radius: 6px;
          padding: 3px 8px;
          font-size: 11px;
          font-weight: bold;
          cursor: pointer;
        }
        .btn-restart:active {
          background: #5ac8fa;
          color: #000;
        }

        /* Cajas de Video */
        .video-box {
          position: relative;
          background: #000;
          border: 2px solid #232634;
          border-radius: 8px;
          overflow: hidden;
          display: flex;
          align-items: center;
          justify-content: center;
        }
        .video-box img {
          width: 100%;
          height: 100%;
          object-fit: cover;
          display: block;
        }
        #rawFeedImg {
          transform: rotate(180deg);
        }
        .video-label {
          position: absolute;
          top: 3px;
          left: 4px;
          background: rgba(0, 0, 0, 0.7);
          padding: 2px 4px;
          border-radius: 4px;
          font-size: 9px;
          letter-spacing: 0.5px;
          text-transform: uppercase;
          color: #bbb;
          z-index: 2;
        }

        /* Sliders */
        .slider-panel {
          width: 90%;
          background: #181a24;
          border: 1px solid #262a3a;
          border-radius: 8px;
          padding: 4px 6px;
          display: flex;
          flex-direction: column;
          gap: 2px;
          font-size: 11px;
        }
        .slider-header {
          display: flex;
          justify-content: space-between;
          font-weight: bold;
          color: #aaa;
        }
        input[type=range] {
          width: 100%;
          accent-color: #30d158;
          cursor: pointer;
        }

        .joystick-title {
          font-size: 10px;
          text-transform: uppercase;
          letter-spacing: 1px;
          color: #717790;
          font-weight: bold;
          margin-bottom: 2px;
        }

        .stick-container-h {
          position: relative;
          width: 160px;
          height: 70px;
          background: #090a0f;
          border: 2px solid #262a3a;
          border-radius: 35px;
          display: flex;
          align-items: center;
          justify-content: center;
        }

        .stick-container-v {
          position: relative;
          width: 70px;
          height: 160px;
          background: #090a0f;
          border: 2px solid #262a3a;
          border-radius: 35px;
          display: flex;
          align-items: center;
          justify-content: center;
        }

        .stick-handle {
          position: absolute;
          width: 56px;
          height: 56px;
          background: radial-gradient(circle, #3a3f55 0%, #1f2333 100%);
          border: 2px solid #5a6282;
          border-radius: 50%;
          box-shadow: 0 4px 12px rgba(0, 0, 0, 0.7);
          cursor: grab;
          transition: transform 0.05s linear;
        }
        .stick-handle:active {
          cursor: grabbing;
          border-color: #30d158;
          box-shadow: 0 0 12px rgba(48, 209, 88, 0.4);
        }
      </style>
    </head>
    <body>
      <div id="app-grid">

        <!-- PANEL IZQUIERDO: Flash + Dirección -->
        <div class="card-panel" id="panel-left">
          <div class="slider-panel">
            <div class="slider-header">
              <span>Flash</span>
              <span id="flsVal">0%</span>
            </div>
            <input type="range" min="0" max="255" value="0" oninput="setFlash(this.value)">
          </div>

          <div style="display: flex; flex-direction: column; align-items: center;">
            <div class="joystick-title">◄ Dirección ►</div>
            <div class="stick-container-h" id="trackH">
              <div class="stick-handle" id="handleH"></div>
            </div>
          </div>
        </div>

        <!-- PANEL CENTRAL: Telemetría + 2 Videos -->
        <div class="card-panel" id="panel-center" style="background: transparent; border: none;">
          <div class="header-bar">
            <div id="rssiBadge" class="telemetry-badge">Conectando...</div>
            <button class="btn-restart" onclick="reconnectStreams()">Reiniciar</button>
          </div>

          <div class="video-container">
            <div class="video-box">
              <span class="video-label">Directa</span>
              <img id="rawFeedImg" src="/raw_feed">
            </div>

            <div class="video-box">
              <span class="video-label">YOLOv8</span>
              <img id="aiFeedImg" src="/ai_feed">
            </div>
          </div>
        </div>

        <!-- PANEL DERECHO: Potencia + Tracción -->
        <div class="card-panel" id="panel-right">
          <div class="slider-panel">
            <div class="slider-header">
              <span>Potencia</span>
              <span id="spdVal">100%</span>
            </div>
            <input type="range" min="110" max="255" value="255" oninput="setMaxSpeed(this.value)">
          </div>

          <div style="display: flex; flex-direction: column; align-items: center;">
            <div class="joystick-title">▲ Tracción ▼</div>
            <div class="stick-container-v" id="trackV">
              <div class="stick-handle" id="handleV"></div>
            </div>
          </div>
        </div>

      </div>

      <script>
        let driveState = 0;
        let steerState = 0;
        let maxAllowedSpeed = 255;
        let currentPwmSpeed = 0;
        let currentTurnRatio = 0.45;
        let lastSentAt = 0;
        let motionInFlight = false;
        let pendingMotionUrl = null;

        function dispatchMotion(url) {
          if (motionInFlight) {
            pendingMotionUrl = url;
            return;
          }
          motionInFlight = true;
          fetch(url, { cache: 'no-store' })
            .catch(() => {})
            .finally(() => {
              motionInFlight = false;
              if (pendingMotionUrl) {
                const next = pendingMotionUrl;
                pendingMotionUrl = null;
                dispatchMotion(next);
              }
            });
        }

        function evaluateMotion(force = false) {
          const now = Date.now();
          if (!force && (now - lastSentAt) < 40) return;
          lastSentAt = now;

          let nextCmd = 'S';
          let targetPwm = 0;

          if (driveState === -1) {
            targetPwm = currentPwmSpeed;
            if (steerState === -1) nextCmd = 'G';
            else if (steerState === 1) nextCmd = 'I';
            else nextCmd = 'F';
          } else if (driveState === 1) {
            targetPwm = currentPwmSpeed;
            if (steerState === -1) nextCmd = 'H';
            else if (steerState === 1) nextCmd = 'J';
            else nextCmd = 'B';
          } else {
            if (steerState === -1) {
              nextCmd = 'L';
              targetPwm = Math.max(140, Math.round(maxAllowedSpeed * 0.75));
            } else if (steerState === 1) {
              nextCmd = 'R';
              targetPwm = Math.max(140, Math.round(maxAllowedSpeed * 0.75));
            } else {
              nextCmd = 'S';
              targetPwm = 0;
            }
          }

          dispatchMotion(`/api/action?go=${nextCmd}&speed=${targetPwm}&ratio=${currentTurnRatio.toFixed(2)}`);
        }

        // Keepalive cada 200 ms mientras el joystick está activo (alimenta failsafe del ESP32)
        setInterval(() => {
          if (driveState !== 0 || steerState !== 0) {
            evaluateMotion(true);
          }
        }, 200);

        function setFlash(v) {
          const val = parseInt(v);
          document.getElementById('flsVal').innerText = Math.round((val / 255) * 100) + '%';
          if (val === 0) {
            fetch('/api/flash?val=0');
            return;
          }
          const normalized = val / 255.0;
          const perceivedPwm = Math.round(Math.pow(normalized, 2.2) * 255.0);
          fetch('/api/flash?val=' + perceivedPwm);
        }

        function setMaxSpeed(v) {
          maxAllowedSpeed = parseInt(v);
          document.getElementById('spdVal').innerText = Math.round((maxAllowedSpeed / 255) * 100) + '%';
        }

        // --- JOYSTICK HORIZONTAL (DIRECCIÓN) ---
        const trackH = document.getElementById('trackH');
        const handleH = document.getElementById('handleH');
        const maxH = 52;

        function handleMoveH(clientX) {
          const rect = trackH.getBoundingClientRect();
          const centerX = rect.left + rect.width / 2;
          let deltaX = clientX - centerX;
          deltaX = Math.max(-maxH, Math.min(maxH, deltaX));

          handleH.style.transform = `translateX(${deltaX}px)`;

          const deadZone = 10;
          const absX = Math.abs(deltaX);

          if (absX > deadZone) {
            steerState = deltaX < 0 ? -1 : 1;
            const norm = (absX - deadZone) / (maxH - deadZone);
            currentTurnRatio = 0.70 - (norm * 0.55);
          } else {
            steerState = 0;
            currentTurnRatio = 0.45;
          }

          evaluateMotion();
        }

        function resetHandleH() {
          handleH.style.transition = 'transform 0.15s ease-out';
          handleH.style.transform = 'translateX(0px)';
          steerState = 0;
          currentTurnRatio = 0.45;
          evaluateMotion(true);
          setTimeout(() => { handleH.style.transition = ''; }, 160);
        }

        trackH.addEventListener('pointerdown', (e) => {
          trackH.setPointerCapture(e.pointerId);
          handleMoveH(e.clientX);
        });
        trackH.addEventListener('pointermove', (e) => {
          if (e.buttons > 0) handleMoveH(e.clientX);
        });
        trackH.addEventListener('pointerup', resetHandleH);
        trackH.addEventListener('pointercancel', resetHandleH);

        // --- JOYSTICK VERTICAL (TRACCIÓN) ---
        const trackV = document.getElementById('trackV');
        const handleV = document.getElementById('handleV');
        const maxV = 52; // <-- Antes 42

        function handleMoveV(clientY) {
          const rect = trackV.getBoundingClientRect();
          const centerY = rect.top + rect.height / 2;
          let deltaY = clientY - centerY;
          deltaY = Math.max(-maxV, Math.min(maxV, deltaY));

          handleV.style.transform = `translateY(${deltaY}px)`;

          const deadZone = 10;
          const absY = Math.abs(deltaY);

          if (absY > deadZone) {
            driveState = deltaY < 0 ? -1 : 1;
            const norm = (absY - deadZone) / (maxV - deadZone);

            if (norm >= 0.88) {
              currentPwmSpeed = maxAllowedSpeed;
            } else {
              const minStartPwm = 90;
              currentPwmSpeed = Math.round(minStartPwm + norm * (maxAllowedSpeed - minStartPwm));
            }
          } else {
            driveState = 0;
            currentPwmSpeed = 0;
          }

          evaluateMotion();
        }

        function resetHandleV() {
          handleV.style.transition = 'transform 0.15s ease-out';
          handleV.style.transform = 'translateY(0px)';
          driveState = 0;
          currentPwmSpeed = 0;
          evaluateMotion(true);
          setTimeout(() => { handleV.style.transition = ''; }, 160);
        }

        trackV.addEventListener('pointerdown', (e) => {
          trackV.setPointerCapture(e.pointerId);
          handleMoveV(e.clientY);
        });
        trackV.addEventListener('pointermove', (e) => {
          if (e.buttons > 0) handleMoveV(e.clientY);
        });
        trackV.addEventListener('pointerup', resetHandleV);
        trackV.addEventListener('pointercancel', resetHandleV);

        // --- RECONEXIÓN ---
        function reconnectStreams() {
          const btn = document.querySelector('.btn-restart');
          btn.innerText = 'Reiniciando...';
          fetch('/api/restart_stream')
            .then(() => {
              setTimeout(() => {
                const ts = Date.now();
                document.getElementById('rawFeedImg').src = '/raw_feed?t=' + ts;
                document.getElementById('aiFeedImg').src = '/ai_feed?t=' + ts;
                btn.innerText = 'Reiniciar';
              }, 400);
            })
            .catch(() => { btn.innerText = 'Reiniciar'; });
        }

        // --- RSSI ---
        setInterval(() => {
          fetch('/api/rssi')
            .then(res => res.text())
            .then(data => { document.getElementById('rssiBadge').innerText = data; })
            .catch(() => { document.getElementById('rssiBadge').innerText = 'Desconectado'; });
        }, 2000);

        // --- BLOQUEO ESTRICTO DE ZOOM EN SAFARI ---
        document.addEventListener('gesturestart', (e) => e.preventDefault(), { passive: false });
        document.addEventListener('gesturechange', (e) => e.preventDefault(), { passive: false });
        document.addEventListener('gestureend', (e) => e.preventDefault(), { passive: false });

        let lastTouch = 0;
        document.addEventListener('touchend', (e) => {
          const now = Date.now();
          if (now - lastTouch <= 300) { e.preventDefault(); }
          lastTouch = now;
        }, { passive: false });
      </script>
    </body>
    </html>
    """

    def __init__(self, receiver: VideoReceiver, detector: ObjectDetector, controller: RobotController, jpeg_quality: int = 65):
        self.receiver = receiver
        self.detector = detector
        self.controller = controller
        self.jpeg_quality = jpeg_quality
        self.app = Flask(__name__)

        # Productor único de inferencia IA compartido para todos los clientes
        self._ai_condition = threading.Condition()
        self._latest_ai_jpeg = None
        self._ai_frame_id = 0
        self._ai_thread = threading.Thread(target=self._ai_inference_loop, daemon=True)
        self._ai_thread.start()

        self._register_routes()

    def _ai_inference_loop(self):
        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        last_raw_id = 0
        while True:
            raw_id, frame = self.receiver.wait_for_frame(last_raw_id, timeout=0.4)
            if frame is None or raw_id == last_raw_id:
                with self._ai_condition:
                    if frame is None and self._latest_ai_jpeg is not None:
                        self._latest_ai_jpeg = None
                        self._ai_condition.notify_all()
                continue
            last_raw_id = raw_id

            annotated = self.detector.process_frame(frame)
            ret, jpeg = cv2.imencode('.jpg', annotated, encode_params)
            if ret:
                with self._ai_condition:
                    self._latest_ai_jpeg = jpeg.tobytes()
                    self._ai_frame_id += 1
                    self._ai_condition.notify_all()

    def _create_placeholder(self, text: str = "Conectando al ESP32..."):
        img = np.zeros((240, 240, 3), dtype=np.uint8)
        cv2.putText(img, text, (20, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 180, 255), 1)
        ret, jpeg = cv2.imencode('.jpg', img)
        return jpeg.tobytes()

    def _register_routes(self):
        @self.app.route('/')
        def index():
            return render_template_string(self.HTML_TEMPLATE)

        @self.app.route('/raw_feed')
        def raw_feed():
            return Response(
                self._generate_raw_stream(),
                mimetype='multipart/x-mixed-replace; boundary=frame',
                headers={
                    'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
                    'Pragma': 'no-cache',
                    'X-Accel-Buffering': 'no',
                },
            )

        @self.app.route('/ai_feed')
        def ai_feed():
            return Response(
                self._generate_ai_stream(),
                mimetype='multipart/x-mixed-replace; boundary=frame',
                headers={
                    'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
                    'Pragma': 'no-cache',
                    'X-Accel-Buffering': 'no',
                },
            )

        @self.app.route('/api/action')
        def action():
            go = request.args.get('go', 'S')
            spd = request.args.get('speed', -1)
            ratio = request.args.get('ratio', -1.0)
            self.controller.send_motion(go, int(spd), float(ratio))
            return "OK"

        @self.app.route('/api/flash')
        def flash():
            val = request.args.get('val', 0)
            self.controller.set_flash(int(val))
            return "OK"

        @self.app.route('/api/rssi')
        def rssi():
            return self.controller.get_rssi()

        @self.app.route('/api/restart_stream')
        def restart_stream():
            self.receiver.restart()
            return "RESTARTED"

    @staticmethod
    def _mjpeg_part(jpeg_bytes: bytes) -> bytes:
        header = (
            b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
            + str(len(jpeg_bytes)).encode()
            + b'\r\n\r\n'
        )
        return header + jpeg_bytes + b'\r\n'

    def _generate_raw_stream(self):
        placeholder_bytes = self._create_placeholder("Buscando Video...")
        last_id = 0
        while True:
            frame_id, jpeg_bytes = self.receiver.wait_for_raw_jpeg(last_id, timeout=0.4)
            if jpeg_bytes is None:
                yield self._mjpeg_part(placeholder_bytes)
                continue
            last_id = frame_id
            yield self._mjpeg_part(jpeg_bytes)

    def _generate_ai_stream(self):
        placeholder_bytes = self._create_placeholder("Esperando YOLOv8...")
        last_id = 0
        while True:
            with self._ai_condition:
                if self._ai_frame_id == last_id:
                    self._ai_condition.wait(timeout=0.4)
                ai_bytes = self._latest_ai_jpeg
                current_id = self._ai_frame_id

            if ai_bytes is None:
                yield self._mjpeg_part(placeholder_bytes)
                continue
            last_id = current_id
            yield self._mjpeg_part(ai_bytes)

    def run(self, host: str = '0.0.0.0', port: int = 5000):
        self.app.run(host=host, port=port, threaded=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Backend multicliente para Vision Rover CUDA")
    parser.add_argument("--ip", default=os.getenv("ESP32_IP", "192.168.137.110"), help="IP del nodo ESP32-CAM")
    parser.add_argument("--port", type=int, default=int(os.getenv("PORT", "5000")), help="Puerto del servidor web")
    parser.add_argument("--model", default=os.getenv("MODEL_PATH", "yolov8n.pt"), help="Ruta del modelo YOLO")
    parser.add_argument("--imgsz", type=int, default=int(os.getenv("INPUT_SIZE", "320")), help="Tamaño de entrada YOLO")
    args = parser.parse_args()

    print(f"[Iniciando Subsistemas -> ESP32 en {args.ip}]")
    controller = RobotController(car_ip=args.ip)
    receiver = VideoReceiver(stream_url=f"http://{args.ip}:81/stream")
    detector = ObjectDetector(model_path=args.model, input_size=args.imgsz)

    receiver.start()

    print(f"[Iniciando Servidor Web en http://0.0.0.0:{args.port}]")
    server = RobotServer(receiver=receiver, detector=detector, controller=controller)
    server.run(host='0.0.0.0', port=args.port)