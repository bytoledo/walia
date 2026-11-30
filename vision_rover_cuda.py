import argparse                  # Lee argumentos desde la terminal (--ip, --port, etc.)
from collections import deque    # Lista de tamaño fijo para guardar los últimos eventos
import os                        # Lee variables de entorno del sistema operativo
import socket                    # Comunicación de red por UDP (envío de órdenes y recepción de video)
import struct                    # Convierte bytes binarios (cabecera de video) a números en Python
import threading                 # Permite ejecutar captura de video, IA y web al mismo tiempo
import time                      # Mide tiempos, pausas y calcula FPS

import cv2                       # OpenCV: decodifica JPEG, rota imagen y dibuja texto
import numpy as np               # Convierte bytes de imagen en arreglos numéricos para OpenCV
from flask import Flask, Response, abort, jsonify, render_template_string, request  # Servidor web
from ultralytics import YOLO     # Modelo de detección de objetos YOLOv8

# Puertos UDP compartidos con el ESP32-CAM (deben coincidir con el código Arduino)
UDP_CTRL_PORT = 8888             # Puerto del ESP32 donde recibe órdenes de movimiento/flash/ping
UDP_VIDEO_PORT = 8889            # Puerto de esta PC donde llega el video desde el ESP32

# ================= CONTROLADOR DE MOVIMIENTO ATÓMICO (UDP) =================
class RobotController:
    """Envía órdenes de movimiento y flash al ESP32 por UDP (puerto 8888)."""

    def __init__(self, car_ip: str, ctrl_port: int = UDP_CTRL_PORT):
        # Guarda dirección del carro y crea el socket UDP (sin conexión previa, máxima velocidad)
        self.car_ip = car_ip
        self.ctrl_addr = (car_ip, ctrl_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Estado inicial seguro del robot y telemetría
        self.last_cmd = 'S'
        self.last_speed = -1
        self.last_ratio = -1.0
        self.last_flash = 0
        self.last_rssi = "Desconectado"
        self.last_time = 0.0
        self.events = deque(maxlen=25)  # Solo conserva los últimos 25 comandos para /telemetry
        self.lock = threading.Lock()    # Evita que dos hilos lean/escriban estas variables a la vez

    def send_motion(self, cmd: str, speed_val: int = -1, ratio_val: float = -1.0):
        """Manda M,<cmd>,<speed>,<ratio> por UDP; filtra repetidos < 40 ms salvo STOP."""
        now = time.time()
        with self.lock:
            # Detecta si el usuario acaba de soltar el joystick para frenar
            is_stop_transition = (cmd == 'S' and self.last_cmd != 'S')
            # Revisa si la orden es prácticamente igual a la última enviada
            same_state = (cmd == self.last_cmd and speed_val == self.last_speed and abs(ratio_val - self.last_ratio) < 0.02)
            # Si es la misma orden y pasaron menos de 40 ms, no la manda (evita saturar el Wi-Fi)
            # Pero si es una orden de frenado ('S'), siempre pasa de inmediato por seguridad
            if not is_stop_transition and same_state and (now - self.last_time) < 0.04:
                return
            try:
                # Empaqueta texto ASCII (ej. "M,F,200,0.45") y lo envía por UDP al ESP32
                payload = f"M,{cmd},{speed_val},{ratio_val:.2f}".encode('ascii')
                self.sock.sendto(payload, self.ctrl_addr)
                self.last_cmd = cmd
                self.last_speed = speed_val
                self.last_ratio = ratio_val
                self.last_time = now
                self.events.appendleft(f"[{time.strftime('%H:%M:%S')}] CMD={cmd} SPD={speed_val} RATIO={ratio_val:.2f}")
            except OSError:
                pass

    def set_flash(self, flash_val: int):
        """Manda L,<0..255> por UDP para regular el brillo del LED."""
        try:
            self.sock.sendto(f"L,{flash_val}".encode('ascii'), self.ctrl_addr)
            with self.lock:
                self.last_flash = flash_val
                self.events.appendleft(f"[{time.strftime('%H:%M:%S')}] FLASH={flash_val}")
        except OSError:
            pass

    def get_rssi(self) -> str:
        """Devuelve la última señal Wi-Fi recibida de forma segura entre hilos."""
        with self.lock:
            return self.last_rssi

    def update_rssi(self, rssi_str: str):
        """Actualiza la señal Wi-Fi recibida de forma segura entre hilos."""
        with self.lock:
            self.last_rssi = rssi_str


# ================= RECEPTOR DE VIDEO DE BAJA LATENCIA (UDP) =================
class VideoReceiver:
    """Recibe fragmentos JPEG por UDP (puerto 8889), los arma y avisa al servidor."""

    def __init__(self, car_ip: str, controller: RobotController, ctrl_port: int = UDP_CTRL_PORT, video_port: int = UDP_VIDEO_PORT):
        self.car_ip = car_ip
        self.ctrl_addr = (car_ip, ctrl_port)
        self.video_port = video_port
        self.controller = controller
        self.latest_raw_jpeg = None     # Última foto JPEG completa recibida
        self.frame_id = 0               # Contador incremental para saber si hay foto nueva
        self.rx_fps = 0.0               # Cuántas fotos por segundo llegan desde el ESP32
        self.last_frame_bytes = 0       # Peso en bytes de la última foto
        self.connected = False
        self.condition = threading.Condition()  # Campana para despertar hilos cuando llega foto nueva
        self.running = False
        self._thread = None
        self._ping_thread = None
        self._sock = None
        self._ping_sock = None

    def start(self):
        """Abre sockets UDP (búfer 256 KB) y lanza hilos de captura y ping."""
        self.running = True
        # Socket de video: escucha en todas las interfaces de red en el puerto 8889
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)  # Búfer 256 KB para no perder paquetes
        self._sock.bind(("0.0.0.0", self.video_port))
        self._sock.settimeout(0.5)  # Si no llega nada en 0.5 s, revisa si sigue activo

        # Socket separado para enviar pings y recibir el RSSI sin interferir con el video
        self._ping_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._ping_sock.settimeout(0.4)

        # Hilos daemon: se cierran automáticamente cuando termina el programa principal
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._ping_thread = threading.Thread(target=self._ping_loop, daemon=True)
        self._thread.start()
        self._ping_thread.start()

    def restart(self):
        """Cierra sockets, borra el último frame en caché y reinicia la recepción."""
        self.stop()
        time.sleep(0.1)
        with self.condition:
            self.latest_raw_jpeg = None
            self.condition.notify_all()
        self.start()

    def _ping_loop(self):
        """Envía P,<video_port> cada 1 s para registrar el host y leer el RSSI."""
        msg = f"P,{self.video_port}".encode('ascii')
        while self.running:
            try:
                # Avisa al ESP32: "sigo conectado, manda el video a este puerto"
                self._ping_sock.sendto(msg, self.ctrl_addr)
                # Espera respuesta con la intensidad Wi-Fi (ej. "R,-55 dBm")
                data, _ = self._ping_sock.recvfrom(64)
                txt = data.decode('ascii', errors='ignore').strip()
                if txt.startswith("R,"):
                    self.controller.update_rssi(txt[2:])
            except OSError:
                pass
            time.sleep(1.0)

    def _capture_loop(self):
        """Lee paquetes UDP, arma el JPEG por frame_id y despierta a los consumidores."""
        prev_rx = time.time()
        cur_fid = -1
        cur_total = 0
        chunks = {}
        last_pkt_time = time.time()

        while self.running:
            try:
                data, _ = self._sock.recvfrom(2048)
                if len(data) < 8:
                    continue
                # Desempaqueta 8 bytes iniciales (Big-Endian):
                # fid (4B: ID foto), clen (2B: tamaño trozo), idx (1B: # trozo), total (1B: total trozos)
                fid, clen, idx, total = struct.unpack("!IHBB", data[:8])
                payload = data[8:8 + clen]
                if len(payload) != clen or total == 0:
                    continue

                last_pkt_time = time.time()
                self.connected = True

                # Si llega un frame más nuevo, descarta el incompleto anterior (evita retraso)
                if fid != cur_fid:
                    cur_fid = fid
                    cur_total = total
                    chunks = {}

                # Guarda este trozo en su posición y revisa si ya están todos
                chunks[idx] = payload
                if len(chunks) == cur_total:
                    # Une todos los trozos en orden para reconstruir la imagen JPEG completa
                    jpg = b"".join(chunks[i] for i in range(cur_total) if i in chunks)
                    chunks = {}
                    # Valida que sea un JPEG real: > 1000 B, marca de inicio FFD8 y fin FFD9
                    if len(jpg) > 1000 and jpg.startswith(b'\xff\xd8') and jpg.endswith(b'\xff\xd9'):
                        now = time.time()
                        dt = now - prev_rx
                        prev_rx = now
                        inst_fps = (1.0 / dt) if dt > 0 else 0.0
                        with self.condition:
                            self.latest_raw_jpeg = jpg
                            self.last_frame_bytes = len(jpg)
                            # Promedio suavizado (85% anterior + 15% actual) para evitar saltos en FPS
                            self.rx_fps = (0.85 * self.rx_fps) + (0.15 * inst_fps)
                            self.frame_id += 1
                            self.condition.notify_all()  # Despierta a /raw_feed y a la IA
            except socket.timeout:
                # Si pasan 3 s sin paquetes, marca el stream como desconectado
                if (time.time() - last_pkt_time) > 3.0:
                    self.connected = False
                    self.controller.update_rssi("Desconectado")
            except OSError:
                if self.running:
                    time.sleep(0.1)

    def wait_for_frame(self, last_id: int, timeout: float = 0.4):
        """Espera un frame nuevo, lo decodifica a imagen BGR y lo rota 180° para YOLO."""
        current_id, jpg = self.wait_for_raw_jpeg(last_id, timeout)
        if jpg is None:
            return current_id, None
        # Convierte bytes JPEG a matriz de píxeles OpenCV y la voltea 180° (cámara montada invertida)
        img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return current_id, None
        return current_id, cv2.rotate(img, cv2.ROTATE_180)

    def wait_for_raw_jpeg(self, last_id: int, timeout: float = 0.4):
        """Espera hasta 0.4 s por un frame nuevo y entrega el JPEG crudo sin decodificar."""
        with self.condition:
            if self.frame_id == last_id:
                self.condition.wait(timeout=timeout)  # Duerme sin gastar CPU hasta que llegue foto
            return self.frame_id, self.latest_raw_jpeg

    def stop(self):
        """Detiene los hilos, cierra los sockets UDP y libera hilos en espera."""
        self.running = False
        for s in (self._sock, self._ping_sock):
            if s:
                try:
                    s.close()
                except Exception:
                    pass
        with self.condition:
            self.condition.notify_all()


# ================= INFERENCIA YOLOv8 =================
class ObjectDetector:
    """Detecta objetos con YOLOv8 usando GPU NVIDIA (CUDA) o CPU como respaldo."""

    def __init__(self, model_path: str = "yolov8n.pt", input_size: int = 320):
        # Elige CUDA si hay tarjeta NVIDIA compatible; si no, usa CPU automáticamente
        import torch
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device_tag = torch.cuda.get_device_name(0) if self.device == 'cuda' else 'CPU'
        print(f"[IA] Dispositivo de aceleración activo: {self.device} ({self.device_tag})")

        self.model = YOLO(model_path)
        self.model.to(self.device)
        self.input_size = input_size
        self.prev_time = time.time()
        self.fps_smooth = 0.0
        self.last_infer_ms = 0.0
        self.last_detections = []

    def process_frame(self, frame: np.ndarray) -> np.ndarray:
        """Ejecuta YOLO, mide latencia/FPS, dibuja cajas y superpone el texto de FPS."""
        t0 = time.perf_counter()
        # Corre la detección descartando predicciones con menos de 35% de confianza
        results = self.model(
            frame,
            imgsz=self.input_size,
            conf=0.35,
            device=self.device,
            verbose=False
        )
        self.last_infer_ms = (time.perf_counter() - t0) * 1000.0  # Tiempo que tardó YOLO en ms
        annotated = results[0].plot()  # Imagen con rectángulos y etiquetas dibujadas

        # Guarda lista legible de objetos detectados para mostrarla en /telemetry
        names = results[0].names
        boxes = results[0].boxes
        self.last_detections = [
            f"{names.get(int(b.cls[0]), int(b.cls[0]))} ({float(b.conf[0]):.2f})"
            for b in (boxes if boxes is not None else ())
        ]

        # Calcula FPS suavizado (85% anterior + 15% actual) y lo dibuja en la imagen
        curr_time = time.time()
        dt = curr_time - self.prev_time
        self.prev_time = curr_time
        instant_fps = (1.0 / dt) if dt > 0 else 0
        self.fps_smooth = (0.85 * self.fps_smooth) + (0.15 * instant_fps)

        cv2.putText(annotated, f"CUDA FPS: {self.fps_smooth:.1f}", (20, 228),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        return annotated


# ================= SERVIDOR WEB MULTICLIENTE =================
class RobotServer:
    """Servidor Flask multicliente: UI táctil, streams MJPEG y telemetría local."""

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

        // Mapea ejes (driveState, steerState) a comando diferencial y limita envío a ~25 Hz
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

          fetch(`/api/action?go=${nextCmd}&speed=${targetPwm}&ratio=${currentTurnRatio.toFixed(2)}`, { cache: 'no-store' });
        }

        // Keepalive ligero cada 500 ms mientras el joystick está activo (alimenta failsafe de 1500 ms)
        setInterval(() => {
          if (driveState !== 0 || steerState !== 0) {
            evaluateMotion(true);
          }
        }, 500);

        // Aplica corrección gamma (2.2) para brillo perceptual lineal del LED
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
        const maxH = 52; // Recorrido máximo en píxeles hacia izquierda o derecha

        // Calcula qué tanto se movió el dedo/ratón en X y ajusta el radio de giro
        function handleMoveH(clientX) {
          const rect = trackH.getBoundingClientRect();
          const centerX = rect.left + rect.width / 2;
          let deltaX = clientX - centerX;
          deltaX = Math.max(-maxH, Math.min(maxH, deltaX));

          handleH.style.transform = `translateX(${deltaX}px)`;

          const deadZone = 10; // Ignora movimientos menores a 10 px para evitar giros accidentales
          const absX = Math.abs(deltaX);

          if (absX > deadZone) {
            steerState = deltaX < 0 ? -1 : 1;
            const norm = (absX - deadZone) / (maxH - deadZone);
            // Reduce gradualmente la rueda interior: 0.70 (curva suave) hasta 0.15 (curva cerrada)
            currentTurnRatio = 0.70 - (norm * 0.55);
          } else {
            steerState = 0;
            currentTurnRatio = 0.45;
          }

          evaluateMotion();
        }

        // Regresa el joystick horizontal al centro con animación y detiene el giro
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
        const maxV = 52; // Recorrido máximo en píxeles hacia adelante o atrás

        // Calcula qué tanto se movió el dedo/ratón en Y y lo traduce a potencia PWM
        function handleMoveV(clientY) {
          const rect = trackV.getBoundingClientRect();
          const centerY = rect.top + rect.height / 2;
          let deltaY = clientY - centerY;
          deltaY = Math.max(-maxV, Math.min(maxV, deltaY));

          handleV.style.transform = `translateY(${deltaY}px)`;

          const deadZone = 10; // Zona muerta central de 10 px
          const absY = Math.abs(deltaY);

          if (absY > deadZone) {
            driveState = deltaY < 0 ? -1 : 1;
            const norm = (absY - deadZone) / (maxV - deadZone);

            if (norm >= 0.88) {
              // Al llegar casi al extremo (>= 88%) entrega la potencia máxima configurada
              currentPwmSpeed = maxAllowedSpeed;
            } else {
              // Arranca desde PWM 90 para que los motores tengan fuerza suficiente al despegar
              const minStartPwm = 90;
              currentPwmSpeed = Math.round(minStartPwm + norm * (maxAllowedSpeed - minStartPwm));
            }
          } else {
            driveState = 0;
            currentPwmSpeed = 0;
          }

          evaluateMotion();
        }

        // Regresa el joystick vertical al centro y frena los motores de inmediato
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
        ['gesturestart', 'gesturechange', 'gestureend'].forEach((ev) =>
          document.addEventListener(ev, (e) => e.preventDefault(), { passive: false })
        );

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

    TELEMETRY_TEMPLATE = """
    <!DOCTYPE html>
    <html lang="es">
    <head>
      <meta charset="utf-8">
      <meta name="viewport" content="width=device-width, initial-scale=1.0">
      <title>Telemetría Host · Vision Rover CUDA</title>
      <style>
        body { margin: 0; padding: 20px; background: #090a0f; color: #e5e7eb; font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
        h1 { font-size: 16px; margin: 0 0 16px; color: #30d158; letter-spacing: 0.5px; }
        .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 12px; margin-bottom: 16px; }
        .card { background: #12131a; border: 1px solid #1f212d; border-radius: 10px; padding: 12px 14px; }
        .card h2 { font-size: 11px; text-transform: uppercase; color: #8b93a7; margin: 0 0 8px; letter-spacing: 0.8px; }
        .row { display: flex; justify-content: space-between; font-size: 13px; padding: 3px 0; border-bottom: 1px solid #191b24; }
        .row:last-child { border-bottom: none; }
        .val { color: #5ac8fa; font-weight: bold; }
        .ok { color: #30d158; }
        .bad { color: #ff453a; }
        pre { margin: 0; font-size: 12px; line-height: 1.45; color: #cbd5e1; max-height: 220px; overflow-y: auto; }
      </style>
    </head>
    <body>
      <h1>TELEMETRÍA HOST (SOLO LOCALHOST) · VISION ROVER CUDA</h1>
      <div class="grid">
        <div class="card">
          <h2>GPU &amp; YOLOv8</h2>
          <div class="row"><span>Dispositivo</span><span class="val" id="gpu">-</span></div>
          <div class="row"><span>FPS Inferencia</span><span class="val" id="aiFps">-</span></div>
          <div class="row"><span>Latencia YOLO</span><span class="val" id="inferMs">-</span></div>
          <div class="row"><span>Detecciones</span><span class="val" id="dets">-</span></div>
        </div>
        <div class="card">
          <h2>Stream ESP32-CAM</h2>
          <div class="row"><span>Estado</span><span class="val" id="rxStatus">-</span></div>
          <div class="row"><span>FPS Entrada</span><span class="val" id="rxFps">-</span></div>
          <div class="row"><span>Tamaño Frame</span><span class="val" id="frameKb">-</span></div>
          <div class="row"><span>Frames Totales</span><span class="val" id="frameId">-</span></div>
        </div>
        <div class="card">
          <h2>Control &amp; Red</h2>
          <div class="row"><span>IP ESP32</span><span class="val" id="espIp">-</span></div>
          <div class="row"><span>RSSI</span><span class="val" id="rssi">-</span></div>
          <div class="row"><span>Último CMD</span><span class="val" id="cmd">-</span></div>
          <div class="row"><span>Flash</span><span class="val" id="flash">-</span></div>
        </div>
        <div class="card">
          <h2>Clientes Conectados</h2>
          <div class="row"><span>/raw_feed</span><span class="val" id="rawCli">0</span></div>
          <div class="row"><span>/ai_feed</span><span class="val" id="aiCli">0</span></div>
        </div>
      </div>
      <div class="card">
        <h2>Log de Eventos Recientes</h2>
        <pre id="events">Sin eventos aún...</pre>
      </div>
      <script>
        async function refresh() {
          try {
            const r = await fetch('/api/telemetry', { cache: 'no-store' });
            const d = await r.json();
            document.getElementById('gpu').innerText = d.gpu.device;
            document.getElementById('aiFps').innerText = d.gpu.fps.toFixed(1) + ' fps';
            document.getElementById('inferMs').innerText = d.gpu.infer_ms.toFixed(1) + ' ms';
            document.getElementById('dets').innerText = d.gpu.detections.length ? d.gpu.detections.join(', ') : 'Ninguna';

            const rxEl = document.getElementById('rxStatus');
            rxEl.innerText = d.stream.connected ? 'Conectado' : 'Desconectado';
            rxEl.className = 'val ' + (d.stream.connected ? 'ok' : 'bad');
            document.getElementById('rxFps').innerText = d.stream.rx_fps.toFixed(1) + ' fps';
            document.getElementById('frameKb').innerText = (d.stream.frame_bytes / 1024).toFixed(1) + ' KB';
            document.getElementById('frameId').innerText = d.stream.frame_id;

            document.getElementById('espIp').innerText = d.control.esp_ip;
            document.getElementById('rssi').innerText = d.control.rssi;
            document.getElementById('cmd').innerText = `${d.control.cmd} (spd=${d.control.speed}, ratio=${d.control.ratio.toFixed(2)})`;
            document.getElementById('flash').innerText = d.control.flash;

            document.getElementById('rawCli').innerText = d.clients.raw_feed;
            document.getElementById('aiCli').innerText = d.clients.ai_feed;
            document.getElementById('events').innerText = d.events.length ? d.events.join('\\n') : 'Sin eventos aún...';
          } catch (e) {}
        }
        refresh();
        setInterval(refresh, 500);
      </script>
    </body>
    </html>
    """

    def __init__(self, receiver: VideoReceiver, detector: ObjectDetector, controller: RobotController, jpeg_quality: int = 65):
        """Configura Flask, contadores de clientes y arranca el hilo único de IA."""
        self.receiver = receiver
        self.detector = detector
        self.controller = controller
        self.jpeg_quality = jpeg_quality
        self.app = Flask(__name__)
        self._clients_lock = threading.Lock()
        self.raw_clients = 0
        self.ai_clients = 0

        # Un solo hilo procesa YOLO para compartir el resultado entre todos los clientes
        self._ai_condition = threading.Condition()
        self._latest_ai_jpeg = None
        self._ai_frame_id = 0
        self._ai_thread = threading.Thread(target=self._ai_inference_loop, daemon=True)
        self._ai_thread.start()

        self._register_routes()

    def _ai_inference_loop(self):
        """Toma cada frame nuevo, corre YOLO, comprime a JPEG y despierta a /ai_feed."""
        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        last_raw_id = 0
        while True:
            raw_id, frame = self.receiver.wait_for_frame(last_raw_id, timeout=0.4)
            if frame is None or raw_id == last_raw_id:
                # Si se perdió la señal, borra la imagen de IA para volver al placeholder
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
        """Dibuja un JPEG negro 240x240 con texto cuando aún no hay señal de video."""
        img = np.zeros((240, 240, 3), dtype=np.uint8)
        cv2.putText(img, text, (20, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 180, 255), 1)
        ret, jpeg = cv2.imencode('.jpg', img)
        return jpeg.tobytes()

    @staticmethod
    def _is_localhost() -> bool:
        """Devuelve True solo si la petición viene de esta misma PC (127.0.0.1 / ::1)."""
        return request.remote_addr in ("127.0.0.1", "::1")

    def _register_routes(self):
        """Define las rutas web: interfaz, streams MJPEG, control y telemetría local."""
        @self.app.route('/')
        def index():
            # Página principal con joysticks táctiles y vista dual de video
            return render_template_string(self.HTML_TEMPLATE)

        @self.app.route('/telemetry')
        def telemetry_page():
            # Panel técnico de diagnóstico; bloqueado con 403 si no se abre desde esta PC
            if not self._is_localhost():
                abort(403)
            return render_template_string(self.TELEMETRY_TEMPLATE)

        @self.app.route('/api/telemetry')
        def telemetry_api():
            # Devuelve JSON con estado de GPU, stream UDP, último comando, clientes y eventos
            if not self._is_localhost():
                abort(403)
            with self.controller.lock:
                ctrl_data = {
                    "esp_ip": self.controller.car_ip,
                    "cmd": self.controller.last_cmd,
                    "speed": self.controller.last_speed,
                    "ratio": self.controller.last_ratio,
                    "flash": self.controller.last_flash,
                    "rssi": self.controller.last_rssi,
                }
                events = list(self.controller.events)
            with self._clients_lock:
                clients = {"raw_feed": self.raw_clients, "ai_feed": self.ai_clients}
            return jsonify({
                "gpu": {
                    "device": self.detector.device_tag,
                    "fps": self.detector.fps_smooth,
                    "infer_ms": self.detector.last_infer_ms,
                    "detections": self.detector.last_detections,
                },
                "stream": {
                    "connected": self.receiver.connected,
                    "rx_fps": self.receiver.rx_fps,
                    "frame_bytes": self.receiver.last_frame_bytes,
                    "frame_id": self.receiver.frame_id,
                },
                "control": ctrl_data,
                "clients": clients,
                "events": events,
            })

        @self.app.route('/raw_feed')
        def raw_feed():
            # Stream directo sin decodificar ni pasar por IA (mínima latencia)
            return self._stream_response(
                self._mjpeg_stream(
                    lambda lid: self.receiver.wait_for_raw_jpeg(lid, timeout=0.4),
                    "Buscando Video...",
                    "raw_clients",
                )
            )

        @self.app.route('/ai_feed')
        def ai_feed():
            # Stream procesado por YOLOv8 compartido para todos los clientes
            return self._stream_response(
                self._mjpeg_stream(self._wait_for_ai_jpeg, "Esperando YOLOv8...", "ai_clients")
            )

        @self.app.route('/api/action')
        def action():
            # Recibe comando de movimiento desde el joystick del navegador y lo manda por UDP
            go = request.args.get('go', 'S')
            spd = request.args.get('speed', -1)
            ratio = request.args.get('ratio', -1.0)
            self.controller.send_motion(go, int(spd), float(ratio))
            return "OK"

        @self.app.route('/api/flash')
        def flash():
            # Recibe intensidad del flash (0..255) y la manda por UDP
            val = request.args.get('val', 0)
            self.controller.set_flash(int(val))
            return "OK"

        @self.app.route('/api/rssi')
        def rssi():
            # Devuelve el texto actual de señal Wi-Fi (ej. "-55 dBm")
            return self.controller.get_rssi()

        @self.app.route('/api/restart_stream')
        def restart_stream():
            # Reinicia la escucha de video UDP cuando el usuario pulsa "Reiniciar"
            self.receiver.restart()
            return "RESTARTED"

    @staticmethod
    def _stream_response(gen):
        """Agrega cabeceras MJPEG y desactiva caché/buffering para video en vivo."""
        return Response(
            gen,
            mimetype='multipart/x-mixed-replace; boundary=frame',
            headers={
                'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
                'Pragma': 'no-cache',
                'X-Accel-Buffering': 'no',
            },
        )

    @staticmethod
    def _mjpeg_part(jpeg_bytes: bytes) -> bytes:
        """Envuelve un JPEG con su Content-Length para que el navegador lo pinte al instante."""
        return f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg_bytes)}\r\n\r\n".encode() + jpeg_bytes + b"\r\n"

    def _wait_for_ai_jpeg(self, last_id: int):
        """Espera hasta 0.4 s por el siguiente JPEG anotado por YOLO."""
        with self._ai_condition:
            if self._ai_frame_id == last_id:
                self._ai_condition.wait(timeout=0.4)
            return self._ai_frame_id, self._latest_ai_jpeg

    def _mjpeg_stream(self, wait_fn, placeholder_text: str, client_attr: str):
        """Cuenta clientes activos (+1/-1) y emite cada frame nuevo o el placeholder."""
        placeholder = self._create_placeholder(placeholder_text)
        last_id = 0
        with self._clients_lock:
            setattr(self, client_attr, getattr(self, client_attr) + 1)
        try:
            while True:
                frame_id, jpeg_bytes = wait_fn(last_id)
                if jpeg_bytes is None:
                    yield self._mjpeg_part(placeholder)
                    continue
                last_id = frame_id
                yield self._mjpeg_part(jpeg_bytes)
        finally:
            with self._clients_lock:
                setattr(self, client_attr, getattr(self, client_attr) - 1)

    def run(self, host: str = '0.0.0.0', port: int = 5000):
        """Arranca Flask en modo multihilo para atender varios navegadores a la vez."""
        self.app.run(host=host, port=port, threaded=True)


# ================= PUNTO DE ENTRADA CLI =================
if __name__ == '__main__':
    # Lee argumentos de consola (con respaldo en variables de entorno)
    parser = argparse.ArgumentParser(description="Backend multicliente para Vision Rover CUDA")
    parser.add_argument("--ip", default=os.getenv("ESP32_IP", "192.168.137.110"), help="IP del nodo ESP32-CAM")
    parser.add_argument("--port", type=int, default=int(os.getenv("PORT", "5000")), help="Puerto del servidor web")
    parser.add_argument("--model", default=os.getenv("MODEL_PATH", "yolov8n.pt"), help="Ruta del modelo YOLO")
    parser.add_argument("--imgsz", type=int, default=int(os.getenv("INPUT_SIZE", "320")), help="Tamaño de entrada YOLO")
    args = parser.parse_args()

    # Instancia subsistemas, inicia recepción de video UDP y levanta el servidor web
    print(f"[Iniciando Subsistemas -> ESP32 en {args.ip} (UDP {UDP_CTRL_PORT}/{UDP_VIDEO_PORT})]")
    controller = RobotController(car_ip=args.ip)
    receiver = VideoReceiver(car_ip=args.ip, controller=controller)
    detector = ObjectDetector(model_path=args.model, input_size=args.imgsz)

    receiver.start()

    print(f"[Iniciando Servidor Web en http://0.0.0.0:{args.port}]")
    server = RobotServer(receiver=receiver, detector=detector, controller=controller)
    server.run(host='0.0.0.0', port=args.port)