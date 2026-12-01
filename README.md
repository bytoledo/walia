<div align="center">

# WALIA

**Wireless Accelerated Low-latency Inference Apparatus**

**English** | [Español](README.es.md)

![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat&logo=python&logoColor=white)
![CUDA](https://img.shields.io/badge/CUDA-PyTorch-76B900?style=flat&logo=nvidia&logoColor=white)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-00FFFF?style=flat)
![Flask](https://img.shields.io/badge/Flask-Multi--Client%20MJPEG-000000?style=flat&logo=flask&logoColor=white)
![ESP32-CAM](https://img.shields.io/badge/ESP32--CAM-UDP%20320x240-E7352C?style=flat&logo=espressif&logoColor=white)

Real-time teleoperation and computer vision rover built on an **ESP32-CAM** thin edge node (pure UDP transport) and a **Python / Flask / YOLOv8** backend with **CUDA** acceleration and multi-client support.

[Features](#features) • [Architecture](#architecture) • [Getting Started](#getting-started) • [Hardware Acceleration Alternatives](#hardware-acceleration-alternatives) • [Technical Guide (ES)](docs/GUIA_TECNICA_Y_ACELERACION.md)

</div>

---

## Features

* **ESP32-CAM Embedded Node (`vision_rover_cuda/vision_rover_cuda.ino`):**
  * QVGA (`320×240`) capture at `20 MHz` XCLK, `jpeg_quality=16`, and dual DMA framebuffers in PSRAM (`CAMERA_GRAB_LATEST`).
  * **Pure UDP** transport: control channel on port `8888` and fragmented video streaming (`1400 B` per chunk, `8 B` Big-Endian header, ~`15 FPS` cap).
  * Differential PWM drive for **L298N** H-bridge (`F, B, L, R, G, I, H, J, S`), `5 kHz` PWM LED flash, and automatic `1500 ms` **failsafe** on command timeout or Wi-Fi drop.
* **Low-Latency UDP Video Receiver (`VideoReceiver`):**
  * Listens on UDP port `8889` (`SO_RCVBUF = 256 KB`), drops incomplete frames whenever a newer `frame_id` arrives, and validates JPEG markers (`FFD8`–`FFD9`).
  * Streams directly to `/raw_feed` without re-encoding (`180°` orientation handled client-side via CSS).
* **Shared YOLOv8 Inference (`ObjectDetector`):**
  * Single producer thread runs YOLOv8 (`yolov8n.pt`, `imgsz=320`, `conf=0.35`) on **CUDA** (with automatic CPU fallback) and broadcasts annotated frames to `/ai_feed` via `threading.Condition`.
* **Multi-Client Web UI & Telemetry (`RobotServer`):**
  * Responsive dual touch joysticks (landscape / portrait), power and flash sliders (gamma `2.2` correction), `500 ms` keepalive, and live RSSI badge.
  * Localhost-only diagnostic dashboard at `/telemetry` and `/api/telemetry` (restricted to `127.0.0.1` / `::1`).

---

## Architecture

```mermaid
flowchart TD
    subgraph Edge["Embedded Node (ESP32-CAM)"]
        CAM["OV2640 320×240 JPEG (20 MHz, q=16)"]
        NET["RoverNetwork (UDP :8888 Ctrl / Chunks 1400B)"]
        MOT["MotionController L298N PWM + Failsafe 1500ms"]
    end

    subgraph Backend["Host PC (vision_rover_cuda.py)"]
        RX["VideoReceiver (UDP :8889, drop-incomplete)"]
        AI["ObjectDetector (YOLOv8 CUDA/CPU, imgsz=320)"]
        RC["RobotController (UDP :8888, 40ms debounce)"]
        WEB["Multi-client Flask (:5000 + /telemetry localhost)"]
    end

    subgraph Clients["Browsers (PC / Mobile)"]
        RAW["Raw Feed (/raw_feed)"]
        DET["YOLOv8 (/ai_feed)"]
        UI["Touch Joysticks + RSSI"]
    end

    CAM --> NET
    NET -->|Video UDP :8889| RX
    RX --> WEB
    RX --> AI
    AI --> WEB
    WEB --> RAW
    WEB --> DET
    UI --> WEB
    WEB --> RC
    RC -->|Commands UDP :8888| NET
    NET --> MOT
```

---

## API & Endpoints

| Endpoint | Access | Description |
| :--- | :--- | :--- |
| `GET /` | LAN | Responsive touch teleoperation UI with dual joysticks and dual video feeds. |
| `GET /raw_feed` | LAN | Direct MJPEG stream from ESP32-CAM without re-encoding. |
| `GET /ai_feed` | LAN | YOLOv8-annotated MJPEG stream with FPS overlay. |
| `GET /api/action?go=<CMD>&speed=<0..255>&ratio=<0..1>` | LAN | Sends a drive command (`F,B,L,R,G,I,H,J,S`) over UDP. |
| `GET /api/flash?val=<0..255>` | LAN | Sets the LED flash PWM duty cycle. |
| `GET /api/rssi` | LAN | Returns the latest Wi-Fi signal strength (`dBm`). |
| `GET /api/restart_stream` | LAN | Restarts the UDP video receiver sockets. |
| `GET /telemetry` | `localhost` only | Real-time dashboard for GPU stats, UDP stream, clients, and event logs. |
| `GET /api/telemetry` | `localhost` only | JSON payload with inference, network, and control metrics. |

---

## Getting Started

### 1. Clone the repository

```bash
git clone https://github.com/bytoledo/walia.git
cd walia
```

### 2. Configure and flash the ESP32-CAM firmware

1. Copy [`vision_rover_cuda/secrets.example.h`](vision_rover_cuda/secrets.example.h) to `vision_rover_cuda/secrets.h` and set your `WIFI_SSID` and `WIFI_PASS` (git-ignored).
2. Open [`vision_rover_cuda/vision_rover_cuda.ino`](vision_rover_cuda/vision_rover_cuda.ino) in **Arduino IDE**:
   * **Board:** `AI Thinker ESP32-CAM`
   * **Flash Mode:** `DIO`
   * **Upload Speed:** `115200`
3. Compile, upload the sketch, and check the assigned IP address in the Serial Monitor (`115200` baud).

### 3. Install Python dependencies

**Option A — With NVIDIA GPU (CUDA 12.8):**

```powershell
python -m venv .venv
.\.venv\Scripts\activate
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r requirements.txt
```

**Option B — Without NVIDIA GPU (CPU only):**

```powershell
python -m venv .venv
.\.venv\Scripts\activate
pip install -r requirements.txt
```

### 4. Run the backend

```powershell
python vision_rover_cuda.py --ip <ESP32_IP>
```

Optional CLI flags (also configurable via environment variables):
* `--ip` / `ESP32_IP`: ESP32-CAM IP address (default `192.168.137.110`).
* `--port` / `PORT`: Flask HTTP port (default `5000`).
* `--model` / `MODEL_PATH`: YOLO model path (default `yolov8n.pt`, downloaded automatically on first run).
* `--imgsz` / `INPUT_SIZE`: YOLO inference input size (default `320`).

Open `http://localhost:5000` (controller), `http://localhost:5000/telemetry` (diagnostics), or `http://<HOST_IP>:5000` from a mobile device on the same network.

> **Windows Firewall:** Allow inbound UDP traffic on port `8889` and inbound TCP traffic on port `5000` for private networks.

---

## Hardware Acceleration Alternatives

The backend automatically selects **CUDA** when a compatible NVIDIA GPU is detected, and falls back to **CPU** with no code changes. If your host machine does not have an NVIDIA GPU, these Ultralytics-compatible alternatives are available (detailed in [`docs/GUIA_TECNICA_Y_ACELERACION.md`](docs/GUIA_TECNICA_Y_ACELERACION.md)):

| Available Hardware | Recommended Backend | Required Setup |
| :--- | :--- | :--- |
| **NVIDIA GPU (Windows/Linux)** | PyTorch + CUDA (default) | Install the `cu128` wheel (or driver-compatible CUDA build). |
| **NVIDIA GPU + Jetson / Edge** | **TensorRT** (`.engine` FP16) | Run `yolo export model=yolov8n.pt format=engine half=True imgsz=320` and pass `--model yolov8n.engine`. |
| **Intel CPU / iGPU / NPU** | **OpenVINO** | `pip install openvino`, export `format=openvino`, and pass `--model yolov8n_openvino_model/`. |
| **AMD / Intel GPU (Windows)** | **ONNX Runtime + DirectML** | Export `format=onnx` and install `onnxruntime-directml`. |
| **Apple Silicon (M1/M2/M3/M4)** | **PyTorch MPS** or CoreML | Switch `'cuda'` to `'mps'` in `ObjectDetector` or export `format=coreml`. |
| **CPU only** | **CPU + lower resolution** | Pass `--imgsz 256` or `192` to boost pure-CPU FPS. |

---

## License

Distributed under the MIT License. See [`LICENSE`](LICENSE) for details.

For deep-dive details on the UDP protocol, pin mapping, and hardware acceleration tuning, see [`docs/GUIA_TECNICA_Y_ACELERACION.md`](docs/GUIA_TECNICA_Y_ACELERACION.md).
