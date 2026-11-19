<div align="center">

# Vision Rover CUDA

![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat&logo=python&logoColor=white)
![CUDA](https://img.shields.io/badge/CUDA-PyTorch-76B900?style=flat&logo=nvidia&logoColor=white)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-00FFFF?style=flat)
![Flask](https://img.shields.io/badge/Flask-MJPEG%20Multicliente-000000?style=flat&logo=flask&logoColor=white)
![ESP32-CAM](https://img.shields.io/badge/ESP32--CAM-320x240%20MJPEG-E7352C?style=flat&logo=espressif&logoColor=white)

Sistema minimalista y de baja latencia para teleoperación y visión en tiempo real sobre **ESP32-CAM** (nodo delgado) + backend **Python / Flask / YOLOv8 en CUDA** con soporte multicliente.

[Características](#características) • [Arquitectura](#arquitectura) • [API y Controles](#api-y-controles) • [Puesta en Marcha](#puesta-en-marcha-rápida-quickstart)

</div>

---

## Características

* **Nodo Delgado ESP32-CAM (`vision_rover_cuda/vision_rover_cuda.ino`):**
  * Captura en `320×240` (`FRAMESIZE_QVGA`), reloj a `10 MHz`, `jpeg_quality=24`, buffer en PSRAM (`fb_count=2`, `CAMERA_GRAB_LATEST`).
  * `TCP_NODELAY` en el stream MJPEG (puerto `81`), `WiFi.setSleep(false)` y `WiFi.setAutoReconnect(true)` para baja latencia y recuperación ante microcortes.
  * Control PWM de puente H **L298N** con giros proporcionales (`F, B, L, R, G, I, H, J, S`), control de flash LED y **failsafe automático** a los `600 ms` sin comandos o pérdida de Wi-Fi.
* **Ingesta MJPEG de Baja Latencia (`VideoReceiver`):**
  * Lectura TCP *drop-oldest* que descarta frames rezagados y entrega el JPEG más reciente sin re-compresión para `/raw_feed` (rotación `180°` delegada al navegador vía CSS).
  * Cabeceras `Content-Length` y `Cache-Control: no-store` para renderizado inmediato en navegador.
* **Inferencia YOLOv8 Compartida en GPU (`ObjectDetector`):**
  * Un único hilo productor ejecuta YOLOv8 (`imgsz=320`, `conf=0.45`) en CUDA (o CPU como respaldo) y distribuye el stream anotado a todos los clientes conectados a `/ai_feed` vía `threading.Condition`.
* **Interfaz Táctil Multicliente (`RobotServer` + `RobotController`):**
  * Doble joystick táctil (dirección + tracción proporcional), sliders de potencia y flash, telemetría RSSI y botón de reconexión.
  * `requests.Session()` en Python y cola de 1 petición en vuelo (`dispatchMotion`) en el cliente con keepalive cada `200 ms`.

---

## Arquitectura

```mermaid
flowchart TD
    subgraph Edge["Nodo Embebido (ESP32-CAM)"]
        CAM["OV2640 320×240 MJPEG (:81/stream)"]
        CTRL_ESP["WebServer (:80/action, /rssi) + Failsafe 600ms"]
        MOT["Puente H L298N (PWM) + Flash LED"]
    end

    subgraph Backend["Host PC (vision_rover_cuda.py)"]
        RX["VideoReceiver (drop-oldest, sin re-compresión)"]
        AI["Hilo Único YOLOv8 CUDA (imgsz=320)"]
        RC["RobotController (requests.Session)"]
        WEB["Flask Multicliente (:5000)"]
    end

    subgraph Clients["Navegadores (PC / Móvil)"]
        RAW["Directa (/raw_feed)"]
        DET["YOLOv8 (/ai_feed)"]
        UI["Joysticks Táctiles + Telemetría"]
    end

    CAM --> RX
    RX --> WEB
    RX --> AI
    AI --> WEB
    WEB --> RAW
    WEB --> DET
    UI --> WEB
    WEB --> RC
    RC --> CTRL_ESP
    CTRL_ESP --> MOT
```

---

## API y Controles

* `GET /`: Interfaz web responsiva (landscape / portrait) con doble joystick táctil.
* `GET /raw_feed`: Stream MJPEG directo del ESP32-CAM.
* `GET /ai_feed`: Stream MJPEG anotado con YOLOv8 y FPS de GPU.
* `GET /api/action?go=<CMD>&speed=<0..255>&ratio=<0.0..1.0>`: Envío atómico de movimiento al ESP32.
* `GET /api/flash?val=<0..255>`: Control de intensidad del flash LED.
* `GET /api/rssi`: Intensidad de señal Wi-Fi del ESP32 (`dBm`).
* `GET /api/restart_stream`: Reinicia el receptor de video MJPEG.

---

## Puesta en Marcha Rápida (Quickstart)

### 1. Clonar el repositorio

```bash
git clone https://github.com/ToIedo/vision-rover-cuda.git
cd vision-rover-cuda
```

### 2. Configurar y subir el firmware al ESP32-CAM

1. Copia `vision_rover_cuda/secrets.example.h` como `vision_rover_cuda/secrets.h` y coloca tu `WIFI_SSID` y `WIFI_PASS`.
2. Abre `vision_rover_cuda/vision_rover_cuda.ino` en **Arduino IDE**:
   * **Board:** `AI Thinker ESP32-CAM`
   * **Flash Mode:** `DIO`
   * **Upload Speed:** `115200`
3. Sube el sketch y anota la IP asignada en el Monitor Serie (`115200` baudios).

### 3. Instalar dependencias en Python (con CUDA)

```powershell
python -m venv .venv
.\.venv\Scripts\activate
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r requirements.txt
```

### 4. Ejecutar el backend

```powershell
python vision_rover_cuda.py --ip <IP_DEL_ESP32>
```

*(Ultralytics descargará `yolov8n.pt` automáticamente en el primer arranque si no existe).*

Abre `http://localhost:5000` en tu navegador (o `http://<IP_HOST>:5000` desde el celular).
