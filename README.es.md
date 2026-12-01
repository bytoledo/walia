<div align="center">

# WALIA

**Wireless Accelerated Low-latency Inference Apparatus**

[English](README.md) | **Español**

![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat&logo=python&logoColor=white)
![CUDA](https://img.shields.io/badge/CUDA-PyTorch-76B900?style=flat&logo=nvidia&logoColor=white)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-00FFFF?style=flat)
![Flask](https://img.shields.io/badge/Flask-MJPEG%20Multicliente-000000?style=flat&logo=flask&logoColor=white)
![ESP32-CAM](https://img.shields.io/badge/ESP32--CAM-UDP%20320x240-E7352C?style=flat&logo=espressif&logoColor=white)

Sistema de teleoperación y visión por computadora en tiempo real sobre **ESP32-CAM** (nodo embebido por UDP puro) y backend **Python / Flask / YOLOv8** con aceleración **CUDA** y soporte multicliente.

[Características](#características) • [Arquitectura](#arquitectura) • [Instalación y Uso](#instalación-y-puesta-en-marcha) • [Alternativas de Aceleración](#alternativas-a-la-aceleración-por-hardware) • [Documentación Técnica](docs/GUIA_TECNICA_Y_ACELERACION.md)

</div>

---

## Características

* **Nodo Embebido ESP32-CAM (`vision_rover_cuda/vision_rover_cuda.ino`):**
  * Captura QVGA (`320×240`) con reloj a `20 MHz`, `jpeg_quality=16` y doble búfer DMA en PSRAM (`CAMERA_GRAB_LATEST`).
  * Transporte **UDP puro**: control en puerto `8888` y transmisión de video fragmentado (`1400 B` por paquete, cabecera de `8 B` Big-Endian, tope ~`15 FPS`).
  * Control PWM diferencial para puente H **L298N** (`F, B, L, R, G, I, H, J, S`), flash LED con PWM a `5 kHz` y **failsafe** automático a los `1500 ms` sin comandos o ante pérdida de Wi-Fi.
* **Receptor UDP de Baja Latencia (`VideoReceiver`):**
  * Escucha en puerto UDP `8889` (`SO_RCVBUF = 256 KB`), descarta frames incompletos al recibir un `frame_id` más nuevo y valida marcadores JPEG (`FFD8`–`FFD9`).
  * Entrega directa a `/raw_feed` sin re-compresión (rotación `180°` delegada al navegador vía CSS).
* **Inferencia YOLOv8 Compartida (`ObjectDetector`):**
  * Hilo único productor ejecuta YOLOv8 (`yolov8n.pt`, `imgsz=320`, `conf=0.35`) en **CUDA** (o CPU como respaldo) y distribuye el stream anotado a `/ai_feed` mediante `threading.Condition`.
* **Interfaz Web Multicliente y Telemetría (`RobotServer`):**
  * Doble joystick táctil responsivo (landscape / portrait), sliders de potencia y flash (corrección gamma `2.2`), keepalive cada `500 ms` y badge RSSI.
  * Panel de diagnóstico local en `/telemetry` y `/api/telemetry` (restringido a `127.0.0.1` / `::1`).

---

## Arquitectura

```mermaid
flowchart TD
    subgraph Edge["Nodo Embebido (ESP32-CAM)"]
        CAM["OV2640 320×240 JPEG (20 MHz, q=16)"]
        NET["RoverNetwork (UDP :8888 Ctrl / Chunks 1400B)"]
        MOT["MotionController L298N PWM + Failsafe 1500ms"]
    end

    subgraph Backend["Host PC (vision_rover_cuda.py)"]
        RX["VideoReceiver (UDP :8889, drop-incomplete)"]
        AI["ObjectDetector (YOLOv8 CUDA/CPU, imgsz=320)"]
        RC["RobotController (UDP :8888, antirrebote 40ms)"]
        WEB["Flask Multicliente (:5000 + /telemetry localhost)"]
    end

    subgraph Clients["Navegadores (PC / Móvil)"]
        RAW["Directa (/raw_feed)"]
        DET["YOLOv8 (/ai_feed)"]
        UI["Joysticks Táctiles + RSSI"]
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
    RC -->|Comandos UDP :8888| NET
    NET --> MOT
```

---

## API y Endpoints

| Endpoint | Acceso | Descripción |
| :--- | :--- | :--- |
| `GET /` | Red local | Interfaz táctil de teleoperación con doble joystick y video dual. |
| `GET /raw_feed` | Red local | Stream MJPEG directo del ESP32-CAM sin re-compresión. |
| `GET /ai_feed` | Red local | Stream MJPEG anotado con YOLOv8 y contador de FPS. |
| `GET /api/action?go=<CMD>&speed=<0..255>&ratio=<0..1>` | Red local | Envía comando de tracción (`F,B,L,R,G,I,H,J,S`) por UDP. |
| `GET /api/flash?val=<0..255>` | Red local | Ajusta la intensidad PWM del flash LED. |
| `GET /api/rssi` | Red local | Devuelve la última intensidad de señal Wi-Fi (`dBm`). |
| `GET /api/restart_stream` | Red local | Reinicia los sockets UDP de recepción de video. |
| `GET /telemetry` | Solo `localhost` | Dashboard en tiempo real de GPU, stream UDP, clientes y eventos. |
| `GET /api/telemetry` | Solo `localhost` | Payload JSON con métricas de inferencia, red y control. |

---

## Instalación y Puesta en Marcha

### 1. Clonar el repositorio

```bash
git clone https://github.com/bytoledo/walia.git
cd walia
```

### 2. Configurar y cargar el firmware al ESP32-CAM

1. Copia [`vision_rover_cuda/secrets.example.h`](vision_rover_cuda/secrets.example.h) como `vision_rover_cuda/secrets.h` y escribe tu `WIFI_SSID` y `WIFI_PASS` (archivo ignorado por Git).
2. Abre [`vision_rover_cuda/vision_rover_cuda.ino`](vision_rover_cuda/vision_rover_cuda.ino) en **Arduino IDE**:
   * **Board:** `AI Thinker ESP32-CAM`
   * **Flash Mode:** `DIO`
   * **Upload Speed:** `115200`
3. Compila, sube el sketch y consulta la IP asignada en el Monitor Serie (`115200` baudios).

### 3. Instalar dependencias en Python

**Opción A — Con GPU NVIDIA (CUDA 12.8):**

```powershell
python -m venv .venv
.\.venv\Scripts\activate
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r requirements.txt
```

**Opción B — Sin GPU NVIDIA (solo CPU):**

```powershell
python -m venv .venv
.\.venv\Scripts\activate
pip install -r requirements.txt
```

### 4. Ejecutar el backend

```powershell
python vision_rover_cuda.py --ip <IP_DEL_ESP32>
```

Parámetros opcionales (también configurables por variables de entorno):
* `--ip` / `ESP32_IP`: IP del ESP32-CAM (por defecto `192.168.137.110`).
* `--port` / `PORT`: puerto HTTP de Flask (por defecto `5000`).
* `--model` / `MODEL_PATH`: modelo YOLO (por defecto `yolov8n.pt`, se descarga automáticamente en el primer arranque).
* `--imgsz` / `INPUT_SIZE`: resolución de entrada YOLO (por defecto `320`).

Abre `http://localhost:5000` (control), `http://localhost:5000/telemetry` (diagnóstico) o `http://<IP_HOST>:5000` desde un teléfono en la misma red.

> **Firewall en Windows:** Asegúrate de permitir tráfico UDP entrante en el puerto `8889` y TCP entrante en `5000` para redes privadas.

---

## Alternativas a la Aceleración por Hardware

El sistema selecciona **CUDA** automáticamente si detecta una GPU NVIDIA compatible; en caso contrario cambia a **CPU** sin modificar código. Si el equipo anfitrión no cuenta con GPU NVIDIA, existen estas alternativas detalladas en [`docs/GUIA_TECNICA_Y_ACELERACION.md`](docs/GUIA_TECNICA_Y_ACELERACION.md):

| Hardware disponible | Alternativa recomendada | Cambio requerido |
| :--- | :--- | :--- |
| **GPU NVIDIA (Windows/Linux)** | PyTorch + CUDA (predeterminado) | Instalar rueda `cu128` (o compatible con el driver). |
| **GPU NVIDIA + Jetson / Edge** | **TensorRT** (`.engine` FP16) | Exportar `yolo export model=yolov8n.pt format=engine half=True imgsz=320` y pasar `--model yolov8n.engine`. |
| **CPU / iGPU / NPU Intel** | **OpenVINO** | `pip install openvino`, exportar `format=openvino` y pasar `--model yolov8n_openvino_model/`. |
| **GPU AMD / Intel (Windows)** | **ONNX Runtime + DirectML** | Exportar `format=onnx` e instalar `onnxruntime-directml`. |
| **Apple Silicon (M1/M2/M3/M4)** | **PyTorch MPS** o CoreML | Cambiar `'cuda'` por `'mps'` en `ObjectDetector` o exportar `format=coreml`. |
| **Sin GPU dedicada** | **CPU + ajuste de resolución** | Usar `--imgsz 256` o `192` para aumentar FPS en CPU pura. |

---

## Licencia

Distribuido bajo la licencia MIT. Consulta el archivo [`LICENSE`](LICENSE) para más detalles.

Para profundizar en el protocolo UDP, mapeo de pines y alternativas de aceleración, revisa [`docs/GUIA_TECNICA_Y_ACELERACION.md`](docs/GUIA_TECNICA_Y_ACELERACION.md).
