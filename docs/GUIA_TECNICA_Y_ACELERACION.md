# Guía Técnica, Operación y Alternativas de Aceleración — WALIA

Documento técnico de referencia para arquitectura, despliegue, operación y mantenimiento del sistema **WALIA** (*Wireless Accelerated Low-latency Inference Apparatus*).

---

## 1. Estructura del Repositorio

| Archivo | Rol |
| :--- | :--- |
| [`vision_rover_cuda/vision_rover_cuda.ino`](../vision_rover_cuda/vision_rover_cuda.ino) | Firmware del nodo ESP32-CAM: captura OV2640, PWM L298N, failsafe y transporte UDP. |
| [`vision_rover_cuda/secrets.example.h`](../vision_rover_cuda/secrets.example.h) | Plantilla de credenciales Wi-Fi (copiar como `secrets.h`, ignorado por Git). |
| [`vision_rover_cuda.py`](../vision_rover_cuda.py) | Backend host: receptor UDP de video, inferencia YOLOv8 (CUDA/CPU), servidor Flask y UI táctil. |
| [`requirements.txt`](../requirements.txt) | Dependencias base de Python (`flask`, `numpy`, `opencv-python`, `ultralytics`). |
| [`README.md`](../README.md) | Resumen ejecutivo, arquitectura y guía de inicio rápido. |

---

## 2. Conexiones de Hardware (ESP32-CAM AI-Thinker + L298N)

| Señal | GPIO ESP32-CAM | Pin L298N / Periférico | Función |
| :--- | :---: | :--- | :--- |
| `PIN_IN1` | `12` | `IN1` | Motor izquierdo — avance / PWM (`CH_IN1`) |
| `PIN_IN2` | `13` | `IN2` | Motor izquierdo — reversa / PWM (`CH_IN2`) |
| `PIN_IN3` | `14` | `IN3` | Motor derecho — reversa / PWM (`CH_IN3`) |
| `PIN_IN4` | `15` | `IN4` | Motor derecho — avance / PWM (`CH_IN4`) |
| `PIN_FLASH` | `4` | LED integrado | Iluminación auxiliar (`5 kHz`, 8 bits) |
| `GND` | `GND` | `GND` común | Referencia compartida obligatoria |

> **Nota de alimentación:** El ESP32-CAM requiere una fuente estable de `5 V` (≥ `1 A`) independiente de la etapa de potencia de los motores. El firmware desactiva el detector de *brownout* (`RTC_CNTL_BROWN_OUT_REG`) para tolerar picos transitorios al transmitir por Wi-Fi.

---

## 3. Protocolo de Comunicación (UDP Puro)

### 3.1 Canal de Control y Keepalive (`Puerto 8888`)

Datagramas ASCII enviados desde el host (`RobotController` / `VideoReceiver`) hacia el ESP32-CAM:

| Mensaje | Dirección | Descripción |
| :--- | :--- | :--- |
| `M,<cmd>,<speed>,<ratio>` | Host → ESP32 | Comando de movimiento (`F,B,L,R,G,I,H,J,S`), PWM (`0..255`) y factor de giro (`0.00..1.00`). |
| `L,<val>` | Host → ESP32 | Intensidad PWM del flash LED (`0..255`). |
| `P,<video_port>` | Host → ESP32 | Ping cada `1.0 s`; registra IP/puerto de video del host. |
| `R,<rssi> dBm` | ESP32 → Host | Respuesta inmediata al ping con la intensidad de señal Wi-Fi. |

* En el ESP32, `handleUdpPacket()` drena hasta `8` datagramas pendientes por ciclo para ejecutar siempre el comando más reciente sin latencia acumulada.
* En el host, `send_motion()` aplica antirrebote de `40 ms` para estados idénticos, dejando pasar `S` (*Stop*) de forma inmediata.

### 3.2 Canal de Video Fragmentado (`Puerto 8889`)

El ESP32 captura frames `320×240` (`PIXFORMAT_JPEG`, `q=16`, `xclk=20 MHz`, tope ~`15 FPS`) y los fragmenta en bloques de hasta `1400 bytes` (`UDP_CHUNK_SIZE`).

Cada datagrama inicia con una cabecera binaria de **8 bytes en Big-Endian** (`!IHBB`):

| Offset | Tipo | Campo | Descripción |
| :---: | :---: | :--- | :--- |
| `0..3` | `uint32` | `frame_id` | Identificador incremental del frame. |
| `4..5` | `uint16` | `chunk_len` | Longitud útil del fragmento JPEG (`<= 1400`). |
| `6` | `uint8` | `idx` | Índice del fragmento (`0 .. total-1`). |
| `7` | `uint8` | `total` | Total de fragmentos del frame (`1 .. 64`). |

* **Estrategia *drop-incomplete*:** Si llega un paquete con nuevo `frame_id`, el receptor descarta cualquier frame anterior incompleto para evitar latencia.
* **Validación:** Solo se publica un frame si contiene todos sus fragmentos, supera `1000 B` y conserva los marcadores JPEG `0xFF 0xD8` (SOI) y `0xFF 0xD9` (EOI).

---

## 4. Comandos de Movimiento y Seguridad

| Comando | Acción | Rueda Izquierda | Rueda Derecha |
| :---: | :--- | :--- | :--- |
| `F` / `B` | Avance / Reversa | `speedPwm` | `speedPwm` |
| `L` / `R` | Giro sobre eje (izq / der) | `speedPwm` (inv) | `speedPwm` (inv) |
| `G` / `I` | Curva adelante (izq / der) | `inner` / `speedPwm` | `speedPwm` / `inner` |
| `H` / `J` | Curva atrás (izq / der) | `inner` / `speedPwm` | `speedPwm` / `inner` |
| `S` | Detención total | `0` | `0` |

* `innerSpeed = speedPwm * turnRatio`, donde `turnRatio` varía dinámicamente entre `0.70` (giro suave) y `0.15` (giro cerrado) según el desplazamiento del joystick horizontal.
* **Failsafe doble:**
  1. Si transcurren más de `1500 ms` (`FAILSAFE_TIMEOUT_MS`) sin comandos, `checkFailsafe()` detiene los motores.
  2. Si `WiFi.status() != WL_CONNECTED`, `handleClient()` corta los motores de inmediato.

---

## 5. Instrucciones Detalladas de Instalación y Ejecución

### Paso 1: Firmware ESP32-CAM (Arduino IDE)
1. Instalar el soporte de placas **esp32 by Espressif Systems** en el Gestor de Tarjetas de Arduino IDE.
2. Copiar `vision_rover_cuda/secrets.example.h` como `vision_rover_cuda/secrets.h` y colocar el SSID y contraseña de una red Wi-Fi de **2.4 GHz** (el ESP32-CAM no soporta 5 GHz).
3. Seleccionar:
   * **Placa:** `AI Thinker ESP32-CAM`
   * **Flash Mode:** `DIO`
   * **Partition Scheme:** `Huge APP (3MB No OTA/1MB SPIFFS)` (recomendado si falta espacio).
4. Subir el código (manteniendo `GPIO 0` a `GND` durante el flasheo si se usa programador FTDI externo), retirar el puente y abrir el Monitor Serie a `115200` baudios para anotar la IP asignada.

### Paso 2: Entorno Python en el Host
1. Crear y activar entorno virtual:
   ```powershell
   python -m venv .venv
   .\.venv\Scripts\activate
   ```
2. Instalar PyTorch (con CUDA si hay GPU NVIDIA) y dependencias:
   ```powershell
   pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
   pip install -r requirements.txt
   ```
3. Verificar reglas de Firewall en Windows (permitir `UDP 8889` entrante y `TCP 5000` entrante en red privada).

### Paso 3: Ejecución y Operación
```powershell
python vision_rover_cuda.py --ip <IP_DEL_ESP32>
```
* **Control web (PC o móvil):** `http://<IP_HOST>:5000`
* **Telemetría técnica (solo PC local):** `http://localhost:5000/telemetry`

---

## 6. Alternativas a la Aceleración por Hardware

El módulo `ObjectDetector` en [`vision_rover_cuda.py`](../vision_rover_cuda.py) detecta CUDA automáticamente y hace respaldo a CPU cuando no existe GPU NVIDIA. Si se requiere ejecutar el proyecto en equipos sin CUDA o maximizar el rendimiento en otro hardware, se pueden usar las siguientes alternativas compatibles con Ultralytics YOLOv8:

### 6.1 CPU Estándar (Sin GPU dedicada)
* **Cuándo usar:** Laptops o PCs de evaluación sin GPU NVIDIA.
* **Configuración:** Instalar solo `pip install -r requirements.txt` (PyTorch CPU se instala automáticamente).
* **Optimización recomendada:** Reducir resolución de inferencia para mantener fluidez:
  ```powershell
  python vision_rover_cuda.py --ip <IP_DEL_ESP32> --imgsz 224
  ```
* **Rendimiento esperado:** ~`6–15 FPS` en procesadores modernos x86_64 (suficiente para pruebas funcionales, dado que la cámara transmite a ~`15 FPS`).

### 6.2 Intel OpenVINO (CPU Intel / Gráficos Integrados Intel / NPU)
* **Cuándo usar:** Equipos con procesador Intel Core (especialmente laptops sin GPU NVIDIA). Acelera entre `2×` y `3×` frente a PyTorch CPU.
* **Pasos:**
  ```powershell
  pip install openvino
  yolo export model=yolov8n.pt format=openvino imgsz=320 half=True
  python vision_rover_cuda.py --ip <IP_DEL_ESP32> --model yolov8n_openvino_model
  ```

### 6.3 ONNX Runtime + DirectML (GPUs AMD Radeon e Intel Arc en Windows)
* **Cuándo usar:** PCs Windows con GPU AMD o Intel integrada/dedicada.
* **Pasos:**
  ```powershell
  pip install onnx onnxruntime-directml
  yolo export model=yolov8n.pt format=onnx imgsz=320
  ```
  Luego ejecutar pasando `--model yolov8n.onnx` (o usar `onnxruntime` con `DmlExecutionProvider` si se requiere fijar explícitamente el proveedor DirectML).

### 6.4 NVIDIA TensorRT (Máximo rendimiento en GPU NVIDIA / Jetson)
* **Cuándo usar:** Despliegue en **NVIDIA Jetson** (Nano/Orin) o PCs NVIDIA donde se busque latencia mínima (< `3 ms`).
* **Pasos:**
  ```powershell
  pip install tensorrt
  yolo export model=yolov8n.pt format=engine imgsz=320 half=True
  python vision_rover_cuda.py --ip <IP_DEL_ESP32> --model yolov8n.engine
  ```

### 6.5 Apple Silicon (macOS M1 / M2 / M3 / M4)
* **Cuándo usar:** Evaluación en MacBook con chip Apple Silicon.
* **Pasos:** Cambiar la detección de dispositivo en `ObjectDetector.__init__` para incluir MPS:
  ```python
  self.device = 'cuda' if torch.cuda.is_available() else ('mps' if torch.backends.mps.is_available() else 'cpu')
  ```
  Opcionalmente exportar a CoreML (`yolo export model=yolov8n.pt format=coreml imgsz=320`).

---

## 7. Solución de Problemas Frecuentes

| Síntoma | Causa probable | Solución |
| :--- | :--- | :--- |
| `/raw_feed` muestra *"Buscando Video..."* | Firewall bloquea UDP `8889` o IP incorrecta del ESP32. | Verificar `--ip`, habilitar puerto UDP `8889` en Firewall y revisar RSSI en Monitor Serie. |
| Video lento o con cortes | Red Wi-Fi saturada o señal débil (`< -75 dBm`). | Usar red 2.4 GHz dedicada/hotspot cercano; bajar `jpeg_quality` o `imgsz` a `256`. |
| El ESP32 se reinicia al mover motores | Caída de voltaje en la fuente de `5 V`. | Separar alimentación lógica (`5 V` estable) de la batería de motores manteniendo `GND` común. |
| `/telemetry` devuelve `403 Forbidden` | Acceso desde otro dispositivo de la red. | Comportamiento intencional: abrir únicamente desde `http://localhost:5000/telemetry` en el host. |

---

## 8. Licencia

Este proyecto y su documentación se distribuyen bajo la licencia MIT. Consulta [`LICENSE`](../LICENSE) para más información.
