#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include "esp_http_server.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <lwip/sockets.h>

// ================= ASIGNACIÓN DE PINES (AI-THINKER ESP32-CAM) =================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// Pines de tracción (Puente H L298N)
#define PIN_IN1           12
#define PIN_IN2           13
#define PIN_IN3           14
#define PIN_IN4           15

// Flash integrado
#define PIN_FLASH          4

// Canales PWM (LEDC) - compatibilidad Core 2.x / 3.x
#define CH_IN1             1
#define CH_IN2             2
#define CH_IN3             3
#define CH_IN4             4
#define CH_FLASH           5

#define PWM_FREQ        1000
#define PWM_RESOLUTION     8
#define FLASH_PWM_FREQ  5000

// Tiempo máximo sin recibir comando antes de detener motores (ms)
#define FAILSAFE_TIMEOUT_MS 600

#ifndef ESP_ARDUINO_VERSION_VAL
#define ESP_ARDUINO_VERSION_VAL(major, minor, patch) ((major << 16) | (minor << 8) | (patch))
#endif

// ================= CREDENCIALES WI-FI =================
// Crea secrets.h a partir de secrets.example.h con tu SSID y contraseña
#include "secrets.h"

// ================= CLASE: GESTOR DE CÁMARA =================
class CameraManager {
public:
  static bool init() {
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;
    config.pin_d1       = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;
    config.pin_d3       = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;
    config.pin_d5       = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;
    config.pin_d7       = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;

    // Reloj a 10 MHz para filtrar ruido electromagnético
    config.xclk_freq_hz = 10000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size   = FRAMESIZE_QVGA; // 320x240
    config.jpeg_quality = 24;             // Ligero para Wi-Fi con ruido sin perder detección YOLO
    if (psramFound()) {
      config.fb_location = CAMERA_FB_IN_PSRAM;
      config.fb_count    = 2;
      config.grab_mode   = CAMERA_GRAB_LATEST; // Purga búfer DMA automáticamente
    } else {
      config.fb_location = CAMERA_FB_IN_DRAM;
      config.fb_count    = 1;
      config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
      Serial.printf("[CÁMARA] Error de inicialización: 0x%x\n", err);
      return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      s->set_whitebal(s, 1);
      s->set_awb_gain(s, 1);
      s->set_wb_mode(s, 0);
    }
    Serial.println("[CÁMARA] Sensor OV2640 inicializado con éxito.");
    return true;
  }
};

// ================= CLASE: CONTROLADOR DE TRACCIÓN Y CINEMÁTICA =================
class MotionController {
private:
  int speedPwm = 160;
  float turnRatio = 0.45f;
  char currentCmd = 'S';
  unsigned long lastCommandMs = 0;

  void writePinPWM(uint8_t pin, uint8_t ch, int value) {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(pin, value);
#else
    ledcWrite(ch, value);
#endif
  }

  void writePWM(int in1, int in2, int in3, int in4) {
    writePinPWM(PIN_IN1, CH_IN1, in1);
    writePinPWM(PIN_IN2, CH_IN2, in2);
    writePinPWM(PIN_IN3, CH_IN3, in3);
    writePinPWM(PIN_IN4, CH_IN4, in4);
  }

public:
  void init() {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttachChannel(PIN_IN1, PWM_FREQ, PWM_RESOLUTION, CH_IN1);
    ledcAttachChannel(PIN_IN2, PWM_FREQ, PWM_RESOLUTION, CH_IN2);
    ledcAttachChannel(PIN_IN3, PWM_FREQ, PWM_RESOLUTION, CH_IN3);
    ledcAttachChannel(PIN_IN4, PWM_FREQ, PWM_RESOLUTION, CH_IN4);
    ledcAttachChannel(PIN_FLASH, FLASH_PWM_FREQ, PWM_RESOLUTION, CH_FLASH);
#else
    ledcSetup(CH_IN1, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(CH_IN2, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(CH_IN3, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(CH_IN4, PWM_FREQ, PWM_RESOLUTION);

    ledcAttachPin(PIN_IN1, CH_IN1);
    ledcAttachPin(PIN_IN2, CH_IN2);
    ledcAttachPin(PIN_IN3, CH_IN3);
    ledcAttachPin(PIN_IN4, CH_IN4);

    ledcSetup(CH_FLASH, FLASH_PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PIN_FLASH, CH_FLASH);
#endif

    stop();
    setFlash(0);
    Serial.println("[MOTORES] Puente H y PWM listos.");
  }

  void setSpeed(int spd) {
    if (spd >= 0) {
      speedPwm = constrain(spd, 0, 255);
    }
  }

  void setTurnRatio(float ratio) {
    turnRatio = constrain(ratio, 0.0f, 1.0f);
  }

  void setFlash(int val) {
    writePinPWM(PIN_FLASH, CH_FLASH, constrain(val, 0, 255));
  }

  void stop() {
    currentCmd = 'S';
    writePWM(0, 0, 0, 0);
  }

  void checkFailsafe() {
    if (currentCmd != 'S' && (millis() - lastCommandMs) > FAILSAFE_TIMEOUT_MS) {
      stop();
    }
  }

  void execute(char cmd) {
    lastCommandMs = millis();
    currentCmd = cmd;
    int innerSpeed = (int)(speedPwm * turnRatio);

    switch (cmd) {
      // Movimientos cardinales directos
      case 'F': writePWM(speedPwm, 0, 0, speedPwm); break;
      case 'B': writePWM(0, speedPwm, speedPwm, 0); break;
      case 'L': writePWM(0, speedPwm, 0, speedPwm); break;
      case 'R': writePWM(speedPwm, 0, speedPwm, 0); break;

      // Giros combinados corregidos
      case 'G': // Adelante + Izquierda
        writePWM(innerSpeed, 0, 0, speedPwm);
        break;

      case 'I': // Adelante + Derecha
        writePWM(speedPwm, 0, 0, innerSpeed);
        break;

      case 'H': // Atrás + Izquierda
        writePWM(0, innerSpeed, speedPwm, 0);
        break;

      case 'J': // Atrás + Derecha
        writePWM(0, speedPwm, innerSpeed, 0);
        break;

      case 'S':
      default:
        stop();
        break;
    }
  }
};

// ================= CLASE: GESTOR DE SERVICIOS Y RED =================
class RoverNetwork {
private:
  WebServer controlServer;
  httpd_handle_t streamHttpd = NULL;
  MotionController &motion;

  static esp_err_t streamHandler(httpd_req_t *req) {
    camera_fb_t *fb = NULL;
    esp_err_t res = ESP_OK;
    size_t _jpg_buf_len = 0;
    uint8_t *_jpg_buf = NULL;
    char part_buf[64];

    res = httpd_resp_set_type(req, "multipart/x-mixed-replace; boundary=frame");
    if (res != ESP_OK) return res;

    // Desactiva algoritmo de Nagle para enviar cada frame al instante
    int sock = httpd_req_to_sockfd(req);
    int nodelay = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    while (true) {
      fb = esp_camera_fb_get();
      if (!fb) {
        res = ESP_FAIL;
        break;
      }

      if (fb->format != PIXFORMAT_JPEG) {
        bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
        esp_camera_fb_return(fb);
        fb = NULL;
        if (!jpeg_converted) {
          res = ESP_FAIL;
          break;
        }
      } else {
        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;
      }

      size_t hlen = snprintf(part_buf, 64, "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", _jpg_buf_len);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
      if (res == ESP_OK) {
        res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
      }
      if (res == ESP_OK) {
        res = httpd_resp_send_chunk(req, "\r\n", 2);
      }

      if (fb) {
        esp_camera_fb_return(fb);
        fb = NULL;
        _jpg_buf = NULL;
      } else if (_jpg_buf) {
        free(_jpg_buf);
        _jpg_buf = NULL;
      }

      if (res != ESP_OK) break;
    }
    return res;
  }

public:
  RoverNetwork(MotionController &m) : controlServer(80), motion(m) {}

  void init() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);         // Minimiza latencia en comandos HTTP y streaming
    WiFi.setAutoReconnect(true);  // Reconexión automática en segundo plano ante microcortes
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("[WIFI] Conectando");

    while (WiFi.status() != WL_CONNECTED) {
      delay(400);
      Serial.print(".");
    }

    Serial.println("\n[WIFI] Conexión establecida.");
    Serial.print("[WIFI] IP Asignada: ");
    Serial.println(WiFi.localIP());

    // Endpoint Atómico Consolidado
    controlServer.on("/action", [this]() {
      // 1. Se sincroniza la velocidad primero si viene presente
      if (controlServer.hasArg("speed")) {
        int spd = controlServer.arg("speed").toInt();
        motion.setSpeed(spd);
      }
      // 2. Se sincroniza la relación de giro si viene presente
      if (controlServer.hasArg("ratio")) {
        float r = controlServer.arg("ratio").toFloat();
        motion.setTurnRatio(r);
      }
      // 3. Se sincroniza el flash si viene presente
      if (controlServer.hasArg("flash")) {
        int fls = controlServer.arg("flash").toInt();
        motion.setFlash(fls);
      }
      // 4. Se ejecuta la cinemática con las variables ya cargadas
      if (controlServer.hasArg("go")) {
        char cmd = controlServer.arg("go")[0];
        motion.execute(cmd);
      }
      controlServer.send(200, "text/plain", "OK");
    });

    controlServer.on("/rssi", [this]() {
      int rssi = WiFi.RSSI();
      controlServer.send(200, "text/plain", String(rssi) + " dBm");
    });

    controlServer.begin();
    Serial.println("[HTTP] Servidor de control listo en puerto 80.");

    // Servidor MJPEG Streaming (Puerto 81)
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 81;
    config.ctrl_port = 32769;
    config.max_open_sockets = 2;
    config.lru_purge_enable = true; // Purga sockets colgados al reconectar Python
    config.send_wait_timeout = 2;
    config.recv_wait_timeout = 2;

    httpd_uri_t stream_uri = {
      .uri       = "/stream",
      .method    = HTTP_GET,
      .handler   = streamHandler,
      .user_ctx  = NULL
    };

    if (httpd_start(&streamHttpd, &config) == ESP_OK) {
      httpd_register_uri_handler(streamHttpd, &stream_uri);
      Serial.println("[STREAM] Servidor MJPEG activo en puerto 81.");
    }
  }

  void handleClient() {
    if (WiFi.status() != WL_CONNECTED) {
      motion.stop();
    } else {
      motion.checkFailsafe();
    }
    controlServer.handleClient();
  }
};

// ================= INSTANCIAS GLOBALES =================
MotionController robotMotors;
RoverNetwork* netManager = nullptr;

// ================= SETUP Y LOOP =================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Evita reinicios por micro-caídas de voltaje al activar Wi-Fi/cámara
  Serial.begin(115200);
  delay(200);
  Serial.println("\n--- INICIALIZANDO NODO ESP32-CAM ---");

  robotMotors.init();

  if (!CameraManager::init()) {
    Serial.println("[ERROR CRÍTICO] La cámara no pudo inicializar.");
    while (true) delay(1000);
  }

  netManager = new RoverNetwork(robotMotors);
  netManager->init();
  Serial.println("--- SISTEMA LISTO PARA OPERACIÓN ---");
}

void loop() {
  if (netManager) {
    netManager->handleClient();
  }
}