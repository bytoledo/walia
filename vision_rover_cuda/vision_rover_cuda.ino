#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_wifi.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ================= ASIGNACIÓN DE PINES (AI-THINKER ESP32-CAM) =================
// Bus de cámara OV2640 (SCCB + datos paralelos D0-D7)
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

// Pines de tracción: Puente H L298N (IN1/IN2 motor izq, IN3/IN4 motor der)
#define PIN_IN1           12
#define PIN_IN2           13
#define PIN_IN3           14
#define PIN_IN4           15

// Flash LED integrado (GPIO 4, alta corriente)
#define PIN_FLASH          4

// Canales PWM (LEDC) - compatibilidad Core 2.x (por canal) / 3.x (por pin)
#define CH_IN1             1
#define CH_IN2             2
#define CH_IN3             3
#define CH_IN4             4
#define CH_FLASH           5

#define PWM_FREQ        1000   // 1 kHz para motores DC
#define PWM_RESOLUTION     8   // 8 bits (0-255)
#define FLASH_PWM_FREQ  5000   // 5 kHz evita parpadeo visible en cámara

// Failsafe: detiene motores si no hay comando válido en este lapso (ms)
#define FAILSAFE_TIMEOUT_MS 1500

// Protocolo UDP: puerto fijo de control y MTU segura por fragmento
#define UDP_CTRL_PORT   8888
#define UDP_CHUNK_SIZE  1400

#ifndef ESP_ARDUINO_VERSION_VAL
#define ESP_ARDUINO_VERSION_VAL(major, minor, patch) ((major << 16) | (minor << 8) | (patch))
#endif

// ================= CREDENCIALES WI-FI =================
// Crea secrets.h a partir de secrets.example.h con tu SSID y contraseña
#include "secrets.h"

// ================= CLASE: GESTOR DE CÁMARA =================
// Configura sensor OV2640 en QVGA JPEG con doble búfer PSRAM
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

    // Reloj 20 MHz y compresión JPEG q=16
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size   = FRAMESIZE_QVGA; // 320x240: coincide con entrada YOLOv8
    config.jpeg_quality = 16;
    if (psramFound()) {
      config.fb_location = CAMERA_FB_IN_PSRAM;
      config.fb_count    = 2;
      config.grab_mode   = CAMERA_GRAB_LATEST; // Descarta frames viejos en DMA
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

    // Ajuste automático de exposición, balance de blancos y ganancia moderada
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      s->set_whitebal(s, 1);
      s->set_awb_gain(s, 1);
      s->set_wb_mode(s, 0);
      s->set_exposure_ctrl(s, 1);
      s->set_aec2(s, 1);
      s->set_ae_level(s, -1);
      s->set_gain_ctrl(s, 1);
      s->set_gainceiling(s, (gainceiling_t)2);
      s->set_brightness(s, -1);
    }
    Serial.println("[CÁMARA] Sensor OV2640 inicializado con éxito.");
    return true;
  }
};

// ================= CONTROLADOR DE TRACCIÓN Y CAMARA =================
// Gestiona PWM del puente H L298N, giros diferenciales y failsafe por inactividad
class MotionController {
private:
  int speedPwm = 160;
  float turnRatio = 0.45f;          // Factor de reducción para rueda interior en giros
  char currentCmd = 'S';
  unsigned long lastCommandMs = 0;

  // Abstracción LEDC: Core 3.x indexa por GPIO; Core 2.x indexa por canal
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
  // Inicializa canales PWM para motores y flash; arranca en estado seguro (detenido)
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

  // Detención automática si expira FAILSAFE_TIMEOUT_MS sin recibir comandos
  void checkFailsafe() {
    if (currentCmd != 'S' && (millis() - lastCommandMs) > FAILSAFE_TIMEOUT_MS) {
      stop();
    }
  }

  // F/B/L/R cardinales, G/I/H/J giros con innerSpeed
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

      // Giros proporcionales (rueda interior reducida por turnRatio)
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

// ================= GESTOR DE SERVICIOS Y RED =================
// Recibe comandos (M/L/P) en puerto 8888 y transmite JPEG fragmentado al host
class RoverNetwork {
private:
  WiFiUDP udpCtrl;
  WiFiUDP udpStream;
  MotionController &motion;

  IPAddress clientIp;
  uint16_t clientVideoPort = 0;
  unsigned long lastPingMs = 0;
  unsigned long lastFrameMs = 0;
  uint32_t frameSeq = 0;
  uint8_t txBuf[8 + UDP_CHUNK_SIZE]; // Cabecera 8B + payload máximo 1400B

  // Procesa datagramas entrantes; drena hasta 8 para priorizar el comando más reciente
  void handleUdpPacket() {
    for (int i = 0; i < 8; i++) {
      int pktLen = udpCtrl.parsePacket();
      if (pktLen <= 0) break;

      char buf[64];
      int n = udpCtrl.read(buf, sizeof(buf) - 1);
      if (n <= 0) continue;
      buf[n] = '\0';

      if (buf[0] == 'M' && buf[1] == ',') {
        // M,<cmd>,<speed>,<ratio> -> actualiza y ejecuta
        char cmd = buf[2];
        int spd = -1;
        float ratio = -1.0f;
        char *p1 = strchr(buf + 3, ',');
        if (p1) {
          spd = atoi(p1 + 1);
          char *p2 = strchr(p1 + 1, ',');
          if (p2) ratio = atof(p2 + 1);
        }
        if (spd >= 0) motion.setSpeed(spd);
        if (ratio >= 0.0f) motion.setTurnRatio(ratio);
        motion.execute(cmd);
      } else if (buf[0] == 'L' && buf[1] == ',') {
        // L,<0..255> -> intensidad PWM del flash LED
        motion.setFlash(atoi(buf + 2));
      } else if (buf[0] == 'P' && buf[1] == ',') {
        // P,<video_port> -> registra destino del stream y responde RSSI
        uint16_t vport = (uint16_t)atoi(buf + 2);
        if (vport > 0) {
          clientIp = udpCtrl.remoteIP();
          clientVideoPort = vport;
          lastPingMs = millis();
        }
        char rssiMsg[24];
        snprintf(rssiMsg, sizeof(rssiMsg), "R,%d dBm", WiFi.RSSI());
        udpCtrl.beginPacket(udpCtrl.remoteIP(), udpCtrl.remotePort());
        udpCtrl.write((const uint8_t *)rssiMsg, strlen(rssiMsg));
        udpCtrl.endPacket();
      }
    }
  }

  // Captura frame y lo fragmenta en chunks (~15 FPS máx, pausa tras 5 s sin ping)
  void sendVideoFrame() {
    unsigned long now = millis();
    if (clientVideoPort == 0 || (now - lastPingMs) > 5000) return;
    if ((now - lastFrameMs) < 66) return;
    lastFrameMs = now;

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return;

    uint8_t *jpgBuf = fb->buf;
    size_t jpgLen = fb->len;
    bool converted = false;

    if (fb->format != PIXFORMAT_JPEG) {
      converted = frame2jpg(fb, 80, &jpgBuf, &jpgLen);
      esp_camera_fb_return(fb);
      fb = NULL;
      if (!converted) return;
    }

    uint8_t totalChunks = (uint8_t)((jpgLen + UDP_CHUNK_SIZE - 1) / UDP_CHUNK_SIZE);
    if (totalChunks > 0 && totalChunks <= 64) {
      frameSeq++;
      for (uint8_t idx = 0; idx < totalChunks; idx++) {
        size_t offset = (size_t)idx * UDP_CHUNK_SIZE;
        uint16_t chunkLen = (uint16_t)min((size_t)UDP_CHUNK_SIZE, jpgLen - offset);

        // Cabecera 8B Big-Endian: frame_id (4B), chunk_len (2B), idx (1B), total (1B)
        txBuf[0] = (frameSeq >> 24) & 0xFF;
        txBuf[1] = (frameSeq >> 16) & 0xFF;
        txBuf[2] = (frameSeq >> 8) & 0xFF;
        txBuf[3] = frameSeq & 0xFF;
        txBuf[4] = (chunkLen >> 8) & 0xFF;
        txBuf[5] = chunkLen & 0xFF;
        txBuf[6] = idx;
        txBuf[7] = totalChunks;
        memcpy(txBuf + 8, jpgBuf + offset, chunkLen);

        udpStream.beginPacket(clientIp, clientVideoPort);
        udpStream.write(txBuf, 8 + chunkLen);
        udpStream.endPacket();
      }
    }

    if (fb) {
      esp_camera_fb_return(fb);
    } else if (converted && jpgBuf) {
      free(jpgBuf);
    }
  }

public:
  RoverNetwork(MotionController &m) : motion(m) {}

  // Conecta Wi-Fi en 802.11b/g sin ahorro de energía
  void init() {
    WiFi.mode(WIFI_STA);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G);
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("[WIFI] Conectando");

    while (WiFi.status() != WL_CONNECTED) {
      delay(400);
      Serial.print(".");
    }

    Serial.println("\n[WIFI] Conexión establecida.");
    Serial.print("[WIFI] IP Asignada: ");
    Serial.println(WiFi.localIP());

    udpCtrl.begin(UDP_CTRL_PORT);
    udpStream.begin(0);
    Serial.printf("[UDP] Control en puerto %d | Stream UDP dinámico activo.\n", UDP_CTRL_PORT);
  }

  // Ciclo principal de red: corta motores si cae Wi-Fi, valida failsafe, atiende UDP y video
  void handleClient() {
    if (WiFi.status() != WL_CONNECTED) {
      motion.stop();
      delay(10);
      return;
    }
    motion.checkFailsafe();
    handleUdpPacket();
    sendVideoFrame();
  }
};

// ================= INSTANCIAS GLOBALES =================
MotionController robotMotors;
RoverNetwork* netManager = nullptr;

// ================= SETUP Y LOOP =================
void setup() {
  // Desactiva detector brownout ante picos de corriente de Wi-Fi/cámara/motores
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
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