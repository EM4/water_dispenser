#include <Arduino.h>
#include <U8g2lib.h>
#include <SPI.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include "time.h"
#include "esp_task_wdt.h"
#include <WebServer.h>
#include <HTTPUpdateServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>

Preferences prefs;

// ---------------------------------------------------------------------------
// STRUCTS
// ---------------------------------------------------------------------------
struct Button {
  uint8_t raw = HIGH;
  uint8_t stable = HIGH;
  uint8_t last = HIGH;
  uint8_t cnt = 0;
};

struct WifiState {
  String ssid = "";
  String ip   = "";
  int rssi    = 0;
  bool connected = false;
  bool trying    = false;
  uint16_t seconds = 0;
} wifi;

struct SystemState {
  uint32_t systemUptime = 0;
  uint32_t totalServiceTime = 0;
  uint32_t currentServiceTime = 0;

  float waterDispensed = 0.0f;
  float waterCurrentService = 0.0f;
  float waterLastService = 0.0f;

  float flowRateLMin = 0.0f;
  bool flowSensorOK = true;
  uint16_t noFlowSeconds = 0;

  bool valve = false;
} sys;

struct MqttState {
  bool connected = false;
  uint16_t retrySeconds = 0;
  uint16_t pubSeconds = 0;
  bool discoveryPending = false;
  uint16_t discoveryDelay = 0;
} mqtt;

// ---------------------------------------------------------------------------
// CONFIG
// ---------------------------------------------------------------------------
const char* WIFI_SSID = "MONTES-5G";
const char* WIFI_PASS = "Av.Brasil-1433";

const char* MQTT_IP   = "192.168.0.214";
const int   MQTT_PORT = 1883;
const char* MQTT_USER = "mqtt";
const char* MQTT_PASS = "M:Z9BTx2:VmpuPX";

// ---------------------------------------------------------------------------
// SSR STATE MACHINE
// ---------------------------------------------------------------------------
enum SSRState { SSR_OFF, SSR_ON_MANUAL, SSR_ON_AUTO };

SSRState ssrState = SSR_OFF;

// ---------------------------------------------------------------------------
// TIMERS (1 ms tick)
// ---------------------------------------------------------------------------
hw_timer_t* timer = nullptr;

volatile uint32_t t_wifiTaskTimer       = 0;
volatile uint32_t t_mqttTaskTimer       = 0;
volatile uint32_t t_buttonScanTimer     = 0;
volatile uint32_t t_systemUptime        = 0;
volatile uint32_t t_displayRefreshTimer = 0;
volatile uint32_t t_displayIdleTimer    = 0;
volatile uint32_t t_ssrAutoOff          = 0;

void IRAM_ATTR onTimer() {
  t_wifiTaskTimer++;
  t_mqttTaskTimer++;
  t_buttonScanTimer++;
  t_systemUptime++;
  t_displayRefreshTimer++;
  t_displayIdleTimer++;
  t_ssrAutoOff++;
}

// ---------------------------------------------------------------------------
// FLOW SENSOR
// ---------------------------------------------------------------------------
volatile uint32_t flowPulseCount = 0;
volatile uint32_t lastPulseMicros = 0;

const float FLOW_PULSES_PER_LITER = 450.0f;
const uint32_t MIN_PULSE_US = 500;
const float FLOW_ALPHA = 0.25f;
const uint16_t AUTO_OFF_SECONDS = 10;

float autoTargetLiters = 0.5f;
float flowCalibration = 1.25f;

void IRAM_ATTR flowISR() {
  uint32_t now = micros();
  if (now - lastPulseMicros > MIN_PULSE_US) {
    flowPulseCount++;
    lastPulseMicros = now;
  }
}

// ---------------------------------------------------------------------------
// OLED
// ---------------------------------------------------------------------------
U8G2_SH1106_128X64_NONAME_F_4W_HW_SPI *u8g2;

// ---------------------------------------------------------------------------
// BUTTONS
// ---------------------------------------------------------------------------
const int PIN_LED = 2;
const int PIN_BTN_RED    = 25;
const int PIN_BTN_YELLOW = 26;
const int PIN_BTN_GREEN  = 27;
const int PIN_SSR        = 32;
const int PIN_WATER_FLOW = 35;

Button btnGreen, btnYellow, btnRed;

bool debounce(Button &b, int pin) {
  b.raw = digitalRead(pin);
  if (b.raw == b.stable) b.cnt = 0;
  else if (++b.cnt >= 5) { b.stable = b.raw; b.cnt = 0; }

  bool pressed = (b.last == HIGH && b.stable == LOW);
  b.last = b.stable;
  return pressed;
}

// ---------------------------------------------------------------------------
// DISPLAY SCREENS
// ---------------------------------------------------------------------------
enum Screen { SCR_WELCOME, SCR_TEST, SCR_MESSAGE, SCR_SSR, SCR_SYSINFO };

int screen = SCR_WELCOME;
char msgText[32] = "";
int sysInfoPage = 0;
const int sysInfoPages = 2;

bool displayOff = false;
bool displayJustTurnedOff = false;

struct tm timeinfo;

void drawTopBar() {
  u8g2->setFont(u8g2_font_6x12_tr);

  if (!wifi.connected) {
    u8g2->drawStr(0, 12, "----/--/--");
    u8g2->drawStr(80, 12, "--:--:--");
    return;
  }

  if (getLocalTime(&timeinfo)) {
    char dateStr[16], timeStr[16];
    strftime(dateStr, sizeof(dateStr), "%Y-%m-%d", &timeinfo);
    strftime(timeStr, sizeof(timeStr), "%H:%M:%S", &timeinfo);
    u8g2->drawStr(0, 12, dateStr);
    u8g2->drawStr(80, 12, timeStr);
  }
}

void drawWelcome() {
  u8g2->clearBuffer();
  drawTopBar();

  u8g2->setFont(u8g2_font_ncenB14_tr);
  u8g2->drawStr(0, 35, "BIENVENIDO");

  u8g2->setFont(u8g2_font_6x12_tr);

  char buf1[32];
  sprintf(buf1, "T.Tiempo: %lus", sys.totalServiceTime);
  u8g2->drawStr(5, 52, buf1);

  char buf2[32];
  sprintf(buf2, "T.Agua:   %.2f L", sys.waterDispensed);
  u8g2->drawStr(5, 64, buf2);

  u8g2->sendBuffer();
}

void drawTest() {
  static int counter = 0;
  u8g2->clearBuffer();
  drawTopBar();
  u8g2->setFont(u8g2_font_7x14B_tr);
  u8g2->drawStr(0, 30, "Test Screen");
  u8g2->drawHLine(0, 33, 128);
  char buf[32];
  sprintf(buf, "Counter: %d", counter++);
  u8g2->drawStr(0, 55, buf);
  u8g2->sendBuffer();
}

void drawMessage() {
  u8g2->clearBuffer();
  drawTopBar();
  u8g2->setFont(u8g2_font_ncenB14_tr);
  u8g2->drawStr(5, 40, msgText);
  u8g2->sendBuffer();
}

void drawSSR() {
  u8g2->clearBuffer();
  drawTopBar();

  u8g2->setFont(u8g2_font_ncenB10_tr);
  u8g2->drawStr(20, 28, sys.valve ? "ABIERTO" : "CERRADO");

  u8g2->setFont(u8g2_font_6x12_tr);

  if (sys.valve) {
    char buf1[32];
    sprintf(buf1, "Tiempo: %lus", sys.currentServiceTime);
    u8g2->drawStr(5, 40, buf1);

    char buf2[32];
    sprintf(buf2, "Agua:   %.2f L", sys.waterCurrentService);
    u8g2->drawStr(5, 52, buf2);

    char buf3[32];
    sprintf(buf3, "Caudal: %.2f L/m", sys.flowRateLMin);
    u8g2->drawStr(5, 64, buf3);

  } else {
    char buf3[32];
    sprintf(buf3, "Ultimo: %.2f L", sys.waterLastService);
    u8g2->drawStr(5, 52, buf3);

    char buf2[32];
    sprintf(buf2, "Total:  %.2f L", sys.waterDispensed);
    u8g2->drawStr(5, 64, buf2);
  }

  u8g2->sendBuffer();
}

void drawSysInfo() {
  u8g2->clearBuffer();
  drawTopBar();
  u8g2->setFont(u8g2_font_6x12_tr);

  if (sysInfoPage == 0) {

    u8g2->drawStr(0, 28, "SSID:");
    u8g2->drawStr(45, 28, wifi.ssid.c_str());

    u8g2->drawStr(0, 40, "IP:");
    u8g2->drawStr(45, 40, wifi.ip.c_str());

    char rssiBuf[20];
    sprintf(rssiBuf, "%d dBm", wifi.rssi);
    u8g2->drawStr(0, 52, "RSSI:");
    u8g2->drawStr(45, 52, rssiBuf);

    const char* mqttState = mqtt.connected ? "MQTT: OK" : "MQTT: OFF";
    u8g2->drawStr(0, 64, mqttState);

  } else {

    char b1[32], b2[32], b3[32];
    sprintf(b1, "T.Ence: %lus", sys.systemUptime);
    sprintf(b2, "T.Serv: %lus", sys.totalServiceTime);
    sprintf(b3, "T.Agua: %.2f L", sys.waterDispensed);

    u8g2->drawStr(0, 28, b1);
    u8g2->drawStr(0, 40, b2);
    u8g2->drawStr(0, 52, b3);
  }

  u8g2->sendBuffer();
}

// ---------------------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------------------
WiFiClient espClient;
PubSubClient mqttClient(espClient);

void mqttPublishStatus() {
  if (!mqtt.connected) return;

  mqttClient.publish("waterdispenser/status/water", String(sys.waterDispensed, 2).c_str(), true);
  mqttClient.publish("waterdispenser/status/flow_rate", String(sys.flowRateLMin, 2).c_str(), true);
  mqttClient.publish("waterdispenser/status/flow_status", sys.flowSensorOK ? "OK" : "NO_FLOW", true);
}

// ---------------------------------------------------------------------------
// NVS
// ---------------------------------------------------------------------------
void loadNVS() {
  prefs.begin("water", true);

  sys.waterDispensed   = prefs.getFloat("totalLiters", 0.0f);
  sys.totalServiceTime = prefs.getUInt("totalTime", 0);
  flowCalibration      = prefs.getFloat("calib", 1.0f);
  autoTargetLiters     = prefs.getFloat("autoLiters", 0.25f);

  prefs.end();
}

void saveNVS() {
  prefs.begin("water", false);

  prefs.putFloat("totalLiters", sys.waterDispensed);
  prefs.putUInt("totalTime", sys.totalServiceTime);
  prefs.putFloat("calib", flowCalibration);
  prefs.putFloat("autoLiters", autoTargetLiters);

  prefs.end();
}

// ---------------------------------------------------------------------------
// OTA SERVER (IMPROVED)
// ---------------------------------------------------------------------------
WebServer httpServer(80);
HTTPUpdateServer httpUpdater;
bool httpServerStarted = false;

void startOtaServer() {
  // Start mDNS
  if (!MDNS.begin("waterdispenser")) {
    Serial.println("[OTA] ERROR: MDNS failed, OTA disabled");
    httpServerStarted = false;
    return;
  }
  Serial.println("[OTA] mDNS started: waterdispenser.local");

  // Setup OTA with credentials
  httpUpdater.setup(&httpServer, "/update", "admin", "admin123");

  // Add root handler for status
  httpServer.on("/", HTTP_GET, []() {
    String html = "<h1>Water Dispenser OTA</h1>";
    html += "<p>Firmware Update: <a href='/update'>Click here</a></p>";
    html += "<p>Status: OK</p>";
    httpServer.send(200, "text/html", html);
  });

  // Add update complete handler
  httpServer.onNotFound([]() {
    httpServer.send(404, "text/plain", "Not Found");
  });

  httpServer.begin();
  MDNS.addService("http", "tcp", 80);
  
  httpServerStarted = true;
  Serial.println("[OTA] Server started - http://waterdispenser.local/update");
}

void stopOtaServer() {
  if (httpServerStarted) {
    httpServer.stop();
    httpServerStarted = false;
    Serial.println("[OTA] Server stopped");
  }
}

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_LED, OUTPUT);

  pinMode(PIN_SSR, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_SSR, LOW);

  pinMode(PIN_BTN_GREEN,  INPUT_PULLUP);
  pinMode(PIN_BTN_YELLOW, INPUT_PULLUP);
  pinMode(PIN_BTN_RED,    INPUT_PULLUP);
  pinMode(PIN_WATER_FLOW, INPUT);

  loadNVS();
  attachInterrupt(digitalPinToInterrupt(PIN_WATER_FLOW), flowISR, RISING);

  // Timer: 1 ms tick
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, 80000, true);
  timerAlarmEnable(timer);

  // OLED
  u8g2 = new U8G2_SH1106_128X64_NONAME_F_4W_HW_SPI(U8G2_R0, 5, 17, 16);
  u8g2->begin();
  u8g2->setBusClock(8000000);

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);

  mqttClient.setServer(MQTT_IP, MQTT_PORT);

  drawWelcome();

  // Watchdog
  esp_task_wdt_init(3, true);
  esp_task_wdt_add(NULL);
}

// ---------------------------------------------------------------------------
// LOOP
// ---------------------------------------------------------------------------
void loop() {
  esp_task_wdt_reset();

  // -------------------------------------------------------------------------
  // WIFI
  // -------------------------------------------------------------------------
  if (!wifi.connected) {
    if (!wifi.trying) {
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      wifi.trying = true;
      wifi.seconds = 0;
      stopOtaServer();  // Stop OTA if WiFi disconnects
    }

    if (WiFi.status() == WL_CONNECTED) {
      wifi.connected = true;
      wifi.trying = false;
      wifi.ssid = WIFI_SSID;
      wifi.ip   = WiFi.localIP().toString();
      wifi.rssi = WiFi.RSSI();

      configTime(-5 * 3600, 0, "pool.ntp.org", "time.nist.gov");

      if (!httpServerStarted) startOtaServer();
    }

    if (wifi.trying && wifi.seconds >= 60) {
      wifi.trying = false;
      stopOtaServer();
    }
    if (t_wifiTaskTimer >= 1000) { t_wifiTaskTimer = 0; wifi.seconds++; }
  }

  // -------------------------------------------------------------------------
  // OTA (with timeout protection)
  // -------------------------------------------------------------------------
  if (httpServerStarted && wifi.connected) {
    httpServer.handleClient();  // Non-blocking by default
  }

  // -------------------------------------------------------------------------
  // BUTTONS (every 10 ms)
  // -------------------------------------------------------------------------
  if (t_buttonScanTimer >= 10) {
    t_buttonScanTimer = 0;

    if (debounce(btnGreen, PIN_BTN_GREEN)) {

      displayOff = false;
      displayJustTurnedOff = false;
      t_displayIdleTimer = 0;

      switch (ssrState) {
        case SSR_OFF:
          ssrState = SSR_ON_MANUAL;
          sys.valve = true;
          sys.currentServiceTime = 0;
          sys.waterCurrentService = 0.0f;
          flowPulseCount = 0;
          digitalWrite(PIN_SSR, HIGH);
          digitalWrite(PIN_LED, HIGH);
          break;

        case SSR_ON_MANUAL:
          ssrState = SSR_OFF;
          sys.valve = false;
          sys.waterLastService = sys.waterCurrentService;
          saveNVS();
          sys.waterCurrentService = 0.0f;
          sys.currentServiceTime = 0;
          digitalWrite(PIN_SSR, LOW);
          digitalWrite(PIN_LED, LOW);
          break;

        case SSR_ON_AUTO:
          ssrState = SSR_ON_MANUAL;
          sys.valve = true;
          sys.currentServiceTime = 0;
          sys.waterCurrentService = 0.0f;
          flowPulseCount = 0;
          digitalWrite(PIN_SSR, HIGH);
          digitalWrite(PIN_LED, HIGH);
          t_ssrAutoOff = 0;
          break;
      }

      screen = SCR_SSR;
    }

    if (debounce(btnYellow, PIN_BTN_YELLOW)) {

      displayOff = false;
      displayJustTurnedOff = false;
      t_displayIdleTimer = 0;

      ssrState = SSR_ON_AUTO;
      sys.valve = true;

      sys.currentServiceTime = 0;
      sys.waterCurrentService = 0.0f;
      flowPulseCount = 0;

      digitalWrite(PIN_SSR, HIGH);
      digitalWrite(PIN_LED, HIGH);

      screen = SCR_SSR;
    }

    if (debounce(btnRed, PIN_BTN_RED)) {
      displayOff = false;
      displayJustTurnedOff = false;
      t_displayIdleTimer = 0;

      if (screen != SCR_SYSINFO) {
        screen = SCR_SYSINFO;
        sysInfoPage = 0;
      } else {
        sysInfoPage = (sysInfoPage + 1) % sysInfoPages;
      }
    }
  }

  // AUTO-OFF SSR (AUTO)
  if (ssrState == SSR_ON_AUTO) {
    if (sys.waterCurrentService >= autoTargetLiters) {

      ssrState = SSR_OFF;
      sys.valve = false;
      digitalWrite(PIN_SSR, LOW);
      digitalWrite(PIN_LED, LOW);

      sys.waterLastService = sys.waterCurrentService;
      saveNVS();
      sys.waterCurrentService = 0.0f;

      screen = SCR_SSR;
    }
  }

  // INACTIVIDAD
  if (!displayOff) {
    if (sys.valve) t_displayIdleTimer = 0;
    else if (t_displayIdleTimer >= 1000) {
      displayOff = true;
      displayJustTurnedOff = true;
    }
  }

  // MQTT
  if (wifi.connected) {

    mqttClient.loop();

    if (t_mqttTaskTimer >= 100) {
      t_mqttTaskTimer = 0;
      mqtt.retrySeconds++;
      mqtt.pubSeconds++;
    }

    if (!mqttClient.connected()) {
      mqtt.connected = false;

      if (mqtt.retrySeconds >= 10) {
        mqtt.retrySeconds = 0;

        if (mqttClient.connect("WaterDispenser", MQTT_USER, MQTT_PASS,
                               "waterdispenser/status/online", 0, true, "OFF")) {

          mqtt.connected = true;
          mqttClient.publish("waterdispenser/status/online", "ON", true);
          mqttPublishStatus();
          mqtt.discoveryPending = true;
          mqtt.discoveryDelay = 50;
          mqtt.pubSeconds = 0;
        }
      }

    } else {
      mqtt.connected = true;

      if (mqtt.pubSeconds >= 30) {
        mqtt.pubSeconds = 0;
        mqttPublishStatus();
      }
    }

    if (mqtt.discoveryPending) {
      if (mqtt.discoveryDelay > 0) mqtt.discoveryDelay--;
      else {
        mqttPublishStatus();
        mqtt.discoveryPending = false;
      }
    }
  }

  // CÁLCULO DE LITROS + CAUDAL INSTANTÁNEO (cada 1 s)
  if (t_systemUptime >= 100) {
    t_systemUptime = 0;
    sys.systemUptime++;

    uint32_t pulses = flowPulseCount;
    flowPulseCount = 0;

    if (sys.valve) {
      sys.totalServiceTime++;
      sys.currentServiceTime++;

      float liters = (pulses / FLOW_PULSES_PER_LITER) * flowCalibration;
      sys.waterCurrentService += liters;
      sys.waterDispensed += liters;

      float instantLMin = ((pulses * 60.0f) / FLOW_PULSES_PER_LITER) * flowCalibration;
      sys.flowRateLMin = (FLOW_ALPHA * instantLMin) + ((1 - FLOW_ALPHA) * sys.flowRateLMin);

      if (pulses == 0) {
        sys.noFlowSeconds++;
        if (sys.noFlowSeconds >= 3) sys.flowSensorOK = false;
      } else {
        sys.noFlowSeconds = 0;
        sys.flowSensorOK = true;
      }

    } else {
      sys.flowRateLMin = 0;
      sys.noFlowSeconds = 0;
      sys.flowSensorOK = true;
    }
  }

  // -------------------------------------------------------------------------
  // DISPLAY REFRESH (every 250 ms)
  // -------------------------------------------------------------------------
  if (t_displayRefreshTimer >= 250) {
    t_displayRefreshTimer = 0;

    if (displayOff) {
      if (displayJustTurnedOff) {
        u8g2->clearBuffer();
        u8g2->sendBuffer();
        displayJustTurnedOff = false;
      }
      u8g2->clearBuffer();
      drawTopBar();
      u8g2->sendBuffer();
      return;
    }

    switch (screen) {
      case SCR_WELCOME: drawWelcome(); break;
      case SCR_SSR:     drawSSR();     break;
      case SCR_SYSINFO: drawSysInfo(); break;
      case SCR_TEST:    drawTest();    break;
      case SCR_MESSAGE: drawMessage(); break;
    }
  }
}
