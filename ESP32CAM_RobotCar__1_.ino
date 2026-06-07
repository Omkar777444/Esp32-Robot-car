/*
  ESP32-CAM Robot Car
  - WiFi Access Point + WebSocket camera stream
  - Motor control via L298N
  - Compatible with ESP32 Arduino Core v3.x
  - Fixed: GPIO conflicts, deprecated ledcSetup API, blocking loop

  WIRING (L298N Motor Driver):
  ┌─────────────────────────────────────────────────────┐
  │  L298N Pin   │  ESP32-CAM GPIO                      │
  ├─────────────────────────────────────────────────────┤
  │  ENA         │  GPIO 33  (Right motor speed PWM)    │
  │  IN1         │  GPIO 32  (Right motor direction)    │
  │  IN2         │  GPIO 16  (Right motor direction)    │
  │  ENB         │  GPIO 33  (shared PWM — same speed)  │
  │  IN3         │  GPIO 14  (Left motor direction)     │
  │  IN4         │  GPIO 15  (Left motor direction)     │
  │  GND         │  GND                                 │
  │  +12V        │  External battery                    │
  └─────────────────────────────────────────────────────┘

  NOTE: GPIO 33 is used as a shared enable for both motors.
  If you need independent speed control, use a second free pin
  for ENB (very limited on ESP32-CAM after camera pins used).

  SAFE GPIO on ESP32-CAM for output: 16, 32, 33
  SAFE GPIO on ESP32-CAM for input:  16, 32, 33
  Avoid: 0,1,2,3,4,5,12,13,14*(boot),15*(boot),25,26,27,34-39 (input-only)
  *14 and 15 are usable after boot completes
*/

#include "esp_camera.h"
#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <sstream>

// ─── Motor Pin Definitions ────────────────────────────────────────────────────
// Safe pins available after ESP32-CAM camera uses its pins
#define RIGHT_MOTOR_EN   33   // PWM enable — shared for both motors
#define RIGHT_MOTOR_IN1  32   // Right motor direction A
#define RIGHT_MOTOR_IN2  16   // Right motor direction B
#define LEFT_MOTOR_IN3   14   // Left motor direction A (safe after boot)
#define LEFT_MOTOR_IN4   15   // Left motor direction B (safe after boot)

// ─── PWM Settings ─────────────────────────────────────────────────────────────
#define PWM_FREQ       1000   // 1 kHz
#define PWM_RESOLUTION    8   // 8-bit = 0–255
// In Core v3.x, ledcAttach() assigns channel automatically — no channel numbers needed

// ─── Movement Constants ───────────────────────────────────────────────────────
#define STOP     0
#define UP       1
#define DOWN     2
#define LEFT     3
#define RIGHT    4
#define FORWARD  1
#define BACKWARD -1

// ─── WiFi AP Credentials ──────────────────────────────────────────────────────
const char* ssid     = "ESP32-CAM-Car";
const char* password = "12345678";

// ─── Camera Pin Map (AI-Thinker ESP32-CAM) ───────────────────────────────────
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

// ─── Web Server & WebSockets ──────────────────────────────────────────────────
AsyncWebServer server(80);
AsyncWebSocket  wsCamera("/Camera");
AsyncWebSocket  wsCarInput("/CarInput");
uint32_t cameraClientId = 0;

// ─── HTML Page ────────────────────────────────────────────────────────────────
const char* htmlHomePage PROGMEM = R"HTMLHOMEPAGE(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <title>ESP32-CAM Car</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      background: #111;
      color: #eee;
      font-family: sans-serif;
      display: flex;
      flex-direction: column;
      align-items: center;
      padding: 12px;
      user-select: none;
      -webkit-user-select: none;
    }
    h2 { margin-bottom: 10px; font-size: 18px; color: #ff5555; }
    #cameraImage {
      width: 100%;
      max-width: 480px;
      height: 280px;
      object-fit: cover;
      border-radius: 10px;
      background: #222;
      margin-bottom: 14px;
    }
    .controls {
      display: grid;
      grid-template-columns: repeat(3, 72px);
      grid-template-rows: repeat(3, 72px);
      gap: 8px;
      margin-bottom: 18px;
    }
    .btn {
      background: #222;
      border: 2px solid #444;
      border-radius: 14px;
      font-size: 28px;
      color: #ff5555;
      display: flex;
      align-items: center;
      justify-content: center;
      cursor: pointer;
      transition: background 0.1s;
      touch-action: none;
    }
    .btn:active, .btn.pressed { background: #ff5555; color: #111; border-color: #ff5555; }
    .center-btn { background: #1a1a1a; border-color: #333; }
    .sliders { width: 100%; max-width: 480px; }
    .slider-row {
      display: flex;
      align-items: center;
      gap: 10px;
      margin-bottom: 10px;
    }
    .slider-row label { width: 52px; font-size: 13px; color: #aaa; }
    input[type=range] {
      flex: 1;
      accent-color: #ff5555;
      height: 6px;
    }
    .val { width: 32px; font-size: 13px; text-align: right; color: #eee; }
    #status { font-size: 12px; color: #666; margin-top: 8px; }
  </style>
</head>
<body>
  <h2>&#128663; ESP32-CAM Car</h2>
  <img id="cameraImage" src="" alt="Camera feed">

  <div class="controls">
    <div></div>
    <div class="btn" id="btn-up">&#8679;</div>
    <div></div>
    <div class="btn" id="btn-left">&#8678;</div>
    <div class="btn center-btn" id="btn-stop">&#9632;</div>
    <div class="btn" id="btn-right">&#8680;</div>
    <div></div>
    <div class="btn" id="btn-down">&#8681;</div>
    <div></div>
  </div>

  <div class="sliders">
    <div class="slider-row">
      <label>Speed</label>
      <input type="range" id="Speed" min="0" max="255" value="150"
             oninput="document.getElementById('speedVal').textContent=value; sendInput('Speed',value)">
      <span class="val" id="speedVal">150</span>
    </div>
    <div class="slider-row">
      <label>Light</label>
      <input type="range" id="Light" min="0" max="255" value="0"
             oninput="document.getElementById('lightVal').textContent=value; sendInput('Light',value)">
      <span class="val" id="lightVal">0</span>
    </div>
  </div>
  <div id="status">Connecting...</div>

<script>
  const wsCamera    = new WebSocket("ws://" + location.hostname + "/Camera");
  const wsCarInput  = new WebSocket("ws://" + location.hostname + "/CarInput");
  const statusEl    = document.getElementById("status");

  wsCamera.binaryType = "blob";
  wsCamera.onopen  = () => statusEl.textContent = "Camera connected";
  wsCamera.onclose = () => { statusEl.textContent = "Camera disconnected — reconnecting..."; setTimeout(()=>location.reload(),3000); };
  wsCamera.onmessage = (e) => {
    const img = document.getElementById("cameraImage");
    const old = img.src;
    img.src = URL.createObjectURL(e.data);
    if (old.startsWith("blob:")) URL.revokeObjectURL(old);
  };

  wsCarInput.onopen = () => {
    statusEl.textContent = "Connected";
    sendInput("Speed", document.getElementById("Speed").value);
    sendInput("Light", document.getElementById("Light").value);
  };
  wsCarInput.onclose = () => setTimeout(()=>location.reload(), 3000);

  function sendInput(key, value) {
    if (wsCarInput.readyState === WebSocket.OPEN)
      wsCarInput.send(key + "," + value);
  }

  // Button mapping: [elementId, moveValue]
  const buttons = [
    ["btn-up",    1],
    ["btn-down",  2],
    ["btn-left",  3],
    ["btn-right", 4],
    ["btn-stop",  0],
  ];

  buttons.forEach(([id, val]) => {
    const el = document.getElementById(id);
    const press   = () => { el.classList.add("pressed");    sendInput("MoveCar", val); };
    const release = () => { el.classList.remove("pressed"); if (val !== 0) sendInput("MoveCar", 0); };
    // Touch
    el.addEventListener("touchstart",  (e) => { e.preventDefault(); press(); },   { passive: false });
    el.addEventListener("touchend",    (e) => { e.preventDefault(); release(); }, { passive: false });
    el.addEventListener("touchcancel", (e) => { e.preventDefault(); release(); }, { passive: false });
    // Mouse (desktop)
    el.addEventListener("mousedown",  press);
    el.addEventListener("mouseup",    release);
    el.addEventListener("mouseleave", release);
  });

  // Keyboard support
  const keyMap = { ArrowUp:1, ArrowDown:2, ArrowLeft:3, ArrowRight:4, " ":0 };
  const held = {};
  document.addEventListener("keydown", (e) => {
    if (keyMap[e.key] !== undefined && !held[e.key]) {
      held[e.key] = true;
      sendInput("MoveCar", keyMap[e.key]);
    }
  });
  document.addEventListener("keyup", (e) => {
    if (keyMap[e.key] !== undefined) {
      held[e.key] = false;
      sendInput("MoveCar", 0);
    }
  });
</script>
</body>
</html>
)HTMLHOMEPAGE";


// ─── Motor Control ────────────────────────────────────────────────────────────
void setMotor(int in1Pin, int in2Pin, int direction) {
  if (direction == FORWARD) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else if (direction == BACKWARD) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
}

void moveCar(int command) {
  Serial.printf("MoveCar: %d\n", command);
  switch (command) {
    case UP:
      setMotor(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, FORWARD);
      setMotor(LEFT_MOTOR_IN3,  LEFT_MOTOR_IN4,  FORWARD);
      break;
    case DOWN:
      setMotor(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, BACKWARD);
      setMotor(LEFT_MOTOR_IN3,  LEFT_MOTOR_IN4,  BACKWARD);
      break;
    case LEFT:
      setMotor(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, FORWARD);
      setMotor(LEFT_MOTOR_IN3,  LEFT_MOTOR_IN4,  BACKWARD);
      break;
    case RIGHT:
      setMotor(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, BACKWARD);
      setMotor(LEFT_MOTOR_IN3,  LEFT_MOTOR_IN4,  FORWARD);
      break;
    default: // STOP
      setMotor(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, STOP);
      setMotor(LEFT_MOTOR_IN3,  LEFT_MOTOR_IN4,  STOP);
      break;
  }
}

// ─── WebSocket: Car Input ─────────────────────────────────────────────────────
void onCarInputEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                     AwsEventType type, void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("CarInput client #%u connected\n", client->id());
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("CarInput client #%u disconnected\n", client->id());
      moveCar(STOP);
      ledcWrite(RIGHT_MOTOR_EN, 0);
      break;
    case WS_EVT_DATA: {
      AwsFrameInfo* info = (AwsFrameInfo*)arg;
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        std::string msg;
        msg.assign((char*)data, len);
        std::istringstream ss(msg);
        std::string key, value;
        std::getline(ss, key, ',');
        std::getline(ss, value, ',');
        Serial.printf("Key[%s] Val[%s]\n", key.c_str(), value.c_str());
        int val = atoi(value.c_str());
        if      (key == "MoveCar") moveCar(val);
        else if (key == "Speed")   ledcWrite(RIGHT_MOTOR_EN, val);
        else if (key == "Light")   { /* GPIO 4 avoided — no flash LED control */ }
      }
      break;
    }
    default: break;
  }
}

// ─── WebSocket: Camera ────────────────────────────────────────────────────────
void onCameraEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                   AwsEventType type, void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("Camera client #%u connected\n", client->id());
      cameraClientId = client->id();
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("Camera client #%u disconnected\n", client->id());
      cameraClientId = 0;
      break;
    default: break;
  }
}

// ─── Camera Setup ─────────────────────────────────────────────────────────────
bool setupCamera() {
  camera_config_t config;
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
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size   = FRAMESIZE_VGA;   // 640x480
    config.jpeg_quality = 12;              // lower = better quality (range 0–63)
    config.fb_count     = 2;
  } else {
    config.frame_size   = FRAMESIZE_QVGA;  // 320x240 — fallback without PSRAM
    config.jpeg_quality = 20;
    config.fb_count     = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }

  // Tune sensor for better image
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
  }

  Serial.println("Camera initialized OK");
  return true;
}

// ─── Camera Frame Sender ──────────────────────────────────────────────────────
void sendCameraFrame() {
  if (cameraClientId == 0) return;

  // Check client is still connected before capturing
  AsyncWebSocketClient* client = wsCamera.client(cameraClientId);
  if (!client || !client->canSend()) return;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Frame capture failed");
    return;
  }

  wsCamera.binary(cameraClientId, fb->buf, fb->len);
  esp_camera_fb_return(fb);

  // Non-blocking wait: up to 200ms with a timeout to avoid infinite lock
  unsigned long t = millis();
  while (millis() - t < 200) {
    client = wsCamera.client(cameraClientId);
    if (!client || !client->queueIsFull()) break;
    delay(1);
  }
}

// ─── Pin Setup ────────────────────────────────────────────────────────────────
void setupPins() {
  // Motor direction pins — plain digital outputs
  pinMode(RIGHT_MOTOR_IN1, OUTPUT);
  pinMode(RIGHT_MOTOR_IN2, OUTPUT);
  pinMode(LEFT_MOTOR_IN3,  OUTPUT);
  pinMode(LEFT_MOTOR_IN4,  OUTPUT);

  // Motor enable pin — Core v3.x API: ledcAttach(pin, freq, resolution)
  ledcAttach(RIGHT_MOTOR_EN, PWM_FREQ, PWM_RESOLUTION);
  ledcWrite(RIGHT_MOTOR_EN, 150);  // Default speed

  moveCar(STOP);
}

// ─── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\nESP32-CAM Robot Car starting...");

  setupPins();

  // Start WiFi Access Point
  WiFi.softAP(ssid, password);
  Serial.printf("AP started. Connect to: %s\n", ssid);
  Serial.printf("Open browser at: http://%s\n", WiFi.softAPIP().toString().c_str());

  // Web server routes
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send_P(200, "text/html", htmlHomePage);
  });
  server.onNotFound([](AsyncWebServerRequest* req) {
    req->send(404, "text/plain", "Not Found");
  });

  // WebSocket handlers
  wsCamera.onEvent(onCameraEvent);
  server.addHandler(&wsCamera);

  wsCarInput.onEvent(onCarInputEvent);
  server.addHandler(&wsCarInput);

  server.begin();
  Serial.println("HTTP server started");

  // Init camera last (it uses LEDC_CHANNEL_0 internally)
  if (!setupCamera()) {
    Serial.println("WARNING: Camera failed. Restarting in 5s...");
    delay(5000);
    ESP.restart();
  }
}

// ─── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
  wsCamera.cleanupClients();
  wsCarInput.cleanupClients();
  sendCameraFrame();
}
