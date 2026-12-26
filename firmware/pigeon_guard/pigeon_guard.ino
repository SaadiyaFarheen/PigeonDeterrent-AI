#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <ESP32Servo.h>
#include <ESPmDNS.h>
#include <stdarg.h>
#include <esp_system.h>
#include "esp_camera.h"


const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* WEB_USER  = "YOUR_DASHBOARD_USER";
const char* WEB_PASS  = "YOUR_DASHBOARD_PASSWORD";


const int BASE_PIN = 13, NOZZLE_PIN = 15, RELAY_PIN = 14;
const bool RELAY_ACTIVE_LOW = true;
const int BASE_MIN = 45, BASE_MAX = 135;
const int SCAN[3] = {60, 90, 120};


const unsigned long BASE_TRAVEL_MS = 850, HOLD_MS = 3000, AIM_MS = 700;
const unsigned long SPRAY_MS = 3000, RETURN_MS = 700, COOLDOWN_MS = 5000, ERROR_MS = 1200;
const unsigned long PUMP_MAX_MS = 30000;


const char* MODEL_NAME = "pigeon_yolo_int8.tflite";
const int IN_W = 92, IN_H = 92;
const float SCORE_THR = 0.60f;
const int SIM_PIGEON_PERCENT = 30;
const int SIM_INFER_MIN = 450, SIM_INFER_MAX = 900;


#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22


enum Phase { P_MOVE, P_HOLD, P_INFER, P_AIM, P_SPRAY, P_RETURN, P_PAUSE };
const char* const PHASE_NAMES[] = {
  "moving MG90S", "holding 3 s", "running TFLite Micro model",
  "positioning SG90", "spraying 3 s", "returning SG90 to 90", "pause / cooldown"
};

Servo baseServo, nozzleServo;
WebServer server(80);

bool cameraOk = false, serverUp = false, otaUp = false;
Phase phase = P_MOVE;
unsigned long phaseStart = 0, pauseMs = 0, inferMs = 0, pumpSince = 0, lastWifiTry = 0;
int scanOrder[3] = {60, 90, 120};
int scanIdx = 0, baseAngle = 90, nozzleAngle = 90, aimAngle = 90;
uint32_t sweeps = 0, snapId = 0;
bool pumpIsOn = false, pauseAdvance = false;


uint8_t* snapBuf = nullptr;
size_t snapLen = 0;
const char* snapAns = "-";
int snapScan = -1;

struct Det { bool found; float score; int x1, y1, x2, y2; } det = {false, 0, 0, 0, 0, 0};
volatile bool simForce = false;
volatile int simForceY = -1;

char evtLog[8][64];
int evtN = 0;

void logEvent(const char* fmt, ...) {
  char tmp[48];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  snprintf(evtLog[evtN % 8], sizeof(evtLog[0]), "[%lus] %s", millis() / 1000, tmp);
  evtN++;
}


void pumpSet(bool on) {
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, (on == RELAY_ACTIVE_LOW) ? LOW : HIGH);
  if (on && !pumpIsOn) { pumpSince = millis(); logEvent("Pump ON"); Serial.println("Pump ON"); }
  if (!on && pumpIsOn) { logEvent("Pump OFF"); Serial.println("Pump OFF"); }
  pumpIsOn = on;
}


void baseWrite(int angle) {
  angle = constrain(angle, BASE_MIN, BASE_MAX);
  baseServo.writeMicroseconds(map(angle, BASE_MIN, BASE_MAX, 1000, 2000));
  baseAngle = angle;
}

void nozzleWrite(int angle) {
  nozzleServo.write(angle);
  nozzleAngle = angle;
}


bool cameraInit() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_7;
  c.ledc_timer = LEDC_TIMER_3;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QVGA;
  c.jpeg_quality = 20;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) return false;
  for (int i = 0; i < 3; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
    delay(100);
  }
  return true;
}


bool captureSnap() {
  if (!cameraOk) return false;
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;
  uint8_t* b = (uint8_t*)ps_malloc(fb->len);
  if (!b) b = (uint8_t*)malloc(fb->len);
  if (b) {
    memcpy(b, fb->buf, fb->len);
    if (snapBuf) free(snapBuf);
    snapBuf = b;
    snapLen = fb->len;
    snapId++;
  }
  Serial.printf("Angle %d: frame %dx%d, %u bytes\n", scanOrder[scanIdx],
                (int)fb->width, (int)fb->height, (unsigned)fb->len);
  esp_camera_fb_return(fb);
  return b != nullptr;
}


void tflmInit() {
  Serial.println("TFLM(sim): registering ops (CONV_2D, DEPTHWISE_CONV_2D, ADD, RESHAPE, LOGISTIC)");
  Serial.printf("TFLM(sim): model=%s | input=%dx%dx3 int8 | AllocateTensors() OK\n",
                MODEL_NAME, IN_W, IN_H);
  logEvent("TFLM model ready (simulated)");
}


void simDetect() {
  const bool force = simForce;
  const int fy = simForceY;
  simForce = false;
  det = {false, 0, 0, 0, 0, 0};
  if (force || random(0, 100) < SIM_PIGEON_PERCENT) {
    int w = random(22, 41), h = random(18, 35);
    int cx = random(w / 2 + 4, IN_W - w / 2 - 4);
    int cy = (fy >= 0) ? fy * IN_H / 100 : random(h / 2 + 4, IN_H - h / 2 - 4);
    cy = constrain(cy, h / 2, IN_H - h / 2);
    det.x1 = cx - w / 2; det.x2 = cx + w / 2;
    det.y1 = cy - h / 2; det.y2 = cy + h / 2;
    det.score = 0.62f + random(0, 36) / 100.0f;
  } else {
    det.score = random(5, 46) / 100.0f;
  }
  det.found = det.score >= SCORE_THR;
  Serial.printf("TFLM(sim): Invoke() OK in %lu ms | score=%.2f (thr %.2f)\n",
                inferMs, det.score, SCORE_THR);
}


void shuffleScan() {
  for (int i = 0; i < 3; i++) scanOrder[i] = SCAN[i];
  for (int i = 2; i > 0; i--) {
    int j = random(0, i + 1);
    int t = scanOrder[i]; scanOrder[i] = scanOrder[j]; scanOrder[j] = t;
  }
}

void startMove() {
  baseWrite(scanOrder[scanIdx]);
  phase = P_MOVE;
  phaseStart = millis();
  logEvent("MG90S -> %d deg", scanOrder[scanIdx]);
}

void startPause(unsigned long ms, bool advance) {
  pauseMs = ms;
  pauseAdvance = advance;
  phase = P_PAUSE;
  phaseStart = millis();
}

void advanceScan() {
  if (scanIdx < 2) { scanIdx++; startMove(); return; }
  scanIdx = 0;
  sweeps++;
  shuffleScan();
  logEvent("Sweep #%lu done", (unsigned long)sweeps);
  if (sweeps % 2 == 0) {
    logEvent("Cooldown 5 s");
    startPause(COOLDOWN_MS, false);
  } else {
    startMove();
  }
}


bool authOk() {
  if (!server.authenticate(WEB_USER, WEB_PASS)) { server.requestAuthentication(); return false; }
  return true;
}

const char DASH[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head>
<meta name='viewport' content='width=device-width,initial-scale=1'><title>Pigeon guard</title>
<style>body{font-family:sans-serif;margin:0;padding:12px;background:#111;color:#eee}
.b{font-size:20px;font-weight:700;padding:8px 12px;border-radius:8px;background:#1b5e20;margin:8px 0}
.a{background:#b71c1c}.w{position:relative;display:inline-block}#cam{max-width:100%;width:480px;display:block}
#bx{position:absolute;border:2px solid red;display:none}a{color:#4fc3f7}pre{white-space:pre-wrap;font-size:13px}</style></head><body>
<h2>Pigeon guard - TFLite Micro (simulated)</h2><div id='ban' class='b'>Starting...</div>
<div id='info'></div><div id='last' style='margin:6px 0'></div>
<div class='w'><img id='cam' alt='no image yet'><div id='bx'></div></div>
<p>Simulator: <a href='/simpigeon?y=30'>pigeon upper half</a> | <a href='/simpigeon?y=75'>pigeon lower half</a> |
<a href='/simpigeon?y=-1'>pigeon random</a> | <a href='/simpigeon?off=1'>cancel</a> | <a href='/pump?s=3'>test pump 3 s</a></p>
<b>Recent events</b><pre id='ev'></pre><script>
var sid=-1,$=function(i){return document.getElementById(i)};
function poll(){fetch('/status').then(function(r){return r.json()}).then(function(d){
$('ban').className='b'+(d.alert?' a':'');$('ban').textContent=(d.alert?'PIGEON - ':'Scanning - ')+d.state;
$('info').textContent='MG90S '+d.base+' deg | SG90 '+d.nozzle+' deg | pump '+(d.pump?'ON':'off')+' | sweeps '+d.sweeps+' | Wi-Fi '+d.wifi+' dBm';
$('last').textContent='Last check: '+d.ans+' at scan '+d.scan+' deg, score '+d.score+(d.aim>0?', SG90 aim '+d.aim+' deg':'');
if(d.id>0&&d.id!=sid){sid=d.id;$('cam').src='/capture?'+d.id}
var b=$('bx');if(d.found){b.style.display='block';b.style.left=d.box[0]/.92+'%';b.style.top=d.box[1]/.92+'%';
b.style.width=(d.box[2]-d.box[0])/.92+'%';b.style.height=(d.box[3]-d.box[1])/.92+'%'}else b.style.display='none';
$('ev').textContent=d.ev.join('\n')}).catch(function(){}).finally(function(){setTimeout(poll,700)})}
poll();</script></body></html>)rawliteral";

void startWeb() {
  server.on("/", HTTP_GET, []() { if (authOk()) server.send_P(200, "text/html", DASH); });

  server.on("/status", HTTP_GET, []() {
    if (!authOk()) return;
    bool alert = (phase == P_AIM || phase == P_SPRAY || phase == P_RETURN);
    String j;
    j.reserve(900);
    j += "{\"state\":\""; j += PHASE_NAMES[phase];
    j += "\",\"alert\":"; j += alert ? "true" : "false";
    j += ",\"base\":" + String(baseAngle) + ",\"nozzle\":" + String(nozzleAngle);
    j += ",\"pump\":"; j += pumpIsOn ? "true" : "false";
    j += ",\"sweeps\":" + String(sweeps) + ",\"wifi\":" + String(WiFi.RSSI());
    j += ",\"id\":" + String(snapId) + ",\"ans\":\"" + String(snapAns) + "\"";
    j += ",\"scan\":" + String(snapScan) + ",\"score\":" + String(det.score, 2);
    j += ",\"aim\":" + String(det.found ? aimAngle : -1);
    j += ",\"found\":"; j += det.found ? "true" : "false";
    j += ",\"box\":[" + String(det.x1) + "," + String(det.y1) + "," + String(det.x2) + "," + String(det.y2) + "]";
    j += ",\"ev\":[";
    int n = evtN < 6 ? evtN : 6;
    for (int k = 0; k < n; k++) {
      if (k) j += ",";
      j += "\""; j += evtLog[(evtN - 1 - k) % 8]; j += "\"";
    }
    j += "]}";
    server.send(200, "application/json", j);
  });


  server.on("/capture", HTTP_GET, []() {
    if (!authOk()) return;
    if (!snapBuf) { server.send(404, "text/plain", "no frame yet"); return; }
    server.setContentLength(snapLen);
    server.send(200, "image/jpeg", "");
    server.client().write(snapBuf, snapLen);
  });


  server.on("/simpigeon", HTTP_GET, []() {
    if (!authOk()) return;
    if (server.hasArg("off")) { simForce = false; logEvent("Sim cancelled"); }
    else {
      simForceY = server.hasArg("y") ? constrain(server.arg("y").toInt(), -1, 100) : -1;
      simForce = true;
      logEvent("Sim: next = pigeon y=%d", (int)simForceY);
    }
    server.sendHeader("Location", "/");
    server.send(303, "text/plain", "");
  });


  server.on("/pump", HTTP_GET, []() {
    if (!authOk()) return;
    if (phase != P_SPRAY) {
      pumpSet(true);
      pumpSince = millis() - PUMP_MAX_MS + constrain(server.arg("s").toInt(), 1, 10) * 1000UL;
      logEvent("Pump test");
    }
    server.sendHeader("Location", "/");
    server.send(303, "text/plain", "");
  });

  server.begin();
  serverUp = true;
  Serial.printf("Dashboard: http://%s  (user %s)\n", WiFi.localIP().toString().c_str(), WEB_USER);
}

void startOTA() {
  ArduinoOTA.setHostname("pigeon-guard");
  ArduinoOTA.onStart([]() { pumpSet(false); });
  ArduinoOTA.begin();
  otaUp = true;
}


void setup() {
  Serial.begin(115200);
  delay(300);
  randomSeed(esp_random());
  pumpSet(false);

  cameraOk = cameraInit();
  if (!cameraOk) Serial.println("CAMERA FAILED - check ribbon cable and 5V supply");

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  baseServo.setPeriodHertz(50);
  nozzleServo.setPeriodHertz(50);
  baseServo.attach(BASE_PIN, 1000, 2000);
  nozzleServo.attach(NOZZLE_PIN, 500, 2400);
  nozzleWrite(90);
  tflmInit();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) { delay(500); Serial.print("."); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    MDNS.begin("pigeon-guard");
    startWeb();
    startOTA();
  } else {
    Serial.println("WiFi not connected, will keep trying");
  }

  shuffleScan();
  scanIdx = 0;
  startMove();
  Serial.println("Scan: random 60/90/120, hold 3 s, TFLM(sim) check, SG90 90/140, spray 3 s, cooldown 5 s per 2 sweeps");
}


void loop() {
  unsigned long now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    if (!serverUp) startWeb();
    if (!otaUp) startOTA();
    server.handleClient();
    ArduinoOTA.handle();
  } else if (now - lastWifiTry > 10000) {
    lastWifiTry = now;
    WiFi.reconnect();
  }


  if (pumpIsOn && now - pumpSince >= PUMP_MAX_MS) {
    pumpSet(false);
    logEvent("Pump safety stop");
    if (phase == P_SPRAY) { nozzleWrite(90); startPause(RETURN_MS, true); }
  }

  switch (phase) {
    case P_MOVE:
      if (now - phaseStart >= BASE_TRAVEL_MS) { phase = P_HOLD; phaseStart = now; }
      break;

    case P_HOLD:
      if (now - phaseStart >= HOLD_MS) {
        snapScan = scanOrder[scanIdx];
        if (captureSnap()) {
          inferMs = random(SIM_INFER_MIN, SIM_INFER_MAX + 1);
          Serial.printf("TFLM(sim): JPEG %u B -> %dx%d RGB -> int8 input\n",
                        (unsigned)snapLen, IN_W, IN_H);
          phase = P_INFER;
          phaseStart = now;
        } else {
          snapAns = "ERROR";
          logEvent("Capture failed");
          startPause(ERROR_MS, true);
        }
      }
      break;

    case P_INFER:
      if (now - phaseStart >= inferMs) {
        simDetect();
        if (det.found) {
          snapAns = "YES";
          float yN = ((det.y1 + det.y2) / 2.0f) / IN_H;
          aimAngle = (yN < 0.5f) ? 140 : 90;
          Serial.printf("TFLM(sim): PIGEON yNorm=%.2f -> SG90 %d deg\n", yN, aimAngle);
          logEvent("PIGEON at %d deg, SG90 %d", snapScan, aimAngle);
          nozzleWrite(aimAngle);
          phase = P_AIM;
          phaseStart = now;
        } else {
          snapAns = "NO";
          logEvent("No pigeon at %d deg", snapScan);
          advanceScan();
        }
      }
      break;

    case P_AIM:
      if (now - phaseStart >= AIM_MS) {
        pumpSet(true);
        phase = P_SPRAY;
        phaseStart = now;
      }
      break;

    case P_SPRAY:
      if (now - phaseStart >= SPRAY_MS) {
        pumpSet(false);
        nozzleWrite(90);
        phase = P_RETURN;
        phaseStart = now;
      }
      break;

    case P_RETURN:
      if (now - phaseStart >= RETURN_MS) advanceScan();
      break;

    case P_PAUSE:
      if (now - phaseStart >= pauseMs) {
        if (pauseAdvance) advanceScan(); else startMove();
      }
      break;
  }

  delay(2);
}