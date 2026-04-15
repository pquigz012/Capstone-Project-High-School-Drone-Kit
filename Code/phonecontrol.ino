#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

const char* AP_SSID = "ESP32_DRONE_CTRL";
const char* AP_PASS = "drone1234";

WebServer server(80);

#define PIN_STBY  4
#define PWMA1  25 
#define AIN1_1 26
#define AIN2_1 27
#define PWMB1  14
#define BIN1_1 16
#define BIN2_1 17
#define PWMB2  13
#define BIN1_2 5
#define BIN2_2 18
#define PWMA2  32 
#define AIN1_2 33
#define AIN2_2 19

struct Sticks {
  float lx; 
  float ly; 
  float rx;
  float ry; 
};

Sticks sticks = {0, 0, 0, 0};

const uint8_t DUTY_MAX       = 200;   // 0..255 — keep safe for now
const uint8_t DUTY_MIN_RUN   = 40;    // ignore very tiny demands
const uint32_t FAILSAFE_MS   = 500;   // stop motors if no command

uint32_t lastCmdMs = 0;

// ================== SIMPLE HELPERS ==================
void setDir(bool forward, int IN1, int IN2) {
  digitalWrite(IN1, forward ? HIGH : LOW);
  digitalWrite(IN2, forward ? LOW  : HIGH);
}

void coast(int PW, int IN1, int IN2) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(PW, 0);
}

uint8_t sat(int v) {
  if (v < 0) return 0;
  if (v > DUTY_MAX) return DUTY_MAX;
  return (uint8_t)v;
}

void applyMotor(int PW, int IN1, int IN2, uint8_t duty, bool forward = true) {
  if (duty < DUTY_MIN_RUN) {
    coast(PW, IN1, IN2);
    return;
  }
  setDir(forward, IN1, IN2);
  analogWrite(PW, duty);
}

void applyAll(uint8_t m1, uint8_t m2, uint8_t m3, uint8_t m4) {
  // Directions assumed “forward” for all – adjust wiring or IN levels if needed
  applyMotor(PWMA1, AIN1_1, AIN2_1, m1, true); // FL
  applyMotor(PWMB1, BIN1_1, BIN2_1, m2, true); // FR
  applyMotor(PWMB2, BIN1_2, BIN2_2, m3, true); // RR
  applyMotor(PWMA2, AIN1_2, AIN2_2, m4, true); // RL
}

void stopAll() {
  coast(PWMA1, AIN1_1, AIN2_1);
  coast(PWMB1, BIN1_1, BIN2_1);
  coast(PWMB2, BIN1_2, BIN2_2);
  coast(PWMA2, AIN1_2, AIN2_2);
}

// ================== HTML/JS PAGE ==================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32 Drone Controller</title>
<style>
  body {
    margin: 0; 
    background: #050816; 
    color: #eee;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, sans-serif;
    touch-action: none;
    user-select: none;
  }
  .wrapper {
    display: flex;
    height: 100vh;
    box-sizing: border-box;
    padding: 10px;
    gap: 10px;
  }
  .stick-area {
    flex: 1;
    position: relative;
    border: 1px solid #444;
    border-radius: 12px;
    background: radial-gradient(circle at 50% 50%, #222 0%, #050816 70%);
    overflow: hidden;
  }
  .label {
    position: absolute;
    top: 6px;
    left: 8px;
    font-size: 0.8rem;
    opacity: 0.8;
  }
  .stick {
    position: absolute;
    width: 70px;
    height: 70px;
    border-radius: 50%;
    border: 2px solid #7dd3fc;
    box-shadow: 0 0 10px rgba(125,211,252,0.6);
    transform: translate(-50%, -50%);
    pointer-events: none;
  }
  #status {
    position: fixed;
    bottom: 6px;
    left: 10px;
    right: 10px;
    font-size: 0.8rem;
    opacity: 0.7;
    text-align: center;
  }
</style>
</head>
<body>
<div class="wrapper">
  <div class="stick-area" id="leftArea">
    <div class="label">LEFT: Throttle (Y) / Yaw (X)</div>
    <div class="stick" id="leftStick"></div>
  </div>
  <div class="stick-area" id="rightArea">
    <div class="label">RIGHT: Roll (X) / Pitch (Y)</div>
    <div class="stick" id="rightStick"></div>
  </div>
</div>
<div id="status">Connecting…</div>

<script>
let lx = 0, ly = 0, rx = 0, ry = 0; // -1..1
let lastSend = 0;
const SEND_HZ = 25;
const SEND_INTERVAL = 1000 / SEND_HZ;

const leftArea = document.getElementById('leftArea');
const rightArea = document.getElementById('rightArea');
const leftStick = document.getElementById('leftStick');
const rightStick = document.getElementById('rightStick');
const statusEl = document.getElementById('status');

function setupStick(area, stick, updateCallback) {
  let active = false;
  let cx = 0, cy = 0, radius = 1;

  function setStickPos(nx, ny) {
    stick.style.left = nx + 'px';
    stick.style.top = ny + 'px';
  }

  function reset() {
    active = false;
    // center
    const rect = area.getBoundingClientRect();
    setStickPos(rect.width/2, rect.height/2);
    updateCallback(0,0);
  }

  area.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    area.setPointerCapture(e.pointerId);
    const rect = area.getBoundingClientRect();
    cx = e.clientX - rect.left;
    cy = e.clientY - rect.top;
    radius = Math.min(rect.width, rect.height) / 2.2;
    active = true;
    setStickPos(cx, cy);
    updateCallback(0,0);
  });

  area.addEventListener('pointermove', (e) => {
    if (!active) return;
    const rect = area.getBoundingClientRect();
    let dx = (e.clientX - rect.left) - cx;
    let dy = (e.clientY - rect.top) - cy;

    // clamp to circle
    const dist = Math.hypot(dx, dy);
    if (dist > radius) {
      dx = dx * radius / dist;
      dy = dy * radius / dist;
    }

    setStickPos(cx + dx, cy + dy);

    // normalize to -1..1; note: +Y is up for our control
    const nx = dx / radius;
    const ny = -dy / radius;
    updateCallback(nx, ny);
  });

  area.addEventListener('pointerup', (e) => {
    reset();
  });
  area.addEventListener('pointerleave', (e) => {
    // optional: reset when leaving area
    // reset();
  });

  // initial center
  window.addEventListener('load', reset);
}

setupStick(leftArea, leftStick, (x,y) => {
  lx = x;
  ly = y;       // up = +1 (we’ll treat this as throttle)
});

setupStick(rightArea, rightStick, (x,y) => {
  rx = x;       // roll
  ry = y;       // pitch
});

function sendLoop() {
  const now = performance.now();
  if (now - lastSend >= SEND_INTERVAL) {
    lastSend = now;
    const params = new URLSearchParams({
      lx: lx.toFixed(3),
      ly: ly.toFixed(3),
      rx: rx.toFixed(3),
      ry: ry.toFixed(3)
    });
    fetch('/ctrl?' + params.toString())
      .then(r => r.text())
      .then(t => {
        statusEl.textContent = "Sent | lx=" + lx.toFixed(2) +
          " ly=" + ly.toFixed(2) +
          " rx=" + rx.toFixed(2) +
          " ry=" + ry.toFixed(2);
      })
      .catch(err => {
        statusEl.textContent = "Error sending: " + err;
      });
  }
  requestAnimationFrame(sendLoop);
}

statusEl.textContent = "Ready. Drag inside boxes to control.";
requestAnimationFrame(sendLoop);
</script>
</body>
</html>
)rawliteral";

// ================== HTTP HANDLERS ==================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleCtrl() {
  // Read query params from phone
  if (server.hasArg("lx")) sticks.lx = server.arg("lx").toFloat();
  if (server.hasArg("ly")) sticks.ly = server.arg("ly").toFloat();
  if (server.hasArg("rx")) sticks.rx = server.arg("rx").toFloat();
  if (server.hasArg("ry")) sticks.ry = server.arg("ry").toFloat();

  lastCmdMs = millis();
  server.send(200, "text/plain", "OK");
}

// ================== SETUP / LOOP ==================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  int pins[] = {
    PWMA1, AIN1_1, AIN2_1,
    PWMB1, BIN1_1, BIN2_1,
    PWMB2, BIN1_2, BIN2_2,
    PWMA2, AIN1_2, AIN2_2
  };
  for (int p : pins) pinMode(p, OUTPUT);

  stopAll();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  IPAddress ip = WiFi.softAPIP();
  Serial.print("AP up. SSID: "); Serial.print(AP_SSID);
  Serial.print("  PASS: "); Serial.print(AP_PASS);
  Serial.print("  IP: "); Serial.println(ip);

  server.on("/", handleRoot);
  server.on("/ctrl", handleCtrl);
  server.begin();
  Serial.println("HTTP server started.");
}

void loop() {
  server.handleClient();

  uint32_t now = millis();

  // Failsafe: no commands recently -> stop motors
  if (now - lastCmdMs > FAILSAFE_MS) {
    stopAll();
    return;
  }

  // ------- Simple open-loop mixer -------
  // left stick Y (ly): throttle (0..1)
  // right stick X (rx): roll (-1..1)
  // right stick Y (ry): pitch (-1..1)

  float throttle_f = sticks.ly;
  float roll_f     = sticks.rx;
  float pitch_f    = sticks.ry;

  if (throttle_f < 0) throttle_f = 0;   // no negative throttle

  auto dz = [](float x, float d=0.08f){
    return (fabsf(x) < d) ? 0.f : x;
  };

  throttle_f = dz(throttle_f);
  roll_f     = dz(roll_f);
  pitch_f    = dz(pitch_f);

  int T = (int)(throttle_f * DUTY_MAX); 
  int R = (int)(roll_f     * (DUTY_MAX/2)); 
  int P = (int)(pitch_f    * (DUTY_MAX/2));

  // X-configuration mixer:
  // M1 (FL): T - R + P
  // M2 (FR): T + R + P
  // M3 (RR): T + R - P
  // M4 (RL): T - R - P
  uint8_t m1 = sat(T - R + P);
  uint8_t m2 = sat(T + R + P);
  uint8_t m3 = sat(T + R - P);
  uint8_t m4 = sat(T - R - P);

  applyAll(m1, m2, m3, m4);

  delay(5);  // ~200 Hz update
}
