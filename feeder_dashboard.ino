// Fish feeder, ESP32 version with live position reporting to a home dashboard.
//
// What it does
//   1. Connects to Wi-Fi in the background (the feeder works even if Wi-Fi is down).
//   2. Homes the carousel to the limit switch.
//   3. Advances ANGLE_DEG every INTERVAL_MS, REPS times, then stops (same test cycle as before).
//
// How the dashboard gets the position
//   A) PULL: the ESP32 serves JSON at  http://fish-feeder.local/status  (or http://<its IP>/status).
//      The dashboard polls that URL. CORS is open so a browser page can fetch it directly.
//   B) PUSH (optional): set DASHBOARD_URL and the ESP32 POSTs the same JSON to it after every
//      state change and as a heartbeat. Plain http:// only. Leave it "" to turn push off.
//
// Library needed: AccelStepper (Arduino Library Manager). Everything else ships with the ESP32 core.
// Board: ESP32 Dev Module. Save this file inside a folder named feeder_dashboard.

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <ESPmDNS.h>
#include <AccelStepper.h>

// ---------- Wi-Fi / dashboard (edit these) ----------
const char* WIFI_SSID     = "SpectrumSetup-C9_2GEXT";
const char* WIFI_PASS     = "rocketbasket739";
const char* FEEDER_HOSTNAME      = "fish-feeder";              // reachable as fish-feeder.local
const char* DASHBOARD_URL = "";                         // e.g. "http://192.168.1.50:3000/api/feeder"
const unsigned long PUSH_HEARTBEAT_MS = 30000;          // push at least this often while idle

// ---------- Pins ----------
const uint8_t STEP_IN1 = 25;       // ULN2003 IN1
const uint8_t STEP_IN2 = 26;       // ULN2003 IN2
const uint8_t STEP_IN3 = 27;       // ULN2003 IN3
const uint8_t STEP_IN4 = 32;       // ULN2003 IN4
const uint8_t FEEDER_HOME_PIN = 33;  // limit switch between this pin and GND (internal pull-up)
const uint8_t FEEDER_LED_PIN  = 2;   // status LED (on-board LED on most DevKits)

// The 28BYJ-48 coil order is IN1, IN3, IN2, IN4 on the ULN2003
AccelStepper stepper(AccelStepper::HALF4WIRE, STEP_IN1, STEP_IN3, STEP_IN2, STEP_IN4);

// ---------- Feeder settings ----------
const float         STEPS_PER_REV  = 4075.77;   // half-steps per output revolution
const float         ANGLE_DEG      = 22.5;      // rotation per move (use 360.0 / 14 for a 14-pocket wheel)
const uint8_t       REPS           = 7;         // number of moves
const unsigned long INTERVAL_MS    = 10000;     // time between moves
const long          HOME_OFFSET    = 10;         // half-steps from switch trigger to "zero"; tune
const long          MAX_HOME_STEPS = 4400;      // one rev plus margin, then give up
const float         HOME_SPEED     = 400;       // steps/sec while homing

// ---------- State ----------
enum State { ST_HOME_CLEAR, ST_HOME_SEEK, ST_HOME_OFFSET, ST_WAITING, ST_MOVING, ST_DONE, ST_ERROR };

State         state        = ST_HOME_CLEAR;
bool          homed        = false;
uint8_t       movesDone    = 0;
unsigned long nextMoveAt   = 0;
const char*   errorMsg     = "";
bool          statusDirty  = true;     // something changed that the dashboard should hear about
unsigned long lastPush     = 0;
bool          netReady     = false;    // mDNS started for the current Wi-Fi connection

WebServer server(80);

// These take int, not State: the Arduino IDE auto-inserts prototypes above the enum definition
const char* stateName(int s) {
  switch (s) {
    case ST_HOME_CLEAR:  return "homing";
    case ST_HOME_SEEK:   return "homing";
    case ST_HOME_OFFSET: return "homing";
    case ST_WAITING:     return "waiting";
    case ST_MOVING:      return "moving";
    case ST_DONE:        return "done";
    default:             return "error";
  }
}

void setState(int s) {
  state = (State)s;
  statusDirty = true;
}

void fail(const char* msg) {
  errorMsg = msg;
  stepper.disableOutputs();
  Serial.printf("ERROR: %s\n", msg);
  setState(ST_ERROR);
}

// ---------- Limit switch with a simple non-blocking debounce ----------
bool switchPressed() {
  static bool lastRaw = false;
  static bool stable = false;
  static unsigned long lastChange = 0;
  bool raw = (digitalRead(FEEDER_HOME_PIN) == LOW);
  if (raw != lastRaw) {
    lastRaw = raw;
    lastChange = millis();
  }
  if (millis() - lastChange >= 10) stable = raw;
  return stable;
}

// ---------- Status JSON ----------
void buildStatus(char* buf, size_t n) {
  long  steps = stepper.currentPosition();
  float angle = steps * 360.0f / STEPS_PER_REV;
  long  nextIn = (state == ST_WAITING) ? (long)(nextMoveAt - millis()) / 1000 : -1;
  time_t now = time(nullptr);
  unsigned long epoch = (now > 1700000000) ? (unsigned long)now : 0;   // 0 until NTP has synced

  snprintf(buf, n,
    "{\"state\":\"%s\",\"error\":\"%s\",\"homed\":%s,"
    "\"position_steps\":%ld,\"angle_deg\":%.1f,"
    "\"moves_done\":%u,\"moves_total\":%u,\"next_move_in_s\":%ld,"
    "\"rssi\":%d,\"ip\":\"%s\",\"uptime_s\":%lu,\"epoch\":%lu}",
    stateName(state), errorMsg, homed ? "true" : "false",
    steps, angle,
    (unsigned)movesDone, (unsigned)REPS, nextIn,
    WiFi.RSSI(), WiFi.localIP().toString().c_str(), millis() / 1000UL, epoch);
}

void handleStatus() {
  char buf[400];
  buildStatus(buf, sizeof(buf));
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void pushStatus() {
  char buf[400];
  buildStatus(buf, sizeof(buf));
  HTTPClient http;
  http.setConnectTimeout(800);
  http.setTimeout(800);
  if (http.begin(DASHBOARD_URL)) {
    http.addHeader("Content-Type", "application/json");
    int code = http.POST((uint8_t*)buf, strlen(buf));
    Serial.printf("push -> %d\n", code);
    http.end();
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  pinMode(FEEDER_HOME_PIN, INPUT_PULLUP);
  pinMode(FEEDER_LED_PIN, OUTPUT);

  stepper.setMaxSpeed(600);
  stepper.setAcceleration(300);
  stepper.enableOutputs();

  // Wi-Fi starts in the background so it never delays homing or feeding
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(FEEDER_HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  configTime(0, 0, "pool.ntp.org");            // UTC epoch for timestamps; syncs once online

  server.on("/", HTTP_GET, handleStatus);
  server.on("/status", HTTP_GET, handleStatus);
  server.begin();

  Serial.println("Homing...");
  stepper.setCurrentPosition(0);
  stepper.setSpeed(HOME_SPEED);                // setCurrentPosition() zeroes the speed, so set it after
  setState(ST_HOME_CLEAR);
}

// ---------- Main loop (never blocks, so the position stays live) ----------
void loop() {
  server.handleClient();

  // (Re)start mDNS whenever Wi-Fi comes up
  if (WiFi.status() == WL_CONNECTED && !netReady) {
    netReady = true;
    if (MDNS.begin(FEEDER_HOSTNAME)) MDNS.addService("http", "tcp", 80);
    Serial.printf("Wi-Fi up. http://%s/status  (or http://%s.local/status)\n",
                  WiFi.localIP().toString().c_str(), FEEDER_HOSTNAME);
    statusDirty = true;
  } else if (WiFi.status() != WL_CONNECTED && netReady) {
    netReady = false;
    MDNS.end();
  }

  switch (state) {
    case ST_HOME_CLEAR:                         // if we start on the switch, rotate off it first
      if (!switchPressed()) {
        stepper.setCurrentPosition(0);
        stepper.setSpeed(HOME_SPEED);
        setState(ST_HOME_SEEK);
        break;
      }
      stepper.runSpeed();
      if (stepper.currentPosition() > MAX_HOME_STEPS) fail("home_switch_stuck_closed");
      break;

    case ST_HOME_SEEK:                          // rotate until the switch triggers
      if (switchPressed()) {
        stepper.setCurrentPosition(0);
        stepper.moveTo(HOME_OFFSET);
        setState(ST_HOME_OFFSET);
        break;
      }
      stepper.runSpeed();
      if (stepper.currentPosition() > MAX_HOME_STEPS) fail("home_switch_never_triggered");
      break;

    case ST_HOME_OFFSET:                        // move to slot 0 and call it zero
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        stepper.setCurrentPosition(0);
        stepper.disableOutputs();
        homed = true;
        movesDone = 0;
        nextMoveAt = millis() + INTERVAL_MS;
        Serial.println("Homed. Starting cycle.");
        setState(ST_WAITING);
      }
      break;

    case ST_WAITING:
      if (movesDone < REPS && (long)(millis() - nextMoveAt) >= 0) {
        // Absolute target from home, so rounding error never accumulates
        long target = lround(STEPS_PER_REV * ANGLE_DEG * (movesDone + 1) / 360.0);
        stepper.moveTo(target);
        setState(ST_MOVING);
      }
      break;

    case ST_MOVING:
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        stepper.disableOutputs();               // release coils between moves
        movesDone++;
        nextMoveAt += INTERVAL_MS;
        Serial.printf("Move %u of %u done (position %ld)\n",
                      (unsigned)movesDone, (unsigned)REPS, stepper.currentPosition());
        setState(movesDone >= REPS ? ST_DONE : ST_WAITING);
      }
      break;

    case ST_DONE:
      digitalWrite(FEEDER_LED_PIN, HIGH);              // done indicator
      break;

    case ST_ERROR: {                            // blink without blocking
      static unsigned long lastBlink = 0;
      if (millis() - lastBlink >= 200) {
        lastBlink = millis();
        digitalWrite(FEEDER_LED_PIN, !digitalRead(FEEDER_LED_PIN));
      }
      break;
    }
  }

  // Push to the dashboard only while the motor is idle, so a slow network call can't stutter a move
  bool motorBusy = (state == ST_HOME_CLEAR || state == ST_HOME_SEEK ||
                    state == ST_HOME_OFFSET || state == ST_MOVING);
  if (!motorBusy) {
    if (DASHBOARD_URL[0] == '\0') {
      statusDirty = false;
    } else if (WiFi.status() == WL_CONNECTED &&
               (statusDirty || millis() - lastPush >= PUSH_HEARTBEAT_MS)) {
      pushStatus();
      lastPush = millis();
      statusDirty = false;
    }
  }
}
