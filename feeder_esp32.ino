// Fish feeder test sketch, ESP32 version.
// Homes to the limit switch, then advances ANGLE_DEG every INTERVAL_MS, REPS times, then stops.
// Library needed: AccelStepper (Arduino Library Manager).
// Pins are chosen for a standard ESP32 DevKit (WROOM/WROVER) and avoid boot-strapping pins.

#include <AccelStepper.h>

// ---------- Pins ----------
const uint8_t IN1 = 25;       // ULN2003 IN1
const uint8_t IN2 = 26;       // ULN2003 IN2
const uint8_t IN3 = 27;       // ULN2003 IN3
const uint8_t IN4 = 32;       // ULN2003 IN4
const uint8_t HOME_PIN = 33;  // limit switch between this pin and GND (internal pull-up)
const uint8_t LED_PIN  = 2;   // status LED (GPIO 2 is the on-board LED on most DevKits)

// The 28BYJ-48 coil order is IN1, IN3, IN2, IN4
AccelStepper stepper(AccelStepper::HALF4WIRE, IN1, IN3, IN2, IN4);

// ---------- Settings ----------
const float         STEPS_PER_REV  = 4075.77;   // half-steps per output revolution
const float         ANGLE_DEG      = 22.5;      // rotation per move (use 360.0 / 14 for a 14-pocket wheel)
const uint8_t       REPS           = 7;         // number of moves
const unsigned long INTERVAL_MS    = 10000;     // time between moves
const long          HOME_OFFSET    = 0;         // half-steps from switch trigger to "zero"; tune
const long          MAX_HOME_STEPS = 4400;      // one rev plus margin, then give up

bool switchPressed() {
  if (digitalRead(HOME_PIN) == HIGH) return false;
  delay(5);                                      // simple debounce
  return digitalRead(HOME_PIN) == LOW;
}

bool homeWheel() {
  stepper.setCurrentPosition(0);
  stepper.setSpeed(400);                         // steps/sec, positive = feed direction

  // 1. If already on the switch, rotate off it first
  while (switchPressed()) {
    stepper.runSpeed();
    if (stepper.currentPosition() > MAX_HOME_STEPS) return false;
  }
  // 2. Rotate until the switch triggers
  while (!switchPressed()) {
    stepper.runSpeed();
    if (stepper.currentPosition() > MAX_HOME_STEPS) return false;
  }
  // 3. Move to the zero offset and define it as position 0
  stepper.setCurrentPosition(0);
  stepper.setMaxSpeed(600);
  stepper.setAcceleration(300);
  stepper.moveTo(HOME_OFFSET);
  stepper.runToPosition();
  stepper.setCurrentPosition(0);
  stepper.disableOutputs();                      // release coils
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(HOME_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  stepper.setMaxSpeed(600);
  stepper.setAcceleration(300);

  Serial.println("Homing...");
  if (!homeWheel()) {
    Serial.println("Homing failed: limit switch never triggered");
    while (true) {                               // blink forever
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(200);
    }
  }
  Serial.println("Homed. Starting cycle.");

  unsigned long nextMove = millis() + INTERVAL_MS;

  for (uint8_t i = 1; i <= REPS; i++) {
    while ((long)(millis() - nextMove) < 0) delay(1);   // wait (yields to the system)

    // Absolute target from home, so rounding error never accumulates
    long target = lround(STEPS_PER_REV * ANGLE_DEG * i / 360.0);
    stepper.moveTo(target);
    stepper.runToPosition();
    stepper.disableOutputs();                    // release coils between moves

    Serial.printf("Move %u of %u done (position %ld)\n", i, REPS, target);
    nextMove += INTERVAL_MS;
  }

  digitalWrite(LED_PIN, HIGH);               // done indicator
  Serial.println("Finished.");
}

void loop() {
  // finished: do nothing
}
