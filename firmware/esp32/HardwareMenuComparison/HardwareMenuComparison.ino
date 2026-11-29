#include <Arduino.h>
#include <string.h>
#if defined(ARDUINO_ARCH_ESP32) && !defined(ARDUINO_ADAFRUIT_FEATHER_ESP32_V2)
#error Select Adafruit Feather ESP32 V2 for the pasted GPIO7/8 pin map.
#endif
// Complete first sketch from owner attachment; duplicate/truncated second copy removed.
// Encoder counts are x2 (channel A CHANGE only), not WheelEncoderTest's x4.
// Wheel tests are timed and do not validate encoder feedback or stop at 360 degrees.
// Startup disable ordering added. Other menu test behavior retained for comparison.
/*
  Robot hardware test menu  -  Adafruit ESP32 Feather V2
  ------------------------------------------------------
  1. Upload, then open Tools > Serial Monitor at 115200 baud.
  2. Type a number and press Enter to run a test.
  3. Send any key while a test is running to stop it.

  Everything runs slowly: wheels ramp up gently to a low speed,
  and the stepper turns about 1 revolution per second.
*/

// ================= PINS (GPIO numbers, Feather label in comment) =================
// Left wheel  - TB6612 channel A
const int AIN1 = 19;        // MO
const int AIN2 = 21;        // MI
const int PWMA = 7;         // RX
// Right wheel - TB6612 channel B
const int BIN1 = 8;         // TX
const int BIN2 = 4;         // A5
const int PWMB = 26;        // A0
const int WHEEL_STBY = 25;  // A1
const int PUMP_STBY  = 13;  // 13 (also the onboard red LED)

// DRV8825 stepper
const int STEP_PIN = 27;    // 27
const int DIR_PIN  = 33;    // 33
const int EN_PIN   = 32;    // 32  (active LOW: LOW = enabled)

// Switches (wired between pin and GND)
const int START_SW = 14;    // 14
const int HOME_SW  = 20;    // SCL
const int LIMIT_SW = 22;    // SDA  (limit switch: COM -> GND, NO -> this pin)

// Encoders (input-only pins, no internal pull-ups)
const int ENC_L_A = 34;     // A2
const int ENC_L_B = 39;     // A3
const int ENC_R_A = 36;     // A4
const int ENC_R_B = 37;     // 37

// ================= TEST SETTINGS (tweak these) =================
const int WHEEL_SPEED          = 70;    // 0-255. Raise if the motors just hum.
const unsigned long WHEEL_RUN_MS = 2000; // time at speed in each direction
const int STEPPER_STEPS        = 200;   // 200 = 1 rev at full step
const unsigned int STEP_DELAY_MS = 20;   // ms between steps. Bigger = slower (20 ms = ~4 s per rev)
const unsigned long STEPPER_PAUSE_MS = 2000; // pause before reversing
const unsigned long PUMP_ON_MS = 3000;
const unsigned long DEBOUNCE_MS = 20;    // ignore switch bounce shorter than this

// ================= PIN LIST (for the "test any pin" option) =================
// PIN(var, ...) also stores the variable's name as text, so the sub-menu
// shows exactly the constant names declared above.
struct PinInfo {
  const char* group;   // heading it appears under
  const char* var;     // constant name, e.g. "AIN1"
  int gpio;
  const char* label;   // Feather silkscreen label
  bool output;
  const char* what;    // short description
};
#define PIN(group, var, label, output, what) { group, #var, var, label, output, what }

const PinInfo PINS[] = {
  PIN("Left wheel  (TB6612 ch A)", AIN1,       "MO",  true,  "direction 1"),
  PIN("Left wheel  (TB6612 ch A)", AIN2,       "MI",  true,  "direction 2"),
  PIN("Left wheel  (TB6612 ch A)", PWMA,       "RX",  true,  "speed (PWM)"),
  PIN("Right wheel (TB6612 ch B)", BIN1,       "TX",  true,  "direction 1"),
  PIN("Right wheel (TB6612 ch B)", BIN2,       "A5",  true,  "direction 2"),
  PIN("Right wheel (TB6612 ch B)", PWMB,       "A0",  true,  "speed (PWM)"),
  PIN("Driver enables",            WHEEL_STBY, "A1",  true,  "wheel driver on"),
  PIN("Driver enables",            PUMP_STBY,  "13",  true,  "pump driver on (+ red LED)"),
  PIN("Stepper (DRV8825)",         STEP_PIN,   "27",  true,  "one pulse = one step"),
  PIN("Stepper (DRV8825)",         DIR_PIN,    "33",  true,  "direction"),
  PIN("Stepper (DRV8825)",         EN_PIN,     "32",  true,  "enable (LOW = on)"),
  PIN("Switches",                  START_SW,   "14",  false, "LOW = pressed"),
  PIN("Switches",                  HOME_SW,    "SCL", false, "LOW = pressed"),
  PIN("Switches",                  LIMIT_SW,   "SDA", false, "limit switch, LOW = pressed"),
  PIN("Encoders",                  ENC_L_A,    "A2",  false, "left, channel A"),
  PIN("Encoders",                  ENC_L_B,    "A3",  false, "left, channel B"),
  PIN("Encoders",                  ENC_R_A,    "A4",  false, "right, channel A"),
  PIN("Encoders",                  ENC_R_B,    "37",  false, "right, channel B"),
};
const int NUM_PINS = sizeof(PINS) / sizeof(PINS[0]);

// ================= ENCODERS =================
volatile long encLeft = 0;
volatile long encRight = 0;

void IRAM_ATTR isrLeft() {
  if (digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) encLeft++; else encLeft--;
}
void IRAM_ATTR isrRight() {
  if (digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) encRight++; else encRight--;
}

long readLeft()  { noInterrupts(); long v = encLeft;  interrupts(); return v; }
long readRight() { noInterrupts(); long v = encRight; interrupts(); return v; }

// ================= HELPERS =================
void drainSerial() {
  delay(150);
  while (Serial.available()) Serial.read();
}

// Waits ms milliseconds. Returns false if the user pressed a key (abort).
bool waitMs(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (Serial.available()) return false;
    delay(5);
  }
  return true;
}

// speed: -255 (reverse) .. 0 (stop) .. 255 (forward)
void setLeft(int speed) {
  digitalWrite(AIN1, speed > 0 ? HIGH : LOW);
  digitalWrite(AIN2, speed < 0 ? HIGH : LOW);
  analogWrite(PWMA, abs(speed));
}
void setRight(int speed) {
  digitalWrite(BIN1, speed > 0 ? HIGH : LOW);
  digitalWrite(BIN2, speed < 0 ? HIGH : LOW);
  analogWrite(PWMB, abs(speed));
}

void stopAll() {
  setLeft(0);
  setRight(0);
  digitalWrite(WHEEL_STBY, LOW);
  digitalWrite(PUMP_STBY, LOW);
  digitalWrite(EN_PIN, HIGH);   // stepper disabled
  digitalWrite(STEP_PIN, LOW);
}

void printEncoders() {
  Serial.print("  enc L: "); Serial.print(readLeft());
  Serial.print("   enc R: "); Serial.println(readRight());
}

// Ramp gently to speed, hold, ramp back down.
// useLeft/useRight pick which wheels move, dir is +1 forward / -1 reverse.
bool runWheels(bool useLeft, bool useRight, int dir) {
  digitalWrite(WHEEL_STBY, HIGH);

  for (int s = 0; s <= WHEEL_SPEED; s += 5) {          // ramp up
    if (useLeft)  setLeft(dir * s);
    if (useRight) setRight(dir * s);
    if (!waitMs(40)) return false;
  }

  unsigned long start = millis();                      // hold, printing encoders
  while (millis() - start < WHEEL_RUN_MS) {
    printEncoders();
    if (!waitMs(250)) return false;
  }

  for (int s = WHEEL_SPEED; s >= 0; s -= 5) {          // ramp down
    if (useLeft)  setLeft(dir * s);
    if (useRight) setRight(dir * s);
    if (!waitMs(40)) return false;
  }
  setLeft(0);
  setRight(0);
  return true;
}

// ================= TESTS =================
void testWheels(bool useLeft, bool useRight, const char* name) {
  Serial.print("\n--- "); Serial.print(name); Serial.println(" ---");
  noInterrupts(); encLeft = 0; encRight = 0; interrupts();

  Serial.println("Forward...");
  if (!runWheels(useLeft, useRight, +1)) return;
  if (!waitMs(1000)) return;

  Serial.println("Reverse...");
  if (!runWheels(useLeft, useRight, -1)) return;

  Serial.println("Done. Encoder count should go up on forward and back down on reverse.");
  printEncoders();
}

bool stepMove(int steps, bool forward) {
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  delayMicroseconds(10);
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(STEP_PIN, LOW);
    if (!waitMs(STEP_DELAY_MS)) return false;
    if ((i + 1) % 50 == 0) {                 // progress every 50 steps
      Serial.print("    step "); Serial.print(i + 1);
      Serial.print(" / "); Serial.println(steps);
    }
  }
  return true;
}

void testStepper() {
  Serial.println("\n--- Stepper (DRV8825) ---");
  digitalWrite(EN_PIN, LOW);   // enable
  delay(5);

  Serial.println("Forward (DIR = HIGH)...");
  if (!stepMove(STEPPER_STEPS, true)) { Serial.println("** Stopped by a key press before reversing **"); return; }

  Serial.print("Pausing "); Serial.print(STEPPER_PAUSE_MS / 1000.0, 1); Serial.println(" s...");
  if (!waitMs(STEPPER_PAUSE_MS)) { Serial.println("** Stopped by a key press before reversing **"); return; }

  Serial.println("Reverse (DIR = LOW)...");
  if (!stepMove(STEPPER_STEPS, false)) { Serial.println("** Stopped by a key press **"); return; }

  digitalWrite(EN_PIN, HIGH);  // disable so it doesn't sit there heating up
  Serial.println("Done.");
}

// Keeps the driver enabled with no stepping, so the shaft should feel locked.
void testStepperHold() {
  Serial.println("\n--- Stepper hold (any key to stop) ---");
  Serial.println("EN is LOW (enabled). Try turning the shaft by hand:");
  Serial.println("  stiff/locked = driver powered + enabled -> problem is STEP/DIR");
  Serial.println("  spins freely = driver not enabled/powered -> check RESET/SLEEP, VMOT, EN");
  digitalWrite(EN_PIN, LOW);
  while (waitMs(1000)) Serial.println("  holding...");
  digitalWrite(EN_PIN, HIGH);
}

// Switches one pin at a time, slowly, so a multimeter can follow it.
// Measure between the pin (at the driver end of the wire) and GND.
bool slowToggle(int pin, const char* name, int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(pin, HIGH);
    Serial.print("  "); Serial.print(name); Serial.println(" = HIGH  (expect ~3.3 V)");
    if (!waitMs(1500)) return false;
    digitalWrite(pin, LOW);
    Serial.print("  "); Serial.print(name); Serial.println(" = LOW   (expect ~0 V)");
    if (!waitMs(1500)) return false;
  }
  return true;
}

void testStepperPins() {
  Serial.println("\n--- Stepper pin check (any key to stop) ---");
  Serial.println("Put the multimeter on DC volts, black probe on GND.");
  Serial.println("Probe each pin AT THE DRIVER to check the wire too.\n");

  Serial.println("EN pin (GPIO32):");
  if (!slowToggle(EN_PIN, "EN", 2)) return;
  digitalWrite(EN_PIN, HIGH);

  Serial.println("\nDIR pin (GPIO33):");
  if (!slowToggle(DIR_PIN, "DIR", 2)) return;

  Serial.println("\nSTEP pin (GPIO27):");
  Serial.println("(Driver is enabled now - motor should click one step on each HIGH.)");
  digitalWrite(EN_PIN, LOW);
  if (!slowToggle(STEP_PIN, "STEP", 4)) return;

  Serial.println("\nDone. Any pin that didn't read ~3.3 V on HIGH has a wiring problem.");
}

// PWM pins are driven by analogWrite, so keep using it for them.
void writePin(int pin, bool high) {
  if (pin == PWMA || pin == PWMB) analogWrite(pin, high ? 255 : 0);
  else digitalWrite(pin, high ? HIGH : LOW);
}

// Waits for the user to type something and press Enter.
String readLine() {
  drainSerial();
  while (!Serial.available()) delay(10);
  String s = Serial.readStringUntil('\n');
  s.trim();
  Serial.println(s);
  return s;
}

// Prints text and pads it with spaces to a fixed column width.
void col(const String& s, int width) {
  Serial.print(s);
  for (int i = s.length(); i < width; i++) Serial.print(' ');
}

void printPinMenu() {
  Serial.println();
  Serial.println("==================== PIN TEST SUB-MENU ====================");
  col(" #", 5); col("VARIABLE", 13); col("GPIO", 6); col("LABEL", 7); col("TYPE", 6);
  Serial.println("WHAT IT IS");

  const char* lastGroup = "";
  for (int i = 0; i < NUM_PINS; i++) {
    const PinInfo& p = PINS[i];
    if (strcmp(p.group, lastGroup) != 0) {        // new heading
      Serial.print("-- "); Serial.print(p.group); Serial.println(" --");
      lastGroup = p.group;
    }
    col(String(i + 1 < 10 ? " " : "") + String(i + 1), 5);
    col(p.var, 13);
    col(String(p.gpio), 6);
    col(p.label, 7);
    col(p.output ? "OUT" : "IN", 6);
    Serial.println(p.what);
  }
  Serial.println("-----------------------------------------------------------");
  Serial.println(" b   Back to main menu");
  Serial.print("Pick a pin # and press Enter: ");
}

void testOnePin(const PinInfo& p);   // defined below

// Stays in the sub-menu until the user types b.
void pinSubMenu() {
  while (true) {
    printPinMenu();
    String in = readLine();
    if (in.equalsIgnoreCase("b")) return;

    int n = in.toInt();
    if (n < 1 || n > NUM_PINS) { Serial.println("Not on the list, try again."); continue; }
    testOnePin(PINS[n - 1]);
    stopAll();
    drainSerial();
  }
}

void testOnePin(const PinInfo& p) {
  Serial.println();
  Serial.print(">>> Testing "); Serial.print(p.var);
  Serial.print("  (GPIO"); Serial.print(p.gpio);
  Serial.print(", label "); Serial.print(p.label);
  Serial.print(") - "); Serial.println(p.what);

  if (p.output) {
    Serial.println("Toggling every 1.5 s. Multimeter on DC volts, black probe on GND,");
    Serial.println("red probe on this pin at the far end of the wire. Any key to stop.");
    while (true) {
      writePin(p.gpio, true);
      Serial.println("  HIGH  (expect ~3.3 V)");
      if (!waitMs(1500)) break;
      writePin(p.gpio, false);
      Serial.println("  LOW   (expect ~0 V)");
      if (!waitMs(1500)) break;
    }
    writePin(p.gpio, false);
  } else {
    Serial.println("Live reading. Press the switch / turn the wheel. Any key to stop.");
    Serial.println("(Switches: LOW = pressed. Encoders: should flip as the wheel turns.)");
    while (true) {
      Serial.println(digitalRead(p.gpio) == HIGH ? "  HIGH" : "  LOW");
      if (!waitMs(250)) break;
    }
  }
}

void testPump() {
  Serial.println("\n--- Pump driver STBY ---");
  Serial.println("STBY HIGH (red LED on)...");
  digitalWrite(PUMP_STBY, HIGH);
  if (!waitMs(PUMP_ON_MS)) return;
  digitalWrite(PUMP_STBY, LOW);
  Serial.println("STBY LOW. Done.");
}

void testSwitches() {
  Serial.println("\n--- Switches (press them; any key to stop) ---");
  while (true) {
    Serial.print("  START: ");
    Serial.print(digitalRead(START_SW) == LOW ? "PRESSED " : "released");
    Serial.print("   HOME: ");
    Serial.println(digitalRead(HOME_SW) == LOW ? "PRESSED" : "released");
    if (!waitMs(250)) return;
  }
}

// Prints only when the limit switch changes, so even a quick tap shows up.
void testLimitSwitch() {
  Serial.println("\n--- Limit switch (any key to stop) ---");
  Serial.print("Pin: LIMIT_SW = GPIO"); Serial.print(LIMIT_SW);
  Serial.println(" (label SDA). Wiring: COM -> GND, NO -> pin.");

  bool pressed = (digitalRead(LIMIT_SW) == LOW);
  Serial.print("Right now: ");
  Serial.println(pressed ? "PRESSED" : "NOT pressed");
  Serial.println("Press and release it...");

  int presses = 0;
  unsigned long lastChange = 0;
  while (true) {
    bool now = (digitalRead(LIMIT_SW) == LOW);
    if (now != pressed && millis() - lastChange > DEBOUNCE_MS) {
      pressed = now;
      lastChange = millis();
      if (pressed) {
        presses++;
        Serial.print("  PRESSED   (press #"); Serial.print(presses); Serial.println(")");
      } else {
        Serial.println("  released");
      }
    }
    if (!waitMs(2)) break;
  }
  Serial.print("Total presses: "); Serial.println(presses);
}

void testEncoders() {
  Serial.println("\n--- Encoders (turn wheels by hand; any key to stop) ---");
  noInterrupts(); encLeft = 0; encRight = 0; interrupts();
  while (true) {
    printEncoders();
    if (!waitMs(250)) return;
  }
}

// ================= MENU =================
void printMenu() {
  Serial.println();
  Serial.println("========= ROBOT TEST MENU =========");
  Serial.println(" 1  Left wheel   (forward, then reverse)");
  Serial.println(" 2  Right wheel  (forward, then reverse)");
  Serial.println(" 3  Both wheels  (forward, then reverse)");
  Serial.println(" 4  Stepper      (forward, then reverse)");
  Serial.println(" 5  Pump driver  (enable for 3 s)");
  Serial.println(" 6  Switches     (live readout)");
  Serial.println(" 7  Encoders     (live readout)");
  Serial.println(" 8  Stepper hold (feel for holding torque)");
  Serial.println(" 9  Stepper pin check (slow, for a multimeter)");
  Serial.println(" l  Limit switch (shows each press/release)");
  Serial.println(" p  Pin test sub-menu (pick any pin)");
  Serial.println(" 0  Stop everything");
  Serial.println("Send any key during a test to stop it.");
  Serial.print("> ");
}

void setup() {
  // Current pasted wiring: disable power stages before configuring other pins.
  // External EN pull-up / STBY pull-downs are still required during reset.
  pinMode(EN_PIN, INPUT_PULLUP);
  digitalWrite(EN_PIN, HIGH); pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);
  digitalWrite(WHEEL_STBY, LOW); pinMode(WHEEL_STBY, OUTPUT); digitalWrite(WHEEL_STBY, LOW);
  digitalWrite(PUMP_STBY, LOW); pinMode(PUMP_STBY, OUTPUT); digitalWrite(PUMP_STBY, LOW);
  pinMode(AIN1, OUTPUT);  pinMode(AIN2, OUTPUT);  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);  pinMode(BIN2, OUTPUT);  pinMode(PWMB, OUTPUT);
  pinMode(WHEEL_STBY, OUTPUT);
  pinMode(PUMP_STBY, OUTPUT);
  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT); pinMode(EN_PIN, OUTPUT);
  stopAll();   // everything off before anything else happens

  pinMode(START_SW, INPUT_PULLUP);
  pinMode(HOME_SW, INPUT_PULLUP);
  pinMode(LIMIT_SW, INPUT_PULLUP);

  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT); pinMode(ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  Serial.begin(115200);
  delay(1000);
  Serial.println("HARDWARE MENU COMPARISON; use 7 for hand-turn encoder test, p then 18 for right B input");
  printMenu();
}

void loop() {
  if (!Serial.available()) return;

  char c = Serial.read();
  if (c == '\n' || c == '\r' || c == ' ') return;  // ignore line endings
  drainSerial();

  switch (c) {
    case '1': testWheels(true,  false, "Left wheel");  break;
    case '2': testWheels(false, true,  "Right wheel"); break;
    case '3': testWheels(true,  true,  "Both wheels"); break;
    case '4': testStepper();  break;
    case '5': testPump();     break;
    case '6': testSwitches(); break;
    case '7': testEncoders(); break;
    case '8': testStepperHold(); break;
    case '9': testStepperPins(); break;
    case 'l':
    case 'L': testLimitSwitch(); break;
    case 'p':
    case 'P': pinSubMenu(); break;
    case '0': Serial.println("\nAll stopped."); break;
    default:  Serial.println("\nUnknown option."); break;
  }

  stopAll();        // always leave things safe after a test
  drainSerial();    // throw away the abort key
  printMenu();
}
