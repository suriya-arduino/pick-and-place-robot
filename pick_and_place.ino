/* final_pickplace_eeprom_serial_debug.ino
   - 2 joysticks control Base, Shoulder, Elbow, Wrist
   - Joystick1 switch -> gripper (hold to close)
   - SAVE (D11) stores current pose to EEPROM
   - PLAY  (D12) toggles replay (replays saved poses once)
   - RESET (D13) moves home and clears EEPROM
   - Serial prints joystick raw values + angles
*/

#include <Servo.h>
#include <EEPROM.h>

// Servo pins (UNO PWM-friendly)
const int basePin     = 3;
const int shoulderPin = 5;
const int elbowPin    = 6;
const int wristPin    = 9;
const int gripperPin  = 10;

// Joystick pins
const int joy1X = A0;
const int joy1Y = A1;
const int joy2X = A2;
const int joy2Y = A3;
const int joy1SW = 7;
const int joy2SW = 8;

// control buttons (wired to GND, internal pull-up)
const int saveBtn  = 11;
const int playBtn  = 12;
const int resetBtn = 13;

// servo objects
Servo baseServo, shoulderServo, elbowServo, wristServo, gripperServo;

// live positions (0..180)
int basePos = 90, shoulderPos = 90, elbowPos = 90, wristPos = 90, gripperPos = 90;

// gripper values
const int GRIP_OPEN = 90;
const int GRIP_CLOSED = 40; // tune as needed

// EEPROM layout
const int maxSteps = 30;   // number of poses to store
const int addrStepCount = 0;      // 1 byte
const int addrDataStart = 1;      // then maxSteps * 5 bytes

uint8_t recordedSteps[maxSteps][5];
int stepCount = 0;

// state
bool playing = false;
unsigned long lastSerialMs = 0;
const unsigned long serialInterval = 250; // ms

// debounce
unsigned long lastDebounce[3] = {0,0,0};
int lastStateRaw[3] = {HIGH, HIGH, HIGH};
bool lastStableState[3] = {HIGH, HIGH, HIGH};
const unsigned long debounceMs = 40;

void setup() {
  Serial.begin(9600);

  baseServo.attach(basePin);
  shoulderServo.attach(shoulderPin);
  elbowServo.attach(elbowPin);
  wristServo.attach(wristPin);
  gripperServo.attach(gripperPin);

  pinMode(joy1SW, INPUT_PULLUP);
  pinMode(joy2SW, INPUT_PULLUP);

  pinMode(saveBtn, INPUT_PULLUP);
  pinMode(playBtn, INPUT_PULLUP);
  pinMode(resetBtn, INPUT_PULLUP);

  loadFromEEPROM();

  moveHome(); // start at home

  Serial.println("Final Pick&Place Ready. Serial @9600");
  Serial.print("Loaded poses: "); Serial.println(stepCount);
}

void loop() {
  // check debounced control presses
  if (wasPressed(saveBtn)) {
    if (stepCount < maxSteps) {
      saveCurrentPose();
      saveToEEPROM();
      Serial.print("Saved pose #"); Serial.println(stepCount);
    } else {
      Serial.println("Memory full, can't save");
    }
    delay(200);
  }
  if (wasPressed(playBtn)) {
    if (stepCount > 0) {
      playing = !playing;
      Serial.print("Play toggled: "); Serial.println(playing ? "ON" : "OFF");
    } else {
      Serial.println("No saved poses to play");
    }
    delay(200);
  }
  if (wasPressed(resetBtn)) {
    Serial.println("RESET pressed -> move Home & clear memory");
    stepCount = 0;
    saveToEEPROM(); // writes zero count
    playing = false;
    moveHome();
    delay(300);
  }

  if (playing && stepCount > 0) {
    // replay saved poses once (interruptible by pressing play or reset)
    Serial.println("Starting playback...");
    for (int i = 0; i < stepCount && playing; i++) {
      uint8_t target[5];
      for (int j = 0; j < 5; j++) target[j] = recordedSteps[i][j];
      if (!smoothMoveToTarget(target, 700)) { // 700ms transition
        Serial.println("Playback interrupted");
        playing = false;
        break;
      }
      // small pause between poses (check interrupts)
      unsigned long t0 = millis();
      while (millis() - t0 < 200) {
        if (digitalRead(playBtn) == LOW || digitalRead(resetBtn) == LOW) { playing = false; break; }
        delay(10);
      }
    }
    if (playing) Serial.println("Playback complete");
    playing = false; // stops after one run
  } else {
    // manual joystick control
    int j1x = analogRead(joy1X);
    int j1y = analogRead(joy1Y);
    int j2x = analogRead(joy2X);
    int j2y = analogRead(joy2Y);

    basePos = joyToPos(basePos, j1x);
    shoulderPos = joyToPos(shoulderPos, j1y);
    elbowPos = joyToPos(elbowPos, j2x);
    wristPos = joyToPos(wristPos, j2y);

    baseServo.write(basePos);
    shoulderServo.write(shoulderPos);
    elbowServo.write(elbowPos);
    wristServo.write(wristPos);

    // gripper by joystick1 switch
    if (digitalRead(joy1SW) == LOW) gripperPos = GRIP_CLOSED;
    else gripperPos = GRIP_OPEN;
    gripperServo.write(gripperPos);

    // periodic serial debug
    unsigned long now = millis();
    if (now - lastSerialMs >= serialInterval) {
      lastSerialMs = now;
      Serial.print("J1 X:"); Serial.print(analogRead(joy1X));
      Serial.print(" Y:"); Serial.print(analogRead(joy1Y));
      Serial.print("  J2 X:"); Serial.print(analogRead(joy2X));
      Serial.print(" Y:"); Serial.print(analogRead(joy2Y));
      Serial.print("  Angles B:"); Serial.print(basePos);
      Serial.print(" Sh:"); Serial.print(shoulderPos);
      Serial.print(" El:"); Serial.print(elbowPos);
      Serial.print(" Wr:"); Serial.print(wristPos);
      Serial.print(" Gr:"); Serial.println(gripperPos);
    }
  }

  delay(10);
}

// ---------------- helpers ----------------
bool wasPressed(int pin) {
  // simple debounced press detector (active LOW)
  int idx = -1;
  if (pin == saveBtn) idx = 0;
  else if (pin == playBtn) idx = 1;
  else if (pin == resetBtn) idx = 2;
  else return false;

  int reading = digitalRead(pin);
  if (reading != lastStateRaw[idx]) {
    lastDebounce[idx] = millis();
    lastStateRaw[idx] = reading;
  }
  if (millis() - lastDebounce[idx] > debounceMs) {
    if (lastStableState[idx] != reading) {
      lastStableState[idx] = reading;
      if (reading == LOW) return true; // pressed event
    }
  }
  return false;
}

// map joystick raw -> incremental movement for nicer control
int joyToPos(int current, int raw) {
  const int center = 512;
  const int deadzone = 60;
  const int maxStep = 3; // degrees per loop when fully deflected

  int diff = raw - center;
  if (abs(diff) <= deadzone) return current;

  int speed = map(abs(diff), deadzone, 512, 1, maxStep);
  if (speed < 1) speed = 1;
  if (diff > 0) current += speed;
  else current -= speed;

  if (current < 0) current = 0;
  if (current > 180) current = 180;
  return current;
}

// save current pose into RAM array
void saveCurrentPose() {
  if (stepCount < maxSteps) {
    recordedSteps[stepCount][0] = (uint8_t) basePos;
    recordedSteps[stepCount][1] = (uint8_t) shoulderPos;
    recordedSteps[stepCount][2] = (uint8_t) elbowPos;
    recordedSteps[stepCount][3] = (uint8_t) wristPos;
    recordedSteps[stepCount][4] = (uint8_t) gripperPos;
    stepCount++;
  }
}

// smooth interpolation target[5] over durationMs; returns false if interrupted
bool smoothMoveToTarget(uint8_t target[5], int durationMs) {
  int start[5] = { basePos, shoulderPos, elbowPos, wristPos, gripperPos };
  int steps = max(1, durationMs / 20);
  for (int s = 1; s <= steps; s++) {
    for (int i = 0; i < 5; i++) {
      int v = start[i] + ((int)target[i] - start[i]) * s / steps;
      switch (i) {
        case 0: baseServo.write(v); basePos = v; break;
        case 1: shoulderServo.write(v); shoulderPos = v; break;
        case 2: elbowServo.write(v); elbowPos = v; break;
        case 3: wristServo.write(v); wristPos = v; break;
        case 4: gripperServo.write(v); gripperPos = v; break;
      }
    }
    // allow interrupts
    unsigned long t0 = millis();
    while (millis() - t0 < 20) {
      if (digitalRead(resetBtn) == LOW) return false;
      if (digitalRead(playBtn) == LOW)  return false;
      delay(2);
    }
  }
  return true;
}

void moveHome() {
  basePos = shoulderPos = elbowPos = wristPos = 90;
  gripperPos = GRIP_OPEN;
  baseServo.write(basePos);
  shoulderServo.write(shoulderPos);
  elbowServo.write(elbowPos);
  wristServo.write(wristPos);
  gripperServo.write(gripperPos);
}

// ---------------- EEPROM ----------------
void saveToEEPROM() {
  if (stepCount < 0) stepCount = 0;
  if (stepCount > maxSteps) stepCount = maxSteps;
  EEPROM.update(addrStepCount, (uint8_t)stepCount);
  int addr = addrDataStart;
  for (int i = 0; i < stepCount; i++) {
    for (int j = 0; j < 5; j++) {
      EEPROM.update(addr++, recordedSteps[i][j]);
    }
  }
  Serial.println("EEPROM write done");
}

void loadFromEEPROM() {
  int sc = EEPROM.read(addrStepCount);
  if (sc < 0 || sc > maxSteps) sc = 0;
  stepCount = sc;
  int addr = addrDataStart;
  for (int i = 0; i < stepCount; i++) {
    for (int j = 0; j < 5; j++) {
      recordedSteps[i][j] = EEPROM.read(addr++);
    }
  }
}
