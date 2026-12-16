Arduino code:

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <Servo.h>

// Set to true if using a Common Anode RGB LED (wired to 5V)
const bool COMMON_ANODE = false;

// --- Pin Definitions ---
// D0/D1 = serial link to the ESP32
const int PIN_RED      = 10;
const int PIN_GREEN    = 11;
const int PIN_BLUE     = A0;
const int PIN_BUZZER   = A1;
const int PIN_SERVO_1  = 12;
const int PIN_SERVO_2  = 13;

// --- Servo Lock Angles ---
const int LOCK_ANGLE_1   = 0;
const int UNLOCK_ANGLE_1 = 90;
const int LOCK_ANGLE_2   = 0;
const int UNLOCK_ANGLE_2 = 135;

// Delay between moving lockServo and secondServo (ms)
const unsigned long SERVO_STEP_DELAY_MS = 1000;

// --- 4x4 Keypad Setup ---
const byte ROWS = 4;
const byte COLS = 4;
char keys[ROWS][COLS] = {
  {'D', '#', '0', '*'},
  {'C', '9', '8', '7'},
  {'B', '6', '5', '4'},
  {'A', '3', '2', '1'}
};
byte rowPins[ROWS] = {6, 7, 8, 9};
byte colPins[COLS] = {2, 3, 4, 5};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// --- LCD Setup ---
LiquidCrystal_I2C lcd(0x27, 16, 2);

// --- Door Lock Servos ---
Servo lockServo;
Servo secondServo;

// --- Code, Attempts & Lock State ---
const String SECRET_CODE = "2000";
const byte CODE_LENGTH = 4;
const byte MAX_ATTEMPTS = 3;
const unsigned long LOCKOUT_MS = 30000;  // 30-second cooldown after 3 wrong tries

String enteredCode = "";
bool isUnlocked = false;
byte failedAttempts = 0;
bool isLockedOut = false;
unsigned long lockoutStart = 0;
unsigned long lastCountdownUpdate = 0;

// --- Commands from the ESP32 ---
const unsigned long MSG_TIMEOUT_MS = 5000;     // stop if ESP32 goes quiet

// Tilt alarm (red flash + buzzer)
const unsigned long FLASH_MS = 250;
bool alarmActive = false;
bool alarmFlashOn = false;
unsigned long lastFlash = 0;
unsigned long lastAlarmMsg = 0;

// Hopper (yellow flash, max 20 seconds)
const unsigned long HOPPER_FLASH_MS = 400;
const unsigned long HOPPER_MAX_MS = 20000;     // stop flashing after 20s
bool hopperActive = false;      // flashing right now
bool hopperTimedOut = false;    // flashed 20s, waiting for hopper to close
bool hopperFlashOn = false;
unsigned long hopperStart = 0;
unsigned long lastHopperFlash = 0;
unsigned long lastHopperMsg = 0;

char rxBuf[24];
byte rxLen = 0;

void setRGB(bool redOn, bool greenOn, bool blueOn) {
  int rVal = redOn   ? (COMMON_ANODE ? LOW : HIGH) : (COMMON_ANODE ? HIGH : LOW);
  int gVal = greenOn ? (COMMON_ANODE ? LOW : HIGH) : (COMMON_ANODE ? HIGH : LOW);
  int bVal = blueOn  ? (COMMON_ANODE ? LOW : HIGH) : (COMMON_ANODE ? HIGH : LOW);
  digitalWrite(PIN_RED, rVal);
  digitalWrite(PIN_GREEN, gVal);
  digitalWrite(PIN_BLUE, bVal);
}

// Put the RGB back to its normal colour without touching the LCD
void restoreRGB() {
  if (alarmActive) return;
  if (isLockedOut) setRGB(true, false, false);   // red during lockout
  else if (isUnlocked) setRGB(false, true, false); // green
  else setRGB(false, false, true);               // blue
}

void setServosLocked() {
  lockServo.write(LOCK_ANGLE_1);
  delay(SERVO_STEP_DELAY_MS);
  secondServo.write(LOCK_ANGLE_2);
}

void setServosUnlocked() {
  lockServo.write(UNLOCK_ANGLE_1);
  delay(SERVO_STEP_DELAY_MS);
  secondServo.write(UNLOCK_ANGLE_2);
}

void setIdleState() {
  enteredCode = "";
  isUnlocked = false;
  isLockedOut = false;
  setServosLocked();
  setRGB(false, false, true);  // Blue when locked & idle
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Locked - Enter:");
  lcd.setCursor(0, 1);
  lcd.print("Code: ");
}

void showLockoutScreen(unsigned long remainingSec) {
  setRGB(true, false, false);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("3 Wrong Tries!");
  lcd.setCursor(0, 1);
  lcd.print("Wait ");
  lcd.print(remainingSec);
  lcd.print("s        ");
}

void showUnlockedScreen() {
  setRGB(false, true, false);  // Green while unlocked
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Unlocked!");
  lcd.setCursor(0, 1);
  lcd.print("Press D to Lock");
}

void restoreNormalScreen() {
  noTone(PIN_BUZZER);
  if (isLockedOut) {
    unsigned long elapsed = millis() - lockoutStart;
    unsigned long rem = (elapsed < LOCKOUT_MS) ? ((LOCKOUT_MS - elapsed + 999) / 1000) : 0;
    showLockoutScreen(rem);
    lastCountdownUpdate = millis();
  } else if (isUnlocked) {
    showUnlockedScreen();
  } else {
    setIdleState();
  }
}

void keyBeep() {
  tone(PIN_BUZZER, 1200, 70);
  delay(80);
  noTone(PIN_BUZZER);
}

void handleSuccess() {
  isUnlocked = true;
  failedAttempts = 0;
  isLockedOut = false;
  enteredCode = "";
  showUnlockedScreen();
  tone(PIN_BUZZER, 1500, 250);
  setServosUnlocked();
  noTone(PIN_BUZZER);
}

void handleLockCommand() {
  failedAttempts = 0;
  isLockedOut = false;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Locking...");
  tone(PIN_BUZZER, 900, 150);
  setServosLocked();
  noTone(PIN_BUZZER);
  setIdleState();
}

void handleFailure() {
  failedAttempts++;
  enteredCode = "";
  setRGB(true, false, false);
  setServosLocked();
  lcd.clear();

  if (failedAttempts >= MAX_ATTEMPTS) {
    isLockedOut = true;
    lockoutStart = millis();
    lastCountdownUpdate = millis();
    unsigned long remSec = (LOCKOUT_MS + 999) / 1000;
    lcd.setCursor(0, 0);
    lcd.print("3 Wrong Tries!");
    lcd.setCursor(0, 1);
    lcd.print("Wait ");
    lcd.print(remSec);
    lcd.print("s");

    for (int i = 0; i < 3; i++) {
      tone(PIN_BUZZER, 350);
      delay(220);
      noTone(PIN_BUZZER);
      delay(150);
    }
    return;
  }

  byte triesLeft = MAX_ATTEMPTS - failedAttempts;
  lcd.setCursor(0, 0);
  lcd.print("Wrong Code!");
  lcd.setCursor(0, 1);
  lcd.print(triesLeft);
  lcd.print(triesLeft == 1 ? " try left" : " tries left");

  for (int i = 0; i < 2; i++) {
    tone(PIN_BUZZER, 400);
    delay(250);
    noTone(PIN_BUZZER);
    delay(250);
  }
  delay(600);
  setIdleState();
}

void updateLockout() {
  unsigned long elapsed = millis() - lockoutStart;
  if (elapsed >= LOCKOUT_MS) {
    failedAttempts = 0;
    isLockedOut = false;
    tone(PIN_BUZZER, 1100, 120);
    setIdleState();
    return;
  }

  if (millis() - lastCountdownUpdate >= 1000) {
    lastCountdownUpdate = millis();
    unsigned long remSec = (LOCKOUT_MS - elapsed + 999) / 1000;
    if (!alarmActive && !hopperActive) {
      showLockoutScreen(remSec);
    }
  }
}

// ---------------- Hopper (yellow flash, 20s max) ----------------
void startHopper() {
  hopperActive = true;
  hopperTimedOut = false;
  hopperStart = millis();
  lastHopperMsg = millis();
  hopperFlashOn = false;
  lastHopperFlash = 0;
  if (!alarmActive) tone(PIN_BUZZER, 1000, 120);   // one short beep
}

void endHopperFlash() {          // stop flashing, put the normal colour back
  hopperActive = false;
  if (!alarmActive) restoreRGB();
}

void updateHopper() {
  // ESP32 went quiet: treat hopper as closed
  if (millis() - lastHopperMsg > MSG_TIMEOUT_MS) {
    hopperTimedOut = false;
    endHopperFlash();
    return;
  }
  // Flashed for 20 seconds: stop until the hopper closes and opens again
  if (millis() - hopperStart >= HOPPER_MAX_MS) {
    hopperTimedOut = true;
    endHopperFlash();
    return;
  }
  if (millis() - lastHopperFlash >= HOPPER_FLASH_MS) {
    lastHopperFlash = millis();
    hopperFlashOn = !hopperFlashOn;
    if (hopperFlashOn) setRGB(true, true, false);   // red + green = yellow
    else setRGB(false, false, false);
  }
}

// ---------------- Tilt alarm (red flash + buzzer) ----------------
void startAlarm() {
  alarmActive = true;
  alarmFlashOn = false;
  lastFlash = 0;
  lastAlarmMsg = millis();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("!! TAMPER !!");
  lcd.setCursor(0, 1);
  lcd.print("Box was tilted");
}

void stopAlarm() {
  alarmActive = false;
  restoreNormalScreen();   // hopper flash resumes by itself if still active
}

void updateAlarm() {
  if (millis() - lastAlarmMsg > MSG_TIMEOUT_MS) {
    stopAlarm();
    return;
  }
  if (millis() - lastFlash >= FLASH_MS) {
    lastFlash = millis();
    alarmFlashOn = !alarmFlashOn;
    if (alarmFlashOn) {
      setRGB(true, false, false);
      tone(PIN_BUZZER, 2000);
    } else {
      setRGB(false, false, false);
      noTone(PIN_BUZZER);
    }
  }
}

// ---------------- Serial commands ----------------
void handleCommand(const char* cmd) {
  if (strcmp(cmd, "ALARM_ON") == 0) {
    if (!alarmActive) startAlarm();
    lastAlarmMsg = millis();
  } else if (strcmp(cmd, "ALARM_OFF") == 0) {
    if (alarmActive) stopAlarm();
  } else if (strcmp(cmd, "HOPPER_ON") == 0) {
    if (!hopperActive && !hopperTimedOut) startHopper();
    lastHopperMsg = millis();
  } else if (strcmp(cmd, "HOPPER_OFF") == 0) {
    hopperTimedOut = false;        // hopper closed: ready for the next delivery
    if (hopperActive) endHopperFlash();
  }
}

void readESP32() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (rxLen > 0 && rxBuf[rxLen - 1] == '\r') rxLen--;
      rxBuf[rxLen] = '\0';
      handleCommand(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

// ---------------- Setup & Loop ----------------
void setup() {
  Serial.begin(9600);   // serial link to the ESP32 on D0/D1

  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_GREEN, OUTPUT);
  pinMode(PIN_BLUE, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  lockServo.attach(PIN_SERVO_1);
  secondServo.attach(PIN_SERVO_2);

  lcd.init();
  lcd.backlight();

  setIdleState();
}

void loop() {
  readESP32();

  // Priority: tamper alarm, then hopper flash, then lockout/keypad
  if (alarmActive) {
    updateAlarm();
    return;
  }
  if (hopperActive) {
    updateHopper();
    return;
  }
  if (isLockedOut) {
    updateLockout();
    return;
  }

  char key = keypad.getKey();
  if (key) {
    keyBeep();

    if (key == 'D') {
      handleLockCommand();
      return;
    }

    if (isUnlocked) return;

    if (key == '*') {
      enteredCode = "";
      lcd.setCursor(0, 1);
      lcd.print("Code:           ");
      return;
    }

    if (enteredCode.length() < CODE_LENGTH) {
      enteredCode += key;
      lcd.setCursor(6 + enteredCode.length() - 1, 1);
      lcd.print('*');
    }

    if (enteredCode.length() == CODE_LENGTH) {
      delay(200);
      if (enteredCode == SECRET_CODE) {
        handleSuccess();
      } else {
        handleFailure();
      }
    }
  }
}