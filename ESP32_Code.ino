#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>

// ---------------- Wi-Fi + ThingSpeak ----------------
const char* WIFI_SSID = "IOT";
const char* WIFI_PASS = "R0bot1c$IOT@MDX";
const char* TS_KEY    = "NAEQ4UAOFMNN8L6H";

// ---------------- Pins ----------------
const int LDR_PIN = 39;                  // VN pin
const int TRIG_PINS[3] = {25, 26, 27};
const int ECHO_PINS[3] = {32, 33, 34};   // through the 1k/2k dividers
const uint8_t MPU_ADDR = 0x68;           // scanner found 0x68

// ---------------- Tilt alarm settings ----------------
const float Y_LIMIT = 15.0;               // degrees of Y tilt before the alarm goes off
const unsigned long ALARM_HOLD_MS = 3000;  // keep alarm going 3s after box is level again
const unsigned long ALARM_RESEND_MS = 500;
const unsigned long SENSOR_INTERVAL_MS = 5000;   // status print
const unsigned long UPLOAD_INTERVAL_MS = 20000;

// ---------------- Hopper (LDR) settings ----------------
const bool LDR_INVERT = false;             // set true if MORE light gives a LOWER number
const int LDR_OPEN  = 400;                 // above this = hopper open
const int LDR_CLOSE = 300;                 // below this = hopper closed again
const unsigned long HOPPER_HOLD_MS = 1000;
const unsigned long HOPPER_RESEND_MS = 500;
const unsigned long HOPPER_CONFIRM_MS = 300;

// ---------------- Parcel detection (ultrasonics) ----------------
const float PKG_DIST_CM = 25.0;            // US2 AND US3 below this = parcel inside
const unsigned long ULTRA_INTERVAL_MS = 1000;
const int PKG_CONFIRM_READS = 2;           // same result this many times in a row
const unsigned long PKG_RESEND_MS = 2000;

float ax, ay, az, gx, gy, gz;
float baseTiltX = 0, baseTiltY = 0;
float gOffX = 0, gOffY = 0, gOffZ = 0;
bool mpuOK = false;
bool alarmOn = false;
unsigned long lastMove = 0;
unsigned long lastAlarmSend = 0;
unsigned long lastSensorRead = 0;
unsigned long lastUpload = 0;

bool hopperOpen = false;
unsigned long lastBright = 0;
unsigned long brightSince = 0;
unsigned long lastHopperSend = 0;

bool parcelInside = false;
int pkgChangeCount = 0;
unsigned long lastUltraRead = 0;
unsigned long lastPkgSend = 0;

int ldrValue = 0;
float dist[3] = {-1, -1, -1};

// ---------------- Wi-Fi ----------------
void printWiFiReason(int st) {
  if (st == 1)      Serial.println("-> Network not found (wrong name? out of range? 5GHz?)");
  else if (st == 4) Serial.println("-> Connection failed (usually WRONG PASSWORD)");
  else if (st == 5) Serial.println("-> Connection lost");
  else if (st == 6) Serial.println("-> Disconnected / refused by the network");
  else              Serial.println("-> Other problem, try a phone hotspot");
}

void connectWiFi() {
  WiFi.disconnect(true);
  delay(1000);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);

  Serial.print("ESP32 MAC address: ");
  Serial.println(WiFi.macAddress());

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to ");
  Serial.print(WIFI_SSID);
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500);
    Serial.print(".");
    tries++;
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected! IP: ");
    Serial.println(WiFi.localIP());
  } else {
    int st = WiFi.status();
    Serial.print("Wi-Fi FAILED, status code: ");
    Serial.println(st);
    printWiFiReason(st);
    Serial.println("Continuing without Wi-Fi (sensors still work).");
  }
}

// ---------------- MPU6050 (library-free) ----------------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuRead() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission() != 0) return false;   // full stop, no repeated start
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  int16_t rax = (Wire.read() << 8) | Wire.read();
  int16_t ray = (Wire.read() << 8) | Wire.read();
  int16_t raz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();   // skip temperature
  int16_t rgx = (Wire.read() << 8) | Wire.read();
  int16_t rgy = (Wire.read() << 8) | Wire.read();
  int16_t rgz = (Wire.read() << 8) | Wire.read();

  ax = rax / 16384.0;  ay = ray / 16384.0;  az = raz / 16384.0;
  gx = rgx / 131.0;    gy = rgy / 131.0;    gz = rgz / 131.0;
  return true;
}

void getTilt(float &tx, float &ty) {
  tx = atan2(ay, az) * 180 / PI;
  ty = atan2(-ax, sqrt(ay * ay + az * az)) * 180 / PI;
}

void calibrateMPU() {
  Serial.println("Calibrating... keep the box still");
  float sTX = 0, sTY = 0, sGX = 0, sGY = 0, sGZ = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    if (mpuRead()) {
      float tx, ty;
      getTilt(tx, ty);
      sTX += tx; sTY += ty; sGX += gx; sGY += gy; sGZ += gz;
      n++;
    }
    delay(5);
  }
  if (n == 0) {
    Serial.println("Calibration FAILED: no readings from the MPU6050.");
    mpuOK = false;
    return;
  }
  baseTiltX = sTX / n;  baseTiltY = sTY / n;
  gOffX = sGX / n;      gOffY = sGY / n;      gOffZ = sGZ / n;
  Serial.print("Calibration done (");
  Serial.print(n);
  Serial.println("/200 readings). Box ARMED.");
}

// ---------------- Ultrasonic ----------------
float readDistanceCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 15000);
  if (duration == 0) return -1;
  return duration * 0.0343 / 2;
}

bool closeEnough(float d) {
  return d > 0 && d < PKG_DIST_CM;   // -1 (no echo) counts as nothing there
}

// ---------------- ThingSpeak ----------------
void sendToThingSpeak(int ldr, float d1, float d2, float d3, bool moved, bool parcel) {
  if (WiFi.status() != WL_CONNECTED) {
    int st = WiFi.status();
    Serial.print("No Wi-Fi (status ");
    Serial.print(st);
    Serial.println("), reconnecting...");
    printWiFiReason(st);
    WiFi.reconnect();
    return;
  }

  String url = "https://api.thingspeak.com/update?api_key=" + String(TS_KEY) +
               "&field1=" + String(ldr) +
               "&field2=" + String(d1, 1) +
               "&field3=" + String(d2, 1) +
               "&field4=" + String(d3, 1) +
               "&field5=" + String(moved ? 1 : 0) +
               "&field6=" + String(parcel ? 1 : 0);

  HTTPClient http;
  http.begin(url);
  int code = http.GET();
  String body = http.getString();
  Serial.print("ThingSpeak response: ");
  Serial.print(code);
  Serial.print("  entry: ");
  Serial.println(body);
  http.end();
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial2.begin(9600, SERIAL_8N1, 16, 17);   // to the Uno (RX2=16, TX2=17)
  Serial2.println("ALARM_OFF");              // make sure the Uno starts quiet
  Serial2.println("HOPPER_OFF");
  Serial2.println("PKG_OUT");

  connectWiFi();

  for (int i = 0; i < 3; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }

  Wire.begin(21, 22);      // SDA, SCL
  Wire.setClock(100000);   // slower, more reliable I2C

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not found! Check wiring.");
    mpuOK = false;
  } else {
    mpuOK = true;
    mpuWrite(0x6B, 0x00);   // wake up
    delay(100);
    mpuWrite(0x1A, 0x04);   // filter
    mpuWrite(0x1B, 0x00);   // gyro +-250 deg/s
    mpuWrite(0x1C, 0x00);   // accel +-2g
    delay(1000);
    calibrateMPU();
  }
}

// ---------------- Loop ----------------
void loop() {
  unsigned long now = millis();

  // --- Y tilt check ---
  float tiltY = 0;
  bool tilted = false;
  if (mpuOK && mpuRead()) {
    float tx, ty;
    getTilt(tx, ty);
    tiltY = abs(ty - baseTiltY);
    tilted = (tiltY > Y_LIMIT);
  }

  if (tilted) {
    lastMove = now;
    if (!alarmOn) {
      alarmOn = true;
      Serial.println(">>> TILT ALARM! <<<");
      Serial2.println("ALARM_ON");
      lastAlarmSend = now;
    }
  }

  if (alarmOn && !tilted && (now - lastMove > ALARM_HOLD_MS)) {
    alarmOn = false;
    Serial.println("Box level again, alarm off");
    Serial2.println("ALARM_OFF");
    Serial2.println("ALARM_OFF");
  }

  if (alarmOn && (now - lastAlarmSend >= ALARM_RESEND_MS)) {
    Serial2.println("ALARM_ON");
    lastAlarmSend = now;
  }

  // --- Hopper check (averaged LDR, must stay bright to count) ---
  long ldrSum = 0;
  for (int i = 0; i < 10; i++) ldrSum += analogRead(LDR_PIN);
  ldrValue = ldrSum / 10;
  if (LDR_INVERT) ldrValue = 4095 - ldrValue;

  if (ldrValue > LDR_OPEN) {
    if (brightSince == 0) brightSince = now;
    lastBright = now;
    if (!hopperOpen && now - brightSince >= HOPPER_CONFIRM_MS) {
      hopperOpen = true;
      Serial.print(">>> HOPPER OPENED <<<  LDR = ");
      Serial.println(ldrValue);
      Serial2.println("HOPPER_ON");
      lastHopperSend = now;
    }
  } else {
    brightSince = 0;
  }

  if (hopperOpen && ldrValue < LDR_CLOSE && (now - lastBright > HOPPER_HOLD_MS)) {
    hopperOpen = false;
    Serial.println("Hopper closed");
    Serial2.println("HOPPER_OFF");
    Serial2.println("HOPPER_OFF");
  }

  if (hopperOpen && (now - lastHopperSend >= HOPPER_RESEND_MS)) {
    Serial2.println("HOPPER_ON");
    lastHopperSend = now;
  }

  // --- Ultrasonics + parcel detection (every second) ---
  if (now - lastUltraRead >= ULTRA_INTERVAL_MS) {
    lastUltraRead = now;
    for (int i = 0; i < 3; i++) {
      dist[i] = readDistanceCM(TRIG_PINS[i], ECHO_PINS[i]);
      delay(30);
    }

    bool seen = closeEnough(dist[1]) && closeEnough(dist[2]);   // US2 AND US3

    if (seen != parcelInside) {
      pkgChangeCount++;
      if (pkgChangeCount >= PKG_CONFIRM_READS) {
        parcelInside = seen;
        pkgChangeCount = 0;
        if (parcelInside) {
          Serial.println(">>> PARCEL DETECTED <<<");
          Serial2.println("PKG_IN");
        } else {
          Serial.println("Parcel removed / box empty");
          Serial2.println("PKG_OUT");
        }
        lastPkgSend = now;
      }
    } else {
      pkgChangeCount = 0;
    }
  }

  // Remind the Uno of the parcel state every 2 seconds
  if (now - lastPkgSend >= PKG_RESEND_MS) {
    Serial2.println(parcelInside ? "PKG_IN" : "PKG_OUT");
    lastPkgSend = now;
  }

  // --- Status print every 5 seconds ---
  if (now - lastSensorRead >= SENSOR_INTERVAL_MS) {
    lastSensorRead = now;

    Serial.print("LDR: ");
    Serial.print(ldrValue);
    Serial.print(hopperOpen ? " (OPEN)" : " (closed)");
    for (int i = 0; i < 3; i++) {
      Serial.print("   US");
      Serial.print(i + 1);
      Serial.print(": ");
      if (dist[i] < 0) Serial.print("--");
      else { Serial.print(dist[i], 1); Serial.print("cm"); }
    }
    Serial.print("   Parcel: ");
    Serial.print(parcelInside ? "YES" : "no");
    Serial.print("   TiltY: ");
    if (mpuOK) Serial.print(tiltY, 1);
    else Serial.print("MPU missing");
    Serial.print("   Alarm: ");
    Serial.print(alarmOn ? "ON" : "off");
    Serial.print("   WiFi: ");
    Serial.println(WiFi.status() == WL_CONNECTED ? "OK" : "down");
  }

  // --- Upload to ThingSpeak every 20 seconds ---
  if (now - lastUpload >= UPLOAD_INTERVAL_MS) {
    lastUpload = now;
    sendToThingSpeak(ldrValue, dist[0], dist[1], dist[2], alarmOn, parcelInside);
  }
}