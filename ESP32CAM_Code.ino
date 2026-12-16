// Smart parcel box camera
// 1st motion -> photo of the delivery driver
// 2nd motion -> photo of the parcel
// Photos are taken at once. Email and ThingSpeak run in the background.
// Board: "AI Thinker ESP32-CAM"
// Wiring: PIR OUT -> IO13, PIR VCC -> 5V, PIR GND -> GND

#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <base64.h>

// ====== FILL THESE IN ======
const char* WIFI_SSID = "wifi user";      // must be 2.4 GHz
const char* WIFI_PASS = "password";

// Gmail account that SENDS the photos
const String GMAIL_USER     = "Gmail";
const String GMAIL_APP_PASS = "16 pin";  // NOT your normal password
// Address that RECEIVES the photos (can be the same one)
const String EMAIL_TO       = "Gmail";

// ThingSpeak normal channel (free): used to log each photo
const String TS_WRITE_KEY = "YOUR_THINGSPEAK_WRITE_KEY";

// ThingSpeak IMAGE channel (needs a paid license). Leave "" to skip.
const String TS_IMAGE_CHANNEL_ID = "";
const String TS_IMAGE_KEY        = "";
// ===========================

const int PIR_PIN = 13;
const int FLASH_PIN = 4;
// Status blinks. 4 = the bright flash LED (works on every board).
// 33 = the tiny red LED on the back (some boards don't have one).
const int STATUS_LED_PIN = 4;
const bool STATUS_LED_ACTIVE_LOW = false;       // set true if you use pin 33
const unsigned long WARMUP_MS = 30000;          // PIR ignores motion while warming up
const bool TEST_ON_BOOT = true;                 // true = take one test photo and email it at start-up
                                                // (checks the camera and email without the PIR). Set false when done.
const bool USE_FLASH = false;                   // false = fastest and lowest power. Turn on once emails work
const unsigned long COOLDOWN_MS = 3000;         // minimum gap between photos
const unsigned long PARCEL_TIMEOUT_MS = 180000; // 3 min, then start again
const unsigned long TS_GAP_MS = 16000;          // free ThingSpeak: 15 s limit
const int EMAIL_TRIES = 3;

// Camera pins for the AI Thinker ESP32-CAM (do not change)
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

void blinkLed(int times, int ms) {
  for (int i = 0; i < times; i++) {
    digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_LOW ? LOW : HIGH);  delay(ms);
    digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_LOW ? HIGH : LOW);  delay(ms);
  }
}

// A photo waiting to be uploaded
struct Job {
  uint8_t* data;
  size_t len;
  int type;      // 1 = driver, 2 = parcel
  int number;    // delivery number
};

QueueHandle_t uploadQueue;

bool lastMotion = false;
unsigned long lastEvent = 0;
unsigned long driverTime = 0;
unsigned long lastLog = 0;
bool anyEvent = false;
bool anyLog = false;
int stage = 1;       // 1 = driver photo next, 2 = parcel photo next
int delivery = 1;

bool startCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000;   // slower clock, fewer overflows
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;    // 640x480
  config.jpeg_quality = 15;             // lower number = better quality

  if (psramFound()) {
    config.fb_count = 2;                     // camera keeps running
    config.grab_mode = CAMERA_GRAB_LATEST;   // always give the newest frame
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera failed: 0x%x\n", err);
    return false;
  }

  // Better in dim rooms: automatic exposure and gain, a little brighter
  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_aec2(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);
    sensor->set_gainceiling(sensor, GAINCEILING_8X);
    sensor->set_brightness(sensor, 1);
  }
  return true;
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.print("Connecting to Wi-Fi");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);              // steadier connection
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(" connected, signal " + String(WiFi.RSSI()) + " dBm");
  } else {
    // 1 = network not found (wrong name or 5 GHz), 4 = wrong password
    Serial.printf(" FAILED (status %d)\n", WiFi.status());
  }
}

// A good JPEG starts with FF D8, ends with FF D9 and is not tiny.
// Black photos compress to a few KB, garbled ones usually have no proper end.
bool photoLooksGood(camera_fb_t* fb) {
  if (!fb || fb->len < 6000) return false;
  if (fb->buf[0] != 0xFF || fb->buf[1] != 0xD8) return false;
  for (size_t i = fb->len - 1; i > fb->len - 16 && i > 1; i--) {
    if (fb->buf[i] == 0xD9 && fb->buf[i - 1] == 0xFF) return true;
  }
  return false;
}

camera_fb_t* takePhoto() {
  for (int attempt = 0; attempt < 3; attempt++) {
    // First try follows USE_FLASH. Retries always use the flash (dark scene).
    if (USE_FLASH || attempt > 0) {
      digitalWrite(FLASH_PIN, HIGH);
      if (attempt > 0) delay(150);
    }

    // Skip two frames: clears old pictures and lets exposure react
    for (int i = 0; i < 2; i++) {
      camera_fb_t* old = esp_camera_fb_get();
      if (old) esp_camera_fb_return(old);
    }
    camera_fb_t* fb = esp_camera_fb_get();
    digitalWrite(FLASH_PIN, LOW);

    if (photoLooksGood(fb)) return fb;

    Serial.printf("Bad photo (try %d, %u bytes), retaking\n",
                  attempt + 1, fb ? (unsigned)fb->len : 0u);
    if (fb) esp_camera_fb_return(fb);
  }
  // Still bad: send whatever the camera gives, so you at least get something
  return esp_camera_fb_get();
}

// Reads Gmail's reply and returns its 3-digit code (0 = no reply)
int smtpReply(WiFiClientSecure& client) {
  String line = "";
  unsigned long start = millis();
  while (millis() - start < 15000) {
    while (client.available()) {
      char c = client.read();
      if (c == '\n') {
        // The last line of a reply has a space after the code
        if (line.length() >= 4 && line.charAt(3) == ' ') {
          if (line.charAt(0) >= '4') Serial.println("Gmail: " + line);
          return line.substring(0, 3).toInt();
        }
        line = "";
      } else if (c != '\r') {
        line += c;
      }
    }
    if (!client.connected()) break;
    delay(10);
  }
  return 0;
}

bool smtpStep(WiFiClientSecure& client, const String& command,
              int expected, const char* name) {
  client.print(command + "\r\n");
  int code = smtpReply(client);
  if (code == expected) return true;
  Serial.printf("Email failed at %s (code %d)\n", name, code);
  return false;
}

bool writeText(WiFiClientSecure& client, const String& text) {
  return client.print(text) == text.length();
}

bool sendEmail(const uint8_t* data, size_t len, const String& subject, const String& fileName) {
  WiFiClientSecure client;
  // Encrypted, but does not verify the server's certificate.
  // Fine for a prototype; add a root certificate for real-world use.
  client.setInsecure();

  if (!client.connect("smtp.gmail.com", 465)) {
    Serial.println("Cannot reach Gmail");
    return false;
  }
  if (smtpReply(client) != 220) {
    Serial.println("Gmail did not greet us");
    return false;
  }

  String password = GMAIL_APP_PASS;
  password.replace(" ", "");   // Google shows it with spaces

  if (!smtpStep(client, "EHLO esp32cam", 250, "hello") ||
      !smtpStep(client, "AUTH LOGIN", 334, "login") ||
      !smtpStep(client, base64::encode(GMAIL_USER), 334, "email address") ||
      !smtpStep(client, base64::encode(password), 235, "app password") ||
      !smtpStep(client, "MAIL FROM:<" + GMAIL_USER + ">", 250, "sender") ||
      !smtpStep(client, "RCPT TO:<" + EMAIL_TO + ">", 250, "receiver") ||
      !smtpStep(client, "DATA", 354, "data")) {
    client.stop();
    return false;
  }

  String boundary = "ParcelBoxBoundary";
  String head =
      "From: Parcel Box <" + GMAIL_USER + ">\r\n"
      "To: <" + EMAIL_TO + ">\r\n"
      "Subject: " + subject + "\r\n"
      "MIME-Version: 1.0\r\n"
      "Content-Type: multipart/mixed; boundary=" + boundary + "\r\n\r\n"
      "--" + boundary + "\r\n"
      "Content-Type: text/plain; charset=UTF-8\r\n\r\n" +
      subject + ". Photo attached.\r\n"
      "--" + boundary + "\r\n"
      "Content-Type: image/jpeg; name=\"" + fileName + "\"\r\n"
      "Content-Disposition: attachment; filename=\"" + fileName + "\"\r\n"
      "Content-Transfer-Encoding: base64\r\n\r\n";

  bool ok = writeText(client, head);

  // Send the photo as text (base64), 76 characters per line
  String block = "";
  for (size_t i = 0; ok && i < len; i += 57) {
    size_t n = min((size_t)57, len - i);
    block += base64::encode(data + i, n) + "\r\n";
    if (block.length() >= 1000 || i + n >= len) {
      ok = writeText(client, block);
      block = "";
    }
  }

  if (ok) ok = writeText(client, "--" + boundary + "--\r\n");
  if (!ok) {
    Serial.println("Upload interrupted");
    client.stop();
    return false;
  }

  // A single dot on its own line ends the email
  ok = smtpStep(client, ".", 250, "sending");
  client.print("QUIT\r\n");
  client.stop();
  return ok;
}

// Uploads the photo to a ThingSpeak image channel (optional)
void sendImageToThingSpeak(const uint8_t* data, size_t len) {
  if (TS_IMAGE_CHANNEL_ID.length() == 0) return;

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://data.thingspeak.com/channels/" +
               TS_IMAGE_CHANNEL_ID + "/images";
  if (!http.begin(client, url)) {
    Serial.println("ThingSpeak image: cannot connect");
    return;
  }
  http.addHeader("Content-Type", "image/jpeg");
  http.addHeader("thingspeak-image-channel-api-key", TS_IMAGE_KEY);
  int code = http.POST((uint8_t*)data, len);
  Serial.printf("ThingSpeak image reply: %d (202 = accepted)\n", code);
  http.end();
}

// field1 = photo type (1 driver, 2 parcel)
// field2 = delivery number
// field3 = email sent (1 yes, 0 no)
void logToThingSpeak(int type, int number, bool sent) {
  if (anyLog && millis() - lastLog < TS_GAP_MS) {
    delay(TS_GAP_MS - (millis() - lastLog));
  }

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://api.thingspeak.com/update?api_key=" + TS_WRITE_KEY +
               "&field1=" + String(type) +
               "&field2=" + String(number) +
               "&field3=" + String(sent ? 1 : 0);
  if (!http.begin(client, url)) {
    Serial.println("ThingSpeak log: cannot connect");
    return;
  }
  int code = http.GET();
  String reply = (code == 200) ? http.getString() : "";
  http.end();
  lastLog = millis();
  anyLog = true;

  if (code == 200 && reply.toInt() > 0) {
    Serial.println("ThingSpeak logged, entry " + reply);
  } else {
    Serial.printf("ThingSpeak log failed (code %d)\n", code);
  }
}

// Runs in the background on the other core
void uploadTask(void* unused) {
  Job job;
  for (;;) {
    if (xQueueReceive(uploadQueue, &job, portMAX_DELAY) != pdTRUE) continue;

    bool isDriver = (job.type == 1);
    String subject = "Parcel box delivery " + String(job.number) +
                     (isDriver ? ": delivery driver" : ": parcel");
    String fileName = isDriver ? "driver.jpg" : "parcel.jpg";

    bool sent = false;
    for (int attempt = 1; attempt <= EMAIL_TRIES && !sent; attempt++) {
      connectWiFi();
      sent = WiFi.status() == WL_CONNECTED && sendEmail(job.data, job.len, subject, fileName);
      if (!sent) delay(3000);
    }
    Serial.println(sent ? "Email: sent" : "Email: NOT sent");
    blinkLed(sent ? 2 : 6, sent ? 150 : 60);   // 2 slow = sent, 6 fast = failed

    if (WiFi.status() == WL_CONNECTED) {
      sendImageToThingSpeak(job.data, job.len);
      logToThingSpeak(job.type, job.number, sent);
    }
    free(job.data);
  }
}

void handleMotion() {
  camera_fb_t* fb = takePhoto();      // photo first, everything else after
  if (!fb) {
    Serial.println("Photo capture failed");
    return;
  }

  // Copy the photo so the camera is free again straight away
  Job job;
  job.len = fb->len;
  job.type = stage;
  job.number = delivery;
  job.data = (uint8_t*)(psramFound() ? ps_malloc(fb->len) : malloc(fb->len));
  if (job.data) memcpy(job.data, fb->buf, fb->len);
  esp_camera_fb_return(fb);

  if (!job.data) {
    Serial.println("Out of memory, photo dropped");
    return;
  }
  if (xQueueSend(uploadQueue, &job, 0) != pdTRUE) {
    Serial.println("Upload queue full, photo dropped");
    free(job.data);
    return;
  }
  Serial.println(stage == 1 ? "Driver photo taken" : "Parcel photo taken");
  blinkLed(1, 80);                    // 1 short blink = photo taken

  if (stage == 1) {
    stage = 2;
    driverTime = millis();
  } else {
    stage = 1;
    delivery++;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  // 1 = normal power-on, 15 = BROWNOUT (power too weak), 3/4 = software restart
  Serial.printf("Start-up reason: %d\n", (int)esp_reset_reason());
  pinMode(PIR_PIN, INPUT_PULLDOWN);
  pinMode(FLASH_PIN, OUTPUT);
  digitalWrite(FLASH_PIN, LOW);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_LOW ? HIGH : LOW);   // off

  blinkLed(1, 150);                   // 1 blink = board started
  delay(700);

  if (!startCamera()) {
    Serial.println("Check the camera ribbon cable. Restarting in 5 s...");
    blinkLed(15, 60);                 // 15 fast blinks = CAMERA FAILED
    delay(3000);
    ESP.restart();
  }
  blinkLed(2, 150);                   // 2 blinks = camera OK
  delay(700);

  connectWiFi();
  if (WiFi.status() == WL_CONNECTED) {
    blinkLed(3, 150);                 // 3 blinks = Wi-Fi OK
  } else {
    blinkLed(8, 60);                  // 8 fast blinks = Wi-Fi FAILED (will retry later)
  }
  delay(700);

  uploadQueue = xQueueCreate(4, sizeof(Job));
  xTaskCreatePinnedToCore(uploadTask, "upload", 16384, NULL, 1, NULL, 0);

  Serial.println("PIR warming up...");
  delay(WARMUP_MS);                   // only happens once, at power-on
  Serial.println("Smart camera ready");
  if (TEST_ON_BOOT) {
    Serial.println("Test photo...");
    handleMotion();
    stage = 1;                        // the test does not count as a delivery
  }
  digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_LOW ? LOW : HIGH);   // light stays ON for 2 s = READY
  delay(2000);
  digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_LOW ? HIGH : LOW);
}

void loop() {
  if (stage == 2 && millis() - driverTime >= PARCEL_TIMEOUT_MS) {
    Serial.println("No parcel photo in time. Starting again.");
    stage = 1;
    delivery++;
  }

  bool motion = digitalRead(PIR_PIN) == HIGH;
  bool newMotion = motion && !lastMotion;
  lastMotion = motion;

  if (newMotion && (!anyEvent || millis() - lastEvent >= COOLDOWN_MS)) {
    handleMotion();
    anyEvent = true;
    lastEvent = millis();
  }
  delay(10);
}

