
/*
  LANDSLIDE EARLY WARNING SYSTEM
  ESP32 DevKit V1

  Sensors:
  1. Soil moisture sensor
  2. Rain sensor
  3. DHT11
  4. MPU6050 / MPU6500-compatible module

  MPU communication:
  Direct I2C register communication.
  No Adafruit MPU6050 initialization required.
*/

#include <WiFi.h>
#include <HTTPClient.h>
#include <DHT.h>
#include <Wire.h>
#include <math.h>

// =====================================================
// 1. WIFI AND BACKEND SETTINGS
// =====================================================

const char* WIFI_SSID = "Airtel_uday_3251";
const char* WIFI_PASSWORD = "Air@31194";

const char* SERVER_URL ="http://192.168.1.4:5000/api/sensor-data";

const char* DEVICE_ID = "node-1";
const char* API_KEY = "21db3e10a8bd7459cb76e35855882dc5";

// =====================================================
// 2. PIN CONFIGURATION
// =====================================================

#define SOIL_PIN 34
#define RAIN_PIN 35
#define DHT_PIN 4

#define MPU_SDA 21
#define MPU_SCL 22

#define MPU_ADDR 0x68

#define BUZZER_PIN 25
#define LED_GREEN 26
#define LED_YELLOW 27
#define LED_RED 14

// =====================================================
// 3. SYSTEM CONFIGURATION
// =====================================================

#define DHT_TYPE DHT11

const float TILT_OFFSET_MS2 = 0.0;

const float LOCAL_TILT_LIMIT_DEG = 10.0;
const float LOCAL_VIBRATION_LIMIT = 3.0;

const bool BUZZER_ACTIVE_HIGH = true;
const bool USE_STATUS_LEDS = true;

const unsigned long READ_INTERVAL_MS = 2000;
const unsigned long SEND_INTERVAL_MS = 5000;
const unsigned long WIFI_RETRY_MS = 10000;
const unsigned long LINK_TIMEOUT_MS = 30000;

const int MAX_RETRIES = 3;

// MPU configuration:
// Accelerometer: +/- 4g
// Gyroscope: +/- 1000 degrees/second

const float ACCEL_SCALE = 8192.0;
const float GYRO_SCALE = 32.8;

const float GRAVITY = 9.80665;
const float DEG_TO_RAD_VALUE = 0.01745329252;

const char* RISK_NAMES[4] = {
  "LOW",
  "MODERATE",
  "HIGH",
  "CRITICAL"
};

// =====================================================
// 4. SENSOR OBJECTS
// =====================================================

DHT dht(DHT_PIN, DHT_TYPE);

bool mpuOk = false;

uint8_t mpuIdentity = 0;

// =====================================================
// 5. SENSOR DATA STRUCTURE
// =====================================================

struct Snapshot {

  int soilRaw;
  int rainRaw;

  float temperature;
  float humidity;

  float ax;
  float ay;
  float az;

  float gx;
  float gy;
  float gz;

  float tiltDeg;
  float vibration;

  bool valid;
};

Snapshot latest = {
  0, 0,
  0, 0,
  0, 0, 0,
  0, 0, 0,
  0, 0,
  false
};

// =====================================================
// 6. GLOBAL VARIABLES
// =====================================================

float lastGoodTemp = 0;
float lastGoodHum = 0;

bool haveDht = false;

int currentRisk = -1;
int consecutiveFailures = 0;

unsigned long lastReadMs = 0;
unsigned long lastSendMs = 0;
unsigned long lastWifiTry = 0;
unsigned long lastSuccessMs = 0;
unsigned long lastLocalBeep = 0;
bool localFailsafeActive = false;
bool buzzerOutputState = false;
int lastBuzzerMode = -1;

// =====================================================
// 7. FUNCTION DECLARATIONS
// =====================================================

void buzzerSet(bool on);
void beep(int times, int onMs, int offMs);
void updateBuzzer();

int readAnalogAvg(int pin);

void connectWiFiBlocking();
void maintainWiFi();

bool mpuWriteRegister(uint8_t reg, uint8_t value);
bool mpuReadRegister(uint8_t reg, uint8_t &value);
bool mpuReadRegisters(uint8_t reg, uint8_t count, uint8_t* buffer);

bool initMPU();
bool readMPU(float &ax, float &ay, float &az,
             float &gx, float &gy, float &gz);

void readSensors();
void localFailsafe();

int parseRiskIndex(const String& body);
void applyRisk(int idx);

void sendReading();
void updateLeds();

// =====================================================
// 8. BUZZER
// =====================================================

void buzzerSet(bool on) {

  digitalWrite(
    BUZZER_PIN,
    (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW
  );
}

void beep(int times, int onMs, int offMs) {

  for (int i = 0; i < times; i++) {

    buzzerSet(true);
    delay(onMs);

    buzzerSet(false);

    if (i < times - 1) {
      delay(offMs);
    }
  }
}

// Repeating, non-blocking buzzer alerts.
// LOW/MODERATE = OFF; HIGH = intermittent; CRITICAL = rapid.
void updateBuzzer() {

  int buzzerMode = 0;  // 0=OFF, 1=HIGH, 2=CRITICAL

  if (localFailsafeActive || currentRisk == 3) {
    buzzerMode = 2;
  } else if (currentRisk == 2) {
    buzzerMode = 1;
  }

  unsigned long now = millis();
  bool shouldBeOn = false;

  if (buzzerMode == 1) {
    // HIGH: 250 ms ON, 500 ms OFF
    shouldBeOn = (now % 750UL) < 250UL;
  } else if (buzzerMode == 2) {
    // CRITICAL: 150 ms ON, 150 ms OFF
    shouldBeOn = (now % 300UL) < 150UL;
  }

  if (shouldBeOn != buzzerOutputState) {
    buzzerOutputState = shouldBeOn;
    buzzerSet(shouldBeOn);
  }

  if (buzzerMode != lastBuzzerMode) {
    lastBuzzerMode = buzzerMode;
    Serial.print("BUZZER MODE: ");
    if (buzzerMode == 0) Serial.println("OFF");
    else if (buzzerMode == 1) Serial.println("HIGH - intermittent beep");
    else Serial.println("CRITICAL - rapid beep");
  }
}

// =====================================================
// 9. ANALOG SENSOR READING
// =====================================================

int readAnalogAvg(int pin) {

  long sum = 0;

  for (int i = 0; i < 16; i++) {

    sum += analogRead(pin);
    delay(2);
  }

  return (int)(sum / 16);
}

// =====================================================
// 10. MPU I2C REGISTER WRITE
// =====================================================

bool mpuWriteRegister(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(value);

  uint8_t error = Wire.endTransmission();

  return (error == 0);
}

// =====================================================
// 11. MPU I2C REGISTER READ
// =====================================================

bool mpuReadRegister(uint8_t reg, uint8_t &value) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);

  uint8_t error = Wire.endTransmission(false);

  if (error != 0) {
    return false;
  }

  uint8_t count = Wire.requestFrom(
    (uint8_t)MPU_ADDR,
    (uint8_t)1
  );

  if (count != 1 || !Wire.available()) {
    return false;
  }

  value = Wire.read();

  return true;
}

// =====================================================
// 12. MPU MULTIPLE REGISTER READ
// =====================================================

bool mpuReadRegisters(
  uint8_t reg,
  uint8_t count,
  uint8_t* buffer
) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);

  uint8_t error = Wire.endTransmission(false);

  if (error != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(
    (uint8_t)MPU_ADDR,
    count
  );

  if (received != count) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }

  for (uint8_t i = 0; i < count; i++) {

    if (!Wire.available()) {
      return false;
    }

    buffer[i] = Wire.read();
  }

  return true;
}

// =====================================================
// 13. MPU INITIALIZATION
// =====================================================

bool initMPU() {

  Serial.println();
  Serial.println("================================");
  Serial.println("Initializing MPU sensor...");
  Serial.println("================================");

  // Check I2C address

  Wire.beginTransmission(MPU_ADDR);

  uint8_t error = Wire.endTransmission();

  if (error != 0) {

    Serial.println(
      "MPU: No I2C response at address 0x68."
    );

    return false;
  }

  Serial.println(
    "MPU: I2C address 0x68 acknowledged."
  );

  // Read WHO_AM_I register (0x75)

  if (!mpuReadRegister(0x75, mpuIdentity)) {

    Serial.println(
      "MPU: WHO_AM_I register read failed."
    );

    return false;
  }

  Serial.print("MPU WHO_AM_I = 0x");
  Serial.println(mpuIdentity, HEX);

  // Accept the MPU6050 and MPU6500 identities.
  // Both use compatible core accelerometer/gyro registers.

  if (mpuIdentity == 0x68) {

    Serial.println(
      "MPU6050 identity detected."
    );

  } else if (mpuIdentity == 0x70) {

    Serial.println(
      "MPU6500-compatible identity detected."
    );

  } else {

    Serial.println(
      "Unsupported MPU identity. Initialization stopped."
    );

    return false;
  }

  // Wake up sensor
  // PWR_MGMT_1 = 0x6B
  // 0x01 selects PLL clock source

  if (!mpuWriteRegister(0x6B, 0x01)) {

    Serial.println("MPU wake-up failed.");

    return false;
  }

  delay(100);

  // Reset signal paths / disable standby
  // CONFIG = 0x1A
  // DLPF configuration = 3

  if (!mpuWriteRegister(0x1A, 0x03)) {

    Serial.println("MPU filter configuration failed.");

    return false;
  }

  // Sample rate divider
  // 1 kHz / (1 + 4) = 200 Hz

  if (!mpuWriteRegister(0x19, 0x04)) {

    Serial.println("MPU sample-rate configuration failed.");

    return false;
  }

  // Gyroscope configuration
  // GYRO_CONFIG = 0x1B
  // 0x10 = +/- 1000 degrees/second

  if (!mpuWriteRegister(0x1B, 0x10)) {

    Serial.println("MPU gyro configuration failed.");

    return false;
  }

  // Accelerometer configuration
  // ACCEL_CONFIG = 0x1C
  // 0x08 = +/- 4g

  if (!mpuWriteRegister(0x1C, 0x08)) {

    Serial.println("MPU accelerometer configuration failed.");

    return false;
  }

  delay(100);

  Serial.println(
    "MPU initialized using direct I2C register communication."
  );

  Serial.println(
    "Accelerometer range: +/- 4g"
  );

  Serial.println(
    "Gyroscope range: +/- 1000 dps"
  );

  Serial.println(
    "MPU initialization successful!"
  );

  Serial.println();

  return true;
}

// =====================================================
// 14. READ ACCELEROMETER AND GYROSCOPE
// =====================================================

bool readMPU(
  float &ax,
  float &ay,
  float &az,
  float &gx,
  float &gy,
  float &gz
) {

  uint8_t data[14];

  // ACCEL_XOUT_H starts at register 0x3B.
  // Read accelerometer, temperature and gyroscope.

  if (!mpuReadRegisters(0x3B, 14, data)) {

    Serial.println(
      "MPU: Sensor data read failed."
    );

    return false;
  }

  // Convert high and low bytes into signed 16-bit values.

  int16_t rawAx =
    (int16_t)((data[0] << 8) | data[1]);

  int16_t rawAy =
    (int16_t)((data[2] << 8) | data[3]);

  int16_t rawAz =
    (int16_t)((data[4] << 8) | data[5]);

  int16_t rawGx =
    (int16_t)((data[8] << 8) | data[9]);

  int16_t rawGy =
    (int16_t)((data[10] << 8) | data[11]);

  int16_t rawGz =
    (int16_t)((data[12] << 8) | data[13]);

  // Accelerometer conversion to m/s2.

  ax = ((float)rawAx / ACCEL_SCALE) * GRAVITY;

  ay = ((float)rawAy / ACCEL_SCALE) * GRAVITY;

  az = ((float)rawAz / ACCEL_SCALE) * GRAVITY;

  // Gyroscope conversion to rad/s.

  gx =
    ((float)rawGx / GYRO_SCALE) * DEG_TO_RAD_VALUE;

  gy =
    ((float)rawGy / GYRO_SCALE) * DEG_TO_RAD_VALUE;

  gz =
    ((float)rawGz / GYRO_SCALE) * DEG_TO_RAD_VALUE;

  return true;
}

// =====================================================
// 15. WIFI CONNECTION
// =====================================================

void connectWiFiBlocking() {

  Serial.print("Connecting to Wi-Fi");

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int tries = 0;

  while (
    WiFi.status() != WL_CONNECTED &&
    tries < 40
  ) {

    delay(500);

    Serial.print(".");

    tries++;
  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println();

    Serial.println("Wi-Fi connected!");

    Serial.print("ESP32 IP: ");

    Serial.println(WiFi.localIP());

  } else {

    Serial.println();

    Serial.println(
      "Wi-Fi not connected. Retrying in background."
    );
  }
}

void maintainWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (millis() - lastWifiTry < WIFI_RETRY_MS) {
    return;
  }

  lastWifiTry = millis();

  Serial.println("Wi-Fi disconnected. Reconnecting...");

  WiFi.disconnect();

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// =====================================================
// 16. READ ALL SENSORS
// =====================================================

void readSensors() {

  // Retry MPU initialization when necessary.

  if (!mpuOk) {

    Serial.println("MPU retry...");

    mpuOk = initMPU();

    if (!mpuOk) {

      Serial.println(
        "MPU unavailable. Waiting for next retry."
      );

      latest.valid = false;

      return;
    }
  }

  // Read soil and rain sensors.

  int soil = readAnalogAvg(SOIL_PIN);

  int rain = readAnalogAvg(RAIN_PIN);

  // Read DHT11.

  float temperature = dht.readTemperature();

  float humidity = dht.readHumidity();

  if (isnan(temperature) || isnan(humidity)) {

    Serial.println("DHT11 reading failed.");

    if (!haveDht) {

      latest.valid = false;

      return;
    }

    temperature = lastGoodTemp;

    humidity = lastGoodHum;

  } else {

    lastGoodTemp = temperature;

    lastGoodHum = humidity;

    haveDht = true;
  }

  // Read MPU data.

  float ax, ay, az;

  float gx, gy, gz;

  if (!readMPU(ax, ay, az, gx, gy, gz)) {

    Serial.println(
      "MPU data unavailable. Skipping this cycle."
    );

    mpuOk = false;

    latest.valid = false;

    return;
  }

  // Calculate tilt using accelerometer X-axis.

  float tiltDeg = fabs(
    atan2(
      ax - TILT_OFFSET_MS2,
      9.81
    ) * 57.2957795
  );

  // Gyroscope magnitude in rad/s.

  float vibration = sqrt(
    gx * gx +
    gy * gy +
    gz * gz
  );

  // Store readings.

  latest.soilRaw = soil;

  latest.rainRaw = rain;

  latest.temperature = temperature;

  latest.humidity = humidity;

  latest.ax = ax;

  latest.ay = ay;

  latest.az = az;

  latest.gx = gx;

  latest.gy = gy;

  latest.gz = gz;

  latest.tiltDeg = tiltDeg;

  latest.vibration = vibration;

  latest.valid = true;

  // Serial output.

  Serial.println();
  Serial.println("========== SENSOR READINGS ==========");

  Serial.printf("Soil raw       : %d\n", soil);

  Serial.printf("Rain raw       : %d\n", rain);

  Serial.printf("Temperature    : %.2f C\n", temperature);

  Serial.printf("Humidity       : %.2f %%\n", humidity);

  Serial.printf(
    "Accelerometer  : X=%.3f Y=%.3f Z=%.3f m/s2\n",
    ax, ay, az
  );

  Serial.printf(
    "Gyroscope      : X=%.3f Y=%.3f Z=%.3f rad/s\n",
    gx, gy, gz
  );

  Serial.printf("Tilt angle     : %.2f degrees\n", tiltDeg);

  Serial.printf("Vibration      : %.3f rad/s\n", vibration);

  Serial.println("=====================================");
}

// =====================================================
// 17. LOCAL SAFETY ALERT
// =====================================================

void localFailsafe() {

  if (!latest.valid) {
    localFailsafeActive = false;
    return;
  }

  localFailsafeActive =
    latest.tiltDeg > LOCAL_TILT_LIMIT_DEG ||
    latest.vibration > LOCAL_VIBRATION_LIMIT;

  if (localFailsafeActive) {
    Serial.println("WARNING: LOCAL SAFETY LIMIT EXCEEDED! Rapid buzzer alert active.");
  }
}

// 18. PARSE BACKEND RISK
// =====================================================

int parseRiskIndex(const String& body) {

  int k = body.indexOf("\"risk_class\"");

  if (k < 0) return -1;

  int colon = body.indexOf(':', k);

  if (colon < 0) return -1;

  int q1 = body.indexOf('"', colon + 1);

  if (q1 < 0) return -1;

  int q2 = body.indexOf('"', q1 + 1);

  if (q2 < 0) return -1;

  String name = body.substring(q1 + 1, q2);

  for (int i = 0; i < 4; i++) {

    if (name == RISK_NAMES[i]) {
      return i;
    }
  }

  return -1;
}

// =====================================================
// 19. APPLY RISK ALERT
// =====================================================

void applyRisk(int idx) {

  if (idx < 0 || idx > 3) {
    Serial.println("Invalid backend risk index. Keeping previous LED state.");
    return;
  }

  currentRisk = idx;

  Serial.print("Risk accepted by ESP32: ");
  Serial.print(RISK_NAMES[currentRisk]);
  Serial.print(" (index ");
  Serial.print(currentRisk);
  Serial.println(")");

  // Repeating buzzer patterns are handled continuously by updateBuzzer().
}

// =====================================================
// 20. SEND SENSOR DATA TO FLASK
// =====================================================

void sendReading() {

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println(
      "Cannot send: Wi-Fi disconnected."
    );

    consecutiveFailures++;

    return;
  }

  char payload[400];

  snprintf(
    payload,
    sizeof(payload),

    "{\"device_id\":\"%s\","
    "\"soil_raw\":%d,"
    "\"rain_raw\":%d,"
    "\"temperature\":%.1f,"
    "\"humidity\":%.1f,"
    "\"tilt_x_raw\":%.3f,"
    "\"vibration_raw\":%.3f}",

    DEVICE_ID,

    latest.soilRaw,

    latest.rainRaw,

    latest.temperature,

    latest.humidity,

    latest.ax,

    latest.vibration
  );

  Serial.println();
  Serial.println("Sending sensor data to Flask...");

  for (
    int attempt = 1;
    attempt <= MAX_RETRIES;
    attempt++
  ) {

    WiFiClient client;

    HTTPClient http;

    if (!http.begin(client, SERVER_URL)) {

      Serial.println("HTTP connection initialization failed.");

      consecutiveFailures++;

      return;
    }

    http.setTimeout(5000);

    http.addHeader(
      "Content-Type",
      "application/json"
    );

    http.addHeader(
      "X-API-Key",
      API_KEY
    );

    int code = http.POST(String(payload));

    if (code == 201) {

      String body = http.getString();

      http.end();

      int idx = parseRiskIndex(body);

      Serial.println("Sensor data successfully sent!");

      Serial.printf(
        "Backend risk: %s\n",
        idx >= 0 ? RISK_NAMES[idx] : "unknown"
      );

      consecutiveFailures = 0;

      lastSuccessMs = millis();

      applyRisk(idx);

      return;
    }

    if (code == 401) {

      Serial.println(
        "AUTH FAILED: Check API_KEY and DEVICE_ID."
      );

      http.end();

      consecutiveFailures++;

      return;
    }

    if (code == 400) {

      Serial.print("Backend rejected data: ");

      Serial.println(http.getString());

      http.end();

      consecutiveFailures++;

      return;
    }

    Serial.printf(
      "HTTP failure, attempt %d/%d: %s\n",
      attempt,
      MAX_RETRIES,
      code > 0
        ? String(code).c_str()
        : HTTPClient::errorToString(code).c_str()
    );

    http.end();

    if (attempt < MAX_RETRIES) {
      delay(500 * attempt);
    }
  }

  consecutiveFailures++;

  if (consecutiveFailures == 5) {

    Serial.println(
      "WARNING: 5 consecutive backend failures."
    );

    beep(2, 100, 100);
  }
}

// =====================================================
// 21. LED INDICATORS
// =====================================================

void updateLeds() {

  if (!USE_STATUS_LEDS) {
    return;
  }

  bool green = false;
  bool yellow = false;
  bool red = false;

  switch (currentRisk) {

    case 0:  // LOW
      green = true;
      break;

    case 1:  // MODERATE
      yellow = true;
      break;

    case 2:  // HIGH
      yellow = true;
      red = true;
      break;

    case 3:  // CRITICAL
      red = ((millis() / 300) % 2) == 0;
      break;

    default: // No valid backend result yet
      break;
  }

  digitalWrite(LED_GREEN, green ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_RED, red ? HIGH : LOW);

  // Print the physical GPIO output state only when the risk state changes.
  static int lastLoggedRisk = -999;
  if (currentRisk != lastLoggedRisk) {
    lastLoggedRisk = currentRisk;

    Serial.println("---------- LED STATUS ----------");
    Serial.print("Risk index: ");
    Serial.println(currentRisk);
    Serial.print("Green LED (GPIO 26): ");
    Serial.println(digitalRead(LED_GREEN));
    Serial.print("Yellow LED (GPIO 27): ");
    Serial.println(digitalRead(LED_YELLOW));
    Serial.print("Red LED (GPIO 14): ");
    Serial.println(digitalRead(LED_RED));
    Serial.println("--------------------------------");
  }
}

// =====================================================
// 22. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();

  Serial.println(
    "=========================================="
  );

  Serial.println(
    "LANDSLIDE EARLY WARNING SYSTEM"
  );

  Serial.println(
    "ESP32 DevKit V1"
  );

  Serial.println(
    "=========================================="
  );

  // Buzzer

  pinMode(BUZZER_PIN, OUTPUT);

  buzzerSet(false);

  // LEDs

  if (USE_STATUS_LEDS) {

    pinMode(LED_GREEN, OUTPUT);

    pinMode(LED_YELLOW, OUTPUT);

    pinMode(LED_RED, OUTPUT);

    digitalWrite(LED_GREEN, LOW);

    digitalWrite(LED_YELLOW, LOW);

    digitalWrite(LED_RED, LOW);
  }

  // ADC

  analogReadResolution(12);

  analogSetAttenuation(ADC_11db);

  // DHT11

  dht.begin();

  delay(1000);

  Serial.println("DHT11 initialized.");

  // I2C

  Serial.println("Starting I2C bus...");

  Wire.begin(MPU_SDA, MPU_SCL);

  Wire.setClock(100000);

  delay(200);

  Serial.println("I2C initialized.");

  // MPU

  mpuOk = initMPU();

  if (mpuOk) {

    Serial.println("MPU STATUS: READY");

  } else {

    Serial.println(
      "MPU STATUS: NOT READY. Will retry."
    );
  }

  beep(1, 120, 0);

  // Wi-Fi

  WiFi.mode(WIFI_STA);

  WiFi.setAutoReconnect(true);

  connectWiFiBlocking();

  Serial.println();

  Serial.println(
    "SYSTEM SETUP COMPLETED."
  );

  Serial.println(
    "Starting sensor monitoring..."
  );
}

// =====================================================
// 23. MAIN LOOP
// =====================================================

void loop() {

  unsigned long now = millis();

  // Maintain Wi-Fi

  maintainWiFi();

  // Read all sensors every 2 seconds

  if (
    now - lastReadMs >= READ_INTERVAL_MS
  ) {

    lastReadMs = now;

    readSensors();

    localFailsafe();
  }

  // Send data every 5 seconds

  if (
    now - lastSendMs >= SEND_INTERVAL_MS
  ) {

    lastSendMs = now;

    if (latest.valid) {

      sendReading();

    } else {

      Serial.println(
        "Waiting for a valid sensor reading. Not sending data."
      );
    }
  }

  // Backend communication timeout

  if (
    currentRisk >= 0 &&
    millis() - lastSuccessMs > LINK_TIMEOUT_MS
  ) {

    currentRisk = -1;

    Serial.println(
      "Backend connection timeout. LEDs switched off."
    );
  }

  // Update LED indicators and repeating buzzer alerts

  updateLeds();
  updateBuzzer();

  delay(10);
}
