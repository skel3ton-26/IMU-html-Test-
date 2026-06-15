#include <SPI.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define SCK_PIN  12
#define MOSI_PIN 11
#define MISO_PIN 13
#define CS_PIN   10

#define OUTX_L_G     0x22
#define OUTX_L_A     0x28
#define CTRL1_XL     0x10
#define CTRL2_G      0x11

#define RED_PIN   5
#define GREEN_PIN 4
#define BLUE_PIN  6

#define TILT_DANGER_THRESHOLD 20.0  // degrees - adjust as needed
#define CONTRA_ANGLE 22.5          // degrees - sensor-to-drill-tip offset

#define SERVICE_UUID        "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID "abcd1234-5678-1234-5678-abcdef123456"

SPIClass spi(FSPI);
BLECharacteristic *pCharacteristic;
bool deviceConnected = false;

float pitch = 0, roll = 0;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
unsigned long lastTime;

// ---------------------------------------------------------------------------
// Advanced DSP & Sensitivity Variables
// ---------------------------------------------------------------------------
const int WINDOW_SIZE = 15;
float accelMags[WINDOW_SIZE] = {1.0};
int magIndex = 0;

unsigned long stationaryStartTime = 0;
bool isStill = false;
bool isMoving = false;
bool isDrilling = false;

// Variance-based drilling/vibration detection
bool detectDrilling(float current_mag) {
  accelMags[magIndex] = current_mag;
  magIndex = (magIndex + 1) % WINDOW_SIZE;
  
  float sum = 0;
  for (int i = 0; i < WINDOW_SIZE; i++) sum += accelMags[i];
  float mean = sum / WINDOW_SIZE;
  
  float varianceSum = 0;
  for (int i = 0; i < WINDOW_SIZE; i++) {
    float diff = accelMags[i] - mean;
    varianceSum += diff * diff;
  }
  float variance = varianceSum / WINDOW_SIZE;
  
  // A threshold of 0.01 isolates drill vibrations
  return (variance > 0.01);
}

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE Connected");
  }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("BLE Disconnected");
    delay(500);
    BLEDevice::startAdvertising();
  }
};

void setColor(bool r, bool g, bool b) {
  digitalWrite(RED_PIN, r ? HIGH : LOW);
  digitalWrite(GREEN_PIN, g ? HIGH : LOW);
  digitalWrite(BLUE_PIN, b ? HIGH : LOW);
}

void writeRegister(uint8_t reg, uint8_t value) {
  digitalWrite(CS_PIN, LOW);
  spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  spi.transfer(reg & 0x7F);
  spi.transfer(value);
  spi.endTransaction();
  digitalWrite(CS_PIN, HIGH);
}

void readXYZ(uint8_t startReg, int16_t &x, int16_t &y, int16_t &z) {
  digitalWrite(CS_PIN, LOW);
  spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  spi.transfer(startReg | 0x80);
  uint8_t xl = spi.transfer(0x00);
  uint8_t xh = spi.transfer(0x00);
  uint8_t yl = spi.transfer(0x00);
  uint8_t yh = spi.transfer(0x00);
  uint8_t zl = spi.transfer(0x00);
  uint8_t zh = spi.transfer(0x00);
  spi.endTransaction();
  digitalWrite(CS_PIN, HIGH);

  x = (int16_t)(xh << 8 | xl);
  y = (int16_t)(yh << 8 | yl);
  z = (int16_t)(zh << 8 | zl);
}

void calibrateGyro() {
  long sumX = 0, sumY = 0, sumZ = 0;
  const int samples = 200;
  for (int i = 0; i < samples; i++) {
    int16_t gx, gy, gz;
    readXYZ(OUTX_L_G, gx, gy, gz);
    sumX += gx; sumY += gy; sumZ += gz;
    delay(5);
  }
  gyroBiasX = sumX / (float)samples;
  gyroBiasY = sumY / (float)samples;
  gyroBiasZ = sumZ / (float)samples;
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("=== Booting ===");

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  setColor(true, false, false); // Red = not connected yet

  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  spi.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);

  writeRegister(CTRL1_XL, 0x40); // accel 104Hz, 2g
  writeRegister(CTRL2_G, 0x4C);  // gyro 104Hz, 2000dps
  delay(100);

  Serial.println("Calibrating gyro, keep still...");
  calibrateGyro();

  int16_t ax, ay, az;
  readXYZ(OUTX_L_A, ax, ay, az);
  float axg = ax / 16384.0;
  float ayg = ay / 16384.0;
  float azg = az / 16384.0;
  pitch = atan2(-ayg, azg) * 180.0 / PI - 90.0;
  roll  = atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 180.0 / PI;
  Serial.println("Initial position set");

  Serial.println("Initializing BLE...");
  BLEDevice::init("DentalTiltSensor");

  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_READ |
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
  pCharacteristic->addDescriptor(new BLE2902());
  pCharacteristic->setValue("0.0,0.0,0.0,0,0");

  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("=== BLE Advertising Started: DentalTiltSensor ===");

  lastTime = millis();
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  int16_t gx, gy, gz, ax, ay, az;
  readXYZ(OUTX_L_G, gx, gy, gz);
  readXYZ(OUTX_L_A, ax, ay, az);

  // Convert raw angular rates to degrees/sec using 70 mdps/LSB (at 2000 dps FS)
  float gxds = (gx - gyroBiasX) * 70.0 / 1000.0;
  float gyds = (gy - gyroBiasY) * 70.0 / 1000.0;

  // Convert accel to g unit
  float axg = ax / 16384.0;
  float ayg = ay / 16384.0;
  float azg = az / 16384.0;

  // Accel orientation
  float accelPitch = atan2(-ayg, azg) * 180.0 / PI - 90.0;
  float accelRoll  = atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 180.0 / PI;

  // Magnitudes for motion status
  float gyroRateMag = sqrt(gxds*gxds + gyds*gyds);
  float accelMag = sqrt(axg*axg + ayg*ayg + azg*azg);

  // 1. ZUPT (Zero Velocity Update) drift correction
  bool currentlyStill = (gyroRateMag < 2.0) && (abs(accelMag - 1.0) < 0.05);
  if (currentlyStill) {
    if (stationaryStartTime == 0) {
      stationaryStartTime = now;
    } else if (now - stationaryStartTime > 800) {
      isStill = true;
      // Slowly adjust zero bias using exponential running average
      gyroBiasX = 0.999 * gyroBiasX + 0.001 * gx;
      gyroBiasY = 0.999 * gyroBiasY + 0.001 * gy;
      gyroBiasZ = 0.999 * gyroBiasZ + 0.001 * gz;
    }
  } else {
    stationaryStartTime = 0;
    isStill = false;
  }

  // 2. Drilling detection
  isDrilling = detectDrilling(accelMag);

  // 3. Motion state
  isMoving = (gyroRateMag > 30.0) || (abs(accelMag - 1.0) > 0.3);

  // 4. Adaptive complementary filter (Alpha tuning)
  float alpha = 0.95; // Normal operation
  if (isDrilling) {
    alpha = 0.98;    // Lock filter to gyro to ignore vibration-corrupted accel
  } else if (isMoving) {
    alpha = 0.99;    // Rely more on gyro to avoid transient linear accel errors
  } else if (isStill) {
    alpha = 0.90;    // Rely more on accelerometer to align orientation quickly
  }

  pitch = alpha * (pitch - gxds * dt) + (1.0 - alpha) * accelPitch;
  roll  = alpha * (roll + gyds * dt) + (1.0 - alpha) * accelRoll;

  // Contra-angle compensation: sensor body is 22.5° offset from drill tip
  float pitch_actual = pitch - CONTRA_ANGLE;

  float tilt = sqrt(pitch_actual * pitch_actual + roll * roll);

  char buf[64];
  // Pack: tilt, pitch_actual, roll, isMoving, isDrilling
  snprintf(buf, sizeof(buf), "%.1f,%.1f,%.1f,%d,%d", tilt, pitch_actual, roll, isMoving ? 1 : 0, isDrilling ? 1 : 0);

  // LED indication logic
  if (!deviceConnected) {
    setColor(false, false, true); // Blue = waiting for BLE connection
  } else {
    if (tilt > TILT_DANGER_THRESHOLD) {
      setColor(true, false, false); // Red = dangerous tilt
    } else {
      setColor(false, true, false); // Green = stable
    }
  }

  static unsigned long lastPrint = 0;
  if (now - lastPrint > 500) {
    Serial.print("Tilt: "); Serial.print(tilt, 1);
    Serial.print("  Pitch: "); Serial.print(pitch_actual, 1);
    Serial.print("  Roll: "); Serial.print(roll, 1);
    Serial.print("  State: ");
    if (isDrilling) Serial.print("Drilling ");
    else if (isMoving) Serial.print("Moving   ");
    else if (isStill)  Serial.print("Still    ");
    else Serial.print("Active   ");
    Serial.print("  BLE: "); Serial.println(deviceConnected ? "Connected" : "Waiting");
    lastPrint = now;
  }

  if (deviceConnected) {
    pCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pCharacteristic->notify();
  }

  delay(20);
}