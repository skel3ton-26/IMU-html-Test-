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

#define SERVICE_UUID        "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID "abcd1234-5678-1234-5678-abcdef123456"

SPIClass spi(FSPI);
BLECharacteristic *pCharacteristic;
bool deviceConnected = false;

float pitch = 0, roll = 0;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
unsigned long lastTime;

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
  pitch = atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 180.0 / PI;
  roll  = atan2(ayg, azg) * 180.0 / PI;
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
  pCharacteristic->setValue("0.0,0.0,0.0");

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

  float gxds = (gx - gyroBiasX) * 70.0 / 1000.0;
  float gyds = (gy - gyroBiasY) * 70.0 / 1000.0;

  float axg = ax / 16384.0;
  float ayg = ay / 16384.0;
  float azg = az / 16384.0;

  float accelPitch = atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 180.0 / PI;
  float accelRoll  = atan2(ayg, azg) * 180.0 / PI;

  pitch = 0.98 * (pitch + gxds * dt) + 0.02 * accelPitch;
  roll  = 0.98 * (roll + gyds * dt) + 0.02 * accelRoll;

  float tilt = sqrt(pitch * pitch + roll * roll);

  char buf[64];
  snprintf(buf, sizeof(buf), "%.1f,%.1f,%.1f", tilt, pitch, roll);

  // LED logic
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
    Serial.print("  Pitch: "); Serial.print(pitch, 1);
    Serial.print("  Roll: "); Serial.print(roll, 1);
    Serial.print("  BLE: "); Serial.println(deviceConnected ? "Connected" : "Waiting");
    lastPrint = now;
  }

  if (deviceConnected) {
    pCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pCharacteristic->notify();
  }

  delay(20);
}