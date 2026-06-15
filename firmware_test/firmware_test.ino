#include <Arduino.h>
#include <NimBLEDevice.h>

// LED pins (same as main firmware)
#define LED_R_PIN 4
#define LED_G_PIN 5
#define LED_B_PIN 6

// BLE config (same as main firmware)
#define BLE_DEVICE_NAME "DentalIMU"
#define BLE_SERVICE_UUID "12345678-1234-1234-1234-123456789abc"
#define BLE_NOTIFY_UUID "abcd1234-ab12-ab12-ab12-abcdef123456"
#define BLE_WRITE_UUID "dcba4321-ba21-ba21-ba21-fedcba654321"

static NimBLEServer* pServer = NULL;
static NimBLECharacteristic* pNotifyCharacteristic = NULL;
static NimBLECharacteristic* pWriteCharacteristic = NULL;

void ledSetColor(uint8_t r, uint8_t g, uint8_t b) {
    analogWrite(LED_R_PIN, r);
    analogWrite(LED_G_PIN, g);
    analogWrite(LED_B_PIN, b);
}

// Blink LED N times with given color
void ledBlink(uint8_t r, uint8_t g, uint8_t b, int count, int delay_ms) {
    for (int i = 0; i < count; i++) {
        ledSetColor(r, g, b);
        delay(delay_ms);
        ledSetColor(0, 0, 0);
        delay(delay_ms);
    }
}

class MyServerCallbacks: public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer) override {
        Serial.println("BLE: Device connected");
        ledSetColor(0, 255, 0); // Solid green when connected
    }
    void onDisconnect(NimBLEServer* pServer) override {
        Serial.println("BLE: Device disconnected");
        ledSetColor(0, 0, 255); // Blue = advertising
        NimBLEDevice::startAdvertising();
    }
};

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== BLE TEST FIRMWARE ===");

    // Init LED
    pinMode(LED_R_PIN, OUTPUT);
    pinMode(LED_G_PIN, OUTPUT);
    pinMode(LED_B_PIN, OUTPUT);

    // Step 1: White blink = booting
    Serial.println("Step 1: Boot");
    ledBlink(255, 255, 255, 3, 200);

    // Step 2: Init NimBLE
    Serial.println("Step 2: Init NimBLE");
    ledSetColor(255, 0, 255); // Purple = initializing BLE
    NimBLEDevice::init(BLE_DEVICE_NAME);
    NimBLEDevice::setMTU(200);
    Serial.println("NimBLE initialized");

    // Step 3: Create server
    Serial.println("Step 3: Create server");
    ledSetColor(255, 128, 0); // Orange = creating server
    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    // Step 4: Create service + characteristics
    Serial.println("Step 4: Create service");
    ledSetColor(255, 255, 0); // Yellow = creating service
    NimBLEService* pService = pServer->createService(BLE_SERVICE_UUID);

    pNotifyCharacteristic = pService->createCharacteristic(
        BLE_NOTIFY_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );

    pWriteCharacteristic = pService->createCharacteristic(
        BLE_WRITE_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );

    pService->start();
    Serial.println("Service started");

    // Step 5: Configure advertising
    Serial.println("Step 5: Configure advertising");
    ledSetColor(0, 128, 255); // Light blue = advertising config
    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();

    NimBLEAdvertisementData advData;
    advData.setFlags(0x06);
    advData.setCompleteServices(NimBLEUUID(BLE_SERVICE_UUID));
    pAdvertising->setAdvertisementData(advData);

    NimBLEAdvertisementData scanResponseData;
    scanResponseData.setName(BLE_DEVICE_NAME);
    pAdvertising->setScanResponseData(scanResponseData);

    pAdvertising->setScanResponse(true);
    pAdvertising->setAdvertisementType(0);
    pAdvertising->setAppearance(0x0200);

    // Step 6: Start advertising
    Serial.println("Step 6: Start advertising");
    pAdvertising->start();
    Serial.println("BLE advertising started!");

    // Step 7: Done - solid blue = advertising, ready to connect
    Serial.println("=== BLE TEST READY ===");
    Serial.println("Scan for 'DentalIMU' on your phone");
    ledSetColor(0, 0, 255); // Blue = advertising
}

void loop() {
    // Send a test notification every 2 seconds if connected
    static unsigned long lastNotify = 0;
    if (millis() - lastNotify > 2000) {
        lastNotify = millis();
        if (pServer->getConnectedCount() > 0) {
            const char* testMsg = "{\"test\":true}";
            pNotifyCharacteristic->setValue((uint8_t*)testMsg, strlen(testMsg));
            pNotifyCharacteristic->notify();
            Serial.println("Sent test notification");
        }
    }
    delay(100);
}
