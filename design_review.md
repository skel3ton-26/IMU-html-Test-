# Dental Handpiece IMU — Design Review & Gap Analysis

What's missing, what could break, and what to improve — organized by subsystem.

---

## 1. Hardware Gaps

### 1.1 No Battery Voltage Monitoring Path

> [!CAUTION]
> The LED table specifies "Low battery → Red slow blink at 3.4V" but **there is no ADC connection** from the battery to the ESP32 in the wiring diagram.

**Fix:** Connect LiPo (+) through a voltage divider (e.g., 100kΩ + 100kΩ) to an ESP32 ADC pin (e.g., GPIO1 or GPIO2). The divider halves the voltage so the 4.2V max stays within the ESP32's 0–3.3V ADC range.

```
LiPo (+) → 100kΩ → ADC_PIN → 100kΩ → GND
```

Add a 100nF cap across the lower resistor to stabilize ADC readings.

---

### 1.2 No ESD / Reverse Polarity on Signal Lines

The spec includes a 1N4007 diode on the USB side, but:
- **I2C lines (GPIO8, GPIO9)** have no ESD protection — the IMU breakout is on external wires susceptible to static discharge
- **No TVS diodes** on any signal line

**Risk:** In a dental clinic with ultrasonic scalers and high-speed turbines, static discharge events are common.

**Fix:** Add a dual-channel TVS diode (e.g., PRTR5V0U2X) on SDA/SCL near the ESP32.

---

### 1.3 Charging While Operating

> [!WARNING]
> If the USB-C cable is plugged in during use, the TP4056 charges the battery while the boost converter draws from it simultaneously. This can cause:
> - TP4056 never terminating charge (constant trickle)
> - Thermal stress on TP4056
> - Ground loop noise injected into IMU readings

**Fix options:**
1. **Mechanical interlock** — physically block USB access when device is assembled in housing
2. **Load-sharing circuit** — use a MOSFET (e.g., DMP2035U) to disconnect battery from load during USB power, letting USB power the system directly
3. **Software lockout** — detect USB voltage on an ADC pin and refuse to stream data while charging

---

### 1.4 TPS61023 Enable Pin Behavior

The EN pin is tied directly to VIN through the switch. The TPS61023 datasheet specifies EN must be > 1.2V to enable. This works, but:
- **No soft-start control** — inrush current on cold boot could cause a voltage dip
- **No way to software-sleep** — the ESP32 cannot shut down its own power supply

**Fix:** Route EN through a GPIO-controlled MOSFET so the ESP32 can self-power-off after a `SLEEP` command, rather than relying on the physical switch.

---

### 1.5 Decoupling Placement Not Specified

The spec lists capacitor values but not **placement rules**. For IMU accuracy:
- 100nF caps must be **within 5mm** of the LSM6DSO VDD and GND pins
- 10µF bulk cap on 3.3V rail should be **within 10mm** of ESP32

**Risk:** Long capacitor leads or distant placement = ineffective decoupling = noisy IMU readings.

---

## 2. Firmware Architecture Gaps

### 2.1 No Watchdog Timer

> [!IMPORTANT]
> A medical-adjacent device with no watchdog timer is a reliability risk. If the main loop hangs (I2C bus lockup, BLE stack crash), the device becomes unresponsive with **no recovery mechanism**.

**Fix:** Enable ESP32 hardware watchdog with a 5-second timeout. Feed it in the main loop. On timeout, the device reboots automatically.

```cpp
#include <esp_task_wdt.h>
esp_task_wdt_init(5, true);  // 5s timeout, panic on expire
esp_task_wdt_add(NULL);       // add current task
// In loop:
esp_task_wdt_reset();
```

---

### 2.2 No I2C Bus Recovery

I2C bus lockup is a **known failure mode** with the LSM6DSO — if a read is interrupted mid-transaction, the sensor can hold SDA low indefinitely.

**Fix:** Implement I2C bus recovery by bit-banging 9 clock pulses on SCL before `Wire.begin()`:

```cpp
void recoverI2C() {
    pinMode(SCL_PIN, OUTPUT);
    for (int i = 0; i < 9; i++) {
        digitalWrite(SCL_PIN, HIGH); delayMicroseconds(5);
        digitalWrite(SCL_PIN, LOW);  delayMicroseconds(5);
    }
    digitalWrite(SCL_PIN, HIGH);
    Wire.begin(SDA_PIN, SCL_PIN, 400000);
}
```

---

### 2.3 No OTA Firmware Updates

The device will be **inside a sealed housing** attached to a dental handpiece. Requiring USB access for firmware updates is impractical in a clinical setting.

**Fix:** Implement ESP32 OTA via BLE or Wi-Fi. The ESP32-S3 has dual OTA partitions. This allows firmware updates from the companion app.

---

### 2.4 No Persistent Calibration Storage

Calibration data (IMU offsets, contra-angle value, home position preferences) is lost on every reboot.

**Fix:** Use ESP32 `Preferences` library (NVS flash) to store:
- Accelerometer zero offsets (from factory calibration)
- Gyroscope zero-rate offsets (from boot-time calibration)
- User's preferred contra-angle value (not all handpieces are 22.5°)
- Last-known good battery calibration

---

### 2.5 No Boot-Time Gyroscope Calibration

> [!WARNING]
> The LSM6DSO gyroscope has a zero-rate offset that varies unit-to-unit and with temperature. Without calibration, the gyro will have a **constant bias of 1–3 dps**, causing pitch/roll drift of ~1° every few seconds.

**Fix:** On boot, while showing the white LED flash:
1. Require the device to be stationary for 2 seconds
2. Average 200 gyroscope samples
3. Subtract this bias from all future gyro readings

```cpp
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
void calibrateGyro() {
    for (int i = 0; i < 200; i++) {
        readIMU();
        gyroBiasX += gx; gyroBiasY += gy; gyroBiasZ += gz;
        delay(5);
    }
    gyroBiasX /= 200; gyroBiasY /= 200; gyroBiasZ /= 200;
}
```

---

### 2.6 No Error State Machine

The firmware has no defined state machine. What happens when:
- IMU fails to initialize? → Currently undefined
- BLE disconnects mid-procedure? → Data loss? Crash?
- Battery drops below safe voltage during streaming? → Corrupt data?

**Fix:** Define explicit states:

```
BOOT → CALIBRATING → BLE_ADVERTISING → BLE_CONNECTED → 
HOME_WAITING → STREAMING → ERROR → SLEEP
```

Each state should have defined entry/exit actions and valid transitions.

---

## 3. Signal Processing Gaps

### 3.1 Filter Initialization Problem

On first boot, `pitch_filt` and `roll_filt` are 0. The complementary filter needs **several seconds** to converge from 0 to the actual orientation. During this time, readings are wrong.

**Fix:** Initialize the filter with the first accelerometer reading:

```cpp
// On first sample:
pitch_filt = pitch_acc;  // start from accel estimate, not 0
roll_filt = roll_acc;
```

---

### 3.2 Sample Rate Mismatch

| Parameter | Value | Issue |
|---|---|---|
| Sensor ODR | 200 Hz | Set in IMU config |
| Main loop | 100 Hz (10ms) | Set in `LOOP_RATE_MS` |
| BLE send | 50 Hz (20ms) | Set in `BLE_SEND_MS` |

**Problem:** At 100Hz loop reading a 200Hz sensor, you're discarding every other sample. This wastes power (sensor is running at 200Hz for nothing) and could alias high-frequency vibration.

**Fix:** Either:
- Set sensor ODR to 104 Hz (LSM6DSO's closest native rate) to match the loop, **or**
- Read and average 2 samples per loop iteration, **or**
- Increase loop to 200Hz and decimate for BLE

---

### 3.3 Variance Window May Be Too Short

20 samples at 100Hz = **200ms window**. A dental drill reaches full speed in ~500ms. This means:
- Drill-on detection has ~200ms latency (acceptable)
- But the window is sensitive to **transient bumps** — setting the handpiece down on a tray could trigger a false `isDrilling` flag

**Fix:** Use a dual-threshold approach:
```
Enter drilling:  variance > 0.01 for 5 consecutive windows (1 second)
Exit drilling:   variance < 0.005 for 10 consecutive windows (2 seconds)
```

This adds hysteresis and avoids flickering.

---

### 3.4 Gimbal Lock Near Vertical

> [!WARNING]
> The dental handpiece operates near vertical (pitch ≈ 0° after compensation). At exactly vertical, `Az = 0` and `atan2(Ay, Az)` becomes numerically unstable. Small vibrations cause **large pitch jumps**.

This is the classic gimbal lock problem. It's particularly bad here because the **primary operating orientation** is right at the singularity.

**Fix options:**
1. **Quaternion-based filter** (Madgwick or Mahony) — avoids gimbal lock entirely. More complex but well-suited for this application.
2. **Guard clause** — if `|Az| < 0.05g`, freeze pitch_acc updates and rely purely on gyro integration.

---

### 3.5 No Accelerometer Calibration

The LSM6DSO accelerometer has factory offsets of ±40 mg. At ±2g range with 16-bit resolution, this is significant. Without calibration:
- "Vertical" might read as 1.5° off
- This becomes the **floor** of your accuracy — zones can't be trusted below ~2°

**Fix:** Implement 6-position calibration (place sensor on each face of a cube, record readings, compute offset and scale for each axis). Store results in NVS.

---

### 3.6 `dt` Is Assumed Constant

The filter uses `dt` implicitly from `LOOP_RATE_MS`. But the actual loop time varies due to:
- I2C read time (~500µs)
- BLE notify time (~1ms on notify cycles)
- JSON serialization time

**Fix:** Measure actual `dt` with `micros()`:

```cpp
unsigned long now = micros();
float dt = (now - lastTime) / 1000000.0f;
lastTime = now;
```

---

### 3.7 Confidence Score Is Too Coarse

The current confidence calculation has only 4 discrete levels: 100, 80, 70, 50, 30. This doesn't give the app enough granularity to make UI decisions.

**Fix:** Make it continuous:

```cpp
confidence = 100.0f;
confidence -= clamp(accel_error * 200.0f, 0, 40);     // 0-40 penalty
confidence -= isDrilling ? 15.0f : 0.0f;               // 0-15 penalty
confidence -= clamp(timeSinceZUPT / 3.0f, 0, 30);     // 0-30 penalty (ramps over 90s)
confidence = clamp(confidence, 0, 100);
```

---

## 4. BLE Protocol Gaps

### 4.1 JSON Is Bandwidth-Heavy

Each JSON packet is ~80-100 bytes. At 50Hz, that's **4-5 KB/s**. BLE 4.2 with default MTU (23 bytes) means each packet needs **4-5 BLE frames**, adding latency and increasing power consumption.

**Fix:** Use a binary packed struct (16 bytes total):

```cpp
struct __attribute__((packed)) IMUPacket {
    int16_t pitch;      // pitch × 100 (2 bytes)
    int16_t roll;       // roll × 100 (2 bytes)
    int16_t deltaPitch; // dp × 100 (2 bytes)
    int16_t deltaRoll;  // dr × 100 (2 bytes)
    uint8_t zone;       // 0/1/2 (1 byte)
    uint8_t flags;      // bit0=moving, bit1=drilling (1 byte)
    uint8_t confidence; // 0-100 (1 byte)
    uint8_t battery;    // 0-100% (1 byte)
    uint16_t sequence;  // packet counter (2 bytes)
    uint16_t timestamp; // ms since boot, mod 65536 (2 bytes)
};  // Total: 16 bytes — fits in ONE BLE frame
```

Negotiate MTU to 23+ bytes (NimBLE supports this easily). One packet = one frame = lower latency, lower power.

---

### 4.2 No Packet Sequence Numbers

If a BLE packet is dropped (which happens frequently), the app has **no way to know**. It will display stale data as if it were current.

**Fix:** Add a monotonic sequence counter (see binary struct above). App detects gaps and can show a "data loss" indicator.

---

### 4.3 No Reconnection Strategy

What happens when BLE disconnects mid-procedure?
- Does the ESP32 keep computing angles? (It should)
- Does it buffer data? (It doesn't currently)
- Does it re-advertise? (Not specified)
- Does the app re-send HOME on reconnect? (Not specified)

**Fix:** Define reconnection behavior:
1. On disconnect → resume BLE advertising, keep filter running, LED → blue blink
2. On reconnect → send current state immediately, **don't** reset home position
3. Optionally buffer last 5 seconds of data in a ring buffer for the app to request on reconnect

---

### 4.4 No Command Acknowledgment

When the app sends `HOME`, `START`, `STOP`, or `SLEEP`, there is no acknowledgment. The app doesn't know if the command was received.

**Fix:** After processing each command, send a response on the notify characteristic:

```json
{"cmd": "HOME", "ack": true, "p": 2.34, "r": -1.12}
```

Or in binary: a single-byte ACK packet with command ID.

---

### 4.5 No Authentication / Pairing

Any BLE device in range can connect to "DentalIMU" and send commands — including `SLEEP` (denial of service) or `HOME` (disrupting an active procedure).

**Fix:** Enable BLE pairing with a static passkey (e.g., 6-digit PIN). NimBLE supports this:

```cpp
NimBLEDevice::setSecurityAuth(true, true, true);  // bonding, MITM, SC
NimBLEDevice::setSecurityPasskey(123456);
```

---

## 5. Clinical Workflow Gaps

### 5.1 No Calibration Routine / Guided Setup

The spec assumes the doctor just powers on and starts. But:
- Gyro bias calibration needs the device stationary for 2 seconds
- The doctor needs to know **when** calibration is done
- There's no feedback if calibration fails (e.g., device was moving)

**Fix:** Define a calibration sequence with LED feedback:
1. Power on → white LED → "hold still"
2. Calibrating → white pulse → 2 seconds
3. Calibration OK → blue blink → ready for BLE
4. Calibration FAIL → red flash → auto-retry

---

### 5.2 No Session Data Logging

> [!IMPORTANT]
> For clinical value beyond real-time guidance, the system should **record sessions** for post-procedure review. Currently, if the app disconnects or crashes, all data is lost.

**Fix options:**
1. **ESP32-side:** Log to SPIFFS/LittleFS during `START`→`STOP` sessions. Download via BLE or Wi-Fi after procedure.
2. **App-side:** The companion app should log all received packets with timestamps to local storage.

---

### 5.3 No Multi-Handpiece Support

In a real clinic, a dentist may have **multiple handpieces** (high-speed, low-speed, surgical). Each has a different contra-angle.

**Fix:** 
- Add a handpiece profile selector (via BLE command or stored in NVS)
- Different profiles store different `CONTRA_ANGLE` values
- Device name could include a profile suffix: `DentalIMU-HS`, `DentalIMU-LS`

---

### 5.4 No Orientation Validation Before Procedure

The doctor sets HOME, but what if the handpiece was accidentally at a weird angle? There's no sanity check.

**Fix:** When HOME is received, validate:
- `pitch_actual` is within expected range for drilling position (e.g., -30° to +30°)
- `confidence` is above 80
- Device is not flagged as moving

If validation fails, reject HOME and notify the app with a reason.

---

### 5.5 No Temperature Compensation

The spec acknowledges "temperature drift" as a known limitation but offers no mitigation. The LSM6DSO has an **internal temperature sensor**.

**Fix:** Read the LSM6DSO temperature register and apply a linear correction to gyro bias:

```cpp
float temp = readIMUTemp();
float tempDelta = temp - calibTemp;  // delta from calibration temperature
gyroBiasX_corrected = gyroBiasX + tempCoeffX * tempDelta;
```

The temperature coefficient can be characterized during development (run device cold → hot, record drift).

---

## 6. Missing from the Spec Entirely

| Item | Why It Matters |
|---|---|
| **Housing / enclosure design** | Device needs to be sterilizable or have a disposable sleeve — dental infection control |
| **Sterilization compatibility** | Electronics can't be autoclaved (134°C steam). Need a barrier or cold sterilization protocol |
| **Regulatory considerations** | If used clinically, this may fall under medical device regulations (FDA Class I/II, CE MDR) |
| **Electromagnetic compatibility (EMC)** | Dental operatories have electrosurgery units, ultrasonic scalers, curing lights — all EMI sources |
| **Vibration isolation** | The IMU is directly mounted. High-speed turbine vibration (3000+ Hz) will alias into readings. A silicone damper between sensor and housing could help |
| **User manual / clinical protocol** | How should the doctor use this? When to calibrate? How to interpret zones? |
| **Failure mode analysis** | What happens if the sensor falls off mid-procedure? What if it gives wrong readings? |
| **Data privacy** | If session data is logged, it contains patient procedure data — HIPAA / GDPR implications |

---

## Priority Matrix

| Priority | Item | Effort |
|---|---|---|
| 🔴 Critical | Battery voltage monitoring (§1.1) | Low |
| 🔴 Critical | Gyro bias calibration at boot (§2.5) | Low |
| 🔴 Critical | Filter initialization from accel (§3.1) | Trivial |
| 🔴 Critical | Watchdog timer (§2.1) | Low |
| 🔴 Critical | Gimbal lock mitigation (§3.4) | Medium |
| 🟠 High | I2C bus recovery (§2.2) | Low |
| 🟠 High | Actual dt measurement (§3.6) | Trivial |
| 🟠 High | Binary BLE packets (§4.1) | Medium |
| 🟠 High | State machine (§2.6) | Medium |
| 🟠 High | Reconnection strategy (§4.3) | Medium |
| 🟡 Medium | Drilling detection hysteresis (§3.3) | Low |
| 🟡 Medium | Sample rate alignment (§3.2) | Low |
| 🟡 Medium | Command acknowledgment (§4.4) | Low |
| 🟡 Medium | Persistent calibration (§2.4) | Low |
| 🟡 Medium | Calibration routine with LED (§5.1) | Medium |
| 🟢 Later | OTA updates (§2.3) | High |
| 🟢 Later | Session logging (§5.2) | High |
| 🟢 Later | BLE pairing (§4.5) | Medium |
| 🟢 Later | Multi-handpiece profiles (§5.3) | Medium |
| 🟢 Later | Temperature compensation (§5.5) | Medium |
| 🟢 Later | Load-sharing circuit (§1.3) | Medium |
