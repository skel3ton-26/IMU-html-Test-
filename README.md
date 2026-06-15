# Dental Handpiece IMU Sensor Module

## Hardware Overview

### Components

| Component | Model | Role |
|---|---|---|
| Microcontroller | ESP32-S3 Zero | Processing, BLE, Wi-Fi |
| IMU Sensor | LSM6DSO (SmartElex breakout) | Pitch, roll, yaw sensing |
| Battery | Witty Fox 480mAh 3.7V LiPo | Power source |
| Charger | TP4056 module with USB-C | Battery charging + protection |
| Boost converter | TPS61023 | 3.7V → 5V regulation |
| LED | RGB common cathode | Status indication |
| Switch | SPDT | Power control |
| Resistors | 330Ω × 3, 4.7kΩ × 1 | LED current limit, CS pullup |
| Capacitors | 100nF × 2, 10µF × 2 | Decoupling |
| Diode | 1N4007 | Reverse polarity protection (USB side) |

---

## Wiring Connections

### Power Chain

```
USB-C → TP4056 (built-in port)

LiPo (+) → TP4056 B+
LiPo (-) → TP4056 B-

TP4056 OUT+ → Switch terminal 1
Switch terminal 2 → TPS61023 VIN
Switch terminal 2 → TPS61023 EN   ← same node, EN goes HIGH = output ON

TPS61023 VOUT → ESP32-S3 Zero 5V
TPS61023 GND  → ESP32-S3 Zero GND
```

### Decoupling Capacitors

```
100nF across TPS61023 VIN and GND
10µF  across TPS61023 VOUT and GND  (long leg = positive)
100nF across ESP32 3.3V and GND
10µF  across ESP32 3.3V and GND     (long leg = positive)
```

### IMU (LSM6DSO) to ESP32-S3 Zero (SPI)

```
LSM6DSO 3V3  → ESP32 3.3V
LSM6DSO GND  → ESP32 GND
LSM6DSO CS   → ESP32 GPIO10  (Chip Select)
LSM6DSO SCL  → ESP32 GPIO12  (SCK)
LSM6DSO SDA  → ESP32 GPIO11  (MOSI)
LSM6DSO SDO  → ESP32 GPIO13  (MISO)
LSM6DSO INT1 → floating
LSM6DSO INT2 → floating
LSM6DSO OCX  → floating
LSM6DSO SCX  → floating
LSM6DSO SDIX → floating
LSM6DSO SDOX → floating

SPI CS pullup resistor (recommended):
4.7kΩ from ESP32 3.3V → GPIO10 (CS) to prevent floating CS during boot
```

### RGB LED to ESP32-S3 Zero

```
ESP32 GPIO4 → 330Ω → LED Red anode
ESP32 GPIO5 → 330Ω → LED Green anode
ESP32 GPIO6 → 330Ω → LED Blue anode
LED common cathode  → GND
```

### Common GND

```
All GND points connected together:
LiPo (-), TP4056 GND, TPS61023 GND,
ESP32 GND, LSM6DSO GND, LED cathode,
capacitor negative legs
```

---

## IMU Configuration

### SPI Protocol
SPI communication mode is active when CS is driven LOW by the controller.

### Sensor Settings
```
Accelerometer range : ±2g    (dental movements are small)
Gyroscope range     : ±250 dps
SPI speed           : 10MHz
Sample rate         : 200Hz
Library             : FastIMU by LiquidCGS (use LSM6DSL class in SPI mode)
```

---

## Physical Mounting

```
Y axis  → along handpiece barrel (toward drill tip)
X axis  → sideways (buccolingual direction)
Z axis  → perpendicular to barrel

Handpiece type   : contra-angle
Bend offset      : 22.5° between sensor body and drill tip
Drilling type    : mandibular (downward)
Attachment       : N52 neodymium magnets on 18mm barrel
```

---

## Mathematical Model

### Step 1 — Unit conversion (handled by FastIMU)
```
Accelerometer output : g units  (1g = 9.81 m/s²)
Gyroscope output     : deg/s
```

### Step 2 — Accelerometer angle estimation

```
Pitch uses single axis (Y along barrel):
  pitch_acc = atan2(Ay, Az) × (180/π) + 90°

Roll uses two axes (sensor is tilted on handpiece):
  roll_acc = atan2(-Ax, √(Ay² + Az²)) × (180/π)
```

Why +90° for pitch — when handpiece points straight down:
- Ay = -1g, Az = 0
- atan2(-1, 0) = -90°
- We want this to read 0° so add 90°

Why two axes for roll — sensor mounting tilt means gravity
projects onto both Y and Z simultaneously. Using √(Ay² + Az²)
as denominator correctly handles this for any handpiece angle.

### Step 3 — Complementary filter

Blends gyro (smooth, fast, drifts) with accel (stable, noisy):

```
α = 0.95 (nominal)

pitch_filt = α × (pitch_filt_prev + Gx × dt) + (1-α) × pitch_acc
roll_filt  = α × (roll_filt_prev  + Gy × dt) + (1-α) × roll_acc
yaw        = yaw_prev + Gz × dt  (gyro only — no accel yaw ref)
```

### Step 4 — Contra-angle compensation

Drill tip is offset 22.5° from sensor body in pitch plane:

```
pitch_actual = pitch_filt - 22.5°
roll_actual  = roll_filt            (no compensation needed)
```

When pitch_actual = 0° → drill tip is truly vertical.

### Step 5 — Dynamic alpha (doctor movement compensation)

During doctor repositioning, accelerometer picks up body motion
which corrupts the filter. Detect movement and trust gyro more:

```
gyro_magnitude = √(Gx² + Gy² + Gz²)
accel_magnitude = √(Ax² + Ay² + Az²)
accel_error = |accel_magnitude - 1.0|   (deviation from 1g)

if accel_error > 0.3 OR gyro_magnitude > 30:
    dynamic_alpha = 0.99   (trust gyro only — doctor moving)
else:
    dynamic_alpha = 0.95   (normal blend)
```

### Step 6 — Drilling detection via variance

Detect when drill is actively cutting vs repositioning:

```
Track last 20 accel_magnitude samples
Compute variance of those 20 samples

variance > 0.01 → isDrilling = true
                → use alpha = 0.98 (filter out vibration noise)
                → send drill flag to app

variance ≤ 0.01 → isDrilling = false
                → use dynamic alpha from Step 5
```

### Step 7 — ZUPT drift correction

When stationary for 1 second, gently correct gyro drift:

```
isStationary = (gyro_magnitude < 2.0 AND accel_error < 0.05)

If stationary for 100 consecutive samples (1 second at 100Hz):
    correction_pitch = average of last 100 pitch_acc values
    correction_roll  = average of last 100 roll_acc values

    pitch_filt = 0.9 × pitch_filt + 0.1 × correction_pitch
    roll_filt  = 0.9 × roll_filt  + 0.1 × correction_roll

    reset stationary counter
```

### Step 8 — Home position (zero reference)

Doctor sets target drill angle as home before procedure:

```
On HOME command received:
    home_pitch = pitch_actual
    home_roll  = roll_actual
    home_set   = true

Delta from home:
    delta_pitch = pitch_actual - home_pitch
    delta_roll  = roll_actual  - home_roll
```

### Step 9 — Zone determination

```
magnitude = √(delta_pitch² + delta_roll²)

magnitude < 2.0° → zone = GREEN  (0) → within tolerance
magnitude < 5.0° → zone = ORANGE (1) → moderate deviation
magnitude ≥ 5.0° → zone = RED    (2) → critical — correct now
```

### Step 10 — Confidence score

Reliability indicator sent to app:

```
confidence = 100

if accel_error > 0.1         → confidence -= 30  (doctor moving)
if isDrilling                → confidence -= 20  (vibration noise)
if time_since_zupt > 60sec   → confidence -= 20  (possible drift)

confidence = clamp(confidence, 0, 100)
```

---

## BLE Communication Protocol

### ESP32 advertises as
```
Device name        : DentalIMU
Service UUID       : 12345678-1234-1234-1234-123456789abc
Notify UUID        : abcd1234-ab12-ab12-ab12-abcdef123456
Write UUID         : dcba4321-ba21-ba21-ba21-fedcba654321
```

### JSON packet sent to app every 20ms
```json
{
  "p":  2.34,
  "r": -1.12,
  "dp": 1.23,
  "dr": -0.45,
  "z":  0,
  "mv": 0,
  "dr_flag": 1,
  "conf": 95
}
```

| Field | Meaning | Unit |
|---|---|---|
| p | pitch actual (contra-angle compensated) | degrees |
| r | roll actual | degrees |
| dp | delta pitch from home | degrees |
| dr | delta roll from home | degrees |
| z | zone (0=green, 1=orange, 2=red) | int |
| mv | moving flag (1=doctor repositioning) | int |
| dr_flag | drilling flag (1=active drilling) | int |
| conf | confidence score | 0-100 |

### Commands received from app
```
HOME   → set current orientation as zero reference
START  → begin high-frequency session recording mode
STOP   → end session recording mode
SLEEP  → enter deep sleep
```

---

## LED Status Codes

| State | LED colour | Meaning |
|---|---|---|
| Boot | White flash | Initialising |
| Scanning BLE | Blue blink slow | Waiting for app connection |
| BLE connected | Blue solid | App connected |
| Home not set | Yellow blink | Waiting for home command |
| Zone GREEN | Green solid | Within tolerance |
| Zone ORANGE | Orange solid | Moderate deviation |
| Zone RED | Red solid + blink | Critical — correct angle |
| Low battery | Red slow blink | Battery below 3.4V |
| Error | Red fast blink | IMU or BLE fault |

---

## File Structure

The project repository is structured as follows:

```
├── firmware/
│   └── firmware.ino      ← Consolidated ESP32-S3 Arduino/PlatformIO firmware
├── test.html             ← Interactive Web Bluetooth dashboard & test console
├── serve.py              ← Python secure HTTPS server for mobile browser testing
├── platformio.ini        ← PlatformIO configuration file
├── .gitignore            ← Excludes build directories and private credentials
└── README.md             ← This documentation file
```

---

## Web Interface & Secure Local Serving

To verify the sensor module without a PC-based Bluetooth card, an interactive test console is provided in [test.html](file:///home/skel3ton/IMU%20Opencode/test.html).

Because Web Bluetooth APIs are restricted to secure contexts by modern browsers, testing the app on a mobile device requires serving it over HTTPS. A lightweight Python script, [serve.py](file:///home/skel3ton/IMU%20Opencode/serve.py), is included to handle this automatically:

### 1. Start the Server
Run the helper script from the repository root:
```bash
python3 serve.py
```
This script will automatically detect your local IP, generate a temporary self-signed SSL certificate (`.server.pem`), and serve the directory on port `8765`.

### 2. Open on Mobile Device
- Connect your mobile phone to the **same Wi-Fi network** as your PC.
- Open your browser (Chrome recommended) and navigate to:
  `https://<YOUR_PC_IP>:8765/test.html`
- *Note:* Bypass the browser's untrusted certificate warnings (Advanced -> Proceed) to access the page.

---

## Firmware Configuration Constants

The following parameters are defined at the top of [firmware.ino](file:///home/skel3ton/IMU%20Opencode/firmware/firmware.ino):

```cpp
// SPI Pin Assignments
#define SCK_PIN               12
#define MOSI_PIN              11
#define MISO_PIN              13
#define CS_PIN                10

// LSM6DSO Register Addresses
#define OUTX_L_G              0x22
#define OUTX_L_A              0x28
#define CTRL1_XL              0x10
#define CTRL2_G               0x11

// RGB LED Status Indicator Pins
#define RED_PIN               5
#define GREEN_PIN             4
#define BLUE_PIN              6

// Safety & Calibration Coefficients
#define TILT_DANGER_THRESHOLD 20.0f  // degrees (triggers RED LED)
#define CONTRA_ANGLE          22.5f  // degrees (offset between sensor body and drill tip)

// BLE Service & Characteristic Identifiers
#define SERVICE_UUID          "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID   "abcd1234-5678-1234-5678-abcdef123456"
```

---

## Arduino IDE Settings for ESP32-S3 Zero

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module |
| Port | /dev/ttyACM0 (Linux) or COMx (Windows) |
| USB Mode | Hardware CDC and JTAG |
| USB CDC On Boot | Enabled |
| Flash Size | 4MB |
| PSRAM | OPI PSRAM |
| Upload Speed | 115200 |

---

## Required Libraries

Install via Arduino IDE Library Manager:

| Library | Author | Install name |
|---|---|---|
| FastIMU | LiquidCGS | FastIMU |
| NimBLE-Arduino | h2zero | NimBLE-Arduino |

---

## Verification Tests

### Test 1 — SPI connection check
Read register `WHO_AM_I` (0x0F). Should return **0x6C** (108).

### Test 2 — Raw angles
Hold handpiece vertical pointing down:
```
pitch_actual ≈ 0°
roll_actual  ≈ 0°
```

### Test 3 — Pitch direction
Tilt handpiece forward (mesiodistal):
```
Tilt forward  → pitch increases (positive)
Tilt backward → pitch decreases (negative)
```

### Test 4 — Roll direction
Tilt handpiece sideways (buccolingual):
```
Tilt left  → roll increases (positive)
Tilt right → roll decreases (negative)
```
If inverted, negate the respective formula.

### Test 5 — Movement detection
Wave handpiece quickly:
```
mv flag = 1 during movement
mv flag = 0 when stationary
```

### Test 6 — Drilling detection
Tap handpiece rapidly (simulate vibration):
```
dr_flag = 1 during vibration
dr_flag = 0 when stopped
```

### Test 7 — Home and zones
Send HOME command. Then tilt:
```
< 2°  deviation → z = 0 (GREEN)
2-5°  deviation → z = 1 (ORANGE)
> 5°  deviation → z = 2 (RED)
```

---

## Power Budget

| State | Current draw | Battery life (480mAh) |
|---|---|---|
| Circuit OFF (switch open) | ~60µA (TP4056 only) | ~277 days |
| BLE advertising, idle | ~15mA | ~32 hours |
| BLE connected, streaming | ~80mA | ~6 hours |
| BLE + active drilling | ~100mA | ~4.8 hours |

Typical dental procedure = 30-60 minutes.
Charge via USB-C between procedures.

---

## Known Limitations

1. **Yaw drift** — LSM6DSO has no magnetometer. Yaw drifts ~12° over 30 minutes. Yaw is informational only — pitch and roll are the clinically relevant axes.

2. **Vibration noise** — High-speed dental drills (200,000+ RPM air turbine) may saturate accelerometer at ±2g range. Switch to ±4g if readings become erratic during drilling.

3. **Magnetic interference** — Neodymium magnets used for attachment are N52 grade. Keep sensor module at least 15mm away from magnet surface to avoid magnetometer interference (not applicable here as LSM6DSO has no magnetometer — safe).

4. **Temperature drift** — LSM6DSO zero-rate level shifts with temperature. Calibrate after sensor reaches operating temperature (approximately 2 minutes after power on).

5. **ZUPT limitation** — ZUPT correction only works when handpiece is fully stationary. If doctor holds handpiece at fixed angle but with slight hand tremor, ZUPT will not trigger and slow drift may accumulate.
