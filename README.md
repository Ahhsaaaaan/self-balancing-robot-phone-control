# ESP32 Self-Balancing Robot — Phone-Tilt Wireless Control

Firmware for a two-wheeled **ESP32 DevKit V1** self-balancing robot with **2-axis Android Chrome phone-tilt driving and differential steering**. It preserves the deterministic **200 Hz (5 ms)** cascaded PID balance controller, encoder velocity hold, and auto-stand-up state machine while letting you lean your phone forward/backward to drive and tilt left/right to steer over the ESP32's built-in SoftAP web dashboard.

No external mobile app or third-party Arduino libraries are required.

---

## Features

* **2-Axis Phone-Tilt Control (`wireless_telemetry.h`):**
  * **Pitch forward/backward (`beta`):** Commands target wheel RPM (`±150 RPM` hard cap) into the outer velocity PI loop so the robot leans and drives smoothly.
  * **Roll left/right (`gamma`):** Commands differential steering PWM (`±280 PWM` max) mixed with balance-priority headroom.
  * **Calibrate Rest & Custom Feel:** Capture your current phone holding angle as neutral (`0 RPM / 0 Turn`), adjust independent pitch/roll deadbands (`4°` / `6°`), `Max RPM`, `Max Turn`, `Invert Pitch` / `Invert Roll`, and monitor commands on a live 2D crosshair joystick gauge.
* **Drive Safety Layers:**
  * Tilt Drive always starts **OFF** on page load.
  * Slew-rate limiters (`180 RPM/s` velocity, `700 PWM/s` turn) prevent abrupt pitch jerks.
  * **Balance-priority headroom clamp:** `appliedTurn` shrinks automatically as `|pidOutput|` nears `PWM_MAX` (`1023`) so balancing always wins over turning.
  * **500 ms firmware watchdog** plus instant stop on `STOP (s)`, toggling Tilt Drive OFF, switching browser tabs (`visibilitychange`), closing the page (`pagehide`), or exiting `STATE_BALANCING`.
* **Cascaded Balance & Auto-Stand-Up:**
  * `200 Hz` inner angle PID + `50 Hz` outer encoder velocity PI loop (`v1`).
  * `STATE_STANDING_UP` PD lift with gyro braking and a `60 ms` soft-start ramp (`STANDUP_RAMP_MS`) to reduce dead-stop current spikes.
  * Complementary IMU filter (`α = 0.996`), gyro D-term EMA filter (`α = 0.70`), and `1 kHz` deadzone-compensated L298N PWM (ESP32 Core 2.x and 3.x compatible).

---

## Repository Contents

| File | Purpose |
| :--- | :--- |
| `SelfBalancingRobot_with_phone.ino` | 200 Hz control loop, state machine, slew-limited drive/turn mixing, and Serial CLI |
| `config.h` | Pinout, geometry, IMU orientation, PID/velocity gains, remote drive limits, and Wi-Fi AP settings |
| `imu_mpu6050.h` | Register-level MPU6050 driver, gyro calibration, complementary filter, and fault detection |
| `encoders.h` | `IRAM_ATTR` quadrature encoder ISRs and 50 Hz EMA-filtered RPM calculation |
| `motors.h` | L298N motor driver with Core 2.x/3.x LEDC PWM, deadzone compensation, and scaling |
| `wireless_telemetry.h` | Core-0 SoftAP server, `/api/drive` + `/api/cmd` + `/api/status`, and mobile tilt-control UI |

---

## Hardware & Wiring

### Bill of Materials
* **MCU:** ESP32 DevKit V1 (`DOIT ESP32 DEVKIT V1`)
* **IMU:** MPU6050 (GY-521), mounted upside-down (`+Z` pointing down, `IMU_Z_SIGN = -1.0f`)
* **Motors:** 2 × JGB37-3530 DC geared motors (12 V, 300 RPM, Hall quadrature encoders, `472` counts/rev)
* **Motor Driver:** L298N dual H-bridge (`ENA` and `ENB` jumpers **removed** for PWM)
* **Wheels & Power:** `70 mm` wheels, 3S Li-ion battery (`11.1 V` nominal), and a dedicated 5 V buck converter (`~5.2 V`) powering ESP32 `VIN`/`GND`

### Pin Mapping

| Subsystem | Module Pin | ESP32 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **L298N Left** | `IN1` / `IN2` / `ENA` | `26` / `27` / `25` | `1 kHz`, 10-bit LEDC PWM (`0..1023`) |
| **L298N Right** | `IN3` / `IN4` / `ENB` | `18` / `19` / `23` | `1 kHz`, 10-bit LEDC PWM (`0..1023`) |
| **MPU6050 IMU** | `SDA` / `SCL` | `21` / `22` | `100 kHz` I²C (`0x68`), `3V3` + dedicated star `GND` to ESP32 |
| **Left Encoder** | `A` (ISR) / `B` (dir) | `13` / `14` | `3V3` powered, `INPUT_PULLUP`, `RISING` ISR |
| **Right Encoder** | `A` (ISR) / `B` (dir) | `32` / `33` | `3V3` powered, `INPUT_PULLUP`, `RISING` ISR |

---

## Getting Started (Arduino IDE)

1. Clone into a folder matching the sketch name (required by Arduino IDE):
   ```bash
   git clone https://github.com/Ahhsaaaaan/self-balancing-robot-phone-control.git SelfBalancingRobot_with_phone
   ```
2. Install the **esp32** board package by *Espressif Systems* in Arduino IDE.
3. Open `SelfBalancingRobot_with_phone/SelfBalancingRobot_with_phone.ino`.
4. Select **DOIT ESP32 DEVKIT V1** (or **ESP32 Dev Module**) and upload.
5. Keep the robot stationary for `~1 s` on boot while the MPU6050 calibrates gyro bias.

---

## Android Chrome Setup (One-Time for Motion Sensors)

Android Chrome blocks `DeviceOrientationEvent` / `DeviceMotionEvent` on plain `http://` origins such as `http://192.168.4.1`. If the Tilt Drive panel shows **NO SENSOR**:

1. Open `chrome://flags/#unsafely-treat-insecure-origin-as-secure` in Android Chrome.
2. Add `http://192.168.4.1` in the text box.
3. Set the flag to **Enabled** and tap **Relaunch**.
4. Reconnect to the `SelfBalanceBot` Wi-Fi network and reload `http://192.168.4.1`.

---

## Driving & Control Flow

1. Power on the robot and connect your phone to Wi-Fi **`SelfBalanceBot`** (password **`12345678`**; disable mobile data if your phone fails to route `192.168.4.1`).
2. Open **`http://192.168.4.1`** in Android Chrome and confirm the robot is in `BALANCING` with `Velocity FB: ON`.
3. Hold the phone comfortably in portrait orientation and tap **Calibrate Rest**.
4. Start with **Max RPM** at `60` (or `40` indoors) and **Max Turn** at `180`, then tap **Tilt Drive: OFF → ON**.
5. Pitch forward/back to drive and roll left/right to steer; tap **STOP (s)** or **Tilt Drive: ON → OFF** to halt immediately.

### Serial & Web Commands

In addition to live dashboard buttons/inputs and `/api/drive?v=<rpm>&t=<turn>`, the firmware accepts these commands over the dashboard raw command box or USB Serial (`115200` baud):

| Command | Action |
| :--- | :--- |
| `m<rpm>` | Set target drive RPM directly (e.g. `m40`, `m-40`, `m0`) |
| `y<pwm>` | Set differential turn PWM directly (e.g. `y150`, `y-150`, `y0`) |
| `p<val>` / `i<val>` / `d<val>` | Live-tune inner balance `Kp` / `Ki` / `Kd` |
| `o<val>` | Set mechanical balance angle offset in degrees (`-20° .. +20°`) |
| `v1` / `v0` | Enable / disable outer encoder velocity feedback |
| `vp<val>` / `vi<val>` | Live-tune outer velocity `Kp` / `Ki` |
| `t1` / `t0` | Enable / disable Serial telemetry output |
| `s` | Emergency stop (motors cut until `r` or `u`) |
| `r` | Arm / resume balancing (triggers stand-up if fallen within `±45°`) |
| `u` | Trigger stand-up sequence (`STATE_STANDING_UP`) |
| `c` | Re-run MPU6050 gyro bias calibration (hold robot still) |
| `z` | Reset encoder counts to `0` |
| `?` | Print current gains and command help to Serial |

---

## Default Tuned Parameters (`config.h`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `DEFAULT_BALANCE_OFFSET_DEG` | `-1.50f` | Center-of-gravity upright angle offset |
| `DEFAULT_KP` / `KI` / `KD` | `115.0f` / `80.0f` / `7.5f` | Inner angle PID gains (`PID_INTEGRAL_MAX_PWM = 150.0f`) |
| `DEFAULT_VELOCITY_FB_ENABLE` | `true` | Outer encoder velocity PI loop enabled on boot |
| `VELOCITY_KP` / `VELOCITY_KI` | `0.07f` / `0.09f` | Outer velocity PI gains (`±5°` integral, `±8°` total trim) |
| `REMOTE_MAX_RPM` / `VEL_SLEW` | `150.0f` / `180.0f` | Max remote target RPM and velocity ramp rate (`RPM/s`) |
| `REMOTE_MAX_TURN_PWM` / `TURN_SLEW` | `280.0f` / `700.0f` | Max differential steering PWM and turn ramp rate (`PWM/s`) |
| `REMOTE_CMD_TIMEOUT_MS` | `500` | Watchdog timeout resetting drive/turn targets to `0` |
| `STANDUP_KP` / `KD` / `MAX_PWM` | `60.0f` / `2.8f` / `850.0f` | Auto-stand-up PD lift gains with `60 ms` `STANDUP_RAMP_MS` |
| `FALL_ANGLE_DEG` / `FLOOR_REST_HOLD_MS` | `30.0f` / `80` | Fast fall / floor-rest motor cutoff thresholds |
