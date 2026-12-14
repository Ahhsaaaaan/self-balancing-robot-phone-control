# ESP32 Self-Balancing Robot (Phone-Tilt Control)

Firmware for a two-wheeled ESP32 self-balancing robot that lets you drive and steer wirelessly by tilting your Android phone in Chrome. Includes full PID balance control, encoder velocity hold, auto-stand-up, and a live Wi-Fi tuning dashboard with no external app or third-party Arduino libraries required.

---

## Features

* **Phone-Tilt Driving & Steering:** Tilt your phone forward/backward to drive and left/right to steer directly from Android Chrome over the robot's Wi-Fi hotspot.
* **Rest Calibration & Custom Controls:** Calibrate any comfortable holding angle as neutral, tune max speed, steering sensitivity, deadbands, and axis inversion, and view a live 2D tilt gauge.
* **Built-In Drive Safety:** Tilt control starts off by default, ramps speed and steering smoothly, prioritizes balance over turning, and stops automatically on connection loss, tab switch, or emergency stop.
* **Dual-Loop Balance & Auto-Stand-Up:** Combines inner tilt PID with outer encoder velocity feedback to resist pushes, plus soft-start auto-stand-up from a fallen position.
* **Live Wi-Fi Dashboard & Serial Tuning:** Tune PID and velocity gains, arm or stop the robot, and monitor live telemetry from your phone browser or USB Serial Monitor.

---

## Repository Contents

| File | Purpose |
| :--- | :--- |
| `SelfBalancingRobot_with_phone.ino` | Main control loop, state machine, drive/turn mixing, and Serial CLI |
| `config.h` | Pin definitions, IMU orientation, PID/velocity gains, remote drive limits, and Wi-Fi settings |
| `imu_mpu6050.h` | MPU6050 driver, startup gyro calibration, complementary filter, and fault checks |
| `encoders.h` | Quadrature encoder interrupt counting and smoothed wheel RPM calculation |
| `motors.h` | L298N motor driver with PWM setup, deadzone compensation, and left/right scaling |
| `wireless_telemetry.h` | Wi-Fi SoftAP web server, drive endpoint, and mobile phone-tilt dashboard |

---

## Hardware & Wiring

### Components
* **Microcontroller:** ESP32 DevKit V1 (`DOIT ESP32 DEVKIT V1`)
* **IMU:** MPU6050 (GY-521)
* **Motors:** 2 × JGB37-3530 12 V 300 RPM DC geared motors with quadrature encoders
* **Motor Driver:** L298N dual H-bridge (`ENA` and `ENB` jumpers removed for PWM)
* **Wheels & Power:** `70 mm` wheels, 3S Li-ion battery (`11.1 V` nominal), and a dedicated 5 V buck converter powering ESP32 `VIN`/`GND`

### Pin Mapping

| Subsystem | Module Pin | ESP32 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **L298N Left** | `IN1` / `IN2` / `ENA` | `26` / `27` / `25` | `1 kHz`, 10-bit PWM (`0..1023`) |
| **L298N Right** | `IN3` / `IN4` / `ENB` | `18` / `19` / `23` | `1 kHz`, 10-bit PWM (`0..1023`) |
| **MPU6050 IMU** | `SDA` / `SCL` | `21` / `22` | `100 kHz` I²C (`0x68`), `3V3` + dedicated `GND` to ESP32 |
| **Left Encoder** | `A` / `B` | `13` / `14` | `3V3` powered, `INPUT_PULLUP` |
| **Right Encoder** | `A` / `B` | `32` / `33` | `3V3` powered, `INPUT_PULLUP` |

---

## Getting Started (Arduino IDE)

1. Clone into a folder matching the sketch name (required by Arduino IDE):
   ```bash
   git clone https://github.com/Ahhsaaaaan/self-balancing-robot-phone-control.git SelfBalancingRobot_with_phone
   ```
2. Install the **esp32** board package by *Espressif Systems* in Arduino IDE.
3. Open `SelfBalancingRobot_with_phone/SelfBalancingRobot_with_phone.ino`.
4. Select **DOIT ESP32 DEVKIT V1** (or **ESP32 Dev Module**) and upload.
5. Keep the robot still for ~1 second at power-on while the IMU calibrates.

---

## Android Chrome Setup (One-Time)

Android Chrome blocks phone motion sensors on plain `http://` pages. If the dashboard shows **NO SENSOR**:

1. Open `chrome://flags/#unsafely-treat-insecure-origin-as-secure` in Android Chrome.
2. Add `http://192.168.4.1` in the text box.
3. Set it to **Enabled** and tap **Relaunch**.
4. Reconnect to `SelfBalanceBot` and reload `http://192.168.4.1`.

---

## How to Drive & Commands

1. Connect your phone to Wi-Fi **`SelfBalanceBot`** (password **`12345678`**; turn off mobile data if `192.168.4.1` does not load).
2. Open **`http://192.168.4.1`** in Chrome and wait until the robot is `BALANCING`.
3. Hold your phone comfortably and tap **Calibrate Rest**.
4. Tap **Tilt Drive: OFF → ON**, then pitch forward/back to drive and tilt left/right to steer.
5. Tap **STOP (s)** or **Tilt Drive: ON → OFF** to stop immediately.

### Serial & Web Commands

Commands can be sent from the dashboard's raw input box or USB Serial Monitor (`115200` baud):

| Command | Action |
| :--- | :--- |
| `m<rpm>` | Set target drive speed directly (e.g. `m40`, `m-40`, `m0`) |
| `y<pwm>` | Set steering offset directly (e.g. `y150`, `y-150`, `y0`) |
| `p<val>` / `i<val>` / `d<val>` | Live-tune inner balance `Kp` / `Ki` / `Kd` |
| `o<val>` | Set mechanical balance angle offset in degrees |
| `v1` / `v0` | Enable / disable outer encoder velocity feedback |
| `vp<val>` / `vi<val>` | Live-tune outer velocity `Kp` / `Ki` |
| `t1` / `t0` | Enable / disable Serial telemetry output |
| `s` | Emergency stop (motors off until `r` or `u`) |
| `r` | Arm / resume balancing (or stand up if fallen) |
| `u` | Trigger auto-stand-up |
| `c` | Recalibrate MPU6050 gyro (hold robot still) |
| `z` | Reset encoder counts to `0` |
| `?` | Print current settings and command help to Serial |

---

## Default Tuned Parameters (`config.h`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `DEFAULT_BALANCE_OFFSET_DEG` | `-1.50f` | Upright balance angle offset |
| `DEFAULT_KP` / `KI` / `KD` | `115.0f` / `80.0f` / `7.5f` | Inner angle PID gains |
| `DEFAULT_VELOCITY_FB_ENABLE` | `true` | Outer velocity hold enabled on boot |
| `VELOCITY_KP` / `VELOCITY_KI` | `0.07f` / `0.09f` | Outer velocity PI gains |
| `REMOTE_MAX_RPM` / `VEL_SLEW` | `150.0f` / `180.0f` | Max drive RPM and acceleration ramp rate |
| `REMOTE_MAX_TURN_PWM` / `TURN_SLEW` | `280.0f` / `700.0f` | Max steering PWM and turn ramp rate |
| `REMOTE_CMD_TIMEOUT_MS` | `500` | Watchdog timeout resetting drive/turn targets to `0` |
| `STANDUP_KP` / `KD` / `MAX_PWM` | `60.0f` / `2.8f` / `850.0f` | Auto-stand-up PD gains with `60 ms` soft-start ramp |
| `FALL_ANGLE_DEG` / `FLOOR_REST_HOLD_MS` | `30.0f` / `80` | Fall / floor-rest motor cutoff thresholds |
