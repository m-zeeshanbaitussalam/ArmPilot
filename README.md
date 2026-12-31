# ArmPilot v2.0

**6-DOF Arduino Uno + PCA9685 Robotic Arm Controller & Firmware**

An upgraded, bug-fixed, and rebranded version of `Coderguy180/robotic-arm` — now including the **missing Arduino firmware**, live sliders, Record & Replay with JSON save/load, Emergency Stop, automatic reconnect, and angle syncing.

Maintained by **[m-zeeshanbaitussalam](https://github.com/m-zeeshanbaitussalam)**.

![ArmPilot 6-DOF Robotic Arm](arm_photo.jpeg)

---

## What Was Fixed & Added

### Bugs Fixed
- **Added missing Arduino firmware** (`arm_firmware/arm_firmware.ino`) — the original repository referenced `robotic_arm/robotic_arm.ino` in the README, but the file was missing.
- **Synced actual angles (`ANGLES ...`)** — the UI now parses `?` responses from the Arduino.
- **Safer serial lifecycle** — `serial.Serial` is no longer opened at module import time; errors are handled cleanly inside the GUI with a **Reconnect** button.
- **Reliable reply timeout** — tracks `last_rx_at` instead of checking `log.index("end-1c") == "1.0"`.
- **Guarded on-screen buttons** — buttons no longer queue held keys before `READY`.

### New Features
- **Live Joint Sliders** for direct angle control alongside keyboard and button controls.
- **Motion Recorder & Replay** — save poses, play/loop sequences, and export/import JSON files.
- **Emergency Stop (`Space` / red button)** — immediately halts all servos at their current positions (`STOP`).
- **Sync Angles (`?`)** button to pull actual servo positions from the Arduino.
- **Speed sync** — `+` / `-` updates both the UI step size and the Arduino's `V<speed>`.
- **Reconnect button** — recover from USB disconnects without restarting the app.

---

## Quick Start

### 1. Upload Firmware
1. Open [`arm_firmware/arm_firmware.ino`](arm_firmware/arm_firmware.ino) in Arduino IDE.
2. Install **Adafruit PWM Servo Driver Library** via Library Manager.
3. Select **Arduino Uno** and upload.

### 2. Run ArmPilot
```bash
pip install -r requirements.txt
python armpilot.py
```
Or specify a port: `python armpilot.py COM15`

---

## Controls

| Key | Action |
|---|---|
| `←` / `→` | Base |
| `↑` / `↓` | Shoulder |
| `W` / `S` | Elbow |
| `A` / `D` | Wrist pitch |
| `Q` / `E` | Wrist roll |
| `Z` / `X` | Gripper |
| `H` | Home |
| `Space` | Emergency Stop |
| `+` / `-` | Faster / slower |
| `Esc` | Quit |

## Serial Protocol (115200 baud)

| Command | Action |
|---|---|
| `S<ch>:<angle>` | Move one servo (0–5) |
| `A <a0> ... <a5>` | Move all 6 servos |
| `V<speed>` | Set degrees per 20 ms step (0.5–10.0) |
| `H` | Go home |
| `?` | Print current angles (`ANGLES ...`) |
| `STOP` | Freeze targets at current positions |

---

## License

MIT — see [LICENSE](LICENSE).
Original project by Shrivardhan Gamji (`Coderguy180`); ArmPilot v2.0 firmware, bug fixes, features, and rebrand by [m-zeeshanbaitussalam](https://github.com/m-zeeshanbaitussalam).
