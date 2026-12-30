# Changelog

## 2.0.0 (2026-12-30) — ArmPilot Rebrand, Firmware & Features
Maintained by `m-zeeshanbaitussalam`.

### Added
- Missing Arduino Uno + PCA9685 firmware (`arm_firmware/arm_firmware.ino`) with smooth stepping, angle limits, PCA9685 startup check, and `STOP` command.
- Live joint sliders in the GUI.
- Motion Recorder & Replay with loop mode and JSON save/load.
- Emergency Stop (`Space` key and button).
- Angle sync button (`?`) and `ANGLES ...` response parser.
- Speed sync (`V<speed>`) when pressing `+` / `-`.
- One-click **Reconnect** button.

### Fixed
- Serial port is no longer opened at import time.
- Timeout detection now uses `last_rx_at` instead of fragile log line index checks.
- On-screen hold buttons ignore presses until the Arduino reports `READY`.
