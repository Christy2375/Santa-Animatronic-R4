# 🎅 Santa Animatronic R4

A WiFi-enabled interactive Santa Claus animatronic built around the
Arduino UNO R4 WiFi.

The system combines servo motion control, current monitoring, audio,
LED animation, WiFi connectivity and an automated continuous Christmas
show.

## 🚀 Features

- Arduino UNO R4 WiFi
- 3-axis servo motion
- ServoEasing smooth motion
- Wave arm
- Rope-pulling arm
- Head movement
- ACS712 current monitoring
- Servo stall detection
- Automatic jam recovery
- DFPlayer Mini audio
- Arduino UNO R4 12×8 LED Matrix
- WiFi connectivity
- Web dashboard
- OTA firmware update
- EEPROM configuration storage
- CRC-protected configuration
- Backup EEPROM configuration
- Non-blocking motion state machine
- Priority motion queue
- Continuous Christmas show
- Emergency stop
- Diagnostics
- WiFi reconnection

## 🧠 System

The controller is based on an Arduino UNO R4 WiFi.

### Motion

Three servo axes are controlled:

1. Wave
2. Rope
3. Head

Servo motion uses easing to provide smooth mechanical movement.

### Safety

ACS712 current sensors monitor the servo loads.

If excessive current is detected:

1. Motion is stopped.
2. The axis enters recovery.
3. The servo reverses by the configured recovery angle.
4. The system waits.
5. Normal operation resumes.

## 🔊 Audio

A DFPlayer Mini provides the Santa audio effects and music.

The DFPlayer BUSY signal is used for audio synchronization.

## 🌐 WiFi

The Arduino UNO R4 WiFi provides:

- Web dashboard
- OTA updates
- Network diagnostics
- Automatic WiFi reconnection

## 💡 LED Matrix

The built-in Arduino UNO R4 WiFi LED matrix provides system status and
Santa animations.

## 🔌 Hardware

Main components:

- Arduino UNO R4 WiFi
- 3 × high-torque servo motors
- 3 × ACS712 current sensors
- DFPlayer Mini
- microSD card
- Speaker
- External servo power supply
- Servo power distribution
- Emergency stop
- Mechanical linkage system

## 📌 Pinout

See:

`docs/PINOUT.md`

## 📦 Material List

See:

`docs/MATERIAL_LIST.md`

## ⚠️ Power

Servo motors must NOT be powered directly from the Arduino.

Use a separate appropriately rated servo power supply.

The Arduino ground and servo power ground must share a common reference.

## 🎄 Show Sequence

Power ON

↓

Startup

↓

Welcome

↓

Ho Ho Ho

↓

Wave

↓

Merry Christmas

↓

Rope Pull

↓

Head Movement

↓

Return Home

↓

Idle

↓

Repeat

The show continues automatically until the system is powered off or
stopped.

## 🛠 Development

Arduino IDE 2.3.10

Target:

Arduino UNO R4 WiFi

Required libraries should be installed through the Arduino Library
Manager or their official repositories.

## 📜 License

MIT License
