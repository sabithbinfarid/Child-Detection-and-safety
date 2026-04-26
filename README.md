# Child Detection and Safety System (ESP32)

This project is an in-vehicle child detection and safety system built with ESP32.
It combines multiple sensors and communication channels to detect a child left in a vehicle, trigger staged alerts, and monitor dangerous temperature conditions.

## Features

- Multi-sensor detection logic using:
  - HC-SR04 ultrasonic distance
  - HLK-LD2510C mmWave human detection (OUT pin)
  - 3 IR sensors
  - Seatbelt/touch sensor
- Staged alert escalation after sustained detection:
  - 20s: child confirmed + buzzer
  - 30s: Telegram alert
  - 40s: SMS alert
  - 50s: phone call
- Temperature safety logic (DHT11):
  - After child confirmation, if temperature exceeds threshold:
    - Fan turns ON immediately
    - Telegram + SMS + call alert sent
    - Alerts repeat with cooldown while danger persists
  - When temperature returns safe:
    - Fan turns OFF
    - Safe notification sent once
- Blynk dashboard integration for live monitoring.

## Hardware Used

- ESP32
- SIM900A GSM module
- HLK-LD2510C mmWave radar module
- HC-SR04 ultrasonic sensor
- DHT11 temperature sensor
- 3x IR sensors
- TTP223 touch sensor (seatbelt status input)
- Buzzer
- Fan + driver/relay as required
- Stable power supply for all modules

## Detection Condition

Detection is considered valid only when all conditions are true at the same time:

- Sonar distance is less than 6 cm
- mmWave OUT pin is HIGH (human presence)
- All three IR sensors read HIGH (clear)
- Seatbelt pin reads HIGH (buckled)

If this condition breaks at any point, the timer and milestone flags reset completely.

## Alert Timeline

- Less than 20s: timer running, not confirmed
- At or after 20s: child confirmed, buzzer beeps once (1 second), temperature monitoring starts
- At or after 30s: Telegram message sent (once)
- At or after 40s: SMS sent (once)
- At or after 50s: phone call placed (once)

## Temperature Danger Logic

- Temperature threshold: 40 C
- Active only after child is confirmed (20s milestone)
- If temperature is above threshold:
  - Fan ON
  - Immediate danger notifications (Telegram + SMS + call)
  - Re-alert every cooldown interval (60s) while still dangerous and child remains detected
- If temperature goes safe again:
  - Fan OFF
  - One safe-state message is sent

## Pin Mapping

From the sketch configuration:

- GSM SIM900A:
  - RX: GPIO16
  - TX: GPIO17
- HLK-LD2510C:
  - Radar RX: GPIO22
  - Radar TX: GPIO21
  - OUT pin: GPIO18
- IR sensors:
  - IR1: GPIO15
  - IR2: GPIO23
  - IR3: GPIO33
- DHT11: GPIO32
- HC-SR04:
  - TRIG: GPIO4
  - ECHO: GPIO19
- Fan control: GPIO27
- Buzzer: GPIO26
- Seatbelt input: GPIO25

## Blynk Virtual Pins

- V0: sonar distance (cm)
- V1: temperature (C)
- V2: child detected
- V3: seatbelt buckled
- V4: mmWave human detected
- V5: IR clear state
- V6: fan status
- V7: alert level
- V8: notification log terminal

## Software Libraries

Install these libraries in Arduino IDE/PlatformIO:

- WiFi (ESP32 core)
- HTTPClient
- DHT sensor library
- Blynk (BlynkSimpleEsp32)

Also ensure ESP32 board support package is installed.

## Setup

1. Open `complete.ino` in Arduino IDE.
2. Install required libraries.
3. Select an ESP32 board and correct COM port.
4. Update configuration values in code:
   - WiFi SSID/password
   - Blynk template/auth token
   - Telegram bot token and chat ID
   - Phone number for SMS/call
5. Wire sensors/modules according to pin map.
6. Upload the sketch.
7. Open Serial Monitor at 115200 baud to observe logs.
8. Verify Blynk dashboard widgets are mapped to V0-V8.

## Security Note

The current sketch contains hardcoded secrets (WiFi credentials, Blynk token, Telegram bot token/chat ID, phone number).
For production use:

- Rotate/regenerate all exposed credentials.
- Move secrets to a private config header that is not committed.
- Add that secrets file to `.gitignore`.

## Repository

GitHub: https://github.com/sabithbinfarid/Child-Detection-and-safety
