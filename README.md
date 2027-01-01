# ESP32 LoRa Digital Walkie-Talkie (Opus + SX1262)

A half-duplex digital walkie-talkie built on the **ESP32** using **LoRa (SX1262 / DX-LR30)** at **915 MHz**, **Opus SILK** wideband voice compression, and **Wi-Fi Over-The-Air (OTA)** firmware updates.

---

## Features

* **Wideband Digital Audio:** 16 kHz audio sampling compressed to 12 kbps CBR using **Opus SILK** (`OPUS_APPLICATION_VOIP`) with In-Band Forward Error Correction (FEC) for clear speech over RF.
* **Audio Conditioning Pipeline:** Built-in 150 Hz high-pass filter, 4 kHz low-pass filter, Automatic Gain Control (AGC), soft-knee limiter, and a 240 ms hold noise gate.
* **High-Speed LoRa Link:** Uses **SF6, 500 kHz bandwidth, CR 4/5** at up to **+22 dBm** TX power with boosted RX gain (`0x96`) for low-latency (~20 ms airtime) 40 ms audio frames.
* **3 Selectable ISM Channels:** Switch between **906.5 MHz**, **915.0 MHz**, and **923.5 MHz** on the fly.
* **Roger Beep & Audio Feedback:** Transmits a 1000 Hz Roger Beep over RF upon PTT release and plays a local 2000 Hz confirmation chirp.
* **Wi-Fi OTA Updates:** Press the onboard `BOOT` button to pause radio operations, connect to Wi-Fi, and pull updated firmware binaries over HTTP.

---

## Hardware Bill of Materials (BOM)

* **Microcontroller:** ESP32 Development Board
* **RF Transceiver:** DX-LR30 (Semtech SX1262 915 MHz LoRa module)
* **Microphone:** DMM-4026 Omnidirectional I2S MEMS Microphone
* **Audio Amplifier:** MAX98357A I2S Class-D Amplifier + Speaker
* **Controls:** Momentary Push-to-Talk (PTT) switch

---

## Pinout & Wiring

### Shared I2S Audio Bus (DMM-4026 Mic & MAX98357A Amp)

| Function | ESP32 GPIO | Connected Device Pin |
| :--- | :--- | :--- |
| **I2S Bit Clock (BCLK)** | `GPIO 22` | Mic `BCLK` & Amp `BCLK` |
| **I2S Word Select (WS / LRC)** | `GPIO 21` | Mic `WS` & Amp `LRC` |
| **I2S Data In (Mic)** | `GPIO 34` | DMM-4026 `DATA` |
| **I2S Data Out (Speaker)** | `GPIO 17` | MAX98357A `DIN` |
| **Amp Shutdown (SD)** | `GPIO 16` | MAX98357A `SD` (`HIGH` = Active, `LOW` = Mute) |

### LoRa Transceiver (DX-LR30 900M22S/ SX1262)

| Function | ESP32 GPIO | SX1262 Pin |
| :--- | :--- | :--- |
| **SPI SCK** | `GPIO 18` | `SCK` |
| **SPI MISO** | `GPIO 19` | `MISO` |
| **SPI MOSI** | `GPIO 23` | `MOSI` |
| **SPI Chip Select (NSS)** | `GPIO 27` | `NSS` |
| **Reset** | `GPIO 26` | `RST` |
| **Busy** | `GPIO 25` | `BUSY` |
| **Interrupt (DIO1)** | `GPIO 14` | `DIO1` |
| **RX Enable** | `GPIO 32` | `RXEN` |
| **TX Enable** | `GPIO 33` | `TXEN` |

### Buttons & Status Indicator

| Function | ESP32 GPIO | Notes |
| :--- | :--- | :--- |
| **Push-to-Talk (PTT)** | `GPIO 13` | Active `LOW` (internal pull-up enabled) |
| **BOOT / Mode Button** | `GPIO 0` | Onboard `BOOT` button (Channel switch & OTA trigger) |
| **Status LED** | `GPIO 2` | Onboard Blue LED |

---

## Controls & LED Status Codes

### Button Controls
* **Hold `PTT` (`GPIO 13`):** Transmit voice; release to send the 1000 Hz Roger Beep.
* **Double-Click `BOOT` (`GPIO 0` within 400 ms):** Cycle through the 3 RF channels:
  * **Channel 1:** `906.5 MHz` (LED blinks **1 time**)
  * **Channel 2:** `915.0 MHz` (LED blinks **2 times**)
  * **Channel 3:** `923.5 MHz` (LED blinks **3 times**)
* **Single-Click `BOOT` (`GPIO 0`):** Toggle Wi-Fi OTA update mode ON/OFF.

### Onboard LED (`GPIO 2`) Patterns
* **OFF:** Idle / Listening
* **Solid ON:** Transmitting (`PTT` held)
* **Slow Blink (every 3 seconds):** Actively receiving voice packets
* **Fast Blink (every 500 ms):** Wi-Fi OTA update mode active
* **2 Quick Flashes:** SX1262 TX timeout error (`DIO1` did not trigger)
* **3 Quick Flashes:** OTA update succeeded (device will reboot automatically)

---

## Getting Started (ESP-IDF)

### 1. Prerequisites
* **ESP-IDF** (v5.x recommended) configured in VS Code or terminal.
* **libopus** component added to your ESP-IDF project (`components/opus` or via ESP Component Registry).

### 2. Configure Wi-Fi & OTA Server

1. Copy `main/secrets.example.h` and rename the copy to `main/secrets.h`.
2. Open `main/secrets.h` and enter your actual Wi-Fi credentials and local OTA server IP:
   ```c
   #define WIFI_SSID        "Your_WiFi_SSID"
   #define WIFI_PASS        "Your_WiFi_Password"
   #define OTA_FIRMWARE_URL "http://0.xx"
   ```
*(Note: `main/secrets.h` is listed in `.gitignore` so your private credentials will never be committed to Git.)*
### 3. Build & Flash
```bash
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

### 4. Using Wi-Fi OTA Updates
1. Build your updated firmware (`idf.py build`) to generate `build/Digital_walkie_talkie.bin`.
2. Host your project directory using a local HTTP server (e.g., `python -m http.server 8080`).
3. Single-click the **BOOT** button on your ESP32 (`GPIO 0`). The LED will blink every 500 ms while it connects to Wi-Fi, downloads the `.bin` file, blinks 3 times, and reboots into the new firmware.

## License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.