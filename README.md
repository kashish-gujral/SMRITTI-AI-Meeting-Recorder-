# Meeting Recorder for ESP32-C3 SuperMini

A compact, self-contained meeting recorder built on the ESP32-C3 SuperMini and INMP441 I²S microphone.  
The device records audio in short segments, transcribes speech using ElevenLabs, and generates structured meeting notes with Google Gemini. Everything is controlled through a simple web interface accessible from any phone or computer.

No SD card, external display, or additional hardware is required (an optional push button is supported for start/stop control).

---

## Features

- Continuous recording in 15-second segments stored in onboard flash
- Real-time speech-to-text via ElevenLabs (`scribe_v1`)
- Automatic or on-demand meeting summaries powered by Google Gemini
- Built-in web interface (no app installation needed)
- Optional physical button for start/stop recording
- Light and Dark themes
- Selectable summary language (English, Punjabi, Hindi, Hinglish, or match transcript)
- Live transcript view during recording
- Microphone diagnostics and level testing
- Persistent SoftAP for easy recovery access

---

## Hardware Requirements

| Component               | Notes                              |
|-------------------------|------------------------------------|
| ESP32-C3 SuperMini      | 4 MB flash version recommended     |
| INMP441 MEMS microphone | I²S interface                      |
| Push button (optional)  | Connected to GPIO7                 |
| USB cable               | Reliable data + power cable        |

### Wiring

| INMP441 Pin | ESP32-C3 SuperMini |
|-------------|--------------------|
| VDD         | 3V3                |
| GND         | GND                |
| SCK (BCLK)  | GPIO4              |
| WS (LRCL)   | GPIO5              |
| SD          | GPIO6              |
| L/R         | GND                |

**Optional record button:** Connect a momentary push button between **GPIO7** and **GND**.

> Recommendation: Solder the microphone header pins. Loose connections are the most common source of intermittent audio issues.

---

## Software Setup

### Prerequisites
- Arduino IDE
- Board package: **esp32 by Espressif** (v3.x)
- Library: **ArduinoJson** (v7.x)

### Board Configuration
| Setting              | Value                              |
|----------------------|------------------------------------|
| Board                | ESP32C3 Dev Module                 |
| USB CDC On Boot      | Enabled                            |
| Flash Size           | 4MB                                |
| Partition Scheme     | No OTA (2MB APP / 2MB SPIFFS)      |

Upload the sketch `MeetingRecorder_C3.ino`.  
Serial Monitor baud rate: **115200**.

---

## Initial Configuration

1. Power the board.
2. Connect to the Wi-Fi network `MeetingRecorder-Setup` (password: `12345678`).
3. Navigate to [http://192.168.4.1](http://192.168.4.1).
4. Enter your 2.4 GHz home Wi-Fi credentials, ElevenLabs API key, and Google AI Studio key.
5. Click **Save and restart**.

After restart, the board joins your home network. The current IP address is displayed in the footer of every page. You can also try `http://meetingrec.local`.

The SoftAP remains active at all times as a recovery access point.

---

## Usage

| Action                    | How                                      |
|---------------------------|------------------------------------------|
| Start / Stop recording    | Web interface or physical button (GPIO7) |
| View live transcript      | Record page (auto-refreshes)             |
| Generate / regenerate notes | Meetings page                          |
| Download transcript       | Meetings page → Download                 |
| Change theme              | Footer link or Settings                  |
| Test microphone           | Settings → Microphone test               |

---

## Configuration Options

Available in **Settings**:

- Microphone volume boost (2–32)
- Audio quality: Light (8 kHz) or Best (16 kHz)
- Default summary language
- Wi-Fi transmit power
- Time zone offset
- Theme (Light / Dark)

---

## Security Notes

- API keys are stored in the ESP32 Preferences namespace and are **not** present in the source code.
- The SoftAP password is fixed (`12345678`). Change it in the code if stronger protection is required.
- HTTPS certificate verification is currently disabled (`setInsecure`).
- The web interface does not implement authentication.

---

## Known Limitations

- No speaker diarization
- Possible word truncation at 15-second segment boundaries
- Some ESP32-C3 SuperMini boards exhibit limited RF performance; lower TX power (default 5 dBm) is recommended
- Certificate pinning / secure storage of keys is not yet implemented

---

## License

This project is released under the **MIT License**.

---

## Acknowledgments

Developed through iterative testing on real hardware.  
Built with the excellent open-source ecosystem surrounding the ESP32 platform.
