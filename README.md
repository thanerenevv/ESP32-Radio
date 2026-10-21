# ESP32 DIY Walkie-Talkie

A DIY walkie-talkie built on the ESP32 microcontroller featuring real-time, half-duplex (push-to-talk) voice communication using NRF24L01 radio modules, ADPCM audio compression, authenticated ChaCha20-Poly1305 link encryption, and an OLED display interface.

## Features

- **Real-time Voice**: Half-duplex push-to-talk voice with ADPCM compression (4:1) and a packet-loss-concealing jitter buffer
- **Encrypted + Authenticated Link**: ChaCha20 encryption of the audio payload and a Poly1305 tag on every packet, so casual listeners can't eavesdrop and corrupted, forged or wrong-key packets are dropped (see [Security](#security))
- **11 Channels** with editable names, all inside the 2.4 GHz ISM band (2405–2475 MHz)
- **Channel Scan**: hop the channel list and stop on the first active conversation
- **VOX** *(optional)*: hands-free voice-activated transmit (best with a headset)
- **TX Timeout**: automatically drops back to RX after 120 s of continuous transmit (anti-stuck-PTT / channel hog)
- **Persistent Settings**: volume, squelch, channel and VOX are saved to NVS and restored on boot
- **OLED Display**: 128x64 SSD1306 or SH1106 (selectable) with channel, battery, signal strength, scrolling menu, and a boot splash; dims and sleeps when idle and wakes on PTT or incoming traffic
- **Battery Monitoring**: LiPo voltage, percentage (discharge-curve based), low/critical warnings and an automatic low-battery shutdown
- **Signal Quality Indicator**: 4-bar strength from the nRF24 carrier-detect flag + packet delivery rate
- **FreeRTOS Multitasking**: dedicated tasks for capture, transmit, receive, playback, and UI across both cores

## Hardware Requirements

| Component | Description |
|-----------|-------------|
| ESP32 Dev Board | Any ESP32 (classic, WROOM-style) development board |
| NRF24L01+ | 2.4GHz radio module (PA/LNA version recommended for better range) |
| OLED | 128x64 I2C OLED, SSD1306 or SH1106 controller |
| I2S Microphone | INMP441 or similar I2S MEMS microphone |
| I2S Amplifier | MAX98357A or similar I2S DAC/amp |
| Speaker | 4-8Ω speaker (match to amplifier) |
| LiPo Battery | 3.7V LiPo cell |
| Push Buttons | 5x momentary push buttons |

## Wiring Guide

### NRF24L01 Radio Module

| NRF24L01 Pin | ESP32 GPIO | Description |
|--------------|-----------|-------------|
| VCC | 3.3V | Power (3.3V only!) |
| GND | GND | Ground |
| CE | GPIO 4 | Chip Enable |
| CSN | GPIO 5 | SPI Chip Select |
| SCK | GPIO 18 | SPI Clock |
| MOSI | GPIO 23 | SPI Data In |
| MISO | GPIO 19 | SPI Data Out |

> **Note**: For better range, use an NRF24L01+PA/LNA module with external antenna. or even better, an E01C-2G4M27D for just 1.5$-2$ more.

### OLED Display (I2C)

| OLED Pin | ESP32 GPIO | Description |
|----------|-----------|-------------|
| VCC | 3.3V | Power |
| GND | GND | Ground |
| SCL | GPIO 22 | I2C Clock |
| SDA | GPIO 21 | I2C Data |

I2C Address: `0x3C`. Set `OLED_DRIVER_SH1106` in `include/config.h` to `1` if your module has an SH1106 controller (picture shifted by 2 pixels / garbage on the right edge with the default SSD1306 driver).

### I2S Speaker Amplifier (MAX98357A)

| Amplifier Pin | ESP32 GPIO | Description |
|---------------|-----------|-------------|
| VCC | 5V or 3.3V | Power (check module specs) |
| GND | GND | Ground |
| BCLK | GPIO 26 | Bit Clock |
| LRC | GPIO 25 | Word Select / LR Clock |
| DIN | GPIO 27 | Data Input |

### I2S Microphone (INMP441)

| Microphone Pin | ESP32 GPIO | Description |
|----------------|-----------|-------------|
| VDD | 3.3V | Power |
| GND | GND | Ground |
| SCK | GPIO 14 | Serial Clock |
| WS | GPIO 33 | Word Select |
| SD | GPIO 32 | Serial Data |
| L/R | GND | Left channel (or VDD for right) |

### Push Buttons

All buttons are active LOW (connect to GND when pressed). Use the internal pull-ups only.

| Button | ESP32 GPIO | Function |
|--------|-----------|----------|
| UP | GPIO 13 | Navigate up / Increase value / next channel |
| DOWN | GPIO 12 | Navigate down / Decrease value / previous channel |
| BACK | GPIO 2 | Go back / Exit menu |
| SELECT | GPIO 15 | Enter menu / Confirm selection |
| PTT | GPIO 16 | Push-to-Talk (hold to transmit) |

### Battery Monitoring

Uses a voltage divider to measure LiPo battery voltage.

| Component | Connection |
|-----------|------------|
| ADC Input | GPIO 34 |
| R1 | 100kΩ (Battery+ to ADC) |
| R2 | 100kΩ (ADC to GND) |
| C1 | ~100 nF (ADC to GND) |

```
Battery+ ──[R1 100kΩ]──┬──[R2 100kΩ]── GND
                       │
                       ├──[C1 100nF]── GND
                       │
                    GPIO 34 (ADC)
```

This divider gives a 2:1 ratio, allowing measurement of up to ~6.6V with 3.3V ADC reference. The capacitor matters: the ESP32 ADC reads low and noisy through a high-impedance divider without it.

## Software Setup

### Prerequisites

- [PlatformIO](https://platformio.org/) installed
- ESP32 board support package

### Installation

1. Clone the repository:
   ```bash
   git clone https://github.com/thanerenevv/ESP32-Radio.git
   cd ESP32-Radio
   ```

2. **Create your own encryption key** (every unit must use the same one):
   ```bash
   cp include/secrets.h.example include/secrets.h
   python3 -c "import os;print(','.join('0x%02x'%b for b in os.urandom(32)))"   # paste the output into secrets.h
   ```
   `include/secrets.h` is git-ignored. Without it the firmware builds with a public default key, warns during the build and shows `DEFAULT KEY!` on the splash screen.

3. Build and flash:
   ```bash
   pio run -t upload
   ```

4. Monitor serial output (optional):
   ```bash
   pio device monitor
   ```

### Tests

The packet, crypto and ADPCM code is hardware independent and has host-side unit tests (RFC 8439 vectors for ChaCha20 and Poly1305, tamper/wrong-key rejection, ADPCM round trips):

```bash
pio test -e native
```

### Configuration

Edit `include/config.h` to customize:

- **Encryption**: `RADIO_ENCRYPTION` (on/off); the 256-bit key lives in `include/secrets.h`
- **Display**: `OLED_DRIVER_SH1106`
- **Radio Settings**: Channel list, channel names, PA level, data rate, pipe address
- **Audio Settings**: Sample rate (8000 Hz default), ADPCM packet sizing
- **Squelch**: threshold and hang time
- **VOX**: `VOX_ENABLE_DEFAULT`, `VOX_OPEN_ENERGY`, `VOX_HANG_MS`
- **TX Timeout**: `TOT_MS` (set `0` to disable)
- **Battery**: warning levels and shutdown threshold
- **Pin Assignments**: All GPIO pins can be remapped (mind the strapping-pin note below)
- **Default Values**: Volume (1–30), squelch (0–1700), default channel

## Usage

### Basic Operation

1. Power on the device
2. The display shows current channel, battery status, and RX mode
3. Hold the **PTT** button to transmit (TX indicator shows)
4. Release PTT to receive
5. **UP/DOWN** on the home screen change channel (not while transmitting)

### Menu Navigation

1. Press **SELECT** (or **BACK**) on the home screen to enter the settings menu
2. Use **UP/DOWN** to navigate between options:
   - **Channel**: Select radio channel (1-11)
   - **Volume**: Adjust speaker volume (1-30)
   - **Squelch**: Set signal threshold (0-1700)
   - **VOX**: Toggle hands-free voice-activated transmit on/off
   - **Scan**: Sweep all channels and stop on the first active conversation (**BACK** to cancel and return to your original channel)
   - **Snd Test**: Play a 1 kHz tone through the speaker to check the amp and volume
3. Press **SELECT** to enter a submenu
4. Use **UP/DOWN** to adjust values (hold to repeat)
5. Press **BACK** to return to previous menu

All settings (volume, squelch, channel, VOX) are saved to NVS automatically a few
seconds after the last change and restored on the next power-up.

### Channel Frequencies

| Channel | Frequency (MHz) |
|---------|-----------------|
| 1 | 2405 |
| 2 | 2412 |
| 3 | 2419 |
| 4 | 2426 |
| 5 | 2433 |
| 6 | 2440 |
| 7 | 2447 |
| 8 | 2454 |
| 9 | 2461 |
| 10 | 2468 |
| 11 | 2475 |

All channels are inside the 2400–2483.5 MHz ISM band. They overlap Wi-Fi, so a quiet one is best if your area is busy.

## Technical Details

### Audio Processing

- **Sample Rate**: 8000 Hz (suitable for voice)
- **Compression**: IMA ADPCM (Adaptive Differential Pulse Code Modulation)
- **Compression Ratio**: 4:1 (16-bit to 4-bit)
- **Effective Bitrate**: 32 kbps
- **TX chain**: DC blocker → pre-gain → pre-emphasis → speech EQ → low-pass → AGC → noise gate → limiter. The receiver applies the exact inverse of the pre-emphasis.
- **RX chain**: squelch (with hang time) → jitter buffer → loss concealment → volume curve

### Radio Protocol

- **Data Rate**: 2 Mbps
- **Payload Size**: 32 bytes per packet (fixed)
- **Link CRC**: 16-bit (nRF24 hardware)
- **Auto-Ack**: Disabled — audio is broadcast one-to-many with no per-packet retries; lost packets are concealed at the receiver
- **Authentication**: 4-byte truncated Poly1305 tag over the header and ciphertext

### Packet Structure (10-byte header + 4-byte tag + 18 data bytes)

```
| Type+Len (1B) | Nonce (4B) | Unit ID (2B) | ADPCM Pred (2B) | ADPCM Idx (1B) | Tag (4B) | Data (18B) |
```

- **Type+Len**: packet type (audio / end-of-transmission) in the top 3 bits, payload length in the low 5
- **Nonce**: per-packet monotonic counter (clear). It is the ChaCha20 nonce and the receiver's loss counter. Persisted to NVS so reboots don't reuse keystream.
- **Unit ID**: 16-bit ID derived from the chip's MAC. It is part of the nonce, so two radios sharing the key never generate the same keystream.
- **ADPCM Pred/Idx**: the encoder state at the start of the packet. Every packet decodes on its own, so packet loss and squelch never desync the decoder.
- **Data**: 18 ADPCM bytes = 36 samples/packet. Encrypted in place when `RADIO_ENCRYPTION = 1`.

### FreeRTOS Tasks

| Task | Priority | Core | Function |
|------|----------|------|----------|
| capture | 4 | 1 | Microphone capture, DSP, ADPCM encoding, VOX detection |
| transmit | 5 | 1 | Radio transmission |
| receive | 5 | 1 | Radio reception, authentication, decryption & decoding |
| playback | 4 | 0 | I2S audio playback (RX audio + TX sidetone) |
| ui | 2 | 0 | Display, buttons, battery, scan, settings persistence |

## Security

Every packet is sealed with **ChaCha20** (confidentiality) and a truncated **Poly1305** tag (integrity and authenticity, encrypt-then-MAC, as in RFC 8439), keyed by a 256-bit pre-shared key. The tag covers the header and the ciphertext, so wrong-key, wrong-channel, corrupted and tampered packets (including forged end-of-transmission packets) are dropped before any field is used. The forgery probability per packet is 2⁻³².

> **Put your own key in `include/secrets.h`** (see [Installation](#installation)). The fallback key in the repo is public and provides no security. Every unit that needs to talk to each other must share the **same key** and the **same `RADIO_ENCRYPTION` setting**.

Scope and limits (be honest with your users):

- **No replay protection**: someone who records packets can play them back later.
- Nonce = 32-bit counter + 16-bit unit ID + channel. The counter is persisted in NVS and jumps forward on boot. If you erase the flash completely the counter restarts, so only do that together with changing the key.
- The unit ID is a collision-avoidance tag, not an identity or access control.
- The header (including the ADPCM predictor state) is sent in clear but authenticated.
- It is "privacy for a hobby radio", not a certified secure communications device.

Set `RADIO_ENCRYPTION` to `0` for an open link: the payload is sent in clear (the tag then uses a fixed public key, so it only detects corruption).

## Hardware notes

- **Strapping pins**: three buttons sit on ESP32 boot-strapping pins.
  - **GPIO2** (`BTN_BACK`): must be low or floating to enter download mode. Holding BACK at power-on is harmless on its own; it only matters together with GPIO0 low.
  - **GPIO12** (`BTN_DOWN`): selects the flash voltage and must **not** be pulled high at boot. Use only the internal pull-up (enabled after boot), never an external one.
  - **GPIO15** (`BTN_SELECT`): low at boot silences the boot log.
  - `BTN_PTT` was moved off **GPIO0** (the BOOT button, tied to the USB auto-reset line, which a tethered serial port can hold low and false-key TX) to **GPIO16**. If you respin the PCB, move BACK/DOWN/SELECT to non-strapping GPIOs (e.g. GPIO17).
- **NRF24L01 power**: the PA/LNA modules draw large current spikes. Use a solid 3.3 V supply with a 10–100 µF cap across the module's VCC/GND, or you'll see brown-out resets and corrupt packets. Lower `NRF_PA_LEVEL` if your rail is weak.
- **Battery divider**: add a ~100 nF capacitor from the ADC pin to GND (see [Battery Monitoring](#battery-monitoring)).
- **Low battery**: below 3.2 V the icon blinks; below 3.0 V (filtered, three readings in a row, only measured while not transmitting) the radio shows a message and deep-sleeps to protect the cell. Reset or power-cycle to wake it. Readings under 2.0 V are treated as "no battery fitted" so USB-powered bench use isn't affected.
- **Regulatory**: channels stay inside the 2.4 GHz ISM band, but you are still responsible for the power limits in your country, especially with PA/LNA modules at `RF24_PA_MAX`.

## Troubleshooting

### No Audio Output
- Check I2S connections (BCLK, WCLK, DATA)
- Verify speaker connection to amplifier
- Check volume setting (increase from menu) and use **Snd Test** to check the speaker path

### Cannot Transmit/Receive
- Verify NRF24L01 connections
- Ensure both units are on same channel
- Ensure both units have the **same key (`secrets.h`) and `RADIO_ENCRYPTION` setting**. A mismatch shows up on the serial monitor as `packets failed authentication` and as silence.
- Check power supply (NRF24L01 needs stable 3.3V)

### Won't Boot
- Don't pull **GPIO12** high with an external resistor (see [Hardware notes](#hardware-notes))
- Don't hold **BACK** (GPIO2) together with the BOOT button while powering on

### Display Not Working / Picture Shifted
- Verify I2C connections (SDA, SCL)
- Check I2C address (try 0x3C or 0x3D)
- Try flipping `OLED_DRIVER_SH1106` in `config.h`
- Ensure display has proper power

### Poor Range
- Use NRF24L01+PA/LNA with external antenna
- Lower PA level if power supply is limited
- Check for 2.4GHz interference (WiFi, Bluetooth)

## Acknowledgments

- [RF24 Library](https://github.com/nRF24/RF24) - NRF24L01 driver
- [Adafruit SSD1306](https://github.com/adafruit/Adafruit_SSD1306) and [Adafruit SH110X](https://github.com/adafruit/Adafruit_SH110X) - OLED display drivers
- [Adafruit GFX](https://github.com/adafruit/Adafruit-GFX-Library) - Graphics library
