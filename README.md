# ESP32 DIY Walkie-Talkie

Push-to-talk voice between two or more ESP32 boards over nRF24L01+ radios. No phone, router or
internet needed.

![Every screen of the user interface](docs/screens.png)

- **Clear voice**: 8 kHz audio, automatic microphone level, background-noise gate, and lost
  packets are filled in instead of heard as clicks
- **11 channels** you can name, with a scanner that stops on the first conversation
- **Encrypted** with your own key, and packets from anyone else are ignored
- **Hands-free (VOX)** in three sensitivities
- **Display** that shows who is talking, signal, battery and level meters, and sleeps when idle
- **Hard to break**: recovers by itself if the radio module drops out, and stops after 2 minutes
  if PTT gets stuck

> **Upgrading from 2.x?** Reflash every unit together. The packet format, data rate and channel
> frequencies changed, so old and new firmware cannot hear each other. Saved settings start fresh.

## Parts

| Part | Notes |
|---|---|
| ESP32 dev board | The original ESP32 (WROOM). On WROVER boards GPIO 16 is taken, so move PTT |
| nRF24L01+ | A PA/LNA version with an antenna reaches further; an E01C-2G4M27D further still. Check the power limit where you live |
| 128×64 I2C OLED | SSD1306 or SH1106, see [Display](#display) |
| INMP441 | I2S microphone |
| MAX98357A | I2S amplifier, with a 4-8 Ω speaker |
| 5 push buttons | Each between its pin and GND |
| LiPo cell, 2 × 100 kΩ | The resistors measure the battery |
| 10-100 µF capacitor | Right across the radio's VCC and GND. Most "no range" problems are this |

## Wiring

| Module | Pin | ESP32 |
|---|---|---|
| **nRF24L01+** | VCC / GND | **3.3 V only** / GND |
| | CE | GPIO 4 |
| | CSN | GPIO 5 |
| | SCK | GPIO 18 |
| | MOSI | GPIO 23 |
| | MISO | GPIO 19 |
| **OLED** | VCC / GND | 3.3 V / GND |
| | SDA | GPIO 21 |
| | SCL | GPIO 22 |
| **MAX98357A** | VIN / GND | 5 V or 3.3 V / GND |
| | BCLK | GPIO 26 |
| | LRC | GPIO 25 |
| | DIN | GPIO 27 |
| **INMP441** | VDD / GND | 3.3 V / GND |
| | SCK | GPIO 14 |
| | WS | GPIO 33 |
| | SD | GPIO 32 |
| | L/R | **GND** |
| **Buttons** | UP | GPIO 13 |
| | DOWN | GPIO 12 |
| | BACK | GPIO 2 |
| | SELECT | GPIO 15 |
| | PTT | GPIO 16 |
| **Battery** | + through 100 kΩ, and 100 kΩ to GND | GPIO 34 |

### Hardware notes

- **GPIO 12 (DOWN)** must not have an external pull-up resistor. High at power-up selects the wrong
  flash voltage and the board will not start. A plain button to GND is fine.
- **GPIO 2 (BACK)** drives an LED on many boards. If BACK seems stuck, remove the LED or move the
  button, for example to GPIO 17. Holding BACK at power-up is harmless; it matters only while
  *flashing*, together with the BOOT button.
- **GPIO 0** must stay free: it is the BOOT button, and USB adapters pull it low.
- The INMP441 datasheet recommends a 100 kΩ resistor from SD to GND.

## Install

1. Install [PlatformIO](https://platformio.org/).
2. Make your own key. Copy `include/secrets.example.h` to `include/secrets.h` and follow the comment
   in it. Use the same file for every unit. Git ignores it, so it stays private.
3. Plug in a board and run:

   ```bash
   pio run -t upload
   ```

`pio device monitor` shows the log. Without a key of your own everything works, but with the public
example key: the About page says "Example key!".

## Use

| Button | On the home screen | In a menu |
|---|---|---|
| **PTT** | Hold to talk | Hold to talk |
| **UP / DOWN** | Change channel | Move, or change the value |
| **SELECT** | Open the menu | Choose |
| **BACK** | Quick volume | Go back |

Hold UP or DOWN to keep going. The first press on a dark screen only wakes it; PTT always works.

| Menu | |
|---|---|
| Channel | 1-11 |
| Volume | 0-30, 0 is silent |
| Squelch | 0-9, mutes background noise from the other side. 0 is off |
| VOX | Off, Low, Med, High. Talk without PTT. Best with a headset |
| Scan | Steps through the channels and stays on the first one with speech |
| End beep | Beeps when the other side is done |
| Hear myself | Your own voice while talking. Use with a headset: an open speaker may howl |
| Speaker test | Steady tone; UP / DOWN sets the volume |
| About | Battery, packets received and lost, encryption |

Each unit has a fixed four-character ID, shown at the bottom right of its home screen. While
somebody talks, their ID is shown there instead. If two people talk at once, you hear whoever
started first.

Settings save themselves.

## Settings in the code

Everything worth changing is in [`include/config.h`](include/config.h). Items marked `[LINK]` must
match on every unit.

### Display

The chip cannot be detected. 0.96" modules are usually SSD1306 (the default), 1.3" ones usually
SH1106. If the picture is shifted with random dots along one edge, set the other one:

```c
#define OLED_DRIVER   OLED_SH1106
```

### Channels

| 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|
| 2402 | 2410 | 2418 | 2426 | 2434 | 2442 | 2450 | 2458 | 2466 | 2474 | 2480 MHz |

All are inside the 2400-2483.5 MHz licence-free band. The build fails if you enter one that is not.
Wi-Fi shares this band, so if reception is poor, try the other end of the list.

## Troubleshooting

| Problem | Try |
|---|---|
| "No radio module" | Wiring of the nRF24, and 3.3 V under load. It retries every second |
| Units do not hear each other | Same firmware version, channel and key on both |
| Choppy or short range | Capacitor on the radio, a different channel, `NRF_PA_LEVEL RF24_PA_HIGH` if the supply is weak, or `RF24_250KBPS` on all units |
| No sound | Volume, then Menu → Speaker test |
| Others cannot hear you | Does the meter move while you talk? If not: microphone wiring, and L/R to GND |
| Voice distorts | Lower `MIC_GAIN_DB` |
| VOX does not trigger, or triggers by itself | Higher or lower VOX setting |
| Blank display | Address `0x3C` or `0x3D` (`OLED_ADDR`), SDA and SCL |
| About says "Power: USB" on battery | Nothing above 2.5 V on GPIO 34: check the two resistors |

## How it works

```
mic task ──txQueue──▶ radio task ──speakerQueue──▶ speaker task
                          ▲                             ▲
                          └────── Shared (app.h) ── ui task
```

Each peripheral belongs to exactly one task, so there are no locks.

| Task | Core | Priority | Owns |
|---|---|---|---|
| radio | 1 | 6 | nRF24, encryption, deciding whom to listen to |
| mic | 1 | 5 | Microphone, filters, gain, VOX, encoding |
| speaker | 0 | 5 | Jitter buffer, loss concealment, squelch, amplifier |
| ui | 0 | 2 | Display, buttons, battery, saved settings |

| Path | |
|---|---|
| `lib/wt_core/` | All logic without hardware: codec, encryption, audio processing, menus. Tested on a PC |
| `src/` | The four tasks, and `screens.cpp`, which draws everything |
| `test/` | Unit tests |
| `tools/ui_preview/` | Draws the picture at the top of this page with the real drawing code |

```bash
pio test -e native                    # unit tests, no board needed
python3 tools/ui_preview/preview.py   # redraw docs/screens.png after changing a screen
```

### Radio format

One packet carries 5 ms of voice: 40 samples at 8 kHz as 4-bit IMA ADPCM. nRF24 at 1 Mbps, 16-bit
CRC, no acknowledgements, so any number of units can listen.

| Bytes | 1 | 2 | 4 | 1 + 2 | 20 | 2 |
|---|---|---|---|---|---|---|
| | version, type | sender ID | counter | decoder state | voice | tag |
| | | | | encrypted | encrypted | |

Every packet carries the decoder state, so it can be played whatever was lost before it.

### Security

Voice is encrypted with ChaCha20. The sender ID, counter, channel and packet type all go into the
nonce, and the counter is reserved in flash before use, so the same keystream is not used twice, even
after a power cut. A SipHash tag rejects altered packets and packets made with another key.

Know the limits:

- The tag is 16 bits, because a packet holds only 32 bytes. One forged packet in 65,536 gets through,
  which would be 5 ms of noise.
- Somebody can record packets and play them back later.
- Sender IDs and the fact that you are talking are visible to anyone. So is jamming.
- If two of your units ever show the same ID (1 in 65,536), do not use them together: they would share
  keystreams.
- Everyone with the key can listen. There is one key for the group.
- Erasing the whole flash restarts the counter at a random place. Change the key if you do that often.

Good enough for keeping neighbours out, not for anything where being overheard is dangerous.

## Acknowledgments

- [RF24](https://github.com/nRF24/RF24), the nRF24L01+ driver
- [U8g2](https://github.com/olikraus/u8g2), display driver and fonts
- ChaCha20 follows [RFC 8439](https://www.rfc-editor.org/rfc/rfc8439)

MIT licence, see [LICENSE](LICENSE).
