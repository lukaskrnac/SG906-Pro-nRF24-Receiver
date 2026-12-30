# SG906 Pro nRF24L01+ Bidirectional Receiver

A standalone, zero-dependency Arduino receiver for the **ZLRC SG906 Pro** drone remote controller using a cheap **nRF24L01+** module — **no XN297L chip required**.

It supports:
- **Standalone Auto-Bind** (no original drone needed)
- **Full Stick & Button Decoding** (`Roll`, `Pitch`, `Throttle`, `Yaw`, Speed, RTH, Headless, Auto Takeoff, Photo, Video, Camera Tilt Up/Down)
- **Bidirectional Telemetry to the Controller's LCD** (altitude, distance, battery %, satellites, signal bars) via software-emulated XN297L Enhanced Auto-ACK
- **No external libraries** (uses only built-in `<SPI.h>`)

---

## Hardware & Wiring (Arduino Nano + nRF24L01+)

| nRF24L01+ Pin | Arduino Nano Pin | Notes |
|---|---|---|
| **GND** | `GND` | |
| **VCC** | `3.3V` | **Never connect to 5V!** Solder a **10 µF capacitor** directly across VCC and GND on the module. |
| **CE** | `D9` | Required for RX/TX switching and timed ACK pulses (cannot be tied to VCC/GND). |
| **CSN** | `D10` | Required for SPI framing (cannot be tied to GND). |
| **SCK** | `D13` | Hardware SPI |
| **MOSI** | `D11` | Hardware SPI |
| **MISO** | `D12` | Hardware SPI |
| **IRQ** | *(unconnected)* | Not required in the current polling implementation |

> **Note on `CE` and `CSN`:** Both pins must be controlled by the MCU. You can move them to other digital pins if needed (update `PIN_CE`, `PIN_CSN`, and the direct port manipulation macros `ceLow()`/`ceHigh()`/`csnLow()`/`csnHigh()`).

---

## Quick Start

1. Open `examples/01_Basic_Receiver/01_Basic_Receiver.ino` in Arduino IDE.
2. Select **Arduino Nano** and upload the sketch.
3. Open **Serial Monitor** at `115200 baud`.
4. Keep the original drone **OFF** and turn **ON** the SG906 Pro controller.
5. Within 1–2 seconds, the controller will beep, lock onto the Arduino receiver, display full signal bars, and stream live stick/button values to Serial Monitor.

To test individual LCD segments (altitude, distance, battery, satellites, RSSI), upload `examples/02_Telemetry_Tester/02_Telemetry_Tester.ino` and send commands via Serial Monitor (`Newline` line ending).

---

## Repository Structure

```text
SG906-Pro-nRF24-Receiver/
├── README.md
├── LICENSE
├── .gitignore
├── docs/
│   └── PROTOCOL.md              # Full reverse-engineered RF & packet specification
├── examples/
│   ├── 01_Basic_Receiver/       # Clean receiver with Bind + Sticks + updateTelemetry()
│   └── 02_Telemetry_Tester/     # Interactive Serial Monitor tester for LCD telemetry
└── hardware/
    └── wiring.txt               # ASCII wiring diagram & hardware notes
```

---

## Technical Highlights

Reverse-engineered via SPI logic analyzer captures and over-the-air nRF24L01+ sniffing:
- **RF Chip in Controller:** XN297L / XN297LBW at `1 Mbps`, 4-byte address, 3-channel frequency hopping (~240 Hz total, ~80 Hz per channel).
- **On-Air Format:** XN297 scrambled address without bit-reversal (MSB-first `^ xn297_scramble[0..3]`), **10-bit PCF** (`7-bit length + 2-bit PID + 1-bit NO_ACK`), bit-reversed payload, and **CRC-16-CCITT** (`poly=0x1021`, `init=0xFFFF`, `xorout=0xFFFF`) computed over unscrambled bits before scrambling.
- **Software ACK Timing:** Real drone ACK arrives at `~626 µs` after TX, leaving plenty of headroom for a 16 MHz Arduino Nano with precomputed RAM ACK buffers to respond reliably on nRF24L01+.

See [`docs/PROTOCOL.md`](docs/PROTOCOL.md) for the complete byte-by-byte specification (including full button bitfields and LCD telemetry mapping).

---

## License

MIT License — see [`LICENSE`](LICENSE).
