# SG906 Pro RF Protocol Specification (XN297L Enhanced)

This document summarizes the reverse-engineered wireless protocol of the **ZLRC SG906 Pro** remote controller, captured from its internal 4-wire SPI bus (`XN297L` / `XN297LBW`) and verified over-the-air with an **nRF24L01+** transceiver.

---

## 1. RF Layer & Framing

| Parameter | Value |
|---|---|
| **Transceiver IC** | XN297L / XN297LBW |
| **Data Rate** | `1 Mbps` |
| **Address Width** | `4 bytes` |
| **Bind Channel** | `25` (`0x19`, 2425 MHz) |
| **Bind Address (SPI LSB-first)** | `AA 55 6B 91` |
| **Operating Channels** | 3 channels (sent in Bind packet, e.g. `41`, `61`, `58`) |
| **TX Packet Rate** | `~240 Hz` (`4.15 ms` between packets; `~12.45 ms` per channel) |
| **Mode** | Enhanced ShockBurst with Auto-ACK payloads (`SETUP_RETR = 0x02`) |

### On-Air Packet Layout (nRF24L01+ Emulation)

1. **Preamble:** `0x71 0x0F 0x55` (for nRF24 TX, use 4-byte `TX_ADDR = {0x55, 0x0F, 0x71, 0x55}` so nRF24 sends `0x55 0x55 0x71 0x0F 0x55`).
2. **4-Byte Address (Scrambled, NO bit-reverse):**
   - On air: `addr_msb[i] ^ xn297_scramble[i]` for `i = 0..3`.
   - For bind address `AA 55 6B 91` (MSB-first `91 6B 55 AA`), on-air scrambled bytes are `72 DA 1E 40`.
   - For nRF24 RX (`RX_ADDR_P0`, LSB-first), write `{0x40, 0x1E, 0xDA, 0x72}`.
3. **10-Bit PCF (Packet Control Field):**
   - Unlike classic 9-bit nRF24/XN297 PCF, this XN297L uses a **10-bit PCF**:
     - Bits `9..3` (7 bits): Payload length in bytes (`0..63`)
     - Bits `2..1` (2 bits): `PID` (`0..3`)
     - Bit `0` (1 bit): `NO_ACK` (`0`)
4. **Payload:**
   - Each byte is **bit-reversed** and shifted right by 2 bits after the 10-bit PCF.
5. **CRC-16:**
   - Polynomial: `0x1021` (CCITT)
   - Initial value: `0xFFFF`
   - Final XOR: `0xFFFF`
   - Computed over the **unscrambled** bitstream: `[4B MSB-first addr] + [10b PCF] + [bit-reversed payload]`.
6. **Scrambling:**
   - All bytes from byte 0 (address) through the end of CRC-16 are XORed with the standard XN297 scramble table:
     ```c
     const uint8_t xn297_scramble[28] = {
       0xE3, 0xB1, 0x4B, 0xEA, 0x85, 0xBC, 0xE5, 0x66,
       0x0D, 0xAE, 0x8C, 0x88, 0x12, 0x69, 0xEE, 0x1F,
       0xC7, 0x62, 0x97, 0xD5, 0x0B, 0x79, 0xCA, 0xCC,
       0x1B, 0x5D, 0x19, 0x10
     };
     ```

---

## 2. Bind Sequence

1. **Step 1 (Channel 25, Bind Address `AA 55 6B 91`):**
   - Controller transmits 15-byte `0xF1` bind packets containing its own 4-byte `txAddr` and 3 hopping channels (`ch0, ch1, ch2`).
   - Receiver responds via Auto-ACK with a 6-byte Bind ACK: `5A [DRONE_ID 4B] A5`.
   - Once accepted, the controller echoes `DRONE_ID` in bytes `10..13` of the `0xF1` packet and alternates to `ch0` with `txAddr`.
2. **Step 2 (Channel `ch0`, Address `txAddr`):**
   - Receiver switches to `ch0` / `txAddr` and responds to `0xF1` with a 6-byte Status ACK: `AA 00 00 00 00 55`.
   - Controller beeps and permanently switches to 18-byte `0xF2` control packets.
3. **Link Loss Behavior:**
   - Once bound, the controller **does not fall back to bind mode** if ACK packets stop arriving; it continues transmitting `0xF2` packets at `~240 Hz`.

### Measured ACK Timing
- Real drone ACK arrives `~624–628 µs` after TX (measured from 10th byte of TX to 10th byte of ACK).
- When receiving a full 15-byte bind packet (`RX_PW_P0 = 19`) on nRF24L01+, asserting `CE` at **`~272 µs`** after `RX_DR` (accounting for the `130 µs` nRF24 PLL lock time) aligns directly with the controller's ACK receive window. For 18-byte `0xF2` packets (`RX_PW_P0 = 22`), add `+24 µs`.

---

## 3. Packet Formats

### 3.1 Bind Packet — Controller → Drone (`0xF1`, 15 bytes)

| Byte | Description |
|---|---|
| `0` | Header `0xF1` |
| `1` | Sub-header `0xA5` |
| `2..5` | Controller unique 4-byte `txAddr` (occasionally `00 00 00 00` before init — ignore zeros) |
| `6..8` | 3 hopping RF channels (`ch0`, `ch1`, `ch2`, e.g. `0x29, 0x3D, 0x3A` = `41, 61, 58`) |
| `9` | `0x00` |
| `10..13` | Echoed 4-byte `DRONE_ID` (`00 00 00 00` until Bind ACK is received) |
| `14` | Checksum: `sum(B0..B13) & 0xFF` |

### 3.2 Control Packet — Controller → Drone (`0xF2`, 18 bytes)

| Byte | Description | Range / Values |
|---|---|---|
| `0` | Header | `0xF2` |
| `1` | Channel/sequence indicator | Varies (`0x00`, `0x3A`, `0x3D`, etc.) |
| `2` | **Roll** (Aileron) | `0x01..0xFF` (center `0x80` = 128) |
| `3` | **Pitch** (Elevator) | `0x01..0xFF` (center `0x80` = 128) |
| `4` | **Throttle** | `0x01..0xFF` (center `0x80` = 128) |
| `5` | **Yaw** (Rudder) | `0x01..0xFF` (center `0x80` = 128) |
| `6..9` | **Buttons / mode flags** | See bitfield table below |
| `10..12` | Trims / auxiliary | `0x80` default |
| `13..16` | Controller 4-byte `txAddr` | Matches bind packet |
| `17` | **Checksum** | `sum(B0..B16) & 0xFF` |

#### Button & Flag Bitfields (`B6..B9`)

| Byte | Mask / Values | Behavior | Controller Button / Function |
|---|---|---|---|
| `B6` | `0x10` | Pulse (~0.68 s) | **Auto Takeoff / Land** |
| `B7` | `0x01` | Toggle | **RTH** (Return to Home) |
| `B7` | `0x02` | Pulse (~0.68 s) | **Headless Mode** |
| `B8` | `0x05 ↔ 0x06` | Toggle | **Speed Mode Switch** |
| `B9` | `0x01` | Toggle | **Video Record** |
| `B9` | `0x02` | Pulse | **Photo** (Camera Shutter) |
| `B9` | `0x04` | Pulse (~0.27 s) | **Camera Tilt Down** |
| `B9` | `0x08` | Pulse (~0.23 s) | **Camera Tilt Up** |
| `B9` | `0x20` | State / Command | **Stick-corner command** (e.g. arm / calibration) |

### 3.3 Bind ACK — Drone → Controller (`0x5A`, 6 bytes)

| Byte | Description |
|---|---|
| `0` | `0x5A` |
| `1..4` | 4-byte `DRONE_ID` (arbitrary, e.g. `95 D2 35 AD`) |
| `5` | `0xA5` |

### 3.4 Status ACK — Drone → Controller (`0xAA`, 6 bytes)

| Byte | Description |
|---|---|
| `0` | `0xAA` |
| `1` | Status / mode feedback flags (`0x00`, `0x40`, `0x80`, etc.) |
| `2..4` | `0x00` |
| `5` | `0x55` |

### 3.5 Telemetry ACK — Drone → Controller (`0xAB`, 12 bytes)

| Byte | Type | LCD Display Field | Notes |
|---|---|---|---|
| `0` | `uint8` | Header | `0xAB` |
| `1..2` | `int16` / `uint16` LE | **Altitude** | `B1` = LSB, `B2` = MSB |
| `3..4` | `uint16` LE | **Distance** | `B3` = LSB, `B4` = MSB |
| `5` | `uint8` | **Battery %** | `0..100` |
| `6` | `uint8` | **GPS Satellites** | `0..99` |
| `7..8` | `uint8` | Unused | `0x00` |
| `9` | `uint8` | **Signal Strength (RSSI)** | `~0..150` (`0xFF` max) |
| `10` | `uint8` | **Checksum** | `sum(B0..B9) & 0xFF` |
| `11` | `uint8` | Footer | `0x56` |
