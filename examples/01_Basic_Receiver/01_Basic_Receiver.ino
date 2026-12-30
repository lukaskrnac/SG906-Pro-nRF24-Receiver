/*
 * SG906 Pro Bidirectional nRF24L01+ Receiver (Basic Example)
 *
 * - Standalone Auto-Bind (no original drone required)
 * - Decodes Roll, Pitch, Throttle, Yaw, and button bytes (B6..B9)
 * - Sends periodic Status (0xAA) and Telemetry (0xAB) ACKs to keep
 *   controller signal bars full and update LCD values.
 *
 * Wiring (Arduino Nano -> nRF24L01+):
 *   D9  -> CE
 *   D10 -> CSN
 *   D11 -> MOSI
 *   D12 -> MISO
 *   D13 -> SCK
 *   3V3 -> VCC (with 10 uF capacitor directly across VCC & GND!)
 *   GND -> GND
 */

#include <SPI.h>

#define PIN_CE   9
#define PIN_CSN  10

// Simulated 4-byte Drone ID
const uint8_t DRONE_ID[4]  = { 0x95, 0xD2, 0x35, 0xAD };
const uint8_t BIND_ADDR[4] = { 0xAA, 0x55, 0x6B, 0x91 };
const uint8_t BIND_CH      = 25; // 0x19

const uint8_t xn297_scramble[28] = {
  0xE3, 0xB1, 0x4B, 0xEA, 0x85, 0xBC, 0xE5, 0x66,
  0x0D, 0xAE, 0x8C, 0x88, 0x12, 0x69, 0xEE, 0x1F,
  0xC7, 0x62, 0x97, 0xD5, 0x0B, 0x79, 0xCA, 0xCC,
  0x1B, 0x5D, 0x19, 0x10
};

enum RxState { STATE_BIND_WAIT, STATE_BIND_CONFIRM, STATE_RUN };
RxState state = STATE_BIND_WAIT;

uint8_t txAddr[4] = { 0x7B, 0xDE, 0x1B, 0x53 };
uint8_t hopCh[3]  = { 41, 61, 58 };

// Outgoing status and telemetry payloads
uint8_t statusPkt[6] = { 0xAA, 0x00, 0x00, 0x00, 0x00, 0x55 };
uint8_t telPkt[12]   = { 0xAB, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 0x00, 150, 0x00, 0x56 };

// Precomputed scrambled ACK buffers for PID 0..3
uint8_t bindAckBuf[4][14];
uint8_t statusAckBuf[4][14];
uint8_t telAckBuf[4][20];

uint16_t ackDelayUs    = 272;
uint16_t ackIntervalMs = 100; // Send ACK every 100 ms (10 Hz)
uint8_t  sweepStep     = 0;
uint8_t  ackPid        = 0;
bool     ackToggle     = false;

unsigned long lastPrintMs = 0;
unsigned long lastAckMs   = 0;

// --- Bit & CRC helpers ---
uint8_t bitReverse(uint8_t b) {
  b = ((b & 0xF0) >> 4) | ((b & 0x0F) << 4);
  b = ((b & 0xCC) >> 2) | ((b & 0x33) << 2);
  b = ((b & 0xAA) >> 1) | ((b & 0x55) << 1);
  return b;
}

uint16_t crc16Xn297(const uint8_t* buf, uint16_t numBits) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < numBits; i++) {
    uint8_t bit = (buf[i >> 3] >> (7 - (i & 7))) & 1;
    uint8_t msb = (crc >> 15) & 1;
    crc <<= 1;
    if (msb ^ bit) crc ^= 0x1021;
  }
  return crc ^ 0xFFFF;
}

uint8_t buildXn297Packet(const uint8_t addrLsb[4], uint8_t pid,
                         const uint8_t* payload, uint8_t payLen, uint8_t* outBuf) {
  uint8_t outLen = 8 + payLen;
  memset(outBuf, 0, outLen);

  for (uint8_t i = 0; i < 4; i++) outBuf[i] = addrLsb[3 - i];
  outBuf[4] = (uint8_t)((payLen << 1) | ((pid >> 1) & 0x01));
  outBuf[5] = (uint8_t)((pid & 0x01) << 7);

  for (uint8_t i = 0; i < payLen; i++) {
    uint8_t b = bitReverse(payload[i]);
    outBuf[5 + i] |= (b >> 2);
    outBuf[6 + i]  = (uint8_t)(b << 6);
  }

  uint16_t crc = crc16Xn297(outBuf, (uint16_t)(4 + payLen) * 8 + 10);
  uint8_t crcHi = (uint8_t)(crc >> 8);
  uint8_t crcLo = (uint8_t)(crc & 0xFF);

  outBuf[5 + payLen] |= (crcHi >> 2);
  outBuf[6 + payLen]  = (uint8_t)((crcHi << 6) | (crcLo >> 2));
  outBuf[7 + payLen]  = (uint8_t)(crcLo << 6);

  for (uint8_t i = 0; i < outLen; i++) outBuf[i] ^= xn297_scramble[i];
  return outLen;
}

void prebuildBind() {
  uint8_t bindAck[6] = { 0x5A, DRONE_ID[0], DRONE_ID[1], DRONE_ID[2], DRONE_ID[3], 0xA5 };
  for (uint8_t p = 0; p < 4; p++) {
    buildXn297Packet(BIND_ADDR, p, bindAck, 6, bindAckBuf[p]);
  }
}

void prebuildRunAcks() {
  uint8_t cs = 0;
  for (uint8_t i = 0; i < 10; i++) cs += telPkt[i];
  telPkt[10] = cs;

  for (uint8_t p = 0; p < 4; p++) {
    buildXn297Packet(txAddr, p, statusPkt, 6, statusAckBuf[p]);
    buildXn297Packet(txAddr, p, telPkt,   12, telAckBuf[p]);
  }
}

// Helper to update values displayed on the SG906 Pro controller LCD
void updateTelemetry(int16_t altitude, uint16_t distance,
                     uint8_t batteryPct, uint8_t sats, uint8_t signal) {
  telPkt[0]  = 0xAB;
  telPkt[1]  = (uint8_t)(altitude & 0xFF);
  telPkt[2]  = (uint8_t)((altitude >> 8) & 0xFF);
  telPkt[3]  = (uint8_t)(distance & 0xFF);
  telPkt[4]  = (uint8_t)((distance >> 8) & 0xFF);
  telPkt[5]  = (batteryPct > 100) ? 100 : batteryPct;
  telPkt[6]  = sats;
  telPkt[7]  = 0x00;
  telPkt[8]  = 0x00;
  telPkt[9]  = signal;
  telPkt[11] = 0x56;
  prebuildRunAcks();
}

// --- Fast nRF24L01+ SPI (ATmega328P direct port access for D9/D10) ---
inline void csnLow()  { PORTB &= ~_BV(PB2); } // D10
inline void csnHigh() { PORTB |=  _BV(PB2); }
inline void ceLow()   { PORTB &= ~_BV(PB1); } // D9
inline void ceHigh()  { PORTB |=  _BV(PB1); }

void nrfWriteReg(uint8_t reg, uint8_t val) {
  csnLow(); SPI.transfer(0x20 | (reg & 0x1F)); SPI.transfer(val); csnHigh();
}
void nrfWriteMulti(uint8_t reg, const uint8_t* data, uint8_t len) {
  csnLow(); SPI.transfer(0x20 | (reg & 0x1F));
  for (uint8_t i = 0; i < len; i++) SPI.transfer(data[i]);
  csnHigh();
}
void nrfCmd(uint8_t cmd) {
  csnLow(); SPI.transfer(cmd); csnHigh();
}
uint8_t nrfReadReg(uint8_t reg) {
  csnLow(); SPI.transfer(reg & 0x1F); uint8_t v = SPI.transfer(0xFF); csnHigh(); return v;
}
void nrfReadPayload(uint8_t* buf, uint8_t len) {
  csnLow(); SPI.transfer(0x61);
  for (uint8_t i = 0; i < len; i++) buf[i] = SPI.transfer(0xFF);
  csnHigh();
}
void nrfWritePayload(const uint8_t* buf, uint8_t len) {
  csnLow(); SPI.transfer(0xA0);
  for (uint8_t i = 0; i < len; i++) SPI.transfer(buf[i]);
  csnHigh();
}

void nrfSetRxMode(uint8_t ch, const uint8_t addrLsb[4], uint8_t rxPw) {
  ceLow();
  nrfWriteReg(0x00, 0x03); // PWR_UP=1, PRIM_RX=1, CRC=OFF
  nrfWriteReg(0x01, 0x00); // EN_AA=0
  nrfWriteReg(0x02, 0x01); // Pipe 0 ON
  nrfWriteReg(0x03, 0x02); // 4-byte address
  nrfWriteReg(0x04, 0x00); // Auto-retransmit OFF
  nrfWriteReg(0x05, ch);
  nrfWriteReg(0x06, 0x07); // 1 Mbps, 0 dBm

  uint8_t rxAddr[4];
  for (uint8_t i = 0; i < 4; i++) rxAddr[3 - i] = addrLsb[3 - i] ^ xn297_scramble[i];
  nrfWriteMulti(0x0A, rxAddr, 4);

  const uint8_t txPre[4] = { 0x55, 0x0F, 0x71, 0x55 };
  nrfWriteMulti(0x10, txPre, 4);

  nrfWriteReg(0x11, rxPw);
  nrfWriteReg(0x07, 0x70);
  nrfCmd(0xE1); // FLUSH_TX
  nrfCmd(0xE2); // FLUSH_RX
  ceHigh();
}

void sendAckAt(const uint8_t* ackBuf, uint8_t ackLen, uint32_t rxTs, uint16_t delayUs) {
  noInterrupts();
  ceLow();
  nrfWriteReg(0x00, 0x02); // TX mode
  nrfWritePayload(ackBuf, ackLen);

  while ((uint32_t)(micros() - rxTs) < delayUs) {
    // Wait until exact ACK window
  }
  ceHigh();
  delayMicroseconds(15);
  ceLow();
  interrupts();

  delayMicroseconds(300); // PLL lock + ACK airtime
  nrfWriteReg(0x07, 0x70);
  nrfCmd(0xE1);
  nrfCmd(0xE2);
  nrfWriteReg(0x00, 0x03); // Back to RX mode
  ceHigh();
}

bool decodeAfterAddr(const uint8_t* raw, uint8_t rawLen, uint8_t expectedPayLen, uint8_t* outPay) {
  uint8_t u[24];
  for (uint8_t i = 0; i < rawLen; i++) u[i] = raw[i] ^ xn297_scramble[4 + i];
  if ((u[0] >> 1) != expectedPayLen) return false;
  for (uint8_t i = 0; i < expectedPayLen; i++) {
    outPay[i] = bitReverse((uint8_t)((u[1 + i] << 2) | (u[2 + i] >> 6)));
  }
  uint8_t sum = 0;
  for (uint8_t i = 0; i < expectedPayLen - 1; i++) sum += outPay[i];
  return (sum == outPay[expectedPayLen - 1]);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_CE, OUTPUT);
  pinMode(PIN_CSN, OUTPUT);
  ceLow(); csnHigh();

  SPI.begin();
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));

  prebuildBind();
  updateTelemetry(0, 0, 85, 8, 150); // Example initial LCD telemetry
  nrfSetRxMode(BIND_CH, BIND_ADDR, 19);

  Serial.print(F("SG906 Pro nRF24 Receiver | RF_CH="));
  Serial.println(nrfReadReg(0x05));
  Serial.println(F("Turn ON the SG906 Pro controller (keep drone OFF)..."));
}

void loop() {
  if (!(nrfReadReg(0x07) & 0x40)) return;
  uint32_t rxTs = micros();

  uint8_t raw[22], pkt[18];

  if (state == STATE_BIND_WAIT) {
    nrfReadPayload(raw, 19);
    nrfWriteReg(0x07, 0x40);

    if (((raw[0] ^ xn297_scramble[4]) >> 1) == 15) {
      ackDelayUs = 220 + ((sweepStep >> 2) * 10);
      sweepStep = (sweepStep + 1) % 52;
      sendAckAt(bindAckBuf[ackPid], 14, rxTs, ackDelayUs);
      ackPid = (ackPid + 1) & 0x03;
    }

    if (decodeAfterAddr(raw, 19, 15, pkt) && pkt[0] == 0xF1 && pkt[1] == 0xA5) {
      if (pkt[2] | pkt[3] | pkt[4] | pkt[5]) memcpy(txAddr, &pkt[2], 4);
      hopCh[0] = pkt[6]; hopCh[1] = pkt[7]; hopCh[2] = pkt[8];

      if (memcmp(&pkt[10], DRONE_ID, 4) == 0) {
        Serial.print(F("Bind step 1 OK! Locked delay="));
        Serial.print(ackDelayUs);
        Serial.print(F(" us | Switching to Ch "));
        Serial.println(hopCh[0]);
        prebuildRunAcks();
        state = STATE_BIND_CONFIRM;
        nrfSetRxMode(hopCh[0], txAddr, 19);
      }
    }
  }
  else if (state == STATE_BIND_CONFIRM) {
    nrfReadPayload(raw, 19);
    nrfWriteReg(0x07, 0x40);

    uint8_t pcfLen = (raw[0] ^ xn297_scramble[4]) >> 1;
    if (pcfLen == 15) {
      sendAckAt(statusAckBuf[ackPid], 14, rxTs, ackDelayUs);
      ackPid = (ackPid + 1) & 0x03;
    } else if (pcfLen == 18) {
      Serial.println(F("Bound! Receiving 0xF2 control packets..."));
      state = STATE_RUN;
      nrfSetRxMode(hopCh[0], txAddr, 22);
    }
  }
  else if (state == STATE_RUN) {
    nrfReadPayload(raw, 22);
    nrfWriteReg(0x07, 0x40);

    unsigned long nowMs = millis();
    if (nowMs - lastAckMs >= ackIntervalMs) {
      if (((raw[0] ^ xn297_scramble[4]) >> 1) == 18) {
        lastAckMs = nowMs;
        ackToggle = !ackToggle;
        if (ackToggle) {
          sendAckAt(telAckBuf[ackPid], 20, rxTs, ackDelayUs + 24);
        } else {
          sendAckAt(statusAckBuf[ackPid], 14, rxTs, ackDelayUs + 24);
        }
        ackPid = (ackPid + 1) & 0x03;
      }
    }

    if (nowMs - lastPrintMs >= 80) {
      if (decodeAfterAddr(raw, 22, 18, pkt) && pkt[0] == 0xF2) {
        lastPrintMs = nowMs;
        char line[96];
        snprintf(line, sizeof(line),
          "Roll:%3u Pitch:%3u Thr:%3u Yaw:%3u | B6:%02X B7:%02X B8:%02X B9:%02X",
          pkt[2], pkt[3], pkt[4], pkt[5], pkt[6], pkt[7], pkt[8], pkt[9]);
        Serial.println(line);
      }
    }
  }
}
