/*==============================================================================
  JMCBus.cpp  -  Hardened, portable Modbus-RTU transport for JMC drives
==============================================================================*/
#include "JMCBus.h"

#ifdef JMC_USE_CONTROLLINO
  #include <Controllino.h>
#endif

// Largest frame we ever build/receive with these drives:
//   write-multiple of 4 x 32-bit regs = slave+fn+addr(2)+num(2)+bytecnt(1)
//                                       +16 data +2 CRC = 25 bytes.
// 32 gives comfortable head-room.
static const uint8_t JMC_MAX_FRAME = 32;

JMCBus::JMCBus(HardwareSerial& serial) : _serial(serial) {}

//------------------------------------------------------------------------------
// Bring-up
//------------------------------------------------------------------------------
void JMCBus::begin(uint32_t baud, int dePin, int rePin) {
  _useControllino = false;
  _dePin = dePin;
  _rePin = rePin;

  if (_dePin >= 0) { pinMode(_dePin, OUTPUT); }
  if (_rePin >= 0) { pinMode(_rePin, OUTPUT); }

  _serial.begin(baud, SERIAL_8N1);   // JMC default: 8 data, 1 stop, no parity
  rxEnable();
  _lastActivityUs = micros();
}

void JMCBus::beginControllino(uint32_t baud) {
#ifdef JMC_USE_CONTROLLINO
  _useControllino = true;
  _serial.begin(baud, SERIAL_8N1);
  Controllino_RS485Init();
  Controllino_RS485RxEnable();
  _lastActivityUs = micros();
#else
  // Controllino support was not compiled in (JMC_USE_CONTROLLINO is off in
  // JMCConfig.h). Start the UART anyway so the build/behaviour degrades
  // gracefully, but direction control will not work - use begin(baud, dePin).
  _useControllino = false;
  _serial.begin(baud, SERIAL_8N1);
  _lastActivityUs = micros();
#endif
}

//------------------------------------------------------------------------------
// RS-485 direction control
//------------------------------------------------------------------------------
void JMCBus::txEnable() {
  if (_useControllino) {
#ifdef JMC_USE_CONTROLLINO
    Controllino_RS485TxEnable();
#endif
    return;
  }
  if (_rePin >= 0) digitalWrite(_rePin, HIGH); // disable receiver (RE active-low)
  if (_dePin >= 0) digitalWrite(_dePin, HIGH); // enable driver
}

void JMCBus::rxEnable() {
  if (_useControllino) {
#ifdef JMC_USE_CONTROLLINO
    Controllino_RS485RxEnable();
#endif
    return;
  }
  if (_dePin >= 0) digitalWrite(_dePin, LOW);  // disable driver
  if (_rePin >= 0) digitalWrite(_rePin, LOW);  // enable receiver (RE active-low)
}

//------------------------------------------------------------------------------
// Timing helpers
//------------------------------------------------------------------------------
void JMCBus::interFrameGuard() {
  // Guarantee >= 3.5 char times of bus idle before we start a new frame.
  uint32_t elapsed = micros() - _lastActivityUs;
  if (elapsed < _gapUs) {
    delayMicroseconds(_gapUs - elapsed);
  }
}

void JMCBus::drainRx() {
  while (_serial.available()) _serial.read();
}

//------------------------------------------------------------------------------
// CRC-16 / Modbus (poly 0xA001, init 0xFFFF)
//------------------------------------------------------------------------------
uint16_t JMCBus::crc16(const uint8_t* data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else              crc >>= 1;
    }
  }
  return crc;   // transmit low byte first, then high byte
}

//------------------------------------------------------------------------------
// Core transaction: send request (+CRC), receive & validate response.
//------------------------------------------------------------------------------
JMCResult JMCBus::transact(uint8_t* req, uint8_t reqLen,
                           uint8_t* resp, uint8_t expectedRespLen,
                           uint8_t slave, uint8_t funcCode) {
  // Append CRC (low byte first).
  uint16_t crc = crc16(req, reqLen);
  req[reqLen]     = (uint8_t)(crc & 0xFF);
  req[reqLen + 1] = (uint8_t)(crc >> 8);
  uint8_t totalReq = reqLen + 2;

  uint8_t attempts = _retries + 1;
  JMCResult lastErr = JMC_ERR_TIMEOUT;

  for (uint8_t a = 0; a < attempts; a++) {
    interFrameGuard();
    drainRx();

    // --- Transmit ---
    txEnable();
    _serial.write(req, totalReq);
    _serial.flush();                 // block until the last bit is on the wire
    delayMicroseconds(50);           // transceiver settle before releasing DE
    rxEnable();
    _lastActivityUs = micros();

    // --- Broadcast: no response expected ---
    if (slave == 0) {
      delayMicroseconds(_gapUs);     // let all slaves process
      _lastActivityUs = micros();
      return JMC_OK;
    }

    // --- Receive with timeout ---
    uint8_t idx = 0;
    uint32_t start = millis();
    while (idx < expectedRespLen) {
      if (_serial.available()) {
        resp[idx++] = (uint8_t)_serial.read();
      } else if ((uint16_t)(millis() - start) > _timeoutMs) {
        break;
      }
    }
    _lastActivityUs = micros();

    // --- Validate ---
    if (idx < 5) {                   // too short to be any valid response
      lastErr = JMC_ERR_TIMEOUT;
      continue;
    }

    if (resp[0] != slave) {          // wrong slave answered
      lastErr = JMC_ERR_BADFRAME;
      continue;
    }

    // Exception frame? (function code with high bit set)
    if (resp[1] == (funcCode | 0x80)) {
      // [slave][fn|0x80][excCode][crcLo][crcHi]
      uint16_t rc = crc16(resp, 3);
      if (((rc & 0xFF) == resp[3]) && ((rc >> 8) == resp[4])) {
        _lastException = resp[2];
        return JMC_ERR_EXCEPTION;
      }
      lastErr = JMC_ERR_CRC;
      continue;
    }

    if (resp[1] != funcCode || idx < expectedRespLen) {
      lastErr = JMC_ERR_BADFRAME;
      continue;
    }

    // CRC over everything except the trailing 2 CRC bytes.
    uint16_t rc = crc16(resp, expectedRespLen - 2);
    if (((rc & 0xFF) != resp[expectedRespLen - 2]) ||
        ((rc >> 8)  != resp[expectedRespLen - 1])) {
      lastErr = JMC_ERR_CRC;
      continue;
    }

    _lastException = 0;
    return JMC_OK;
  }

  return lastErr;
}

//------------------------------------------------------------------------------
// 0x06  Write single 16-bit register
//------------------------------------------------------------------------------
JMCResult JMCBus::writeSingle(uint8_t slave, uint16_t reg, uint16_t value) {
  uint8_t req[JMC_MAX_FRAME];
  req[0] = slave;
  req[1] = 0x06;
  req[2] = (uint8_t)(reg >> 8);
  req[3] = (uint8_t)(reg & 0xFF);
  req[4] = (uint8_t)(value >> 8);
  req[5] = (uint8_t)(value & 0xFF);

  uint8_t resp[JMC_MAX_FRAME];
  // Response to 0x06 echoes the request: 8 bytes total (6 + 2 CRC).
  return transact(req, 6, resp, (slave == 0 ? 0 : 8), slave, 0x06);
}

//------------------------------------------------------------------------------
// 0x10  Write multiple 16-bit registers (used for all 32-bit values)
//------------------------------------------------------------------------------
JMCResult JMCBus::writeMultiple(uint8_t slave, uint16_t reg,
                                const uint16_t* words, uint8_t count) {
  if (count == 0 || (7 + count * 2 + 2) > JMC_MAX_FRAME) return JMC_ERR_PARAM;

  uint8_t req[JMC_MAX_FRAME];
  req[0] = slave;
  req[1] = 0x10;
  req[2] = (uint8_t)(reg >> 8);
  req[3] = (uint8_t)(reg & 0xFF);
  req[4] = 0x00;
  req[5] = count;                 // number of 16-bit registers
  req[6] = count * 2;             // byte count
  uint8_t p = 7;
  for (uint8_t i = 0; i < count; i++) {
    req[p++] = (uint8_t)(words[i] >> 8);
    req[p++] = (uint8_t)(words[i] & 0xFF);
  }

  uint8_t resp[JMC_MAX_FRAME];
  // Response to 0x10: [slave][0x10][regHi][regLo][numHi][numLo][crcLo][crcHi] = 8
  return transact(req, p, resp, (slave == 0 ? 0 : 8), slave, 0x10);
}

//------------------------------------------------------------------------------
// 0x03  Read holding registers
//------------------------------------------------------------------------------
JMCResult JMCBus::readHolding(uint8_t slave, uint16_t reg,
                              uint16_t* out, uint8_t count) {
  if (slave == 0) return JMC_ERR_PARAM;             // broadcast reads illegal
  if (count == 0 || (3 + count * 2 + 2) > JMC_MAX_FRAME) return JMC_ERR_PARAM;

  uint8_t req[JMC_MAX_FRAME];
  req[0] = slave;
  req[1] = 0x03;
  req[2] = (uint8_t)(reg >> 8);
  req[3] = (uint8_t)(reg & 0xFF);
  req[4] = 0x00;
  req[5] = count;

  uint8_t resp[JMC_MAX_FRAME];
  uint8_t expected = 3 + count * 2 + 2;   // addr+fn+bytecnt + data + CRC
  JMCResult r = transact(req, 6, resp, expected, slave, 0x03);
  if (r != JMC_OK) return r;

  if (resp[2] != count * 2) return JMC_ERR_BADFRAME;
  for (uint8_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }
  return JMC_OK;
}

//------------------------------------------------------------------------------
const char* JMCBus::resultName(JMCResult r) {
  switch (r) {
    case JMC_OK:            return "OK";
    case JMC_ERR_TIMEOUT:   return "TIMEOUT";
    case JMC_ERR_CRC:       return "CRC";
    case JMC_ERR_EXCEPTION: return "EXCEPTION";
    case JMC_ERR_BADFRAME:  return "BADFRAME";
    case JMC_ERR_PARAM:     return "PARAM";
    default:                return "?";
  }
}
