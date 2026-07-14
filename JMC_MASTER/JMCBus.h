/*==============================================================================
  JMCBus.h  -  Hardened, portable Modbus-RTU (RS-485) transport for JMC drives
==============================================================================
  Part of the JMC_MASTER standard motor-control library.

  This class owns the RS-485 bus. One JMCBus instance is shared by all the
  JMCMotor devices on the same physical bus. It implements the three Modbus
  function codes the JMC drives support (0x03 read, 0x06 write-single,
  0x10 write-multiple) with:

    * CRC-16 (poly 0xA001) generated on TX and VERIFIED on every response
    * Modbus exception-frame detection (function code | 0x80) + error code
    * Response validation (slave address, function code, byte count)
    * Real timeouts (millis based) instead of blind delay()
    * Automatic retries on timeout / CRC / exception
    * Correct RS-485 half-duplex turnaround (flush() before switching to RX)
    * 3.5-character inter-frame idle gap per the Modbus-RTU spec

  PORTABILITY
  -----------
  Two ways to bring the bus up:

    bus.beginControllino(115200);          // Controllino (needs the macro below)
    bus.begin(115200, DE_PIN);             // any Arduino + RS-485 transceiver
    bus.begin(115200, DE_PIN, RE_PIN);     // separate DE / RE pins

  To use the Controllino convenience mode, define this BEFORE including the
  library (e.g. at the very top of your .ino):

    #define JMC_USE_CONTROLLINO
    #include <Controllino.h>
    #include "JMCBus.h"

  For a generic board, wire the transceiver's DE (and RE, if separate) to a
  GPIO and pass it to begin(). With DE and RE tied together, pass only dePin.
------------------------------------------------------------------------------*/
#ifndef JMCBus_h
#define JMCBus_h

#include <Arduino.h>
#include "JMCConfig.h"   // platform switch (JMC_USE_CONTROLLINO) - shared by all TUs

// Result / error codes returned by every bus transaction.
enum JMCResult : uint8_t {
  JMC_OK = 0,          // transaction completed, response verified
  JMC_ERR_TIMEOUT,     // no (or incomplete) response before the timeout
  JMC_ERR_CRC,         // response CRC did not match
  JMC_ERR_EXCEPTION,   // slave returned a Modbus exception frame
  JMC_ERR_BADFRAME,    // wrong slave / function / byte-count in response
  JMC_ERR_PARAM        // invalid argument supplied by the caller
};

class JMCBus {
  public:
    explicit JMCBus(HardwareSerial& serial);

    // --- Bring-up -----------------------------------------------------------
    // Generic RS-485 transceiver: dePin drives the driver-enable (HIGH = TX).
    // If DE and RE are separate, pass rePin too (RE is active-low, so it is
    // driven together with DE: HIGH to transmit, LOW to receive).
    void begin(uint32_t baud, int dePin, int rePin = -1);

    // Controllino built-in RS-485 (Serial3). Requires JMC_USE_CONTROLLINO.
    void beginControllino(uint32_t baud);

    // --- Tuning (sensible defaults; override before/after begin) -------------
    void setResponseTimeout(uint16_t ms) { _timeoutMs = ms; }
    void setRetries(uint8_t n)           { _retries = n; }
    void setInterFrameGap(uint16_t us)   { _gapUs = us; }

    // --- Modbus operations --------------------------------------------------
    // All return JMC_OK on success. For slave address 0 (broadcast) no
    // response is expected and the call returns JMC_OK after the frame is sent
    // (broadcast is only valid for write 0x06 / 0x10, never for reads).
    JMCResult writeSingle(uint8_t slave, uint16_t reg, uint16_t value);
    JMCResult writeMultiple(uint8_t slave, uint16_t reg,
                            const uint16_t* words, uint8_t count);
    JMCResult readHolding(uint8_t slave, uint16_t reg,
                          uint16_t* out, uint8_t count);

    // Last Modbus exception code (valid after JMC_ERR_EXCEPTION), 0 otherwise.
    uint8_t lastException() const { return _lastException; }

    // Human-readable name for a result code (for logging).
    static const char* resultName(JMCResult r);

    // CRC-16/Modbus (poly 0xA001). Exposed for testing / advanced use.
    static uint16_t crc16(const uint8_t* data, uint16_t len);

  private:
    HardwareSerial& _serial;
    int      _dePin        = -1;
    int      _rePin        = -1;
    bool     _useControllino = false;
    uint16_t _timeoutMs    = 60;    // per-attempt response timeout
    uint8_t  _retries      = 2;     // extra attempts after the first
    uint16_t _gapUs        = 350;   // >= 3.5 char times @115200
    uint32_t _lastActivityUs = 0;
    uint8_t  _lastException = 0;

    void txEnable();
    void rxEnable();
    void interFrameGuard();
    void drainRx();

    // Send a fully-built frame (without CRC) and read/verify the response.
    // reqLen excludes the 2 CRC bytes (they are appended here).
    // expectedRespLen is the full response length including CRC (0 = broadcast).
    JMCResult transact(uint8_t* req, uint8_t reqLen,
                       uint8_t* resp, uint8_t expectedRespLen,
                       uint8_t slave, uint8_t funcCode);
};

#endif
