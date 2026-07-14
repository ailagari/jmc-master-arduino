/*==============================================================================
  JMCMotor.h  -  Device class for a single JMC integrated servo/stepper drive
==============================================================================
  Part of the JMC_MASTER standard motor-control library.

  A JMCMotor represents ONE drive (one Modbus slave ID) on a shared JMCBus.
  Create one JMCBus for the physical RS-485 bus, then one JMCMotor per drive:

    JMCBus  bus(Serial3);
    JMCMotor m1(bus, 1), m2(bus, 2);
    ...
    bus.beginControllino(115200);
    m1.begin(); m2.begin();

  UNITS (all public API is in real engineering units; scaling to the drive's
  internal register format is done inside the library, per the JMC Modbus-RTU
  manual):
    * speed / velocity ....... revolutions per second (rps)
    * acceleration / decel ... rps per second (rps/s)
    * position / offset ...... encoder steps (steps-per-rev set by drive P17)

  Every command returns a JMCResult so callers can detect a dead / faulted
  drive. Getters return the value and stash the transport status in
  lastResult().
------------------------------------------------------------------------------*/
#ifndef JMCMotor_h
#define JMCMotor_h

#include <Arduino.h>
#include "JMCBus.h"

// JMC Modbus register map (see manual section 8, "Register list").
namespace JMCReg {
  const uint16_t ERROR      = 0x1001; // RO  error register
  const uint16_t FORMAT     = 0x6000; // RW  32-bit word order (0=MSB first)
  const uint16_t QUICKSTOP  = 0x605A; // RW  quick-stop code
  const uint16_t HALTCODE   = 0x605D; // RW  halt code
  const uint16_t CONTROL    = 0x6040; // WO  control word
  const uint16_t STATUS     = 0x6041; // RO  status word
  const uint16_t MODE       = 0x6060; // WO  modes of operation
  const uint16_t MODE_DISP  = 0x6061; // RO  mode display
  const uint16_t POS_ACTUAL = 0x6064; // RO  position actual value (INT32)
  const uint16_t VEL_ACTUAL = 0x606C; // RO  velocity actual value (INT32)
  const uint16_t TARGET_POS = 0x607A; // RW  target position (INT32)
  const uint16_t HOME_OFFSET= 0x607C; // RW  home offset (INT32)
  const uint16_t TARGET_VEL = 0x6081; // RW  target velocity (INT32)
  const uint16_t ACCEL      = 0x6083; // RW  acceleration (UINT16)
  const uint16_t DECEL      = 0x6084; // RW  deceleration (UINT16)
  const uint16_t QS_DECEL   = 0x6085; // RW  quick-stop deceleration (UINT16)
  const uint16_t HOME_METHOD= 0x6098; // RW  homing method (INT16)
  const uint16_t HOME_SPEED = 0x6099; // RW  speed to find mechanical origin (U32)
  const uint16_t HOME_ACCEL = 0x609A; // RW  homing acceleration (UINT16)
  const uint16_t HOME_ZEROSPD=0x609B; // RW  speed to find zero origin (U32)
}

class JMCMotor {
  public:
    enum OperationMode : uint8_t {
      MODE_POSITION = 1,
      MODE_VELOCITY = 3,
      MODE_HOMING   = 6
    };

    enum QuickStopMode : uint8_t {
      QUICK_STOP_DECEL     = 1,  // decelerate on the current deceleration ramp
      QUICK_STOP_FAST      = 2,  // decelerate on the quick-stop ramp
      QUICK_STOP_IMMEDIATE = 3   // stop immediately
    };

    // Decoded status word (0x6041), bit meanings per manual section "0x6041".
    struct MotorStatus {
      bool readyToInit;        // bit0
      bool initComplete;       // bit1
      bool motorEnabled;       // bit2
      bool errorStatus;        // bit3  (1 = drive fault)
      bool driveWorking;       // bit4
      bool quickStopActive;    // bit5
      bool initState;          // bit6
      bool warning;            // bit7
      bool motorHalt;          // bit8
      bool motorRunning;       // bit9
      bool targetReached;      // bit10
      bool swMechanicalOrigin; // bit11
      bool homingComplete;     // bit12 (also: "can set new position")
      bool overPositionError;  // bit13
      bool cwLimit;            // bit14
      bool ccwLimit;           // bit15
      bool valid;              // false if the status read failed
    };

    // Decoded error register (0x1001).
    struct ErrorFlags {
      bool generic;      // bit0
      bool current;      // bit1
      bool voltage;      // bit2
      bool temperature;  // bit3
      bool communication;// bit4
      bool overPosition; // bit5
      bool phaseLoss;    // bit7
      uint16_t raw;
      bool valid;
    };

    JMCMotor(JMCBus& bus, uint8_t slaveId);

    // Read format register, then apply the default accel/decel profile and put
    // the drive into position mode. Returns JMC_OK only if the drive answered.
    JMCResult begin(float acceleration = 1.0f, float deceleration = 1.0f);

    // True if the drive currently answers a status read.
    bool isPresent();

    // ---- Configuration ----------------------------------------------------
    JMCResult setAccelDecel(float accel_rps_s, float decel_rps_s);
    JMCResult setOperationMode(OperationMode mode);
    JMCResult loosenBrake();
    JMCResult enable();          // operation enabled (control word 0x000F)
    JMCResult alarmReset();      // clear fault (control word bit7)

    // ---- Position mode ----------------------------------------------------
    // One-shot move. absolute=false => relative move (drive bit6), no software
    // position add (this is the fix for the double-count bug).
    JMCResult moveToPosition(long steps, float velocity_rps, bool absolute = true);

    // Synchronised move across several drives: prepare each, then enable+start
    // them back-to-back so they launch together.
    JMCResult preparePositionMove(long steps, float velocity_rps, bool absolute = true);
    JMCResult enableMovement();  // arm (sets sample bit)
    JMCResult startMovement();   // launch (clears sample bit)

    long getPosition();          // encoder steps (see lastResult())

    // ---- Velocity mode ----------------------------------------------------
    JMCResult setVelocity(float velocity_rps);        // set mode + run now
    JMCResult setTargetVelocity(float velocity_rps);  // just write 0x6081
    JMCResult prepareVelocityMode(float velocity_rps);// for synchronised start
    float getVelocity();                              // rps (see lastResult())

    // ---- Homing -----------------------------------------------------------
    JMCResult setHomingVelocity(float velocity_rps);
    JMCResult setHomingAccel(float accel_rps_s);
    JMCResult setHomingOffset(long steps);
    JMCResult performHoming(uint8_t method);   // methods 0..12
    JMCResult setZeroPosition();               // current position becomes 0
    // Redefine the position counter WITHOUT moving: after this, the current
    // physical position reads <value> (homing method 0 + home offset).
    JMCResult setCurrentPosition(long value);

    // ---- Stopping ---------------------------------------------------------
    JMCResult stop();                          // controlled halt (control 0x010F)
    JMCResult quickStop(QuickStopMode mode = QUICK_STOP_FAST);
    JMCResult eStop();                         // immediate quick-stop

    // ---- Status / diagnostics --------------------------------------------
    uint16_t    getStatusWord();               // raw 0x6041 (see lastResult())
    MotorStatus getDetailedStatus();
    ErrorFlags  getErrorFlags();               // decode 0x1001
    bool        isRunning();                   // status bit9
    bool        isTargetReached();             // status bit10
    bool        hasFault();                    // status bit3

    // ---- Broadcast (slave 0 -> every drive at once) -----------------------
    JMCResult broadcastPrepareMove(long steps, float velocity_rps, bool absolute = true);
    JMCResult broadcastSetVelocity(float velocity_rps);
    JMCResult broadcastEnableMovement();
    JMCResult broadcastStartMovement();
    JMCResult broadcastStop();

    // ---- Introspection ----------------------------------------------------
    uint8_t   slaveId() const   { return _slave; }
    JMCResult lastResult() const{ return _last; }
    JMCBus&   bus() const       { return _bus; }

  private:
    JMCBus&  _bus;
    uint8_t  _slave;
    float    _accel = 1.0f;
    float    _decel = 1.0f;
    bool     _formatMSBFirst = true; // 0x6000 == 0 (JMC default)
    uint16_t _moveBase = 0x000F;     // base control word for the pending move
    JMCResult _last = JMC_OK;

    // Scaling helpers (manual: speed reg = rps*10, accel reg = rps/s*10).
    static uint16_t toSpeedReg16(float rps);
    static int32_t  toSpeedReg32(float rps);
    static uint16_t toAccelReg(float rps_s);

    // Format-aware 32-bit access.
    JMCResult write32(uint8_t slave, uint16_t reg, int32_t value);
    JMCResult read32(uint16_t reg, int32_t& out);

    JMCResult ctrl(uint16_t value) { _last = _bus.writeSingle(_slave, JMCReg::CONTROL, value); return _last; }
};

#endif
