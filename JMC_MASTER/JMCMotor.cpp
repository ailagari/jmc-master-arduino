/*==============================================================================
  JMCMotor.cpp  -  Device class for a single JMC drive (built on JMCBus)
==============================================================================*/
#include "JMCMotor.h"
#include <math.h>

// Control-word bit patterns (manual section "0x6040 control word").
static const uint16_t CW_INIT       = 0x0001; // parameter/variable init, brake shut
static const uint16_t CW_BRAKE_OPEN = 0x0003; // drive power, brake open, motor off
static const uint16_t CW_ENABLE     = 0x000F; // operation enabled
static const uint16_t CW_SAMPLE_BIT = 0x0010; // bit4: position sampling / start homing
static const uint16_t CW_RELATIVE   = 0x0040; // bit6: relative positioning
static const uint16_t CW_HALT       = 0x010F; // bit8: halt (controlled stop)
static const uint16_t CW_QUICKSTOP  = 0x0002; // bit2: quick stop
static const uint16_t CW_RESET      = 0x0080; // bit7: reset & clear error

JMCMotor::JMCMotor(JMCBus& bus, uint8_t slaveId) : _bus(bus), _slave(slaveId) {}

//------------------------------------------------------------------------------
// Scaling helpers  (manual: speed reg = actual_rps * 10; accel reg = rps/s * 10)
//------------------------------------------------------------------------------
uint16_t JMCMotor::toSpeedReg16(float rps)  { return (uint16_t)lroundf(rps * 10.0f); }
int32_t  JMCMotor::toSpeedReg32(float rps)  { return (int32_t)lroundf(rps * 10.0f); }
uint16_t JMCMotor::toAccelReg(float rps_s) {
  long v = lroundf(rps_s * 10.0f);
  if (v < 0)     v = 0;
  if (v > 65535) v = 65535;
  return (uint16_t)v;
}

//------------------------------------------------------------------------------
// Format-aware 32-bit register access
//------------------------------------------------------------------------------
JMCResult JMCMotor::write32(uint8_t slave, uint16_t reg, int32_t value) {
  uint16_t hi = (uint16_t)((uint32_t)value >> 16);
  uint16_t lo = (uint16_t)((uint32_t)value & 0xFFFF);
  uint16_t words[2];
  if (_formatMSBFirst) { words[0] = hi; words[1] = lo; }  // 0x6000 = 0
  else                 { words[0] = lo; words[1] = hi; }  // 0x6000 = 1
  _last = _bus.writeMultiple(slave, reg, words, 2);
  return _last;
}

JMCResult JMCMotor::read32(uint16_t reg, int32_t& out) {
  uint16_t words[2] = {0, 0};
  _last = _bus.readHolding(_slave, reg, words, 2);
  if (_last != JMC_OK) { out = 0; return _last; }
  uint32_t v;
  if (_formatMSBFirst) v = ((uint32_t)words[0] << 16) | words[1];
  else                 v = ((uint32_t)words[1] << 16) | words[0];
  out = (int32_t)v;
  return JMC_OK;
}

//------------------------------------------------------------------------------
// Bring-up
//------------------------------------------------------------------------------
JMCResult JMCMotor::begin(float acceleration, float deceleration) {
  _accel = acceleration;
  _decel = deceleration;

  // Detect 32-bit word order (default 0 = MSB first). If the read fails we keep
  // the default and the presence check below will report the comms failure.
  uint16_t fmt = 0;
  if (_bus.readHolding(_slave, JMCReg::FORMAT, &fmt, 1) == JMC_OK) {
    _formatMSBFirst = (fmt == 0);
  }

  ctrl(CW_INIT);          // 1: parameter init
  ctrl(CW_BRAKE_OPEN);    // 3: brake open, motor still disabled
  ctrl(CW_ENABLE);        // F: operation enabled
  setOperationMode(MODE_POSITION);
  setAccelDecel(_accel, _decel);

  // Safe homing defaults so performHoming() works out of the box. A zero
  // homing / zero-origin speed makes the drive reject the homing operation
  // (manual: "beyond range will lead to homing operation failed"). Override
  // any of these later with setHomingVelocity()/setHomingAccel().
  setHomingAccel(_accel > 0.0f ? _accel : 5.0f);
  write32(_slave, JMCReg::HOME_SPEED,   toSpeedReg32(1.0f)); // approach speed
  write32(_slave, JMCReg::HOME_ZEROSPD, toSpeedReg32(1.0f)); // zero-find speed

  getStatusWord();        // presence probe -> sets _last
  return _last;
}

bool JMCMotor::isPresent() {
  getStatusWord();
  return _last == JMC_OK;
}

//------------------------------------------------------------------------------
// Configuration
//------------------------------------------------------------------------------
JMCResult JMCMotor::setAccelDecel(float accel_rps_s, float decel_rps_s) {
  _accel = accel_rps_s;
  _decel = decel_rps_s;
  JMCResult r = _bus.writeSingle(_slave, JMCReg::ACCEL, toAccelReg(accel_rps_s));
  if (r != JMC_OK) { _last = r; return r; }
  _last = _bus.writeSingle(_slave, JMCReg::DECEL, toAccelReg(decel_rps_s));
  return _last;
}

JMCResult JMCMotor::setOperationMode(OperationMode mode) {
  enable();
  _last = _bus.writeSingle(_slave, JMCReg::MODE, (uint16_t)mode);
  return _last;
}

JMCResult JMCMotor::loosenBrake() { return ctrl(CW_BRAKE_OPEN); }
JMCResult JMCMotor::enable()      { return ctrl(CW_ENABLE); }
JMCResult JMCMotor::alarmReset()  { return ctrl(CW_RESET); }

//------------------------------------------------------------------------------
// Position mode
//------------------------------------------------------------------------------
JMCResult JMCMotor::moveToPosition(long steps, float velocity_rps, bool absolute) {
  JMCResult r = preparePositionMove(steps, velocity_rps, absolute);
  if (r != JMC_OK) return r;
  r = enableMovement();          // sample new position + run
  if (r != JMC_OK) return r;
  return startMovement();        // reset sample bit
}

JMCResult JMCMotor::preparePositionMove(long steps, float velocity_rps, bool absolute) {
  setOperationMode(MODE_POSITION);
  _moveBase = absolute ? CW_ENABLE : (CW_ENABLE | CW_RELATIVE);
  // NOTE: for a relative move we let the DRIVE add the offset (bit6). We do NOT
  // add getPosition() in software - doing both was the double-count bug.
  write32(_slave, JMCReg::TARGET_VEL, toSpeedReg32(fabs(velocity_rps)));
  write32(_slave, JMCReg::TARGET_POS, (int32_t)steps);
  return _last;
}

JMCResult JMCMotor::enableMovement() { return ctrl(_moveBase | CW_SAMPLE_BIT); }
JMCResult JMCMotor::startMovement()  { return ctrl(_moveBase); }

long JMCMotor::getPosition() {
  int32_t v = 0;
  read32(JMCReg::POS_ACTUAL, v);
  return (long)v;
}

//------------------------------------------------------------------------------
// Velocity mode
//------------------------------------------------------------------------------
JMCResult JMCMotor::setVelocity(float velocity_rps) {
  setOperationMode(MODE_VELOCITY);
  setTargetVelocity(velocity_rps);
  return enable();               // 0x000F -> run
}

JMCResult JMCMotor::setTargetVelocity(float velocity_rps) {
  return write32(_slave, JMCReg::TARGET_VEL, toSpeedReg32(velocity_rps));
}

JMCResult JMCMotor::prepareVelocityMode(float velocity_rps) {
  setOperationMode(MODE_VELOCITY);
  setTargetVelocity(velocity_rps);
  _moveBase = CW_ENABLE;
  return _last;
}

float JMCMotor::getVelocity() {
  int32_t v = 0;
  read32(JMCReg::VEL_ACTUAL, v);
  return v / 10.0f;              // manual: actual rps = register / 10
}

//------------------------------------------------------------------------------
// Homing
//------------------------------------------------------------------------------
JMCResult JMCMotor::setHomingVelocity(float velocity_rps) {
  return write32(_slave, JMCReg::HOME_SPEED, toSpeedReg32(fabs(velocity_rps)));
}

JMCResult JMCMotor::setHomingAccel(float accel_rps_s) {
  _last = _bus.writeSingle(_slave, JMCReg::HOME_ACCEL, toAccelReg(accel_rps_s));
  return _last;
}

JMCResult JMCMotor::setHomingOffset(long steps) {
  return write32(_slave, JMCReg::HOME_OFFSET, (int32_t)steps);
}

JMCResult JMCMotor::performHoming(uint8_t method) {
  if (method > 12) { _last = JMC_ERR_PARAM; return _last; }
  setOperationMode(MODE_HOMING);
  _last = _bus.writeSingle(_slave, JMCReg::HOME_METHOD, method);
  if (_last != JMC_OK) return _last;
  ctrl(CW_ENABLE);                       // ensure enabled, bit4 low
  return ctrl(CW_ENABLE | CW_SAMPLE_BIT);// bit4 0->1 starts homing
}

JMCResult JMCMotor::setZeroPosition() { return setCurrentPosition(0); }

// Redefine the position counter without any movement. Homing method 0 declares
// the current residence the origin, and the home offset (0x607C) shifts the
// readout, so afterwards the current physical position reads <value>.
JMCResult JMCMotor::setCurrentPosition(long value) {
  setOperationMode(MODE_HOMING);
  _bus.writeSingle(_slave, JMCReg::HOME_METHOD, 0);   // method 0: no movement
  write32(_slave, JMCReg::HOME_OFFSET, (int32_t)value);
  ctrl(CW_ENABLE);
  return ctrl(CW_ENABLE | CW_SAMPLE_BIT);             // bit4 0->1 executes it
}

//------------------------------------------------------------------------------
// Stopping
//------------------------------------------------------------------------------
JMCResult JMCMotor::stop() { return ctrl(CW_HALT); }

JMCResult JMCMotor::quickStop(QuickStopMode mode) {
  _bus.writeSingle(_slave, JMCReg::QUICKSTOP, (uint16_t)mode); // how to stop
  return ctrl(CW_QUICKSTOP);                                   // bit2: do it
}

JMCResult JMCMotor::eStop() { return quickStop(QUICK_STOP_IMMEDIATE); }

//------------------------------------------------------------------------------
// Status / diagnostics
//------------------------------------------------------------------------------
uint16_t JMCMotor::getStatusWord() {
  uint16_t s = 0;
  _last = _bus.readHolding(_slave, JMCReg::STATUS, &s, 1);
  return (_last == JMC_OK) ? s : 0;
}

JMCMotor::MotorStatus JMCMotor::getDetailedStatus() {
  MotorStatus st;
  uint16_t s = getStatusWord();
  st.valid = (_last == JMC_OK);
  st.readyToInit        = s & 0x0001;
  st.initComplete       = s & 0x0002;
  st.motorEnabled       = s & 0x0004;
  st.errorStatus        = s & 0x0008;
  st.driveWorking       = s & 0x0010;
  st.quickStopActive    = s & 0x0020;
  st.initState          = s & 0x0040;
  st.warning            = s & 0x0080;
  st.motorHalt          = s & 0x0100;
  st.motorRunning       = s & 0x0200;
  st.targetReached      = s & 0x0400;
  st.swMechanicalOrigin = s & 0x0800;
  st.homingComplete     = s & 0x1000;
  st.overPositionError  = s & 0x2000;
  st.cwLimit            = s & 0x4000;
  st.ccwLimit           = s & 0x8000;
  return st;
}

JMCMotor::ErrorFlags JMCMotor::getErrorFlags() {
  ErrorFlags e;
  uint16_t r = 0;
  _last = _bus.readHolding(_slave, JMCReg::ERROR, &r, 1);
  e.valid         = (_last == JMC_OK);
  e.raw           = r;
  e.generic       = r & 0x0001;
  e.current       = r & 0x0002;
  e.voltage       = r & 0x0004;
  e.temperature   = r & 0x0008;
  e.communication = r & 0x0010;
  e.overPosition  = r & 0x0020;
  e.phaseLoss     = r & 0x0080;
  return e;
}

bool JMCMotor::isRunning()       { uint16_t s = getStatusWord(); return (_last == JMC_OK) && (s & 0x0200); }
bool JMCMotor::isTargetReached() { uint16_t s = getStatusWord(); return (_last == JMC_OK) && (s & 0x0400); }
bool JMCMotor::hasFault()        { uint16_t s = getStatusWord(); return (_last == JMC_OK) && (s & 0x0008); }

//------------------------------------------------------------------------------
// Broadcast (slave 0) - manual: only write 0x06 / 0x10 allowed, no response
//------------------------------------------------------------------------------
JMCResult JMCMotor::broadcastPrepareMove(long steps, float velocity_rps, bool absolute) {
  _bus.writeSingle(0, JMCReg::MODE, MODE_POSITION);
  _moveBase = absolute ? CW_ENABLE : (CW_ENABLE | CW_RELATIVE);
  write32(0, JMCReg::TARGET_VEL, toSpeedReg32(fabs(velocity_rps)));
  write32(0, JMCReg::TARGET_POS, (int32_t)steps);
  return _last;
}

JMCResult JMCMotor::broadcastSetVelocity(float velocity_rps) {
  return write32(0, JMCReg::TARGET_VEL, toSpeedReg32(velocity_rps));
}

JMCResult JMCMotor::broadcastEnableMovement() {
  _last = _bus.writeSingle(0, JMCReg::CONTROL, _moveBase | CW_SAMPLE_BIT);
  return _last;
}

JMCResult JMCMotor::broadcastStartMovement() {
  _last = _bus.writeSingle(0, JMCReg::CONTROL, _moveBase);
  return _last;
}

JMCResult JMCMotor::broadcastStop() {
  _last = _bus.writeSingle(0, JMCReg::CONTROL, CW_HALT);
  return _last;
}
