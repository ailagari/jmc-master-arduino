/*==============================================================================
  JMC_MASTER.ino  -  Standard N-motor JMC controller (UDP command interface)
==============================================================================
  Ready-to-run controller for up to MOTOR_COUNT JMC Modbus-RTU drives on one
  RS-485 bus, commanded over Ethernet UDP. Built on the hardened, portable
  JMCBus + JMCMotor library. Implements the JMC_CONTROLLINO_V3 command system.

  NON-BLOCKING DESIGN
  -------------------
  The main loop never blocks:
    * UDP commands are polled every pass and answered immediately.
    * A background monitor reads ONE motor's status word per tick (round
      robin), caches it, and pushes EVENT packets to the PC on changes:
        EVENT:LIMIT:Mn:CW / CCW      (limit switch hit; includes POS + status)
        EVENT:LIMIT:Mn:CW_CLEARED    (limit released)
        EVENT:FAULT:Mn ...           (drive fault appeared; 0x1001 decoded)
        EVENT:ONLINE:Mn / OFFLINE:Mn (drive appeared / stopped answering)
    * Z / ZO redefine the position counter instantly in the drive (homing
      method 0 + home offset) - no movement, no waiting.

  COMMAND SET (JMC_CONTROLLINO_V3)
  --------------------------------
    P:p1,p2,...      absolute move (blank field = skip motor). Reply: OK
    P:? / P:,,? ...  read position of the motors whose slot holds '?'
                     P:? -> M1   P:,,? -> M3   P:?,? -> M1 and M2
    PA:?             read positions of ALL motors -> M1=...,M2=...,...
    S:0[,FMT]        status all motors   FMT = RAW|COMPACT|DETAIL|STATE|BITS|FLAGS
    S:n[,FMT]        status one motor (n = 1..MOTOR_COUNT)
    SD               detailed human-readable status, ALL motors
    SD:? / SD:,,?    detailed status, '?' slots (SD:? -> M1, SD:,,? -> M3)
    B                stop all with deceleration
    B:1 / B:2 / B:3  deceleration brake / fast brake / immediate brake
    L                loosen brakes, all motors
    L:1,2  L:all     loosen brakes, selected motors
    BS               brake status summary
    Z  Z:1,2  Z:all  current position becomes 0 (no movement)
    ZO:v1,v2,...     current position becomes the given value (no movement)
                     e.g. ZO:10000,1000 -> M1 now reads 10000, M2 reads 1000
    ZS               zero-status summary
    R  R:1,2  R:all  alarm reset + re-initialise
    I                detect + initialise all motors, report
    X                reboot controller
  Extensions (kept from the Transformation Room system, fully compatible):
    V:v1,v2,... / V:?    set / read stored run velocities (rps)
    VA:v                 broadcast velocity target to all drives
    VS                   synchronised velocity-mode start at stored speeds
    HV:v1,...            set homing velocity (rps)
    H<m> / H<m>:1,,1     homing method m (1..12) for all / selected motors
    PA:p                 broadcast absolute move, all drives at once
==============================================================================*/

// ======================= CONFIG =============================================
// NOTE: the Controllino-vs-generic switch (JMC_USE_CONTROLLINO) lives in
// JMCConfig.h so it reaches the library .cpp files too. Edit it there.
#include "JMCConfig.h"

#define MOTOR_COUNT 6                 // drives on the bus (slave IDs 1..MOTOR_COUNT)
const uint32_t RS485_BAUD   = 115200; // JMC default (P41 / BD switch = 7)
#define        RS485_SERIAL  Serial3  // hardware UART wired to the transceiver
const int      RS485_DE_PIN = 2;      // generic mode only: DE (or DE+RE) pin
const int      RS485_RE_PIN = -1;     // generic mode only: separate RE pin, -1 if tied

// Default motion profile (real units: rps and rps/s).
// Gentle defaults: 0.3 rps = 18 RPM run speed, soft 0.5 rps/s ramps.
// Raise per installation, or at runtime via the V / VA commands.
const float DEF_ACCEL    = 0.5f;
const float DEF_DECEL    = 0.5f;
const float DEF_VELOCITY = 0.3f;      // stored per-motor run speed
const float DEF_HOMING_V = 0.5f;

// Background monitor timing.
// Limit-switch detection latency ~= MOTOR_COUNT x (tick + ~5 ms read), so with
// 6 motors and an 8 ms tick a CW/CCW hit is reported in well under 100 ms.
const uint32_t MONITOR_TICK_MS  = 8;     // one motor status read per tick
const uint32_t OFFLINE_RETRY_MS = 3000;  // how often to re-probe a dead drive
const uint16_t PROBE_TIMEOUT_MS = 12;    // fast, no-retry probe for dead drives

// Network (JMC_CONTROLLINO_V3 defaults)
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
byte      MAC[]      = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress LOCAL_IP(192, 168, 1, 101);
uint16_t  LOCAL_PORT = 8001;
IPAddress PC_IP(192, 168, 1, 100);
uint16_t  PC_PORT    = 8000;
// ============================================================================

#ifdef JMC_USE_CONTROLLINO
  #include <Controllino.h>
#endif
#include "JMCBus.h"
#include "JMCMotor.h"

EthernetUDP Udp;
const int BUFFER_SIZE = 255;
char cmdBuffer[BUFFER_SIZE];

// ---- Bus + motors ----------------------------------------------------------
JMCBus bus(RS485_SERIAL);

JMCMotor motors[MOTOR_COUNT] = {
  // Slave IDs 1..MOTOR_COUNT. Extend/trim together with MOTOR_COUNT.
  JMCMotor(bus, 1), JMCMotor(bus, 2), JMCMotor(bus, 3),
  JMCMotor(bus, 4), JMCMotor(bus, 5), JMCMotor(bus, 6)
};

float storedVelocity[MOTOR_COUNT];

// ---- Cached per-motor state (fed by the background monitor) ----------------
struct MotorCache {
  bool     online   = false;
  uint8_t  failCnt  = 0;
  uint16_t status   = 0;
  bool     cw       = false;
  bool     ccw      = false;
  bool     fault    = false;
  bool     zeroSet  = false;
};
MotorCache mcache[MOTOR_COUNT];

// ============================================================================
//  Helpers
// ============================================================================
void reply(const String& msg) {
  Udp.beginPacket(PC_IP, PC_PORT);
  Udp.write(msg.c_str());
  Udp.endPacket();
}

void pushEvent(const String& msg) { reply(msg); }   // events use the same pipe

// Split "head:args" (args may be empty). Returns head; args via reference.
String splitCommand(const String& in, String& args) {
  int colon = in.indexOf(':');
  if (colon < 0) { args = ""; return in; }
  args = in.substring(colon + 1);
  return in.substring(0, colon);
}

// Parse positional CSV ("1000,,2000"): value+active per motor slot.
int parseFields(const String& csv, long* value, bool* active) {
  int count = 0;
  String work = csv + ",";
  int start = 0;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    active[i] = false; value[i] = 0;
    int comma = work.indexOf(',', start);
    if (comma < 0) continue;
    String part = work.substring(start, comma); part.trim();
    if (part.length() > 0) { value[i] = atol(part.c_str()); active[i] = true; count++; }
    start = comma + 1;
  }
  return count;
}

// Parse an ID list ("1,3", "all", "" = all): sel[] per motor. Returns count.
int parseIdList(const String& csv, bool* sel) {
  for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = false;
  String s = csv; s.trim();
  if (s.length() == 0 || s.equalsIgnoreCase("all")) {
    for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = true;
    return MOTOR_COUNT;
  }
  int count = 0;
  String work = s + ",";
  int start = 0;
  while (start < (int)work.length()) {
    int comma = work.indexOf(',', start);
    if (comma < 0) break;
    String part = work.substring(start, comma); part.trim();
    int id = part.toInt();
    if (id >= 1 && id <= MOTOR_COUNT && !sel[id - 1]) { sel[id - 1] = true; count++; }
    start = comma + 1;
  }
  return count;
}

// Drive state name per the manual's status-word state table.
const char* driveStateName(uint16_t s) {
  switch (s & 0x000F) {
    case 0x0: return "Uninitialized";
    case 0x1: return "Initialized";
    case 0x3: return "Power on";
    case 0x7: return (s & 0x0020) ? "Device enable" : "Quick stop active";
    case 0xF: return "Fault alarm";
    case 0x8: return "Error state";
    default:  return "Unknown";
  }
}

String flagsString(uint16_t s) {
  const char* names[16] = {
    "READY","INIT","ENABLED","FAULT","WORKING","QSTOP","INITSTATE","WARN",
    "HALT","RUN","REACHED","SWORIGIN","HOMED","POSERR","CWLIM","CCWLIM"
  };
  String out = "";
  for (int b = 0; b < 16; b++) {
    if (s & (1 << b)) { if (out.length()) out += "|"; out += names[b]; }
  }
  return out.length() ? out : String("NONE");
}

String bitsString(uint16_t s) {
  String out = "";
  for (int b = 15; b >= 0; b--) {
    out += (s & (1 << b)) ? "1" : "0";
    if (b == 12 || b == 8 || b == 4) out += " ";
  }
  return out;
}

// ============================================================================
//  Setup / main loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("JMC_MASTER starting"));

#ifdef JMC_USE_CONTROLLINO
  bus.beginControllino(RS485_BAUD);
#else
  bus.begin(RS485_BAUD, RS485_DE_PIN, RS485_RE_PIN);
#endif
  // Keep per-attempt timeouts short so a dead drive can't stall the loop long.
  bus.setRetries(1);
  bus.setResponseTimeout(30);

  Ethernet.begin(MAC, LOCAL_IP);
  Udp.begin(LOCAL_PORT);

  int found = 0;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    storedVelocity[i] = DEF_VELOCITY;
    JMCResult r = motors[i].begin(DEF_ACCEL, DEF_DECEL);
    motors[i].setHomingVelocity(DEF_HOMING_V);
    mcache[i].online = (r == JMC_OK);
    if (r == JMC_OK) {
      found++;
      uint16_t s = motors[i].getStatusWord();
      mcache[i].status = s;
      mcache[i].cw    = s & 0x4000;
      mcache[i].ccw   = s & 0x8000;
      mcache[i].fault = s & 0x0008;
    }
    Serial.print(F("Motor ")); Serial.print(i + 1);
    Serial.print(F(" -> ")); Serial.println(JMCBus::resultName(r));
  }
  reply("READY:" + String(found) + "/" + String(MOTOR_COUNT));
}

void loop() {
  handleUdp();       // always first: commands take priority
  serviceMonitor();  // one cheap status read per tick + event push
}

// ============================================================================
//  UDP command dispatch
// ============================================================================
void handleUdp() {
  int packetSize = Udp.parsePacket();
  if (!packetSize) return;

  memset(cmdBuffer, 0, BUFFER_SIZE);
  Udp.read(cmdBuffer, BUFFER_SIZE - 1);

  String in = String(cmdBuffer);
  in.trim();
  if (!in.length()) return;

  String args;
  String head = splitCommand(in, args);
  head.trim();

  // Exact-match multi-letter commands first, then single letters.
  if      (head == "PA") handlePositionAll(args);
  else if (head == "VA") handleVelocityAll(args);
  else if (head == "VS") handleVelocityStart();
  else if (head == "HV") handleHomingVelocity(args);
  else if (head == "SD") handleStatusDetail(args);
  else if (head == "BS") handleBrakeStatus();
  else if (head == "ZS") handleZeroStatus();
  else if (head == "ZO") handleZeroOffset(args);
  else if (head == "I")  handleInit();
  else if (head == "P")  handlePosition(args);
  else if (head == "V")  handleVelocity(args);
  else if (head == "S")  handleStatus(args);
  else if (head == "B")  handleBrake(args);
  else if (head == "L")  handleLoosen(args);
  else if (head == "Z")  handleZero(args);
  else if (head == "R")  handleReset(args);
  else if (head == "X") {
    reply("System restart initiated...");
    delay(50);
#if defined(__AVR__)
    asm volatile("jmp 0");            // soft reboot (AVR / Controllino)
#endif
  }
  else if (head.startsWith("H") && head.length() > 1 && isDigit(head[1]))
    handleHoming(head, args);
  else reply("INVALID COMMAND");
}

// ============================================================================
//  Background monitor - non-blocking, one motor per tick
// ============================================================================
void serviceMonitor() {
  static uint32_t lastTick = 0;
  static uint32_t offlineTry[MOTOR_COUNT] = {0};
  static int idx = -1;

  uint32_t now = millis();
  if (now - lastTick < MONITOR_TICK_MS) return;
  lastTick = now;

  // Pick the next motor: online ones every sweep, offline ones only every
  // OFFLINE_RETRY_MS (so a dead drive can't eat bus time every cycle).
  int chosen = -1;
  for (int scan = 0; scan < MOTOR_COUNT; scan++) {
    idx = (idx + 1) % MOTOR_COUNT;
    if (mcache[idx].online) { chosen = idx; break; }
    if (now - offlineTry[idx] >= OFFLINE_RETRY_MS) { chosen = idx; break; }
  }
  if (chosen < 0) return;

  MotorCache& c = mcache[chosen];

  uint16_t s;
  if (!c.online) {
    // Dead-drive probe: short timeout, no retries, so it can't stall the
    // sweep and delay limit detection on the live motors.
    offlineTry[chosen] = now;
    bus.setResponseTimeout(PROBE_TIMEOUT_MS);
    bus.setRetries(0);
    s = motors[chosen].getStatusWord();
    bus.setResponseTimeout(30);
    bus.setRetries(1);
  } else {
    s = motors[chosen].getStatusWord();
  }
  bool ok = (motors[chosen].lastResult() == JMC_OK);
  String mn = "M" + String(chosen + 1);

  if (!ok) {
    if (c.online && ++c.failCnt >= 2) {
      c.online = false;
      c.failCnt = 0;
      pushEvent("EVENT:OFFLINE:" + mn);
    }
    return;
  }

  c.failCnt = 0;
  if (!c.online) {
    c.online = true;
    pushEvent("EVENT:ONLINE:" + mn + " ST=0x" + String(s, HEX));
  }

  bool cw    = s & 0x4000;
  bool ccw   = s & 0x8000;
  bool fault = s & 0x0008;

  // Limit-switch edges: push immediately with position context.
  if (cw && !c.cw)
    pushEvent("EVENT:LIMIT:" + mn + ":CW POS=" + String(motors[chosen].getPosition()) +
              " ST=0x" + String(s, HEX));
  if (!cw && c.cw)
    pushEvent("EVENT:LIMIT:" + mn + ":CW_CLEARED");
  if (ccw && !c.ccw)
    pushEvent("EVENT:LIMIT:" + mn + ":CCW POS=" + String(motors[chosen].getPosition()) +
              " ST=0x" + String(s, HEX));
  if (!ccw && c.ccw)
    pushEvent("EVENT:LIMIT:" + mn + ":CCW_CLEARED");

  // Fault edges: decode the 0x1001 error register for the event.
  if (fault && !c.fault) {
    JMCMotor::ErrorFlags e = motors[chosen].getErrorFlags();
    String detail = "";
    if (e.valid) {
      if (e.current)       detail += " CURRENT";
      if (e.voltage)       detail += " VOLTAGE";
      if (e.temperature)   detail += " TEMP";
      if (e.communication) detail += " COMM";
      if (e.overPosition)  detail += " OVERPOS";
      if (e.phaseLoss)     detail += " PHASE";
      if (e.generic && !detail.length()) detail = " GENERIC";
    }
    pushEvent("EVENT:FAULT:" + mn + " ST=0x" + String(s, HEX) +
              " ERR=0x" + String(e.raw, HEX) + detail);
  }
  if (!fault && c.fault)
    pushEvent("EVENT:FAULT_CLEARED:" + mn);

  c.cw = cw; c.ccw = ccw; c.fault = fault; c.status = s;
}

// ============================================================================
//  Command handlers
// ============================================================================

// ---- P : absolute positions (V3: reply "OK") --------------------------------
void handlePosition(const String& args) {
  if (!args.length()) { reply("ERR:P needs positions"); return; }

  // '?' slots -> selective position read (P:? = M1, P:,,? = M3, ...).
  if (args.indexOf('?') >= 0) { handlePositionQuery(args); return; }

  long target[MOTOR_COUNT];
  bool active[MOTOR_COUNT];
  int  n;

  if (args.indexOf(',') < 0) {           // single value => motor 1
    for (int i = 0; i < MOTOR_COUNT; i++) active[i] = false;
    target[0] = atol(args.c_str());
    active[0] = true;
    n = 1;
  } else {
    n = parseFields(args, target, active);
  }
  if (n == 0) { reply("ERR:no positions"); return; }

  // Synchronised start: prepare all, then arm all, then launch all.
  for (int i = 0; i < MOTOR_COUNT; i++)
    if (active[i]) motors[i].preparePositionMove(target[i], storedVelocity[i], true);
  for (int i = 0; i < MOTOR_COUNT; i++)
    if (active[i]) motors[i].enableMovement();
  delayMicroseconds(200);
  for (int i = 0; i < MOTOR_COUNT; i++)
    if (active[i]) motors[i].startMovement();

  reply("OK");
}

// Report positions of the selected motors: "M1=1500,M3=200" (+ WARN: on errors).
void replyPositions(const bool* sel) {
  String out = "";
  bool anyError = false, first = true;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!sel[i]) continue;
    if (!first) out += ",";
    long p = motors[i].getPosition();
    if (motors[i].lastResult() != JMC_OK) { out += "M" + String(i + 1) + "=ERROR"; anyError = true; }
    else                                   out += "M" + String(i + 1) + "=" + String(p);
    first = false;
  }
  reply(anyError ? "WARN: " + out : out);
}

// ---- P:? queries : positional -----------------------------------------------
// Only the motors whose slot contains '?' are read:
//   P:?    -> motor 1        P:,,?  -> motor 3        P:?,?  -> motors 1 and 2
void handlePositionQuery(const String& args) {
  bool sel[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = false;

  String work = args + ",";
  int start = 0, n = 0;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    int comma = work.indexOf(',', start);
    if (comma < 0) break;
    String part = work.substring(start, comma); part.trim();
    if (part == "?") { sel[i] = true; n++; }
    start = comma + 1;
  }
  if (n == 0) { reply("ERR:no '?' fields in P query"); return; }
  replyPositions(sel);
}

// ---- S : status in many formats ----------------------------------------------
String compactStatus(int i) {
  uint16_t s = motors[i].getStatusWord();
  if (motors[i].lastResult() != JMC_OK) return "M" + String(i + 1) + ":ERROR";
  String t1 = (s & 0x0008) ? "ERR" : ((s & 0x0004) ? "RUN" : "OFF");
  String t2 = (s & 0x0200) ? "MOV" : "STP";
  String t3 = (s & 0x0400) ? "TR"  : "NR";
  return "M" + String(i + 1) + ":" + t1 + "|" + t2 + "|" + t3 +
         "|POS=" + String(motors[i].getPosition()) +
         "|VEL=" + String(motors[i].getVelocity(), 1);
}

void sendDetailStatus(int i) {
  uint16_t s = motors[i].getStatusWord();
  String mn = "M" + String(i + 1);
  if (motors[i].lastResult() != JMC_OK) {
    reply(mn + ": NO REPLY (" + String(JMCBus::resultName(motors[i].lastResult())) + ")");
    return;
  }
  String out = mn + " (ID " + String(motors[i].slaveId()) + ")\n";
  out += "  Status: 0x" + String(s, HEX) + " (" + driveStateName(s) + ")\n";
  out += "  Flags:  " + flagsString(s) + "\n";
  out += "  Bits:   " + bitsString(s) + "\n";
  out += "  Pos:    " + String(motors[i].getPosition()) + "\n";
  out += "  Vel:    " + String(motors[i].getVelocity(), 1) + " rps";
  if (s & 0x0008) {
    JMCMotor::ErrorFlags e = motors[i].getErrorFlags();
    out += "\n  Error reg 0x1001 = 0x" + String(e.raw, HEX);
  }
  reply(out);
}

void handleStatus(const String& args) {
  // Parse "n[,FORMAT]" - n = 0 (all) or 1..MOTOR_COUNT.
  String a = args; a.trim();
  String fmt = "RAW";
  int sel = 0;
  int comma = a.indexOf(',');
  if (comma >= 0) {
    fmt = a.substring(comma + 1); fmt.trim(); fmt.toUpperCase();
    a = a.substring(0, comma); a.trim();
  }
  sel = a.toInt();
  if (sel < 0 || sel > MOTOR_COUNT) { reply("ERR:S motor 0.." + String(MOTOR_COUNT)); return; }

  int from = (sel == 0) ? 0 : sel - 1;
  int to   = (sel == 0) ? MOTOR_COUNT - 1 : sel - 1;

  if (fmt == "RAW" || fmt == "") {
    String out = "STATUS:";
    for (int i = from; i <= to; i++) {
      if (i > from) out += ",";
      uint16_t s = motors[i].getStatusWord();
      if (motors[i].lastResult() != JMC_OK) out += "M" + String(i + 1) + "=ERROR";
      else out += "M" + String(i + 1) + "=0x" + String(s, HEX);
    }
    reply(out);
  }
  else if (fmt == "COMPACT") {
    String out = "";
    for (int i = from; i <= to; i++) { if (i > from) out += ","; out += compactStatus(i); }
    reply(out);
  }
  else if (fmt == "STATE") {
    String out = "STATES:";
    for (int i = from; i <= to; i++) {
      if (i > from) out += ",";
      uint16_t s = motors[i].getStatusWord();
      out += "M" + String(i + 1) + ":";
      out += (motors[i].lastResult() != JMC_OK) ? "ERROR" : driveStateName(s);
    }
    reply(out);
  }
  else if (fmt == "BITS") {
    String out = "";
    for (int i = from; i <= to; i++) {
      uint16_t s = motors[i].getStatusWord();
      if (i > from) out += "\n";
      out += "M" + String(i + 1) + ":";
      out += (motors[i].lastResult() != JMC_OK) ? "ERROR" : bitsString(s);
    }
    reply(out);
  }
  else if (fmt == "FLAGS") {
    String out = "";
    for (int i = from; i <= to; i++) {
      uint16_t s = motors[i].getStatusWord();
      if (i > from) out += "\n";
      out += "M" + String(i + 1) + ":";
      out += (motors[i].lastResult() != JMC_OK) ? "ERROR" : flagsString(s);
    }
    reply(out);
  }
  else if (fmt == "DETAIL") {
    for (int i = from; i <= to; i++) sendDetailStatus(i);  // one packet per motor
  }
  else reply("ERR:S formats RAW|COMPACT|DETAIL|STATE|BITS|FLAGS");
}

// ---- SD : detailed status in plain language ------------------------------------
// One UDP packet per motor. Every status-word bit and 0x1001 error code from
// the JMC Modbus manual, spelled out for humans.
void sendHumanStatus(int i) {
  uint16_t s = motors[i].getStatusWord();
  String mn = "MOTOR " + String(i + 1);

  if (motors[i].lastResult() != JMC_OK) {
    reply("=== " + mn + " === NOT RESPONDING (" +
          String(JMCBus::resultName(motors[i].lastResult())) +
          ") - check power, slave ID, RS485 wiring");
    return;
  }

  long  pos = motors[i].getPosition();
  float vel = motors[i].getVelocity();

  String out = "=== " + mn + " (Slave ID " + String(motors[i].slaveId()) +
               ") Status 0x" + String(s, HEX) + " ===\n";

  // Drive state (manual state table) + init details (bits 0,1,4,6)
  out += "State: " + String(driveStateName(s));
  if (s & 0x0040) out += " (entering initialization)";
  out += "\n";

  // Motor & motion (bits 2, 8, 9)
  out += "Motor: ";
  out += (s & 0x0004) ? "ENABLED" : "DISABLED";
  if (s & 0x0200)      out += ", RUNNING";
  else                 out += ", stopped";
  if (s & 0x0100)      out += ", HALT active";
  if (s & 0x0020)      out += ", QUICK-STOP active";
  out += "\n";

  // Position / target (bit 10) and velocity
  out += "Position: " + String(pos) + " steps (target ";
  out += (s & 0x0400) ? "REACHED" : "NOT reached";
  out += ")\n";
  out += "Velocity: " + String(vel, 1) + " rps\n";

  // Homing / origin (bits 11, 12)
  out += "Homing: ";
  out += (s & 0x1000) ? "complete" : "not done";
  out += " | Origin switch: ";
  out += (s & 0x0800) ? "ON" : "off";
  out += "\n";

  // Limit switches (bits 14, 15)
  out += "Limits: CW ";
  out += (s & 0x4000) ? "*** ACTIVE ***" : "clear";
  out += " | CCW ";
  out += (s & 0x8000) ? "*** ACTIVE ***" : "clear";
  out += "\n";

  // Warnings / errors (bits 3, 7, 13 + error register 0x1001)
  if (s & 0x2000) out += "OVER-POSITION ERROR (bit13)\n";
  if (s & 0x0080) out += "WARNING active (bit7)\n";

  if (s & 0x0008) {
    JMCMotor::ErrorFlags e = motors[i].getErrorFlags();
    out += "FAULT:";
    bool named = false;
    if (e.valid) {
      if (e.current)       { out += " over-current";            named = true; }
      if (e.voltage)       { out += " voltage-error";           named = true; }
      if (e.temperature)   { out += " over-temperature";        named = true; }
      if (e.communication) { out += " communication-error";     named = true; }
      if (e.overPosition)  { out += " over-position-protect";   named = true; }
      if (e.phaseLoss)     { out += " motor-phase-loss";        named = true; }
      if (e.generic && !named) { out += " generic-error";       named = true; }
    }
    if (!named) out += " unknown";
    if (e.valid) out += " (0x1001=0x" + String(e.raw, HEX) + ")";
    out += " -> send R:" + String(i + 1) + " to reset\n";
  } else {
    out += "Health: OK, no faults\n";
  }

  reply(out);
}

void handleStatusDetail(const String& args) {
  bool sel[MOTOR_COUNT];
  String a = args; a.trim();

  if (!a.length()) {                       // SD -> all motors
    for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = true;
  }
  else if (a.indexOf('?') >= 0) {          // SD:? / SD:,,? -> positional slots
    for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = false;
    String work = a + ",";
    int start = 0, n = 0;
    for (int i = 0; i < MOTOR_COUNT; i++) {
      int comma = work.indexOf(',', start);
      if (comma < 0) break;
      String part = work.substring(start, comma); part.trim();
      if (part == "?") { sel[i] = true; n++; }
      start = comma + 1;
    }
    if (n == 0) { reply("ERR:no '?' fields in SD query"); return; }
  }
  else {                                   // SD:3 -> motor number also accepted
    int id = a.toInt();
    if (id < 1 || id > MOTOR_COUNT) { reply("ERR:SD use SD, SD:? or SD:1.." + String(MOTOR_COUNT)); return; }
    for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = false;
    sel[id - 1] = true;
  }

  for (int i = 0; i < MOTOR_COUNT; i++)
    if (sel[i]) sendHumanStatus(i);        // one packet per motor
}

// ---- B : brakes ---------------------------------------------------------------
void handleBrake(const String& args) {
  String a = args; a.trim();
  int type = a.toInt();               // "" -> 0

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if      (type == 1) motors[i].quickStop(JMCMotor::QUICK_STOP_DECEL);
    else if (type == 2) motors[i].quickStop(JMCMotor::QUICK_STOP_FAST);
    else if (type == 3) motors[i].quickStop(JMCMotor::QUICK_STOP_IMMEDIATE);
    else                motors[i].stop();
  }
  if      (type == 1) reply("Deceleration brake applied to all motors");
  else if (type == 2) reply("Fast brake applied to all motors");
  else if (type == 3) reply("Immediate brake applied to all motors");
  else                reply("All motors stopped with deceleration");
}

// ---- L : loosen brakes ----------------------------------------------------------
void handleLoosen(const String& args) {
  bool sel[MOTOR_COUNT];
  int n = parseIdList(args, sel);
  if (n == 0) { reply("ERR:L ids 1.." + String(MOTOR_COUNT) + " or all"); return; }

  String done = "";
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!sel[i]) continue;
    motors[i].loosenBrake();
    if (done.length()) done += ",";
    done += String(i + 1);
  }
  reply((n == MOTOR_COUNT) ? "All motor brakes loosened"
                           : "Motor " + done + " brake loosened");
}

// ---- BS : brake status -----------------------------------------------------------
void handleBrakeStatus() {
  String out = "BRAKE STATUS: ";
  int braked = 0, freed = 0, errors = 0;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (i) out += ",";
    uint16_t s = motors[i].getStatusWord();
    if (motors[i].lastResult() != JMC_OK) { out += "M" + String(i + 1) + ":ERROR"; errors++; continue; }
    bool brakeEngaged = (s & 0x0100) || !(s & 0x0004);   // halted or not enabled
    bool running      = s & 0x0200;
    out += "M" + String(i + 1) + ":" + (brakeEngaged ? "BRAKE" : "FREE") + "/" +
           (running ? "RUN" : "STOP");
    if (brakeEngaged) braked++; else freed++;
  }
  out += " | SUMMARY: ";
  if (errors == MOTOR_COUNT)      out += "ERROR";
  else if (braked && !freed)      out += "BRAKED";
  else if (freed && !braked)      out += "FREE";
  else                            out += "MIXED";
  reply(out);
}

// ---- Z : set zero here -------------------------------------------------------------
void handleZero(const String& args) {
  bool sel[MOTOR_COUNT];
  int n = parseIdList(args, sel);
  if (n == 0) { reply("ERR:Z ids 1.." + String(MOTOR_COUNT) + " or all"); return; }

  String done = "";
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!sel[i]) continue;
    motors[i].setZeroPosition();
    delay(20);
    motors[i].setOperationMode(JMCMotor::MODE_POSITION);
    mcache[i].zeroSet = true;
    if (done.length()) done += ",";
    done += String(i + 1);
  }
  reply((n == MOTOR_COUNT) ? "All motors set to zero position"
                           : "Motor " + done + " set to zero position");
}

// ---- ZO : redefine current position (no movement) ---------------------------------
// ZO:10000,1000  ->  motor 1's CURRENT position now reads 10000, motor 2's 1000.
// Wherever each motor physically is right now becomes the given coordinate.
void handleZeroOffset(const String& args) {
  if (!args.length()) { reply("ERR:ZO needs values"); return; }

  long value[MOTOR_COUNT];
  bool active[MOTOR_COUNT];
  int  n;

  if (args.indexOf(',') < 0) {           // single value => motor 1
    for (int i = 0; i < MOTOR_COUNT; i++) active[i] = false;
    value[0] = atol(args.c_str());
    active[0] = true;
    n = 1;
  } else {
    n = parseFields(args, value, active);
  }
  if (n == 0) { reply("ERR:no values"); return; }

  String out = "ZO: ";
  bool first = true;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!active[i]) continue;
    motors[i].setCurrentPosition(value[i]);
    delay(20);                            // let homing method 0 latch
    motors[i].setOperationMode(JMCMotor::MODE_POSITION);
    mcache[i].zeroSet = true;
    if (!first) out += ",";
    out += "M" + String(i + 1) + "=" + String(value[i]);
    first = false;
  }
  reply(out + " (current position redefined)");
}

// ---- ZS : zero status -----------------------------------------------------------------
void handleZeroStatus() {
  String out = "ZERO STATUS: ";
  bool allSet = true;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (i) out += ",";
    long p = motors[i].getPosition();
    bool ok = (motors[i].lastResult() == JMC_OK);
    if (!ok) { out += "M" + String(i + 1) + ":ERROR"; allSet = false; continue; }
    out += "M" + String(i + 1) + ":" + (mcache[i].zeroSet ? "ZERO" : "NOT_SET") +
           "(" + String(p) + ")";
    if (!mcache[i].zeroSet) allSet = false;
  }
  out += allSet ? " | ALL_ZERO_SET" : " | ZERO_NOT_SET";
  reply(out);
}

// ---- R : reset ---------------------------------------------------------------------------
void handleReset(const String& args) {
  bool sel[MOTOR_COUNT];
  int n = parseIdList(args, sel);
  if (n == 0) { reply("ERR:R ids 1.." + String(MOTOR_COUNT) + " or all"); return; }

  String done = "";
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!sel[i]) continue;
    motors[i].alarmReset();
    JMCResult r = motors[i].begin(DEF_ACCEL, DEF_DECEL);
    mcache[i].online = (r == JMC_OK);
    mcache[i].fault  = false;
    if (done.length()) done += ",";
    done += String(i + 1) + (r == JMC_OK ? "" : "(FAIL)");
  }
  reply((n == MOTOR_COUNT) ? "All motors reset complete"
                           : "Motor " + done + " reset complete");
}

// ---- I : detect + initialise ------------------------------------------------------------
void handleInit() {
  String out = "MOTOR INITIALIZATION:\n";
  int found = 0;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    out += "Motor " + String(i + 1) + " (Slave ID " + String(motors[i].slaveId()) + "): ";
    JMCResult r = motors[i].begin(DEF_ACCEL, DEF_DECEL);
    mcache[i].online = (r == JMC_OK);
    if (r == JMC_OK) {
      found++;
      uint16_t s = motors[i].getStatusWord();
      out += "DETECTED - Initialized in Position mode\n";
      out += "  Status: 0x" + String(s, HEX) + " (" + driveStateName(s) + ")\n";
      out += "  Position: " + String(motors[i].getPosition()) + "\n";
    } else {
      out += "NOT DETECTED (" + String(JMCBus::resultName(r)) + ")\n";
      out += "  Check: Power, Address, RS485 wiring\n";
    }
  }
  out += "Total motors detected: " + String(found) + " of " + String(MOTOR_COUNT);
  if (found == MOTOR_COUNT) out += "\nSUCCESS: All expected motors detected and initialized!";
  reply(out);
}

// ============================================================================
//  Extension commands (kept from the Transformation Room system)
// ============================================================================
void handlePositionAll(const String& args) {
  if (!args.length()) { reply("ERR:PA needs position"); return; }

  // PA:? -> read positions of ALL motors.
  if (args.indexOf('?') >= 0) {
    bool sel[MOTOR_COUNT];
    for (int i = 0; i < MOTOR_COUNT; i++) sel[i] = true;
    replyPositions(sel);
    return;
  }

  long pos = atol(args.c_str());
  motors[0].broadcastPrepareMove(pos, storedVelocity[0], true);
  motors[0].broadcastEnableMovement();
  delayMicroseconds(500);
  motors[0].broadcastStartMovement();
  reply("OK");
}

void handleVelocity(const String& args) {
  if (!args.length()) { reply("ERR:V needs argument"); return; }
  String s = args;

  if (s.indexOf('?') >= 0) {
    String out = "V: ";
    for (int i = 0; i < MOTOR_COUNT; i++) { if (i) out += ","; out += String(storedVelocity[i]); }
    reply(out);
    return;
  }

  if (s.indexOf(',') < 0) {
    storedVelocity[0] = s.toFloat();
    reply("Set Motor 1 V: " + String(storedVelocity[0]));
    return;
  }

  String work = s + ","; int start = 0; String out = "Set V: ";
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (i) out += ",";
    int comma = work.indexOf(',', start);
    if (comma < 0) continue;
    String part = work.substring(start, comma); part.trim();
    if (part.length()) { storedVelocity[i] = part.toFloat(); out += String(storedVelocity[i]); }
    start = comma + 1;
  }
  reply(out);
}

void handleVelocityAll(const String& args) {
  String s = args; s.trim();
  if (!s.length()) { reply("ERR:VA needs velocity"); return; }
  if (s.indexOf('?') >= 0) { handleVelocity("?"); return; }
  float v = s.toFloat();
  if (v < 0 || v > 1000.0f) { reply("ERR:VA range 0-1000 rps"); return; }
  for (int i = 0; i < MOTOR_COUNT; i++) storedVelocity[i] = v;
  motors[0].broadcastSetVelocity(v);
  reply("VA: Set all motors velocity to " + String(v) + " rps (BROADCAST)");
}

void handleVelocityStart() {
  for (int i = 0; i < MOTOR_COUNT; i++) motors[i].prepareVelocityMode(storedVelocity[i]);
  for (int i = 0; i < MOTOR_COUNT; i++) motors[i].enableMovement();
  delayMicroseconds(200);
  for (int i = 0; i < MOTOR_COUNT; i++) motors[i].startMovement();
  reply("VS: velocity mode started (stop with B)");
}

void handleHomingVelocity(const String& args) {
  if (!args.length()) { reply("ERR:HV needs argument"); return; }
  String s = args;
  if (s.indexOf(',') < 0) {
    motors[0].setHomingVelocity(s.toFloat());
    reply("Set Motor 1 HV: " + String(s.toFloat()));
    return;
  }
  String work = s + ","; int start = 0; String out = "Set HV: ";
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (i) out += ",";
    int comma = work.indexOf(',', start);
    if (comma < 0) continue;
    String part = work.substring(start, comma); part.trim();
    if (part.length()) { motors[i].setHomingVelocity(part.toFloat()); out += part; }
    start = comma + 1;
  }
  reply(out);
}

void handleHoming(const String& head, const String& args) {
  int method = head.substring(1).toInt();
  if (method < 1 || method > 12) { reply("ERR:homing method H1..H12"); return; }

  if (!args.length()) {
    for (int i = 0; i < MOTOR_COUNT; i++) motors[i].performHoming(method);
    reply("Homing method " + String(method) + " started for all motors");
    return;
  }
  long v[MOTOR_COUNT]; bool active[MOTOR_COUNT];
  parseFields(args, v, active);
  String list = "";
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!active[i]) continue;
    motors[i].performHoming(method);
    if (list.length()) list += ",";
    list += String(i + 1);
  }
  if (list.length()) reply("Homing method " + String(method) + " started for M" + list);
  else               reply("ERR:no motors selected");
}
