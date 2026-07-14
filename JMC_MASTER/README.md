# JMC_MASTER — Standard JMC Servo/Stepper Control Library

A portable, hardened control stack for **JMC integrated servo/stepper drives**
(IHSS / IHT "-RC" series) over **Modbus-RTU / RS-485**. Designed as a reusable
standard for any mechatronics installation, derived and cleaned up from the
Transformation Room controller.

Verified against:
- **JMC Modbus-RTU manual V2.2**
- **JMC IHSS60-R/RC user manual (datasheet)**

---

## Architecture

```
  JMC_MASTER.ino        Application layer (UDP command interface, N motors)
        │
  JMCMotor  (.h/.cpp)   One object per drive: position/velocity/homing, status,
        │               correct unit scaling, bug-fixed control sequences
  JMCBus    (.h/.cpp)   Shared RS-485 transport: Modbus framing, CRC on TX *and*
        │               RX, exception detection, retries, real timeouts
  JMCConfig.h           Compile-time platform switch (Controllino vs generic)
```

One `JMCBus` per physical RS-485 bus; one `JMCMotor` per drive (slave ID).

---

## What was hardened vs. the original

| Area | Original (Transformation Room) | JMC_MASTER |
|---|---|---|
| Response CRC | not checked | verified on every reply |
| Modbus exceptions | ignored | detected + error code exposed |
| Comms failure | silent (void returns) | every op returns `JMCResult` |
| Timeouts | fixed `delay()` | `millis()`-based + retries |
| Relative moves | double-counted position | drive-side bit6, fixed |
| 32-bit word order | mostly assumed | reads `0x6000`, format-aware everywhere |
| Portability | Controllino-hardcoded | configurable serial + DE/RE pin |
| Homing | params could be 0 → fail | safe defaults set in `begin()` |
| Units | scattered ×10 logic | one documented convention |

---

## Units (public API is always real engineering units)

| Quantity | Unit | Register scaling done internally |
|---|---|---|
| speed / velocity | rev/s (rps) | `reg = rps × 10` (0x6081/0x6099/0x609B) |
| acceleration / deceleration | rps/s | `reg = rps/s × 10` (0x6083/0x6084/0x609A) |
| position / offset | encoder steps | raw (steps-per-rev set by drive **P17**) |

> Steps-per-revolution is set on the drive itself (datasheet **P17 / P20**).
> Positions in this library are raw encoder steps — pick your P17 value and
> convert to steps in your application.

---

## Wiring & drive setup (from the datasheet)

- **RS-485**: two-wire half-duplex (A/B). 120 Ω termination on the last drive.
- **Drive comms defaults**: 115200 bps, **8N1**, no parity.
- Set each drive's **Slave ID** (P40 / rotary switches S1,S2: `ID = S2×16 + S1`).
- Set **baud** (P41 / BD switch = 7 → 115200) and **P43 = 0** (RS-485 mode).
- IDs must be unique, 1..N. ID 0 is reserved for broadcast.

---

## Bring-up

### Controllino (default)
`JMCConfig.h` keeps `#define JMC_USE_CONTROLLINO`:
```cpp
JMCBus  bus(Serial3);
JMCMotor m1(bus, 1);
void setup() {
  bus.beginControllino(115200);
  m1.begin(1.0, 1.0);          // accel, decel in rps/s
}
```

### Generic Arduino + RS-485 transceiver
Comment out `JMC_USE_CONTROLLINO` in `JMCConfig.h`, then:
```cpp
JMCBus bus(Serial1);
void setup() {
  bus.begin(115200, /*DE pin*/ 2);        // DE and RE tied together
  // bus.begin(115200, /*DE*/2, /*RE*/3); // separate DE/RE
}
```

---

## Quick API tour
```cpp
m1.moveToPosition(20000, 5.0);        // absolute move, 5 rps
m1.moveToPosition(2000, 5.0, false);  // relative move (+2000 steps)
m1.setVelocity(3.0);                  // velocity mode, run at 3 rps
m1.performHoming(3);                  // homing method 3
m1.stop();                            // controlled halt
m1.eStop();                           // immediate quick-stop

long p = m1.getPosition();            // steps
if (m1.hasFault()) m1.alarmReset();
if (m1.lastResult() != JMC_OK)        // comms diagnostics
    Serial.println(JMCBus::resultName(m1.lastResult()));
```

Synchronised multi-axis start:
```cpp
m1.preparePositionMove(10000, 5.0);  m2.preparePositionMove(-8000, 5.0);
m1.enableMovement();                 m2.enableMovement();
m1.startMovement();                  m2.startMovement();   // launch together
```

Broadcast (all drives at once, slave 0):
```cpp
m1.broadcastPrepareMove(10000, 5.0);
m1.broadcastEnableMovement();
m1.broadcastStartMovement();
```

---

## UDP command set (`JMC_MASTER.ino`) — JMC_CONTROLLINO_V3 system

### Core commands (V3 standard)

| Command | Action | Reply |
|---|---|---|
| `P:p1,p2,…` | synchronised absolute move (blank field = skip motor) | `OK` |
| `P:1000` | move motor 1 only | `OK` |
| `P:?` / `P:,,?` / `P:?,?` | positional query — reads only the motors whose slot holds `?` (`P:?` → M1, `P:,,?` → M3, `P:?,?` → M1+M2) | `M1=1500` / `M3=200` / `M1=1500,M2=2000` (`WARN: …` + `ERROR` for dead motors) |
| `PA:?` | query positions of **all** motors | `M1=…,M2=…,…,M6=…` |
| `S:0[,FMT]` | status, all motors | see formats below |
| `S:n[,FMT]` | status, motor n (1–6) | see formats below |
| `SD` | detailed **human-readable** status, all motors (one packet per motor) | full plain-language report |
| `SD:?` / `SD:,,?` / `SD:n` | detailed status, positional `?` slots (`SD:?` → M1, `SD:,,?` → M3) or motor number | full plain-language report |
| `B` | stop all, controlled deceleration | confirmation |
| `B:1` / `B:2` / `B:3` | deceleration / fast / immediate brake | confirmation |
| `L` / `L:1,2` / `L:all` | loosen brakes (all / selected) | confirmation |
| `BS` | brake status | `BRAKE STATUS: M1:FREE/RUN,… \| SUMMARY: …` |
| `Z` / `Z:1,2` / `Z:all` | current position becomes **0** (no movement) | confirmation |
| `ZO:v1,v2,…` | current position becomes the given **value** (no movement) — `ZO:10000,1000` → wherever M1 is now reads 10000, M2 reads 1000 | `ZO: M1=10000,M2=1000 …` |
| `ZS` | zero status | `ZERO STATUS: M1:ZERO(0),… \| ALL_ZERO_SET` |
| `R` / `R:1,2` / `R:all` | alarm reset + re-initialise | confirmation |
| `I` | detect + initialise all motors | full detection report |
| `X` | reboot controller (AVR) | `System restart initiated…` |

**`S` formats**: `RAW` (default, hex status words) · `COMPACT`
(`M1:RUN|MOV|NR|POS=1500|VEL=2.5`) · `STATE` (drive-state names per the manual
state table) · `BITS` (bit patterns) · `FLAGS` (active flag names) · `DETAIL`
(multi-line report per motor, one UDP packet each; includes 0x1001 decode on
fault).

### Extension commands (kept from the Transformation Room system)

| Command | Action |
|---|---|
| `PA:<steps>` | broadcast: all motors to same absolute position |
| `V:<v1>,…` / `V:?` | set / read stored run velocities (rps) |
| `VA:<rps>` | broadcast velocity-mode target to all |
| `VS` | synchronised velocity-mode start at stored speeds |
| `HV:<rps>,…` | set homing velocity |
| `H<m>` / `H<m>:1,,1` | homing method m (1–12), all / selected motors |

### Automatic event push (non-blocking monitor)

A background monitor polls one motor's status word per **8 ms** tick (round
robin — a full 6-motor sweep in well under 100 ms) and **pushes events to the
PC without being asked**:

| Event | Meaning |
|---|---|
| `EVENT:LIMIT:Mn:CW POS=… ST=0x…` | clockwise limit switch hit |
| `EVENT:LIMIT:Mn:CCW POS=… ST=0x…` | counter-clockwise limit switch hit |
| `EVENT:LIMIT:Mn:CW_CLEARED` / `CCW_CLEARED` | limit released |
| `EVENT:FAULT:Mn ST=0x… ERR=0x… CURRENT/VOLTAGE/…` | drive fault, 0x1001 decoded |
| `EVENT:FAULT_CLEARED:Mn` | fault cleared |
| `EVENT:OFFLINE:Mn` / `EVENT:ONLINE:Mn` | drive stopped/started answering |

Offline drives are re-probed only every 3 s, with a short no-retry probe
(12 ms) so a dead drive can't stall the sweep or delay limit detection on the
live motors. Tip: set `MOTOR_COUNT` to the number of drives actually installed
— fewer motors per sweep = even faster limit response. The main loop never blocks: commands are answered immediately, and
`Z`/`ZO` redefine the position counter instantly in the drive (homing method 0
+ home offset) without any motion or waiting.

Default network (V3 standard): controller `192.168.1.101:8001`, replies and
events to `192.168.1.100:8000`, MAC `DE:AD:BE:EF:FE:ED` (edit the CONFIG block
in the `.ino`).

---

## Status: NOT yet hardware-tested

The code compiles against the Arduino/Controllino toolchain but **has not been
run on real drives in this environment**. Before production use:
1. Verify it builds in the Arduino IDE with your board + Controllino/Ethernet libs.
2. Bench-test one drive: `I:` scan → `L:` → a small `P:` move → `S:`.
3. Confirm direction, scaling, and homing on your specific motor/P17 setting.

See the audit notes for the reasoning behind each fix.
