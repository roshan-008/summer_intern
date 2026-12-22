# Herkulex Morphing Arms: Setup and Operation Guide

How to build, wire, configure, calibrate, test and operate the morphing-arm system of the Morph quad (ArduCopter + 4 Herkulex DRS-0101/0201 servos).

**Status:** the firmware passes all 35 checks against the simulated servo bus in SITL (section 9). It has **not yet been tested on real hardware**. Always test with **props off** first.

---

## Contents

1. [How the system works](#1-how-the-system-works)
2. [Hardware and wiring](#2-hardware-and-wiring)
3. [Build and flash the firmware](#3-build-and-flash-the-firmware)
4. [Parameters](#4-parameters)
5. [Calibrating the arms](#5-calibrating-the-arms)
6. [Normal operation](#6-normal-operation)
7. [Bench test (props off)](#7-bench-test-props-off)
8. [Messages and troubleshooting](#8-messages-and-troubleshooting)
9. [SITL simulation test](#9-sitl-simulation-test)
10. [Logs](#10-logs)
11. [PWM servo backup](#11-pwm-servo-backup)
12. [File reference](#12-file-reference)

---

## 1. How the system works

| Part | Role |
|---|---|
| **AP_HerkulexServo** (`libraries/AP_HerkulexServo/`) | Talks to the servos on a serial port at 50 Hz. Reads every servo's position and status, turns torque on, clears errors, reports faults, and moves the arms. Never blocks the flight code. |
| **AP_MorphRover** (`ArduCopter/AP_MorphRover.*`) | Reads the morph switch (RC8), decides rover or aerial, tells the driver where the arms should go, keeps the flight motors off until it is safe, and drives the wheels in rover mode. |
| **Arming checks** (`ArduCopter/AP_Arming_Copter.cpp`) | Refuse arming if the morph system is misconfigured or a servo is missing or faulty. These checks **cannot be disabled** with `ARMING_SKIPCHK`. |

**Safety rules built into the firmware:**

- **Motors wait for the arms.** After switching to aerial, SERVO1–4 stay at minimum until every arm has **reported** (measured position) that it is within `HERK_TOL` of the aerial position. A dead, unpowered or faulty servo keeps the motors off.
- **No morphing in the air.** The switch is ignored while armed and not landed. Rover mode is forced off in flight.
- **Arm feedback never stops motors in flight.** Once airborne, the arm check is ignored (thrust holds the arms on the aerial stop).
- **No arm movement before RC.** At power-up the arms hold where they are until the receiver is working and the switch position is known.
- **RC failsafe freezes the configuration.** The switch is ignored during a radio failsafe.
- **Throttle handshake.** After a rover→aerial morph, the motors stay off until the throttle stick has been at idle once.
- **Calibration only while disarmed.** All calibration functions refuse to work while armed.

---

## 2. Hardware and wiring

| Item | Setting |
|---|---|
| Flight controller | Cube Orange |
| Servo port | **TELEM1** (SERIAL1) |
| Servos | 4 × Herkulex DRS-0101 / DRS-0201 on one shared bus |
| Servo baud rate | 115200 (Herkulex factory default) |
| Servo supply | **7.4–8.4 V**, separate supply able to deliver the stall current of all 4 servos |

**Wiring (TELEM1 to servo bus):**

| TELEM1 pin | Servo bus |
|---|---|
| TX | servo RXD |
| RX | servo TXD |
| GND | GND (**common ground** between Cube and servo supply is required) |

Do **not** connect the Cube's TELEM1 5 V pin to the servo power line.

> **Supply voltage warning:** the servos are designed for 7.4 V nominal. On 12 V they raise an input-voltage alarm (LED blinks red). The firmware shows `Herkulex: arm N fault VOLT` and **refuses to arm**. Use a 7.4–8.4 V supply.

**Servo IDs and arm numbering:** each arm (HERK1–HERK4) is mapped to a physical servo ID by parameter. Current setup:

| Arm | Parameter | Servo ID |
|---|---|---|
| 1 | `HERK1_ID` | 21 |
| 2 | `HERK2_ID` | 8 |
| 3 | `HERK3_ID` | 2 |
| 4 | `HERK4_ID` | 1 |

Every servo on the bus must have a **different ID**. Change IDs with the Herkulex Manager tool before installing.

**Other outputs (unchanged):**

| Output | Function |
|---|---|
| SERVO1–4 | Flight motors (functions 33–36) |
| SERVO5–8 | Function 0 (PWM morph servo backup, section 11) |
| SERVO9–12 | Wheels: 73 ThrottleLeft / 74 ThrottleRight |

---

## 3. Build and flash the firmware

From the `ardupilot` folder (never use `sudo`):

```bash
cd ~/Documents/version1/morph/ardupilot
./waf configure --board CubeOrange
./waf copter
```

The firmware file is `build/CubeOrange/bin/arducopter.apj`.

**Flash it** with either:
- Mission Planner: *Setup → Install Firmware → Load custom firmware*, select the `.apj` file, or
- command line, with the Cube on USB: `./waf copter --upload`

**Check the right firmware is running:** after boot, the Mission Planner *Messages* tab must show:

```
Herkulex v2: 4 arm(s), bus0 SERIAL1
```

If this line is missing, the board is running an older build.

---

## 4. Parameters

Set these in Mission Planner (*Config → Full Parameter List*), then **reboot** (the serial port settings need a reboot).

### 4.1 Serial port and board

| Parameter | Value | Why |
|---|---|---|
| `SERIAL1_PROTOCOL` | 51 (Herkulex) | Servo bus on TELEM1 |
| `SERIAL1_BAUD` | 115 | 115200 baud |
| `BRD_SER1_RTSCTS` | 0 | No flow control on the servo bus |

### 4.2 Herkulex driver (`HERK…`)

| Parameter | Value | Meaning |
|---|---|---|
| `HERKENABLE` | 1 | Driver on. Set 0 when using PWM servos, otherwise arming is blocked |
| `HERK1_ID` … `HERK4_ID` | 21, 8, 2, 1 | Servo ID of each arm. -1 = arm not used |
| `HERKn_BUS` | 0 | All arms on the first port with protocol 51 |
| `HERKn_MIN` | from calibration | Raw position (0–1023) in **rover** configuration |
| `HERKn_MAX` | from calibration | Raw position (0–1023) in **aerial** configuration |
| `HERKn_TRIM` | 0 | Offset added after MIN/MAX mapping (normally 0) |
| `HERKn_REV` | 0 | Not needed when MIN/MAX are recorded with calibration |
| `HERK_TOL` | 15 | Arm counts as "arrived" within this many counts (1 count = 0.325°, so 15 ≈ 5°) |
| `HERK_TIMEOUT` | 500 | ms without a reply before a servo is "not responding" |
| `HERK_DEBUG` | 0 | 1 = bus statistics message every 5 s |
| `HERKCAL_CH` | **-1** | Arm selected for calibration. **Must be -1 to arm** |
| `HERKCAL_TRQCH` | a free switch channel, e.g. 7 | Calibration torque switch. **Not 5** (5 is the flight mode switch) |
| `HERKCAL_RECCH` | a free 3-position switch channel | Calibration record switch. 0 = unused |

Current calibration values (re-check them, arms 1 and 2 are identical):

| Arm | MIN (rover) | MAX (aerial) |
|---|---|---|
| 1 | 748 | 455 |
| 2 | 748 | 455 |
| 3 | 765 | 484 |
| 4 | 307 | 570 |

### 4.3 Morph logic (`MRPH_…`)

| Parameter | Value | Meaning |
|---|---|---|
| `MRPH_ENABLE` | 1 | Morph system on |
| `MRPH_RC_CHAN` | 8 | Morph switch: high (>1700) = rover, low (<1300) = aerial |
| `MRPH_ACT_TYPE` | **1** | 1 = Herkulex (measured position). 0 = PWM servos (timer only) |
| `MRPH_HK_TIME` | 2.0 | Seconds for a full morph (0.2–2.8) |
| `MRPH_HK_TMOUT` | 6.0 | Seconds before a "Morph held" warning if the arms have not arrived |
| `MRPH_STEER_SRC` | 1 | Rover steering stick: 0 = roll, 1 = yaw |
| `MRPH_NAV_GAIN`, `MRPH_STEER_GAIN`, `MRPH_DRV_SLEW`, `MRPH_NAV_MINSPD` | unchanged | Rover driving tuning |
| `MRPH_TILT_FLT`, `MRPH_TILT_RVR`, `MRPH_SLEW_RATE` | unchanged | Used only with PWM servos |

---

## 5. Calibrating the arms

Calibration records, for each arm, the raw servo position in rover (`HERKn_MIN`) and aerial (`HERKn_MAX`).

**Rules:**
- Vehicle must be **disarmed**, props off, RC transmitter on.
- Record `MAX` exactly at the **aerial mechanical stop**.
- Record `MIN` a **few counts inside** the rover end, never pressing on a stop.
- While `HERKCAL_CH` is not -1, the selected arm ignores the morph switch, and arming is refused.

### 5.1 With RC switches (recommended)

Set up once: `HERKCAL_TRQCH` = a free 2-position switch, `HERKCAL_RECCH` = a free 3-position switch. Put both switches **low** before starting.

| Switch | Low | Middle | High |
|---|---|---|---|
| Torque (`HERKCAL_TRQCH`) | torque ON (arm holds) | – | torque OFF (move arm by hand) |
| Record (`HERKCAL_RECCH`) | idle | record live position as **MIN** (rover) | record live position as **MAX** (aerial) |

The switches act on **changes** only. Their position when calibration starts does nothing.

For each arm `n` (1–4):

1. Set `HERKCAL_CH` = `n`. Message: none needed, arming is now blocked.
2. Flip the **torque switch high**. Message: `Herkulex: arm n torque OFF (free)`.
3. Move the arm by hand to the **aerial stop**.
4. Flip the **record switch high**. Message: `Herkulex: HERKn_MAX = xxx`.
5. Record switch back **low**.
6. Move the arm by hand to the **rover** position (a few counts short of any stop).
7. Flip the **record switch to middle**. Message: `Herkulex: HERKn_MIN = xxx`.
8. Record switch **low**, torque switch **low**. Message: `Herkulex: arm n torque ON`.

When all arms are done, set **`HERKCAL_CH` = -1**. Torque comes back on for every arm, each arm holds where it is, then moves smoothly to the position chosen by the morph switch.

If you see `Herkulex: arm n no live position, not recorded`, the servo is not answering. Check power and wiring.

### 5.2 With MAVLink commands (optional)

Same rules (disarmed only). Sent as `COMMAND_LONG` or `COMMAND_INT`, for example from MAVProxy:

| Command | param1 | param2 | Action |
|---|---|---|---|
| `MAV_CMD_USER_1` (31010) | arm number | step in raw counts (±) | Jog the arm. Requires `HERKCAL_CH` = that arm |
| `MAV_CMD_USER_2` (31011) | arm number | 1 = MAX, 0 = MIN | Record the live position |
| `MAV_CMD_USER_3` (31012) | arm number | 1 = on, 0 = off | Torque on/off |

MAVProxy examples:

```
param set HERKCAL_CH 1
long USER_3 1 0        # arm 1 torque off
long USER_2 1 1        # record arm 1 MAX
long USER_3 1 1        # arm 1 torque on
long USER_1 1 10       # jog arm 1 by +10 counts
param set HERKCAL_CH -1
```

Results: `ACCEPTED` = done, `DENIED` = vehicle armed, `FAILED` = invalid arm, no live position, or (for jog) `HERKCAL_CH` not set to that arm, `UNSUPPORTED` = `HERKENABLE` is 0.

---

## 6. Normal operation

### 6.1 Power-up

1. Power the Cube and the servo supply (any order).
2. Within a second the driver clears the servos' power-up errors and turns torque on. The arms **hold their position**.
3. Turn on the transmitter. Once RC is received the arms move to the position of the RC8 switch over `MRPH_HK_TIME`.
4. If a servo is not answering 5 s after boot: `Herkulex: arm n (ID x) not responding`. When it comes up: `Herkulex: arm n online`, and torque comes on by itself.

### 6.2 Rover → aerial (on the ground)

1. RC8 **low**. All arms move to `MAX` over `MRPH_HK_TIME`.
2. SERVO1–4 stay at minimum until **every arm has reported arrival**.
3. Put the throttle stick at **idle** (if prompted: `Morph: lower throttle to enable flight motors`).
4. Motors are released. Take off as normal.

If an arm does not arrive within `MRPH_HK_TMOUT`, you get `Morph held: <reason>` every 3 s and the motors stay off.

### 6.3 Aerial → rover (on the ground)

1. Land and wait for the landing to be detected.
2. RC8 **high**. Flight motors are shut down immediately, the arms move to `MIN`.
3. Drive with the sticks.

### 6.4 Driving in rover mode

| Flight mode | Wheels |
|---|---|
| STABILIZE, ALT_HOLD | Manual: pitch stick = forward/back, yaw stick (or roll, `MRPH_STEER_SRC`) = steering |
| AUTO, GUIDED | Follow the navigation target |
| any other mode | Wheels stop |

Wheels also stop when disarmed, or on radio or GCS failsafe. Auto-disarm is suspended while in rover mode.

### 6.5 In flight

The morph switch is ignored. Flipping RC8 high in the air gives `Morph Blocked: Flight Active!` (at most every 2 s) and nothing moves.

---

## 7. Bench test (props off)

Do every step with **props removed**.

| # | Action | Expected |
|---|---|---|
| 1 | Power Cube, then servos | `Herkulex v2: 4 arm(s), bus0 SERIAL1`. All servo LEDs stop blinking red; arms stiff (torque on) |
| 2 | Supply at 12 V (only if you want to confirm the alarm) | `arm n fault VOLT`; arming refused with `Herkulex: arm n fault 0x01`. At 7.4–8.4 V the fault clears |
| 3 | Disarmed, RC on, flick RC8 a few times | All arms move together over ~2 s. No jump at power-up before the transmitter is on |
| 4 | RC8 high (rover), arm | Arming works; SERVO1–4 stay at minimum (check *Servo Output* in Mission Planner) |
| 5 | RC8 low (aerial), throttle at idle | SERVO1–4 stay at minimum **until the arms have physically arrived**, then go to spin-arm idle |
| 6 | RC8 high, unplug **one** servo's power, RC8 low | Motors stay at minimum. `arm n not responding`, then `Morph held: …` every 3 s. Re-power the servo: `arm n online`, it finishes the move, motors release |
| 7 | Disarm, `HERKCAL_CH 2`, try to arm | Refused: `Herkulex: calibration on (HERKCAL_CH)`. Set back to -1 |
| 8 | While armed, send `MAV_CMD_USER_3` | Result DENIED |
| 9 | Calibration (section 5) | `HERKn_MIN = …` / `HERKn_MAX = …` messages; torque returns when `HERKCAL_CH` = -1 |
| 10 | Download the log | `HERK` messages with target and position for each arm (section 10) |

Only after all ten steps behave as expected: props on, first hover in an open area.

---

## 8. Messages and troubleshooting

### 8.1 Pre-arm failures

| Message | Cause | Fix |
|---|---|---|
| `Herkulex: not initialised` | Driver not started yet | Wait a moment after boot. Check `HERKENABLE` = 1 |
| `Herkulex: calibration on (HERKCAL_CH)` | Calibration still selected | `HERKCAL_CH` = -1 |
| `Herkulex: HERKn_BUS has no port` | No serial port with protocol 51 | `SERIAL1_PROTOCOL` = 51, then reboot |
| `Herkulex: HERKn/HERKm same ID` | Two arms with the same servo ID | Fix `HERKn_ID` |
| `Herkulex: HERKn MIN=MAX (uncalibrated)` | Arm not calibrated | Calibrate (section 5) |
| `Herkulex: arm n not responding` | No reply from the servo | Servo power, TX/RX swapped, wrong ID, wrong baud, ground missing |
| `Herkulex: arm n fault 0xNN` | Servo reports an error (table below) | Fix the cause; the driver clears the error automatically once it is gone |
| `Herkulex: arm n torque off` | Torque turned off (calibration switch or `USER_3`), or servo not yet torqued | Torque switch low / `USER_3 n 1`; wait 1 s after power-up |
| `Morph: ACT_TYPE=1 needs HERKENABLE=1` | Herkulex mode selected but driver off | `HERKENABLE` = 1, or `MRPH_ACT_TYPE` = 0 |
| `Morph: no HERKn_ID set` | No arm configured | Set `HERK1_ID`…`HERK4_ID` |

### 8.2 Servo fault bits

| Bit | Name in message | Meaning | Typical cause |
|---|---|---|---|
| 0x01 | VOLT | Input voltage out of range | Supply too high (12 V) or sagging |
| 0x02 | POT | Position outside the allowed range | Arm pushed past its limit, MIN/MAX outside servo range |
| 0x04 | TEMP | Over temperature | Arm stalled against a stop for a long time |
| 0x08 | (not reported) | Invalid packet | Line noise at power-up. Cleared automatically, not treated as a fault |
| 0x10 | OVERLOAD | Overload | Arm blocked, or MIN/MAX pressing into a mechanical stop |
| 0x20 | DRIVER | Motor driver fault | Hardware problem in the servo |
| 0x40 | EEP | EEPROM corrupted | Re-flash the servo's settings with Herkulex Manager |

### 8.3 Messages during operation

| Message | Meaning |
|---|---|
| `Herkulex: arm n (ID x) not responding` | Servo stopped answering. Its position is treated as unknown; motors cannot be released on the ground |
| `Herkulex: arm n online` | Servo answering again. Torque is turned on and the pending move is completed |
| `Herkulex: arm n fault …` / `fault cleared` | Fault appeared / went away |
| `Morph held: …` | On the ground in aerial, the arms have not arrived after `MRPH_HK_TMOUT`. The reason follows |
| `Morph: lower throttle to enable flight motors` | Throttle handshake after a morph: put throttle at idle |
| `Morph Blocked: Flight Active!` | Morph switch moved while flying. Ignored |

### 8.4 Common problems

| Symptom | Check |
|---|---|
| No `Herkulex v2` message at boot | Old firmware on the board. Re-flash `build/CubeOrange/bin/arducopter.apj` |
| All arms "not responding" | `SERIAL1_PROTOCOL` 51 and reboot, `SERIAL1_BAUD` 115, TX/RX crossed, common ground, `BRD_SER1_RTSCTS` 0 |
| Servo LEDs blink red | Fault active. Read the fault message; most often supply voltage |
| Arm moves the wrong way / to the wrong end | Re-record MIN and MAX (section 5) |
| Motors never release after aerial | Look for `Morph held:` reason. Increase `HERK_TOL` slightly if an arm stops just short of `MAX` (e.g. held off by the stop) |
| Flight mode changes during calibration | `HERKCAL_TRQCH` is on the flight mode channel (5). Move it to a free channel |
| Bus statistics wanted | `HERK_DEBUG` = 1: `HERK tx= drop= ok= bad=` and per-arm state every 5 s (1 offline, 2 init, 3 ready, 4 fault) |

---

## 9. SITL simulation test

Tests the whole system on the PC, with a simulated Herkulex bus, before touching hardware. Folder: `~/Documents/version1/morph/herkulex_tools/`.

| File | Purpose |
|---|---|
| `herk_sim.py` | Simulated 4-servo Herkulex bus (position read, torque, error clear, I_JOG moves). Connects to SITL SERIAL1 on TCP port 5762 |
| `herk.parm` | SITL parameters: section 4 values plus test settings (`DISARM_DELAY 0`, `SIM_RC_FAIL 1`, `FLTMODE1 0`, calibration switches on RC9/RC10) |
| `run_tests.py` | Starts SITL and the simulator, runs the bench tests automatically, prints PASS/FAIL |

**One-time setup:**

```bash
pip3 install --user pymavlink
cd ~/Documents/version1/morph/ardupilot
./waf configure --board sitl
./waf copter
```

`run_tests.py` expects the ArduPilot tree at `/home/predator/Documents/version1/morph/ardupilot` (variable `REPO` at the top of the file). Rebuild SITL after any code change.

**Run:**

```bash
cd ~/Documents/version1/morph/herkulex_tools
rm -rf logs eeprom.bin
python3 run_tests.py
```

Takes about 3 minutes. Expected last line: `==== SUMMARY: 35/35 passed`.

What it checks: boot marker, automatic torque-on, no movement before RC, morph timing, motors held until arms arrive, DENIED while armed, unplugged-servo handling and recovery, voltage fault blocking arming, calibration blocking arming, full switch calibration, no snap after calibration, `HERK` log messages.

Output files in the same folder: `sitl.log`, `herk_sim.log` (every command the servos received), `herk_state` (live simulated positions), `logs/*.BIN`.

**Manual testing** (optional): start SITL yourself, then the simulator, and connect Mission Planner or MAVProxy to `tcp:127.0.0.1:5760`:

```bash
cd ~/Documents/version1/morph/herkulex_tools
../ardupilot/build/sitl/bin/arducopter --model + --speedup 1 -w \
  --defaults ../ardupilot/Tools/autotest/default_params/copter.parm,herk.parm &
python3 herk_sim.py 5762 . &
```

Control the simulated servos by writing one line to `herk_ctl`:

```bash
echo "kill 8" > herk_ctl                 # servo ID 8 stops answering
echo "revive 8" > herk_ctl               # it comes back (torque off, like a real power-up)
echo "fault 2 0x01 sticky" > herk_ctl    # ID 2 reports a voltage fault that stays set
echo "fault 2 0" > herk_ctl              # fault removed
echo "move 21 700" > herk_ctl            # move ID 21 by hand (only while its torque is off)
cat herk_state                           # positions, T = torque on, X = dead
```

The simulator is idealised (perfect wiring, no load). It does not replace the hardware bench test.

---

## 10. Logs

Every position reply is logged as message **`HERK`** (only while armed, unless `LOG_DISARMED` = 1):

| Field | Meaning |
|---|---|
| `Ch` | Arm number (HERKn) |
| `Id` | Servo ID |
| `St` | State: 0 unused, 1 offline, 2 init, 3 ready, 4 fault |
| `Tgt` | Commanded raw position |
| `Pos` | Measured raw position |
| `Err` | Servo error byte (section 8.2) |
| `Det` | Servo detail byte (0x40 = torque on) |

In Mission Planner: *DataFlash Logs → Review a Log*, graph `HERK.Pos` and `HERK.Tgt` per arm to see arrival times, and `HERK.Err` for faults.

---

## 11. PWM servo backup

To fly with ordinary PWM morph servos instead of Herkulex:

| Parameter | Value |
|---|---|
| `MRPH_ACT_TYPE` | 0 |
| `HERKENABLE` | 0 (otherwise arming is blocked because no Herkulex servo answers) |
| `SERVO5_FUNCTION` … `SERVO8_FUNCTION` | 41 (tilt servo) |
| `SERVOn_REVERSED` | so that `MRPH_TILT_FLT` gives the aerial position |

In this mode there is **no feedback**: motors are released when the commanded tilt reaches `MRPH_TILT_FLT` (timer based, as in the old firmware).

---

## 12. File reference

| File | Contents |
|---|---|
| `libraries/AP_HerkulexServo/AP_HerkulexServo.h/.cpp` | Herkulex driver, `HERK…` parameters, `HERK` log message |
| `ArduCopter/AP_MorphRover.h/.cpp` | Morph logic, motor gate, rover driving, `MRPH_…` parameters |
| `ArduCopter/AP_Arming_Copter.h/.cpp` | `morph_checks()` pre-arm checks |
| `ArduCopter/GCS_MAVLink_Copter.cpp` | `MAV_CMD_USER_1/2/3` calibration commands |
| `ArduCopter/Copter.cpp` | Scheduler: driver at 50 Hz, morph logic every loop |
| `ArduCopter/Parameters.cpp` | `HERK` (G2 index 62) and `MRPH_` parameter groups |
| `libraries/AP_SerialManager/AP_SerialManager.*` | Serial protocol 51 (Herkulex) |
| `herkulex_tools/` | This guide and the SITL test tools |
