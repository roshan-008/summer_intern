#!/usr/bin/env python3
"""Drive SITL + herk_sim.py through the bench-test procedure (section 7)."""
import glob
import os
import subprocess
import sys
import time

from pymavlink import mavutil

DIR = os.path.dirname(os.path.abspath(__file__))
REPO = '/home/predator/Documents/version1/morph/ardupilot'
CTL = os.path.join(DIR, 'herk_ctl')
STATE = os.path.join(DIR, 'herk_state')

MIN = {21: 748, 8: 748, 2: 765, 1: 307}
MAX = {21: 455, 8: 455, 2: 484, 1: 570}
TOL = 15

results = []
texts = []           # (t, text)
servo = [0] * 8
rc = {i: 0 for i in range(1, 19)}
rc_active = False
last_rc = 0.0
acks = []


def ctl(line):
    open(CTL, 'w').write(line + '\n')
    time.sleep(0.2)


def herk_state():
    try:
        out = {}
        for tok in open(STATE).read().split():
            sid, rest = tok.split(':')
            num = ''.join(c for c in rest if c.isdigit())
            out[int(sid)] = (int(num), 'T' in rest, 'X' in rest)
        return out
    except Exception:
        return {}


def arms_at(target, tol=TOL):
    st = herk_state()
    return len(st) == 4 and all(abs(st[i][0] - target[i]) <= tol for i in target)


def pump(dur, until=None):
    global last_rc
    end = time.time() + dur
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=0.02)
        if msg is not None:
            t = msg.get_type()
            if t == 'STATUSTEXT':
                texts.append((time.time(), msg.text))
                print('   [GCS] %s' % msg.text)
            elif t == 'SERVO_OUTPUT_RAW':
                servo[:] = [getattr(msg, 'servo%u_raw' % i) for i in range(1, 9)]
            elif t == 'COMMAND_ACK':
                acks.append(msg)
        if rc_active and time.time() - last_rc > 0.1:
            vals = [rc[i] for i in range(1, 19)]
            m.mav.rc_channels_override_send(m.target_system, m.target_component, *vals)
            last_rc = time.time()
        if until is not None and until():
            return True
    return False


def seen(substr, since=0):
    return any(substr in t for (ts, t) in texts if ts >= since)


def check(name, ok, detail=''):
    results.append((name, ok, detail))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail))


def armed():
    return m.motors_armed()


def try_arm(timeout):
    end = time.time() + timeout
    while time.time() < end:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        if pump(2.0, until=armed):
            return True
    return False


def disarm():
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0)
    pump(3.0, until=lambda: not armed())


def param_set(name, value):
    m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value),
                         mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    pump(1.0)


def param_get(name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.time() + 3
    while time.time() < end:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.2)
        if msg is not None and msg.param_id == name:
            return msg.param_value
    return None


def command_int(cmd, p1, p2):
    del acks[:]
    m.mav.command_int_send(m.target_system, m.target_component, 0, cmd, 0, 0, p1, p2, 0, 0, 0, 0, 0)
    pump(1.5, until=lambda: any(a.command == cmd for a in acks))
    for a in acks:
        if a.command == cmd:
            return a.result
    return None


def max_motor_during(dur, until=None):
    peak = 0
    end = time.time() + dur
    while time.time() < end:
        pump(0.05)
        peak = max(peak, max(servo[0:4]))
        if until is not None and until():
            break
    return peak


# ------------------------------------------------------------------
for f in (CTL, STATE):
    if os.path.exists(f):
        os.remove(f)
open(CTL, 'w').write('\n')

sitl = subprocess.Popen([os.path.join(REPO, 'build/sitl/bin/arducopter'), '--model', '+', '--speedup', '1', '-w',
                         '--defaults', os.path.join(REPO, 'Tools/autotest/default_params/copter.parm') + ',' +
                         os.path.join(DIR, 'herk.parm')],
                        cwd=DIR, stdout=open(os.path.join(DIR, 'sitl.log'), 'w'), stderr=subprocess.STDOUT)
sim = subprocess.Popen([sys.executable, os.path.join(DIR, 'herk_sim.py'), '5762', DIR],
                       stdout=open(os.path.join(DIR, 'sim.out'), 'w'), stderr=subprocess.STDOUT)
try:
    time.sleep(1.5)
    m = mavutil.mavlink_connection('tcp:127.0.0.1:5760', source_system=255)
    m.wait_heartbeat(timeout=30)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 36, 50000, 0, 0, 0, 0, 0)

    # ---- 1 + M9: boot, no RC yet: torque comes on, arms do not move
    print('\n== Test 1: boot, no RC yet')
    pump(8.0)
    check('boot marker', seen('Herkulex v2: 4 arm(s), bus0 SERIAL1'))
    st = herk_state()
    check('all 4 servos torqued by driver', len(st) == 4 and all(v[1] for v in st.values()), str(st))
    check('arms did not move before RC (M9)', arms_at(MIN, tol=2), str(st))

    # RC on, switch in rover
    rc.update({1: 1500, 2: 1500, 3: 1000, 4: 1500, 5: 1000, 6: 1000, 7: 1000, 8: 2000, 9: 1000, 10: 1000})
    rc_active = True
    pump(2.0)
    check('rover switch at RC start: arms stay at MIN', arms_at(MIN, tol=2), str(herk_state()))

    # ---- 3: disarmed flicks
    print('\n== Test 3: disarmed RC8 flicks')
    rc[8] = 1000
    t0 = time.time()
    pump(5.0, until=lambda: arms_at(MAX, tol=2))
    dt = time.time() - t0
    check('rover->aerial reaches MAX', arms_at(MAX, tol=2), str(herk_state()))
    check('move takes ~MRPH_HK_TIME (2.0s)', 1.7 <= dt <= 2.6, 'took %.2fs' % dt)
    rc[8] = 2000
    t0 = time.time()
    pump(5.0, until=lambda: arms_at(MIN, tol=2))
    dt = time.time() - t0
    check('aerial->rover reaches MIN', arms_at(MIN, tol=2), 'took %.2fs' % dt)

    # ---- 4: arm in rover mode
    print('\n== Test 4: arm in rover')
    ok = try_arm(120)
    check('armed in rover mode', ok)
    peak = max_motor_during(2.0)
    check('rover armed: SERVO1-4 stay 1000', peak <= 1000, 'peak %d' % peak)

    # ---- 5: aerial, motors only after arms arrive
    print('\n== Test 5: rover->aerial while armed')
    rc[8] = 1000
    t0 = time.time()
    t_arr = t_mot = None
    while time.time() - t0 < 8:
        pump(0.02)
        if t_arr is None and arms_at(MAX):
            t_arr = time.time() - t0
        if t_mot is None and max(servo[0:4]) > 1000:
            t_mot = time.time() - t0
        if t_arr is not None and t_mot is not None:
            break
    check('arms arrived', t_arr is not None, 't=%s' % t_arr)
    check('motors released', t_mot is not None, 't=%s servo=%s' % (t_mot, servo[0:4]))
    check('motors not before arms arrived (C2)', t_arr is not None and t_mot is not None and t_mot >= t_arr - 0.05,
          'arrive %.2fs motors %.2fs' % (t_arr or -1, t_mot or -1))

    # ---- 8: calibration command while armed
    print('\n== Test 8: MAV_CMD_USER_3 while armed')
    res = command_int(mavutil.mavlink.MAV_CMD_USER_3, 1, 0)
    check('USER_3 armed -> DENIED', res == mavutil.mavlink.MAV_RESULT_DENIED, 'result %s' % res)

    # ---- 6: one servo unpowered
    print('\n== Test 6: servo ID 8 unpowered during rover->aerial')
    rc[8] = 2000
    pump(4.0, until=lambda: arms_at(MIN, tol=2) and max(servo[0:4]) <= 1000)
    pump(0.5)
    check('back in rover: motors 1000, arms MIN', max(servo[0:4]) <= 1000 and arms_at(MIN, tol=3),
          'servo %s' % servo[0:4])
    ctl('kill 8')
    t_kill = time.time()
    pump(1.0)
    rc[8] = 1000
    t_flick = time.time()
    peak = max_motor_during(9.0)
    check('motors held at 1000 while arm 2 dead', peak <= 1000, 'peak %d' % peak)
    check('"not responding" reported', seen('arm 2 (ID 8) not responding', t_kill))
    check('"Morph held" after HK_TMOUT', seen('Morph held', t_flick))
    ctl('revive 8')
    t_rev = time.time()
    released = pump(10.0, until=lambda: max(servo[0:4]) > 1000)
    check('"arm 2 online" after revive', seen('arm 2 online', t_rev))
    check('arm 2 finishes move to MAX', arms_at(MAX), str(herk_state()))
    check('motors release after revive', released, 'after %.2fs' % (time.time() - t_rev))

    disarm()
    check('disarmed', not armed())

    # ---- 2: persistent voltage fault
    print('\n== Test 2: sticky VOLT fault on ID 2 (arm 3)')
    t_f = time.time()
    ctl('fault 2 0x01 sticky')
    pump(2.0)
    check('"arm 3 fault VOLT" reported', seen('arm 3 fault VOLT', t_f))
    t_a = time.time()
    check('arming refused with fault', not try_arm(4))
    check('prearm names fault', seen('Herkulex: arm 3 fault 0x01', t_a))
    ctl('fault 2 0')
    t_c = time.time()
    pump(3.0, until=lambda: seen('arm 3 fault cleared', t_c))
    check('"fault cleared" reported', seen('arm 3 fault cleared', t_c))

    # ---- 7: calibration blocks arming
    print('\n== Test 7: HERKCAL_CH=2 blocks arming')
    param_set('HERKCAL_CH', 2)
    t_a = time.time()
    check('arming refused in calibration', not try_arm(4))
    check('prearm says calibration on', seen('calibration on', t_a))
    param_set('HERKCAL_CH', -1)

    # jog without calibration selected -> FAILED
    res = command_int(mavutil.mavlink.MAV_CMD_USER_1, 1, 10)
    check('USER_1 jog without HERKCAL_CH -> FAILED', res == mavutil.mavlink.MAV_RESULT_FAILED, 'result %s' % res)

    # ---- 9: calibration by switches
    print('\n== Test 9: calibration of arm 1 (ID 21) via switches')
    param_set('HERKCAL_CH', 1)
    pump(1.0)
    t_c = time.time()
    rc[9] = 2000
    pump(2.0, until=lambda: not herk_state().get(21, (0, True))[1])
    check('torque switch high -> ID 21 torque off', not herk_state()[21][1] and seen('torque OFF', t_c))
    ctl('move 21 700')
    pump(1.0)
    rc[10] = 1500
    pump(1.5, until=lambda: seen('HERK1_MIN = 700', t_c))
    check('record switch mid -> HERK1_MIN = 700', seen('HERK1_MIN = 700', t_c))
    rc[10] = 1000
    pump(0.5)
    v = param_get('HERK1_MIN')
    check('HERK1_MIN stored', v is not None and int(v) == 700, 'value %s' % v)
    log_mark = os.path.getsize(os.path.join(DIR, 'herk_sim.log'))
    param_set('HERKCAL_CH', -1)
    pump(0.3, until=lambda: herk_state()[21][1])
    check('leaving calibration restores torque', herk_state()[21][1])
    pump(3.0)
    # judge from the simulator's own record of the commands sent to ID 21:
    # first a hold at the hand position, then the aerial move over the full
    # MRPH_HK_TIME (playtime >= 1.8s), never a short jump to 455
    with open(os.path.join(DIR, 'herk_sim.log')) as f:
        f.seek(log_mark)
        jogs = []
        for line in f:
            if 'JOG id=21 ' in line:
                kv = dict(p.split('=') for p in line.split()[2:])
                jogs.append((int(kv['goal']), int(kv['pt']), int(kv['pos'])))
    first_move = next((j for j in jogs if j[0] != 700), None)
    ok = (len(jogs) > 0 and jogs[0][0] == 700 and first_move is not None and
          first_move[0] == 455 and first_move[1] * 11.2 >= 1800)
    check('no snap at torque-on', ok, 'jogs (goal, playtime, pos): %s' % jogs[:4])
    check('arm 1 then moves smoothly back to aerial', abs(herk_state()[21][0] - 455) <= 3,
          str(herk_state()[21]))
    rc[9] = 1000
    param_set('HERK1_MIN', 748)

    # ---- 10: log check needs an armed period, which tests 4-6 provided
    pump(2.0)
finally:
    try:
        sitl.terminate()
        sitl.wait(5)
    except Exception:
        sitl.kill()
    sim.terminate()

print('\n== Test 10: dataflash HERK messages')
logs = sorted(glob.glob(os.path.join(DIR, 'logs', '*.BIN')), key=os.path.getmtime)
if logs:
    from pymavlink import DFReader
    r = DFReader.DFReader_binary(logs[-1])
    n = 0
    samples = []
    while True:
        msg = r.recv_match(type='HERK')
        if msg is None:
            break
        n += 1
        if n % 400 == 1:
            samples.append('Ch%d Id%d St%d Tgt%d Pos%d Err%d' % (msg.Ch, msg.Id, msg.St, msg.Tgt, msg.Pos, msg.Err))
    check('HERK log messages present', n > 0, '%d msgs in %s' % (n, os.path.basename(logs[-1])))
    for s in samples[:6]:
        print('   ', s)
else:
    check('HERK log messages present', False, 'no log found')

print('\n==== SUMMARY: %d/%d passed' % (sum(1 for r in results if r[1]), len(results)))
for name, ok, detail in results:
    if not ok:
        print('FAIL', name, detail)
