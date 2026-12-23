#!/usr/bin/env python3
"""Simulated Herkulex DRS-0101/0201 bus attached to SITL SERIAL1 (tcp).

Implements RAM_READ (position), RAM_WRITE (status clear, torque) and
I_JOG (linear move over playtime). Servos boot torque-off like real ones.
Control file <dir>/herk_ctl (one line, re-read continuously):
    kill <id>               servo stops answering and stops moving
    revive <id>
    fault <id> <errbyte>    latched error, cleared by RAM write 48
    fault <id> <errbyte> sticky   error re-asserts after every clear
    move <id> <pos>         push the arm by hand (only while torque is off)
Usage: herk_sim.py <port> <dir>
"""
import os
import socket
import sys
import threading
import time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 5762
DIR = sys.argv[2] if len(sys.argv) > 2 else '/tmp'
CTL = os.path.join(DIR, 'herk_ctl')
STATE = os.path.join(DIR, 'herk_state')

IDS = [21, 8, 2, 1]
START_POS = {21: 748, 8: 748, 2: 765, 1: 307}   # rover position (HERKn_MIN)


class Servo:
    def __init__(self, sid):
        self.id = sid
        self.pos = float(START_POS[sid])
        self.start = self.pos
        self.goal = self.pos
        self.t0 = 0.0
        self.dur = 0.0
        self.torque = False
        self.err = 0x08          # invalid packet latched at power-up (realistic)
        self.sticky = 0
        self.dead = False
        self.jogs = 0

    def step(self, now):
        if self.dead or not self.torque:
            return
        if self.dur <= 0:
            self.pos = self.goal
            return
        f = min(1.0, (now - self.t0) / self.dur)
        self.pos = self.start + (self.goal - self.start) * f

    def detail(self):
        d = 0x40 if self.torque else 0
        if abs(self.pos - self.goal) < 1:
            d |= 0x02
        return d


servos = {i: Servo(i) for i in IDS}
lock = threading.Lock()
log = open(os.path.join(DIR, 'herk_sim.log'), 'w')


def chk1(b):
    c = 0
    for x in b:
        c ^= x
    return c & 0xFE


def packet(sid, cmd, data):
    size = 7 + len(data)
    c1 = chk1([size, sid, cmd] + data)
    return bytes([0xFF, 0xFF, size, sid, cmd, c1, (~c1) & 0xFE] + data)


def handle(pkt, sock):
    size, sid, cmd = pkt[2], pkt[3], pkt[4]
    data = list(pkt[7:size])
    c1 = chk1([size, sid, cmd] + data)
    if pkt[5] != c1 or pkt[6] != ((~c1) & 0xFE):
        log.write('BAD CHECKSUM\n')
        return
    now = time.time()
    with lock:
        if cmd == 0x05:   # I_JOG broadcast
            for k in range(0, len(data), 5):
                lsb, msb, st, tid, pt = data[k:k + 5]
                s = servos.get(tid)
                if s is None or s.dead:
                    continue
                s.step(now)
                s.jogs += 1
                if not s.torque:
                    continue   # servo ignores motion while torque is off
                goal = float(lsb | (msb << 8))
                if goal != s.goal or pt * 0.0112 != s.dur:
                    log.write('%.2f JOG id=%d goal=%d pt=%d pos=%d\n' % (now, tid, goal, pt, s.pos))
                s.start = s.pos
                s.goal = goal
                s.t0 = now
                s.dur = pt * 0.0112
            log.flush()
            return
        s = servos.get(sid)
        if s is None or s.dead:
            return
        if cmd == 0x04 and data[:2] == [58, 2]:
            s.step(now)
            p = int(round(s.pos)) & 0x3FF
            reply = packet(sid, 0x44, [58, 2, p & 0xFF, (p >> 8) & 0xFF, s.err, s.detail()])
            sock.sendall(reply)
        elif cmd == 0x03:
            if data[0] == 48:
                s.err = s.sticky
                log.write('%.2f CLEAR id=%d\n' % (now, sid))
            elif data[0] == 52:
                s.step(now)
                s.torque = data[2] == 0x60
                s.start = s.goal = s.pos      # torque-on holds present position
                s.dur = 0
                log.write('%.2f TORQUE id=%d %s\n' % (now, sid, s.torque))
    log.flush()


def control_loop():
    last = ''
    while True:
        try:
            line = open(CTL).read().strip()
        except FileNotFoundError:
            line = ''
        if line != last:
            last = line
            parts = line.split()
            with lock:
                if len(parts) >= 2:
                    s = servos.get(int(parts[1]))
                    if s:
                        if parts[0] == 'kill':
                            s.step(time.time())
                            s.dead = True
                        elif parts[0] == 'revive':
                            s.dead = False
                            s.torque = False
                            s.err = 0x08
                        elif parts[0] == 'fault' and len(parts) >= 3:
                            s.err = int(parts[2], 0)
                            s.sticky = s.err if (len(parts) == 4 and parts[3] == 'sticky') else 0
                        elif parts[0] == 'move' and len(parts) == 3 and not s.torque:
                            s.pos = s.start = s.goal = float(parts[2])
            log.write('CTL %s\n' % line)
            log.flush()
        time.sleep(0.05)


def status_loop():
    while True:
        with lock:
            now = time.time()
            for s in servos.values():
                s.step(now)
            st = ' '.join('%d:%d%s%s' % (s.id, round(s.pos), 'T' if s.torque else '-',
                                          'X' if s.dead else '') for s in servos.values())
        tmp = STATE + '.tmp'
        open(tmp, 'w').write(st + '\n')
        os.replace(tmp, STATE)
        time.sleep(0.05)


def main():
    while True:
        try:
            sock = socket.create_connection(('127.0.0.1', PORT))
            break
        except OSError:
            time.sleep(0.5)
    log.write('connected\n')
    log.flush()
    threading.Thread(target=control_loop, daemon=True).start()
    threading.Thread(target=status_loop, daemon=True).start()
    buf = b''
    while True:
        d = sock.recv(4096)
        if not d:
            break
        buf += d
        while True:
            i = buf.find(b'\xff\xff')
            if i < 0:
                buf = buf[-1:]
                break
            buf = buf[i:]
            if len(buf) < 3:
                break
            size = buf[2]
            if size == 0xFF:
                buf = buf[1:]
                continue
            if size < 7:
                buf = buf[2:]
                continue
            if len(buf) < size:
                break
            handle(buf[:size], sock)
            buf = buf[size:]


if __name__ == '__main__':
    main()
