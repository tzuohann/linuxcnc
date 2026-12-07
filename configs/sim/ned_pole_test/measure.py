#!/usr/bin/env python3
"""ned_pole_test headless display (started by run_tests.sh as [DISPLAY]DISPLAY).

Homes in place, runs the program named by POLE_TEST once, and records
joint.4.pos-cmd (A) and joint.5.pos-cmd (C) every servo period through
halsampler (measure.hal). Writes one result line to POLE_OUT:
  peak joint C speed (largest change in one servo period / period),
  largest joint C change over any 3 servo periods,
  closest joint A to 0 after A has first moved more than 1 deg away,
  errors reported by LinuxCNC.
"""
import linuxcnc
import os
import subprocess
import sys
import threading
import time

NGC = os.path.abspath(os.environ['POLE_TEST'])
OUT = os.environ['POLE_OUT']
INI = sys.argv[sys.argv.index('-ini') + 1]
PERIOD = float(linuxcnc.ini(INI).find('EMCMOT', 'SERVO_PERIOD')) * 1e-9
LIM_C = float(linuxcnc.ini(INI).find('JOINT_5', 'MAX_VELOCITY'))

s = linuxcnc.stat()
c = linuxcnc.command()
ec = linuxcnc.error_channel()
errors = []
rows = []
sp = subprocess.Popen(['halsampler', '-c', '0'], stdout=subprocess.PIPE, text=True)


def reader():
    for ln in sp.stdout:
        try:
            a, cc = (float(x) for x in ln.split()[:2])
        except ValueError:
            continue
        rows.append((a, cc))


threading.Thread(target=reader, daemon=True).start()


def drain():
    while True:
        m = ec.poll()
        if not m:
            return
        errors.append(m[1].strip())


def wait(cond, t):
    end = time.time() + t
    while time.time() < end:
        s.poll()
        drain()
        if cond():
            return True
        time.sleep(0.02)
    return False


def main():
    time.sleep(1.0)
    c.state(linuxcnc.STATE_ESTOP_RESET); c.wait_complete(5)
    c.state(linuxcnc.STATE_ON); c.wait_complete(5)
    c.mode(linuxcnc.MODE_MANUAL); c.wait_complete(5)
    c.home(-1); c.wait_complete(5)
    if not wait(lambda: all(s.homed[:7]), 60):
        return 'not homed'
    wait(lambda: s.inpos, 30)
    c.teleop_enable(1); c.wait_complete(5)
    c.mode(linuxcnc.MODE_AUTO); c.wait_complete(5)
    c.program_open(NGC); c.wait_complete(5)
    c.auto(linuxcnc.AUTO_RUN, 0)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, 5)
    if not wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos, 900):
        c.abort(); c.wait_complete(5)
        errors.append('measure.py: program not finished in 900 s -- aborted')
    time.sleep(1.0)
    drain()
    s.poll()
    return 'final joints A %.6f C %.6f' % (s.joint[4]['output'], s.joint[5]['output'])


def report(status):
    r = list(rows)
    name = os.path.splitext(os.path.basename(NGC))[0]
    if len(r) < 4:
        return '%s: %d samples only; %s; errors %s' % (name, len(r), status, errors)
    A = [x[0] for x in r]
    C = [x[1] for x in r]
    d1 = max(abs(C[i + 1] - C[i]) for i in range(len(C) - 1))
    d3 = max(abs(C[i + 3] - C[i]) for i in range(len(C) - 3))
    far = next((i for i, a in enumerate(A) if abs(a) > 1.0), None)
    amin = 'n/a' if far is None else '%.4f deg' % min(abs(a) for a in A[far:])
    verdict = 'PASS' if d1 / PERIOD <= LIM_C * 1.0001 and not errors else 'FAIL'
    return ('%s: %s  peak joint C speed %.0f deg/s (limit %g)  max joint C change in 3 ms %.3f deg  '
            'closest joint A to 0 %s  samples %d  %s  errors %s'
            % (name, verdict, d1 / PERIOD, LIM_C, d3, amin, len(r), status, errors or 'none'))


status = 'driver exception'
try:
    status = main()
except Exception as ex:
    status = 'driver exception %r' % ex
finally:
    sp.terminate()
    time.sleep(0.2)
    line = report(status)
    print(line)
    with open(OUT, 'w') as f:
        f.write(line + '\n')
    c.state(linuxcnc.STATE_ESTOP); c.wait_complete(2)
