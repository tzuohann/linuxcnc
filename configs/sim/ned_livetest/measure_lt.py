#!/usr/bin/env python3
"""ned_livetest headless display (started by run_tests.sh as [DISPLAY]DISPLAY).

Homes in place, runs the program named by LT_PROG once, and records
joint.4.pos-cmd (A) and joint.5.pos-cmd (C) every servo period through
halsampler (measure.hal). Writes one result line to LT_OUT:
  run time (AUTO_RUN to idle), end joints A and C, joint A/C range,
  peak joint A and C speed (largest change in one servo period / period),
  errors reported by LinuxCNC (a refusal or a stop shows up here).
"""
import linuxcnc
import os
import subprocess
import sys
import threading
import time

NGC = os.path.abspath(os.environ['LT_PROG'])
OUT = os.environ['LT_OUT']
INI = sys.argv[sys.argv.index('-ini') + 1]
PERIOD = float(linuxcnc.ini(INI).find('EMCMOT', 'SERVO_PERIOD')) * 1e-9
TIMEOUT = float(os.environ.get('LT_TIMEOUT', '300'))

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
        time.sleep(0.01)
    return False


run_s = None


def main():
    global run_s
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
    t0 = time.time()
    c.auto(linuxcnc.AUTO_RUN, 0)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, 5)
    if not wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos, TIMEOUT):
        errors.append('measure_lt.py: not finished in %g s -- aborted (crawl)' % TIMEOUT)
        c.abort(); c.wait_complete(5)
    run_s = time.time() - t0
    time.sleep(1.0)
    drain()
    s.poll()
    return 'end joints A %.4f C %.4f' % (s.joint[4]['output'], s.joint[5]['output'])


def report(status):
    r = list(rows)
    name = os.path.splitext(os.path.basename(NGC))[0]
    head = '%s: %s  run %s s' % (name, 'STOPPED/REFUSED' if errors else 'DONE',
                                 '?' if run_s is None else '%.1f' % run_s)
    if len(r) < 4:
        return '%s  %d samples only  %s  errors %s' % (head, len(r), status, errors or 'none')
    A = [x[0] for x in r]
    C = [x[1] for x in r]
    va = max(abs(A[i + 1] - A[i]) for i in range(len(A) - 1)) / PERIOD
    vc = max(abs(C[i + 1] - C[i]) for i in range(len(C) - 1)) / PERIOD
    return ('%s  %s  joint A %.4f..%.4f  joint C %.4f..%.4f  peak joint A %.1f deg/s  peak joint C %.1f deg/s  '
            'errors %s' % (head, status, min(A), max(A), min(C), max(C), va, vc, errors or 'none'))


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
