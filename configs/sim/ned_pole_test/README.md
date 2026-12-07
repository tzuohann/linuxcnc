# ned_pole_test

Two tests showing joint C jump near the pole of a leaning C axis on
LinuxCNC master c21c442a51 + PR #4954 (commits 1b1ea69ff9, 5687543344) +
the `ned_ac_kins` kinematics (commit "ned_ac_kins: A/C head kinematics with
measured C-axis tram" on this branch).

When the head's C axis leans (here 0.18 deg), the pose-to-joint map has a
pole on the C axis itself (joint A = 0, not at true vertical). Joint C is
undefined there, so a move that starts on the pole, or passes within about
0.06 deg of it, needs joint C to turn up to 180 deg in a few servo periods.

## Machine

Joints: J0 X, J1 Y, J2 Z, J3 X gantry twin, J4 A (head tilt about X),
J5 C (head spin about Z), J6 B (rotary table, unused).
`KINEMATICS = ned_ac_kins coordinates=XYZXACB`. Servo period 1 ms, mm, deg.
Head constants and C-axis lean: `ned_pole_test.hal`. Tool: T12, `tool.tbl`.
Joint limits: `ned_pole_test.ini` (joint C: 30 deg/s, 16 deg/s^2).

Pass: joint C stays within 30 deg/s at every 1 ms servo sample and no move
is refused or stopped.

## Build

Build dependencies as for any LinuxCNC run-in-place build.

    git clone --branch ned-pole-test https://github.com/tzuohann/linuxcnc
    cd linuxcnc/src
    ./autogen.sh
    ./configure --with-realtime=uspace --disable-check-runtime-deps --enable-build-documentation=no --disable-manpages
    make
    cd ..
    . scripts/rip-environment

## Run

    cd configs/sim/ned_pole_test
    ./run_tests.sh

`run_tests.sh` runs each test program in its own headless LinuxCNC session
(`measure.py` as the display, `measure.hal` adds a sampler on joint.4 and
joint.5 pos-cmd) and prints, per test, the peak joint C speed (largest
change in one servo period), the largest joint C change over 3 servo
periods, the closest joint A to 0, and any errors.

Interactive, with AXIS:

    linuxcnc ned_pole_test.ini

Home All, then open and run `test1_pole_start.ngc` or
`test2_pass_beside_pole.ngc`.

## Tests

`test1_pole_start.ngc`: start on the C axis.

    G90 G94 G64 P0.001 G17 G54 G69
    M6 T12
    G43 H12
    G53.7 G0 J0=-2000 J1=-900 J2=-250 J3=-2000 J4=0 J5=0
    G0 A0
    G0 C0
    M2

Measured: joint C turns 72.3 deg in 3 ms, peak 48232 deg/s.

`test2_pass_beside_pole.ngc`: pass 1 deg of C beside the pole.

    G90 G94 G64 P0.001 G17 G54 G69
    M6 T12
    G43 H12
    G53.7 G0 J0=-2000 J1=-900 J2=-250 J3=-2000 J4=-20 J5=-71.348037
    G0 A-20 C-71.348037
    G0 A20 C-71.348037
    M2

Measured: joint A passes 0.004 deg from 0, joint C peak 44604 deg/s.
