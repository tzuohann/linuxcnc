# ned_livetest

The PR #4954 comparison cases (safe group T6, joint-limit group T7) as a headless
sim, one LinuxCNC session per file. Same machine model as `ned_pole_test`
(ned swivel head, C axis leaning 0.1835 deg, loopback joints, 1 ms servo),
tool T14 (79.519737 mm).

The same folder exists on two branches; only `ned_livetest.ini` and
`ned_livetest.hal` differ:

| Branch | Lean applied in | Config difference |
|---|---|---|
| `ned-livetest-canon-layer` | canon, before planning | `[TRAM]` in the ini, no tram pins in the hal |
| `ned-livetest-kins-pole` | the kins (`tram-fade 0`) | tram pins in the hal, no `[TRAM]` |

## Build and run

    git clone --branch ned-livetest-canon-layer https://github.com/tzuohann/linuxcnc   # or ned-livetest-kins-pole
    cd linuxcnc/src
    ./autogen.sh
    ./configure --with-realtime=uspace --disable-check-runtime-deps --enable-build-documentation=no --disable-manpages
    make
    cd ..
    . scripts/rip-environment
    cd configs/sim/ned_livetest
    ./run_tests.sh          # all 31 files
    ./run_tests.sh T6_04    # one file

## Files

- `ngc/T6_*.ngc`: safe group, 9 moves. Each puts the head at its start with `G53.7` (joints), then runs the move.
- `ngc/T7_*.ngc`: joint-limit group, 22 cases. Each file is the start pose, then the case; every case aims a hair past joint limit A +-115 or C +-315.
- `measure_lt.py`: homes in place, runs one file, writes one line: DONE or STOPPED/REFUSED, run time, end joints, joint A/C range, peak joint A/C speed, LinuxCNC errors. A run longer than 300 s (`LT_TIMEOUT`) is aborted and reported as a crawl.

All joint numbers are joint degrees; A/C words in the programs are DRO degrees.
