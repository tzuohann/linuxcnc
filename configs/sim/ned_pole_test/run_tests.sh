#!/bin/bash
# ned_pole_test: run test1_pole_start.ngc and test2_pass_beside_pole.ngc
# headless, one LinuxCNC session each, and print joint C speed per test.
# Exit 0 when both tests produced a result (PASS or FAIL), 1 otherwise.
# Needs the build environment: . scripts/rip-environment
set -u
here=$(cd "$(dirname "$0")" && pwd)
command -v linuxcnc >/dev/null || { echo "run_tests.sh: linuxcnc not on PATH (. scripts/rip-environment first)"; exit 2; }
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cp "$here/ned_pole_test.hal" "$here/measure.hal" "$here/tool.tbl" "$tmp/"
sed -e "s|^DISPLAY = axis\$|DISPLAY = $here/measure.py|" \
    -e "s|^HALFILE = ned_pole_test.hal\$|HALFILE = ned_pole_test.hal\nHALFILE = measure.hal|" \
    "$here/ned_pole_test.ini" > "$tmp/headless.ini"
rc=0
for t in test1_pole_start test2_pass_beside_pole; do
    POLE_TEST="$here/$t.ngc" POLE_OUT="$tmp/$t.txt" linuxcnc "$tmp/headless.ini" > "$tmp/$t.log" 2>&1
    if [ -s "$tmp/$t.txt" ]; then
        cat "$tmp/$t.txt"
    else
        echo "$t: no result; last lines of the LinuxCNC output:"
        tail -n 30 "$tmp/$t.log"
        rc=1
    fi
done
exit $rc
