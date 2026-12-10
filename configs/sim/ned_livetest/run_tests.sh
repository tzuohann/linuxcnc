#!/bin/bash
# ned_livetest: run each ngc/*.ngc (or those matching $1, e.g. T6 or T7_06) headless,
# one LinuxCNC session per file, and print one result line per file.
# Needs the build environment: . scripts/rip-environment
set -u
here=$(cd "$(dirname "$0")" && pwd)
pat=${1:-}
command -v linuxcnc >/dev/null || { echo "run_tests.sh: linuxcnc not on PATH (. scripts/rip-environment first)"; exit 2; }
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cp "$here/ned_livetest.hal" "$here/measure.hal" "$here/tool.tbl" "$tmp/"
sed -e "s|^DISPLAY = axis\$|DISPLAY = $here/measure_lt.py|" \
    -e "s|^HALFILE = ned_livetest.hal\$|HALFILE = ned_livetest.hal\nHALFILE = measure.hal|" \
    "$here/ned_livetest.ini" > "$tmp/headless.ini"
rc=0
for f in "$here"/ngc/*${pat}*.ngc; do
    t=$(basename "$f" .ngc)
    LT_PROG="$f" LT_OUT="$tmp/$t.txt" linuxcnc "$tmp/headless.ini" > "$tmp/$t.log" 2>&1
    if [ -s "$tmp/$t.txt" ]; then
        cat "$tmp/$t.txt"
    else
        echo "$t: no result; last lines of the LinuxCNC output:"
        tail -n 20 "$tmp/$t.log"
        rc=1
    fi
done
exit $rc
