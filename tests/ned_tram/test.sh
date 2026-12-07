#!/bin/bash
# Build and run the ned_tram.h unit tests (no LinuxCNC run).
#   test.sh           the suite
#   test.sh plant     the suite against planted faults; every plant must FAIL
# BASELINE_SO names the ned_ac_kins.so of the validated build (fork commit
# 8da7a9ee87); with it the kins is compared to that build bit for bit, without
# it that set is skipped and the output says so.
set -u
here=$(cd "$(dirname "$0")" && pwd)
top=$(cd "$here/../.." && pwd)                 # the RIP tree (src/..)
new=$top/rtlib/ned_ac_kins.so
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
base=
if [ -n "${BASELINE_SO:-}" ] && [ -r "$BASELINE_SO" ]; then
    cp "$BASELINE_SO" "$out/baseline.so"
    base=$out/baseline.so
fi
build() {  # $1 = include dir holding ned_tram.h, $2 = binary
    gcc -std=gnu99 -O2 -Wall -Wextra -Wno-unused-parameter -DULAPI \
        -I"$1" -I"$top/include" -I"$top/src" \
        "$here/test_ned_tram.c" -o "$2" -ldl -lm
}
if [ "${1:-}" != plant ]; then
    build "$top/include" "$out/t" || exit 2
    "$out/t" "$new" $base
    exit $?
fi
fails=0
plant() {  # $1 = name, $2 = sed expression on ned_tram.h, $3 = env
    mkdir -p "$out/$1"
    sed "$2" "$top/include/ned_tram.h" > "$out/$1/ned_tram.h"
    if cmp -s "$out/$1/ned_tram.h" "$top/include/ned_tram.h" && [ -z "$3" ]; then
        echo "plant $1: the sed changed nothing -> plant NOT APPLIED"; fails=$((fails+1)); return
    fi
    build "$out/$1" "$out/$1/t" || { echo "plant $1: build failed"; fails=$((fails+1)); return; }
    if env $3 "$out/$1/t" "$new" $base > "$out/$1/log" 2>&1; then
        echo "plant $1: suite PASSED -> the harness did not bite"; fails=$((fails+1))
    else
        echo "plant $1: suite failed as it must ($(grep -c '^FAIL' "$out/$1/log") failure lines shown;" \
             "$(grep 'failed [1-9]' "$out/$1/log" | wc -l) sets failed)"
        grep '^FAIL' "$out/$1/log" | head -2 | cut -c1-160 | sed 's/^/    /'
    fi
}
if [ -n "$base" ]; then
    plant kins_ulp  's/^$//' PLANT_K=1                                 # the kins' pivot one ulp off
else
    echo "plant kins_ulp: SKIPPED, no baseline module given (BASELINE_SO)"
fi
plant inv_x     's/p->x = p->x + u.x;/p->x = p->x + u.x + 1e-7;/' ""
plant cost      's/if (best < 0.0 || cost < best) { best = cost; \*a_cmd/if (best < 0.0 || cost > best) { best = cost; *a_cmd/' ""
plant unchanged 's/if (!(dro->a == seed->a_dro \&\& dro->c == seed->c_dro)) {/if (1) {/' ""
plant keep_c    's/if (ph <= NED_TRAM_POLE_J \&\& ned_tram_leans(t)) { cc = seed_c_cmd; }/;/' ""
plant ident     's/if (!ned_tram_active(t)) { \*dro = \*cmd;/if (0) { *dro = *cmd;/' ""
plant form      's/double cc = i ? c + 180.0 : c, cost;/double cc = c, cost;/' ""
plant real_tip  's/tip->x = j.x + r.x;/tip->x = j.x + r.x + 1e-7;/' ""
plant relength  's/cmd->x += un.x - uo.x;/cmd->x += un.x + uo.x;/' ""
plant frame     's/ned_tram_turn(t, NED_TRAM_T, \&rot->z);/ned_tram_turn(t, NED_TRAM_T_INV, \&rot->z);/' ""
echo "plants not biting: $fails"
exit $fails
