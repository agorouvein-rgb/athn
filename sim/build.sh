#!/bin/sh
# build.sh <athn.c> <out> [--rc]: host simulation of the TX / A-MPDU code
# (--rc: with the real rate choice, for the 6b-8 rate runs).
# Needs illumos-gate's usr/src/uts (commit f71cb08e) in $ILLUMOS.
set -e
D=$(dirname "$0"); I=${ILLUMOS:-$HOME/illumos}/usr/src/uts; A=$(dirname "$1")
python3 -I $D/gen_sim.py "$1" $D/mock.c /tmp/simbuild.c $3
gcc -O1 -g -D_KERNEL $SIMFLAGS -nostdinc -I$A -I$A/inc -I$I/intel -I$I/x86 -I$I/common \
    -I$(gcc -print-file-name=include) -w -o "$2" /tmp/simbuild.c
