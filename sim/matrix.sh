#!/bin/sh
# args: seed nfr loss apw reset plain retry sessend depth ntids chipp
S=${1:-./sim}; fail=0
run() { $S "$@" >/tmp/r.txt 2>&1 || { fail=$((fail+1)); echo "ARGS: $*"; head -3 /tmp/r.txt; }; cat /tmp/r.txt | grep seed; }
for seed in 1 2 3 4 5; do
 run $seed 3000 10 64 0 0 10 0 2 1 5
 run $seed 3000 20 64 0 0 10 0 2 1 5
 run $seed 3000 30 64 0 0 10 0 2 1 5
 run $seed 3000 20 64 30 0 10 0 2 1 5
 run $seed 3000 20 64 0 300 10 0 2 1 5
 run $seed 3000 30 64 20 600 10 0 4 2 5
 run $seed 3000 20 32 0 0 10 0 2 1 5
 run $seed 3000 20 64 0 0 0 0 2 1 5
 run $seed 3000 20 64 10 200 10 1500 2 1 5
 run $seed 2000 50 64 10 300 10 0 2 2 10
 run $seed 3000 20 64 0 0 10 0 2 1 40
done
echo "failures: $fail"
