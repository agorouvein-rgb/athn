#!/bin/sh
S=${1:-./sim}; N=${2:-200}; fail=0; i=0
while [ $i -lt $N ]; do
  i=$((i+1)); seed=$((i*7919 % 100000))
  loss=$(( (i*37) % 45 + 5 )); apw=64; [ $((i%7)) = 0 ] && apw=32
  reset=$(( (i*13) % 4 * 10 )); plain=$(( (i*17) % 4 * 200 ))
  retry=10; [ $((i%5)) = 0 ] && retry=3; [ $((i%11)) = 0 ] && retry=0
  sess=0; [ $((i%9)) = 0 ] && sess=700
  depth=$(( i % 3 + 1 )); [ $depth = 3 ] && depth=4
  nt=$(( i % 2 + 1 )); chip=$(( (i*29) % 40 + 3 ))
  out=$($S $seed 1500 $loss $apw $reset $plain $retry $sess $depth $nt $chip 2>&1) || { fail=$((fail+1)); echo "ARGS $seed 1500 $loss $apw $reset $plain $retry $sess $depth $nt $chip"; echo "$out" | head -3; }
  echo "$out" | grep -q 'clones [1-9]' && clones=$((clones+1))
  echo "$out" | grep -q 'held [1-9]' && held=$((held+1))
  echo "$out" | grep -q 'before [1-9]' && before=$((before+1))
done
echo "runs $N failures $fail; runs with clones ${clones:-0}, BARs held ${held:-0}, acked-before ${before:-0}"
