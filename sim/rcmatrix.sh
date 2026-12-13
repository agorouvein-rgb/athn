#!/bin/sh
# (6b-8) 5 seeds x 5 loss scenarios x fade 1/2 x athn_rc_ampdu 1/0
# rcmatrix.sh <simrc> <secs>: goodput / late changes summary, 5 seeds x scenarios x fade 1,2 x rc_ampdu 1,0
S=$1; T=${2:-40}
for f in 1 2; do for sc in 35/20/5 60/30/5 20/20/20 90/70/10 10/5/2; do for a in 1 0; do
  g=0; c=0; m=0
  for seed in 1 2 3 4 5; do
    l=$($S rc $seed $T $sc - - $a 1 $f | tail -1)
    echo "$l" | grep -q ' ok$' || echo "FAIL: $l"
    g=$(echo "$l" | sed 's/.*goodput \([0-9.]*\).*/\1/'); G="$G $g"
    c=$((c + $(echo "$l" | sed 's/.*after 10 s \([0-9]*\),.*/\1/')))
    x=$(echo "$l" | sed 's/.*window then \([0-9]*\);.*/\1/'); [ $x -gt $m ] && m=$x
  done
  echo "fade $f loss $sc rc_ampdu $a: goodput$G | changes after 10 s (5 runs) $c, most in 5 s $m"; G=""
done; done; done
