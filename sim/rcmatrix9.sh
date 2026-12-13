#!/bin/sh
# (6b-9) rcmatrix9.sh <simrc> <secs> [start_hi] [ping]: 5 seeds x scenarios x fade 1,2
# goodput, changes after 10 s (5 runs), most in a 5 s window, seconds to MCS13+,
# refused up-steps (intervals); FAIL lines on any failed check.
S=$1; T=${2:-40}; H=${3:-1}; PG=${4:-0}
for f in 1 2; do for sc in 35/20/5 60/30/5 20/20/20 90/70/10 10/5/2 40/37/30; do
  G=""; c=0; m=0; F=""; RF=0
  for seed in 1 2 3 4 5; do
    $S rc $seed $T $sc - - 1 1 $f 0 $H $PG > /tmp/rcm9.$$ 2>&1
    l=$(tail -1 /tmp/rcm9.$$); s=$(grep '^start' /tmp/rcm9.$$)
    echo "$l" | grep -q ' ok$' || echo "FAIL: $sc f$f seed $seed: $(grep -i fail /tmp/rcm9.$$ | head -2)"
    G="$G $(echo "$l" | sed 's/.*goodput \([0-9.]*\).*/\1/')"
    c=$((c + $(echo "$l" | sed 's/.*after 10 s \([0-9]*\),.*/\1/')))
    x=$(echo "$l" | sed 's/.*window then \([0-9]*\);.*/\1/'); [ "$x" -gt $m ] && m=$x
    F="$F $(echo "$s" | sed 's/.*MCS13+ //; s/ s$//')"
    r=$(echo "$s" | sed "s/.*refused-under-50% \([0-9]*\),.*/\1/"); RF=$((RF + ${r:-0}))
  done
  echo "fade $f loss $sc: goodput$G | late changes $c, most in 5 s $m | to MCS13+:$F | refused $RF"
done; done
rm -f /tmp/rcm9.$$
