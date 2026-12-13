#!/bin/sh
# usage: run_zbench_multi.sh <nsubs> <cdr|marshal|marshal_inbuf> <pose|image|cloud> <count> <rate> <port>
D=$(dirname "$0"); N=$1; shift
PIDS=""
for i in $(seq 1 $N); do "$D/zbench" sub "$1" "$2" "$3" "$4" "$5" > "/tmp/zb_msub_$5_$i.txt" 2>&1 & PIDS="$PIDS $!"; done
"$D/zbench" pub "$1" "$2" "$3" "$4" "$5" 2>&1
for p in $PIDS; do wait $p; done
for i in $(seq 1 $N); do cat "/tmp/zb_msub_$5_$i.txt"; done
