#!/bin/sh
# usage: run_zbench.sh <cdr|marshal|marshal_inbuf> <pose|image|cloud> <count> <rate> <port> [noshm]
D=$(dirname "$0")
"$D/zbench" sub "$1" "$2" "$3" "$4" "$5" $6 > "/tmp/zb_sub_$5.txt" 2>&1 &
SUB=$!
"$D/zbench" pub "$1" "$2" "$3" "$4" "$5" $6 2>&1
wait $SUB
cat "/tmp/zb_sub_$5.txt"
