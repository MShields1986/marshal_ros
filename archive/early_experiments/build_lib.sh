#!/bin/sh
# usage: build_lib.sh <src_dir> <out_dir> <cflags...>   -> <out_dir>/libmarshal.a
SRC=$1; OUT=$2; shift 2
mkdir -p "$OUT/o"; rm -f "$OUT"/o/*.o "$OUT/libmarshal.a"
for b in $(sed 's#.*/##; s#\.o$##' /home/matthew/Desktop/the_marshal/build/objs.txt); do
  gcc -c -w "$@" -I"$SRC" "$SRC/$b.c" -o "$OUT/o/$b.o" || { echo "FAIL $b"; exit 1; }
done
ar rcs "$OUT/libmarshal.a" "$OUT"/o/*.o && echo "built $OUT/libmarshal.a"
