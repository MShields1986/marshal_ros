#!/bin/sh
# usage: build.sh <debug|release> <test.c> <out>
L=/home/matthew/Desktop/the_marshal/build/$1
F="-O2"; [ "$1" = debug ] && F="-O0 -g -DDEBUG -fsanitize=address,undefined"
gcc $F -w -I/home/matthew/Desktop/the_marshal/marshal_patched "$2" "$L/libmarshal.a" -lm -lrt -o "$3"
