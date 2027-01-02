#!/bin/sh
# build.sh CONTRACTS OUT: the tests of tracks/ with g++ alone. FLAGS: more options (-static, -fsanitize=...); CXX: another compiler.
set -e
here=$(cd "$(dirname "$0")/../.." && pwd)
C="${CXX:-g++} -std=c++17 -O2 -Wall -Wextra $FLAGS -I$here -I$1/include"
mkdir -p "$2"; rm -f "$2"/*.o
for s in tracks/grouping tracks/person_error tracks/course tracks/tracker tracks/stereo ground/pose_history; do $C -c "$here/$s.cc" -o "$2/$(basename $s).o" & done; wait
for t in "$here"/tracks/test/*_test.cc "$here"/tracks/test/step_bench.cc; do $C "$t" "$2"/*.o -o "$2/$(basename "$t" .cc)" & done; wait
