#!/bin/sh
# Host tests (g++ only, no hardware). Usage: test/run.sh
set -e
cd "$(dirname "$0")"
B=$(mktemp -d); trap 'rm -rf "$B"' EXIT
g++ -std=c++17 -O2 -Wall -pthread test_filter.cpp -o "$B/filter" & p1=$!
g++ -std=c++17 -O2 -Wall -Istub -I.. test_sketch.cpp -o "$B/sketch" & p2=$!
wait $p1; wait $p2
"$B/filter" > "$B/filter.txt" & p1=$!
"$B/sketch" > "$B/sketch.txt" & p2=$!
rc=0
wait $p1 || rc=1
wait $p2 || rc=1
cat "$B/filter.txt" "$B/sketch.txt"
exit $rc
