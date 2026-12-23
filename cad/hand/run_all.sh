#!/bin/zsh
# all fit checks for both hands (parts must be built first: build.py <names>)
cd "$(dirname "$0")"; P=$HOME/miniforge3/envs/cadquery/bin/python; L=$(mktemp -d)
r(){ $P check.py $@ > "$L/${1}_$2" 2>&1; }
(r body 3; r body 4; r jam 3) & (r near 3; r near 4; r dock) & (r podoff 3; r podoff 4; r jam 4) & (r pull 3; r pull 4; r wires 3) & (r stroke; r fit; r wires 4) & wait
cat $L/*
