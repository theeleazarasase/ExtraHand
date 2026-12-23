#!/bin/zsh
# every V4T fit check, in parallel. Build first: v4t.py
cd "$(dirname "$0")"; P=$HOME/miniforge3/envs/cadquery/bin/python; L=$(mktemp -d)
for m in frame build carts swing pull podoff unit wires; do $P v4t_asm.py $m > $L/$m 2>&1 & done; wait; cat $L/*
