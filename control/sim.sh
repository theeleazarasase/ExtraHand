#!/bin/zsh
# Simulated hand, driver and screen together.   ./sim.sh          ./sim.sh v3 can        objects: ball cube can none
cd "${0:a:h}"; H=${1:-v2}; O=${2:-ball}; N=$(( ${H#v} + 1 )); L=/tmp/extrahand-$H; mkdir -p logs
cargo build -q -p hand-node -p hand-ui || exit 1
mkfifo /tmp/hand-in-$$; ../.venv/bin/python sim/servo_sim.py --fingers $N --object $O --link $L ${3:+--servo $3} < /tmp/hand-in-$$ & S=$!; exec 3> /tmp/hand-in-$$; rm /tmp/hand-in-$$; until [ -e $L ] || ! kill -0 $S; do sleep .1; done
target/debug/hand-driver run --config config/sim_$H.toml --port $L --log logs/sim_$(date +%m%d_%H%M%S).csv & D=$!
target/debug/hand-ui --hand $H; kill -INT $D; wait $D; echo quit >&3; wait $S
