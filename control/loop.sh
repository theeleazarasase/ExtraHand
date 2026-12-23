#!/bin/zsh
# The live twin: sim beside the hand, correcting itself.
#   ./loop.sh                 V2 with a stand-in for the real hand        ./loop.sh v3 can        objects: ball cube can none
#   ./loop.sh v2 real         the real hand, on the USB board
cd "${0:a:h}"; H=${1:-v2}; O=${2:-ball}; N=$(( ${H#v} + 1 )); P="${0:a:h:h}/.venv/bin/python"; mkdir -p logs; S=""; W=$(date +%m%d_%H%M%S); [[ $# -gt 2 ]] && shift 2 || shift $#
cargo build -q -p hand-node -p hand-ui || exit 1
if [[ $O == real ]]; then C=config/$H.toml; L=auto; else
  C=config/sim_$H.toml; L=/tmp/extrahand-twin-$H; F=/tmp/hand-in-$$; mkfifo $F; $P sim/servo_sim.py --fingers $N --object $O --servo sim/standin_$H.json --link $L < $F & S=$!; exec 3> $F; rm $F; until [ -e $L ] || ! kill -0 $S 2>/dev/null; do sleep .1; done
fi
target/debug/hand-driver run --config $C --port $L --log logs/${O}_$W.csv & D=$!; sleep .5
if kill -0 $D 2>/dev/null; then $P sim/twin.py --config $C --save logs/twin_$W.json ${=ROUNDS:+--rounds $ROUNDS} & T=$!; target/debug/hand-ui --twin --hand $H "$@"; kill -INT $T; wait $T; kill -INT $D; wait $D; fi
[[ -n $S ]] && { echo quit >&3; wait $S; }
