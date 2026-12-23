# extraHand control

Rust, Zenoh and Slint. One driver talks to the servos, and everything else talks to the driver.

| Program | Job |
|---|---|
| `hand-driver` | 100 Hz loop, torque and heat limits, stop, grip sensing, log |
| `hand-task` | saved steps, single commands, the measuring motion |
| `hand-ui` | manual controls, or the live twin with `--twin` |
| `sim/servo_sim.py` | MuJoCo hand that answers like real STS3215 servos on a serial port |
| `sim/twin.py`, `sim/twin_scene.py` | the live twin: prediction, correction, rehearsal, picture |
| `sim/fit.py`, `sim/tune.py` | real to sim, then sim to real |

V2 and V3 differ only in their file in `config/`. The driver accepts connections from this computer only.

## Simulated hand

    ./sim.sh            # V2 with a ball. ./sim.sh v3 can, ./sim.sh v2 none
    ../.venv/bin/python tests/end_to_end.py

## The live twin

    ./loop.sh               # V2, with a stand-in playing the real hand. ./loop.sh v3 can, ./loop.sh v3 none
    ./loop.sh v2 real       # the built hand, on the USB board
    ../.venv/bin/python tests/twin_loop.py

Left is the sim, right is the hand, posed from its servo readings. A blue ghost on the left shows where the real fingers are when the two disagree.
**Run the loop** does four rounds, then turns the motors off:

1. The hand moves. The sim gets the same commands, never the measured angles, so the gap is a true prediction error.
2. The hand grips. The angle where the fingers stop tells the sim how wide the object is, assuming it is round.
3. The sim refits stiffness, drag, friction, inertia and delay for each finger, and keeps a change only if it also predicts moves it was not fitted to.
4. The corrected sim rehearses the grip on that object and picks the torque for the next round: 1.5 times the lowest that holds, never above `torque_nm`. If the object slips, it assumes more weight.

Stop, Space and Esc go straight to the driver. Closing the window also ends the loop. Corrections are saved in `logs/twin_*.json`, and `twin.py --servo` starts from one.
The free moves stay between -18 and -6 degrees, clear of objects up to about 60 mm wide. The stand-in's numbers are in `sim/standin_v2.json`; the twin never reads them.
A real hand has play, flex and pad squeeze that this servo model does not, so expect the error to settle well above the 0.04 degrees seen with the stand-in.

## Building the real hand

The binaries are in `target/debug` after `cargo build`.

1. Before assembly, with one servo connected at a time: `hand-driver set-id --to 2`, then `hand-driver center --id 2`, then fit the horn. New servos have id 1.
2. Assembled, motors off: `hand-driver calibrate`. It asks for each finger straight, then half closed.
3. `hand-driver run --log logs/first.csv`, then `hand-ui`. Start with a low grip torque and keep fingers clear.
4. Grip with nothing in the hand, read the finger angles, and put them in `empty_deg`. Simulated: 13.1 for V2, 14.1 for V3.

`kill -9` or a pulled USB cable skips the motors-off step. The servos then keep their last goal at the torque limit until power is cut.

## Sim to real to sim to real

`./loop.sh v2 real` does it live. By hand, from logs:

1. Sim: get the task working with `./sim.sh`.
2. Real: `hand-driver run --log logs/measure.csv` with `hand-task measure`, empty hand. Restart with `--log logs/check.csv` and run `tasks/check_moves_v2.toml`.
3. Real to sim: `sim/fit.py logs/measure.csv --check logs/check.csv --out sim/servo_v2.json`. The check log is motion the fit never saw.
4. Sim to real: `sim/tune.py --servo sim/servo_v2.json` picks the grip torque. Practice with `./sim.sh v2 ball sim/servo_v2.json`, then run on the hand and repeat from step 2.

Motion cannot reveal absolute torque. Press a fingertip on a kitchen scale and correct `stall_nm` in the config and `STALL` in `sim/servo_model.py`.
The servo's torque limit caps motor voltage, so it also caps speed: about 60 deg/s at 0.44 N m.

## Not measured yet

`stall_nm`, friction, delay, `empty_deg`, pad friction. All are simulated or seller's figures until the hand is built.
