# extraHand

A three-finger robot hand with three motors, built from identical finger cartridges. Each cartridge slides in and out like a drawer with one 2 mm hex key.

![The real V2 hand next to its control screen](media/extraHand_V2_real_and_twin.gif)

*Left: the real hand. Right: my control screen at the same moment. Blue shows where the simulation and the real hand disagree.*

**Watch:** [the film on YouTube](https://youtu.be/Z970SfH8kLs) · [the clip above as video](media/extraHand_V2_real_and_twin.mp4)

**Status:** V2 is built and grips a ball. V3 and V4T are designed and simulated.

## The question

How much of a hand's skill really has to come from its motors?

I am working toward it with one hard task: keep an object turning with the palm facing down. Three hands built from the same finger cartridge lead up to it:

1. **V2**, three motors, tests the basic grip.
2. **V3**, four motors, measures how much stronger the grip gets.
3. **V4T**, five motors, is the one meant to turn the object. So far it does that only in simulation.

## First tests on the real V2

December 27, 2026, one ball, three motors:

| Test | Hold time | Held |
|---|---|---|
| Palm up | 3 s | 20 of 20 |
| Palm down | 10 s | 8 of 10 |

In the two palm-down misses the fingers closed without catching the ball. In the other eight the ball stayed in for the full 10 seconds.

V2 cannot turn the ball yet, and it has no sense of touch. Everything below comes from simulation.

## Picking and placing, in simulation

![V2 and V3 picking and placing a can, a cube and a ball in MuJoCo](media/extrahand_V2_V3_pick_and_place.gif)

V2 and V3 each placed a can, a cube and a ball 5 times out of 5, in all four friction and weight settings tried. An ideal stage moves the hand; there is no arm in this simulation. [Full video](media/extraHand_V2_V3_pick_and_place.mp4).

## A simulation that corrects itself

![The live twin: the sim corrects itself from the hand's feedback](media/extrahand_live_twin.gif)

The hand moves, the simulation predicts it, and the simulation then adjusts itself where the two disagree. The control software is written in Rust, and the same driver is written for both the simulated hand and the real one.

In the run above, a simulated stand-in plays the real hand: prediction error fell from 2.57 to 0.05 degrees in three rounds. A real hand has play and flex that the model lacks, so expect its error to settle higher.

## The earlier study: how few motors can turn an object?

The project began in simulation, with three fingers that could run on six, four, three or one motor.

| Six motors | Three motors |
|---|---|
| ![Six-motor hand turning a sphere palm down in MuJoCo](media/extrahand_A6_gait.gif) | ![Three-motor linkage hand turning a sphere palm down in MuJoCo](media/extrahand_L3S_gait.gif) |
| 0.59 rad/s | 0.41 rad/s |

Both are simulated, turning a 54 mm sphere with assumed pad friction. Hardware tests will decide whether it holds up. What I learned here, linkage fingers and removable motors, led to the hands above.

## Code and design files

They are not public yet. If you would like to talk about the project, find me at [theeleazarasase.github.io](https://theeleazarasase.github.io).

Copyright 2026 Eleazar Asase. All rights reserved.
