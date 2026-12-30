# The goal

Design a table-tennis controller for a **real robot**, and prove it by letting it control a robot in simulation
**without cheating**. Simulation is the test, not the destination. The demonstration we are working toward is two robot
arms that keep a rally going, each from its own cameras, in real time.

## What counts as cheating

Cheating means that the controller uses information taken directly from the simulated world. The test for everything it
receives is: **would a real robot have this, from its own sensors or from preparation before play?**

| The controller may use | The controller must not use |
|---|---|
| Its own cameras' pictures and the times they were taken | The ball's true position, velocity or spin |
| Its own joint sensors | The simulator's contacts, or anything about the opponent |
| Calibration of cameras and table from before play | Trial runs in the simulated world to choose a shot |
| Its own models of flight and contact | Scores or results of earlier shots |

The simulator may write down what really happened, to score a run afterwards. Here it goes to a file that the
controller's container cannot open.

## As few resources as possible

Use the least hardware and computation that still plays well enough. Every extra sensor needs evidence that the simpler
way falls short.

**Why two cameras.** The first design had one, but it could not be made accurate enough. In a
[simulated comparison](../archive/docs/reports/multiview-comparison-20261207.md), the ball was watched for 200 ms and its
place 200 ms later was predicted. Two cameras with 30 pictures per second were right within 10 cm in 199 of 200 cases.
One camera with 60 was right in 26. Both methods got the same number of pictures.

## Where the simulation is kinder than reality

These are not cheating, but a real robot will not have it so easy:

- The controller's numbers for the air come from the formula that the simulated air uses. Those for the table's bounce
  were [measured through the cameras](../archive/docs/demos/rally.md#camera-calibrated-table-bounce-2026-12-25).
- The cameras' places and lenses are known exactly, and their pictures are clean.
- The simulated joints reach any allowed speed at once. Whether the motors are strong enough was only checked on paper.
- The racket is a hard disc. Real rubber also stretches and springs back.
- With two arms, the simulation runs slower than real time on our computer.
