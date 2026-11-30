# Line follower maze simulation

Three independent parts; only "real world" data crosses between them.

| Part | File | Talks to the others only via |
|------|------|------------------------------|
| Map | `generate_maps.py` -> `maps/*.json` | the JSON file |
| Bot | `bot.py` | 7 sensor booleans in, 2 wheel speeds out, `new_run()` start button, `led` |
| Tester | `tester.py` | loads a map, runs the bot at 3000 Hz, scores the match |
| Arduino | `../arduino/bot/bot_core.h` + `bot.ino` | the same bot in C++ for the Nano; `tester.py --bot c` runs it in here |

## Run

```
python3 generate_maps.py --preview      # rebuild maps/*.json (+ preview PNGs)
python3 tester.py --all                 # one full match (dry run + main run) on every map
python3 tester.py --map maps/05_maze_7x7.json --bot-debug   # one map, print the bot's own log
python3 tester.py --all --jitter --seed 3                    # random start offset (+-1.5 cm, +-4 deg)
python3 tester.py --all --bot c --bot-hz 1000                # the Arduino C++ core at the Nano's loop rate
```

`--bot c` compiles `core_shim.cpp` (which includes `../arduino/bot/bot_core.h`) into `libbotcore.so`
with g++ and drives it through `bot_c.py`.  Same maps, same physics, same score: the C++ port scores
2868.2 at 3000 Hz against 2868.3 for `bot.py`, and at the Nano's ~1000 Hz every grid map still
completes both runs on the shortest path.  The last rows of `results/scores.csv` are that 1000 Hz run.

`--yaw-gain 0.8` makes the simulated pivots turn only 80 % as much as the wheel speeds say (high friction), and
`--calibrate` runs the bot's own pivot calibration on a straight line first, as on the real bot.  `bot.py` is the
original reference brain; the Arduino core has since moved on (different speeds per run, braking curve, pivot
calibration), so use `--bot c` for anything that will be uploaded.

Outputs (no video, as requested):

* `results/<map>/dry_trail.png`, `main_trail.png` - path taken, coloured by speed, time stamps every 5 s
* `results/<map>/dry_log.csv`, `main_log.csv` - t, x, y, heading, speed, wheel commands, sensors at 30 Hz
* `results/scores.csv` - one line per match: times of both runs, checkpoints, shortest-path flag, score breakdown

## What the bot does

* **Start**: all sensors on white, drives forward, crosses the start bar, locks onto the stem.
* **Following**: weighted 7-sensor line error -> P + D on the wheel difference.  Speed depends on
  the error and on whether the current line is already known (then it brakes before the next junction).
* **Junctions**: an edge sensor lighting up = a side branch.  The bot drives 15 cm further so the
  axle (centre of rotation) sits on the junction, decides, then pivots on the spot until the centre
  sensor finds the chosen branch.  Dead end = all sensors white for 4 cm -> U-turn.
  Finish box = all 7 sensors black for 6 cm (a crossing line is only 3 cm) -> stop, LED on.
* **Memory**: dead-reckoned pose (commanded wheel speeds through a motor model, heading re-aligned by
  the line while centred).  Junctions become graph nodes (merged when within 16 cm of a known one),
  lines between them become edges with measured length.
* **Dry run**: depth-first exploration (straight, then left, then right), planned backtracking over
  the known graph to the nearest node with an unexplored exit.  Once the finish is known, exits that
  cannot possibly lie on a shorter route (known length to that node + Manhattan distance to the
  finish, with a 30 cm safety margin) are skipped.  When nothing useful is left it drives the best
  route to the finish and stops.  After 105 s it heads home regardless.
* **Main run**: same brain, pose reset by `new_run()`, drives the shortest known route (turns only
  break ties) at up to 1.5 m/s, braking before each known junction.

## Tunables

All at the top of `class Bot` in `bot.py` (speeds, gains, pivot phases, pruning).  The physics
constants (motor lag, friction, slip, sensor geometry) are at the top of `tester.py`.

## Arduino Nano

See `../arduino/README.md` (hardware follows `Basic_line_follower_code`).  The brain is `bot_core.h` (a 1:1 port of `bot.py`, no heap, 40 nodes /
52 edges in 1 KB of RAM) and `bot.ino` is only the hardware layer: sensors, motor PWM, button, LED,
map saved to EEPROM after the dry run.  Change the bot in `bot_core.h` and re-check it with
`tester.py --bot c` before uploading.

## Known limitation

`06_curves_fork` has forks at ~30 degrees.  The edge sensors only catch branches that leave at a
steep angle, so the bot's graph of that map is unreliable: the dry run completes but the main run
does not reliably take the shortest route.  Grid-style mazes (right-angle junctions) are solid.
