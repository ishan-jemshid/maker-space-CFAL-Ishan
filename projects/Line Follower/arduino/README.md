# Arduino Nano build

`bot/bot.ino` + `bot/bot_core.h` is the maze bot.  It is the previous line follower
(`Simulation/Basic_line_follower_code`) converted: same TB6612FNG wiring, same analog sensors with the
spin calibration, same two buttons and LED, with the maze-solving brain from the simulation on top.

Open `bot/bot.ino` in the Arduino IDE (board *Arduino Nano*, processor *ATmega328P* or
*ATmega328P (Old Bootloader)* depending on the clone) and upload.  Only the built-in `EEPROM` library.

| Build | Flash | RAM used | RAM free |
|-------|-------|----------|----------|
| `DEBUG 1` (serial log, default) | 80 % | 1560 B | 488 B |
| `DEBUG 0` | 54 % | 1365 B | 683 B |
| `DEBUG 1` + `USE_ENCODERS 1` | 83 % | 1588 B | 460 B |

## Wiring (same as the old code)

| Function | Pin |
|----------|-----|
| IR sensors LSen_Edge, LSen_2, LSen_1, CentSen, RSen_1, RSen_2, RSen_Edge | A0 A1 A2 A3 A4 A5 A6 (analog) |
| TB6612FNG motor A = left wheel | AIN1 D4, AIN2 D3, PWMA D9 |
| TB6612FNG motor B = right wheel | BIN1 D6, BIN2 D7, PWMB D10 |
| TB6612FNG STBY | D5 (held HIGH) |
| CALIBRATE button | D11 to GND |
| START button | D12 to GND |
| LED | D13 |
| Encoders (optional, `USE_ENCODERS 1`) | left D2, right D8 |

Sensor geometry is fixed in `bot_core.h`: centre sensor 13.5 cm ahead of the axle, inner sensors at
1 and 2 cm, edge sensors at 3.8 cm, wheel track 15.5 cm.  Build the chassis to those numbers or
change `BOT_SENSOR_FWD`, `BOT_TRACK` and `LAT_CM`.

## Using it

| Action | What happens |
|--------|--------------|
| Power on | LED 1 blink = fresh brain (dry run next), 2 blinks = map restored from EEPROM (main run next). Fast flashing = no calibration stored yet |
| Hold START while powering on (2 s) | saved map erased |
| CALIBRATE (D11), axle over a straight line | 1 s later: ~3 s spin recording each sensor's white/black range, then ~20 s of half-turn timing at the four pivot speeds. Saved to EEPROM. Redo it when the surface, battery or tyres change |
| START (D12), bot before the T, all sensors on white | LED flickers 1 s, then the run starts |
| Bot stops, LED on | finished. After a dry run the map is saved, so switching off between rounds is fine |
| START again | main run on the shortest known route (pose reset, map kept) |
| START during a run | emergency stop |

**Calibration set-up.** Put the point midway between the two wheels over a straight line that is at least 30 cm long
on both sides.  The bot does not need to point along it.  The centre sensor, 13.5 cm ahead of the axle, sweeps a
circle and crosses the line twice per turn, exactly 180 degrees apart.  The bot times that and works out its real
turning rate for each pivot speed, so it knows how far it has really turned even with high friction.  The serial
monitor prints the four rates; a rate of 0 means no crossing was seen at that speed.

## Speeds

Set at the top of `bot.ino` (all in m/s, wheel surface speed):

| | Scouting (dry) run | Main run |
|---|---|---|
| Start, explore | 0.19, 0.45 | 0.50 |
| Known line, straights | 0.49 | 1.30, 1.50 |
| Near a junction, through a junction | 0.26, 0.225 | 0.70, 0.60 |
| Pivot, last 30 degrees of a pivot | 0.21, 0.0675 | 0.42, 0.135 |

Braking: on a known line the bot slows along a curve so that it reaches the approach speed just before the
junction.  `BOT_DECEL` (1.5 m/s^2) is the slowing it assumes it can achieve; lower it if the bot still arrives too
fast, and the braking starts earlier.  `PWM_MIN_PIVOT` is the PWM floor used when spinning on the spot.

With `DEBUG 1` the serial monitor (115200) shows, while waiting, the 7 normalised readings (0..1000,
`*` = seen as black) and during a run every state change, node and edge the brain creates plus a
status line twice a second.  Printing blocks the loop for a few ms, so use `DEBUG 0` for real runs.
State numbers: 0 START 1 FOLLOW 2 JUNC 3 TURN 4 LOST 5 END_STOP 6 STOPPED.

## Things to measure before trusting it

1. **Motor direction.**  START on plain white floor: the bot must drive straight forward.  A wheel
   running backwards: flip `L_REVERSED` / `R_REVERSED`.
2. **`WHEEL_V_MAX`** - wheel surface speed at PWM 255.  Every speed the brain asks for is turned into PWM through
   this number, and the distance estimate is built from the same speeds, so an error here scales the whole map.
3. **`PWM_MIN` and `PWM_MIN_PIVOT`** - the PWM at which a wheel just starts to turn, driving and spinning.
4. **Encoders** (`ENC_TICKS_PER_M`) are strongly recommended: the pivot calibration fixes the turn angle, but the
   distance travelled is still estimated from commanded speed, which is what places junctions on the map and
   decides where braking starts.

## Changing the brain

Edit `bot_core.h` only; it is shared with the simulator.  Re-check with

```
cd ../Simulation && python3 tester.py --all --bot c --bot-hz 1000
```

before uploading.  Tunables sit in one `#ifndef BOT_V_START` block near the top; speeds in m/s,
distances in m, gains in m/s per cm of line error.
