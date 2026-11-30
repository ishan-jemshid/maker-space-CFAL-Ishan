/*
 * bot.ino  --  maze solving line follower for Arduino Nano (ATmega328P)
 *
 * Hardware layer around bot_core.h (the brain, a 1:1 port of Simulation/bot.py
 * that is verified with  python3 tester.py --all --bot c --bot-hz 1000).
 * Wiring, sensor calibration and motor driver follow the previous line follower
 * code (Simulation/Basic_line_follower_code): TB6612FNG, 7 analog IR sensors on
 * A0..A6, two push buttons, LED on D13.
 *
 * Buttons
 *   D11  CALIBRATE  put the axle (between the wheels) over a straight line, 30 cm or more.
 *                   The bot spins on the spot: first ~3 s to record each sensor's white/black range,
 *                   then ~20 s timing half turns at its four pivot speeds.  All saved to EEPROM.
 *   D12  START      1 s later the run starts.  First press after power-on with no
 *                   saved map = DRY RUN (explore); with a saved map = MAIN RUN.
 *                   Pressing during a run = emergency stop.
 *   hold D12 while powering on (2 s) = forget the saved map
 *
 * LED (D13)
 *   at power-on: 1 blink = fresh brain, 2 blinks = map restored, fast flashing = not calibrated yet
 *   flickers during the 1 s countdown, steady ON when the bot has finished
 *
 * Wiring
 *   IR sensors  A0 A1 A2 A3 A4 A5 A6 = LSen_Edge LSen_2 LSen_1 CentSen RSen_1 RSen_2 RSen_Edge
 *   TB6612FNG   motor A = LEFT  : AIN1 D4, AIN2 D3, PWMA D9
 *               motor B = RIGHT : BIN1 D6, BIN2 D7, PWMB D10
 *               STBY D5 (driven HIGH; harmless if the board has the enable jumper)
 *   encoders    optional, USE_ENCODERS 1: left D2, right D8 (single channel)
 */
#include <EEPROM.h>

// ------------------------------------------------------------------ build options
#define DEBUG 1                  // 1: state changes + status line on Serial 115200 (costs ~8 KB flash, 200 B RAM).
                                 // Serial printing blocks the loop for a few ms: set 0 for real runs
#define BOT_DEBUG DEBUG
#define BOT_MAX_NODES 40         // RAM: 13 B per node, 5 B per edge (+6 B per node of scratch; EEPROM holds 1 KB)
#define BOT_MAX_EDGES 52

// ------------------------------------------------------------------ hardware
const uint8_t PIN_SENS[7] = {A0, A1, A2, A3, A4, A5, A6};
#define IS_BLACK_LINE 1          // 1: black line on white, 0: white line on black

#define AIN1 4                   // TB6612FNG, motor A = left wheel
#define AIN2 3
#define PWMA 9
#define BIN1 6                   // motor B = right wheel
#define BIN2 7
#define PWMB 10
#define STBY 5
#define L_REVERSED 0             // 1 if the left wheel runs backwards when it should go forward
#define R_REVERSED 0

#define PIN_LED 13
#define PIN_BTN_CAL 11
#define PIN_BTN_START 12

#define WHEEL_V_MAX 1.5f         // m/s the wheel does at PWM 255 on a fresh battery  -- MEASURE THIS
#define PWM_MIN 30               // PWM below which the motor does not turn at all     -- MEASURE THIS
#define PWM_MIN_PIVOT 60         // same, but when spinning on the spot (both wheels pushing against the floor).
                                 // Raise it if the bot stalls or turns unevenly in pivots; the calibration measures the real rate

#define USE_ENCODERS 0           // 1: dead reckon from wheel encoders instead of the commanded speeds
#define PIN_ENC_L 2              // INT0
#define PIN_ENC_R 8              // PCINT0
#define ENC_TICKS_PER_M 1000.0f  // encoder edges (both edges counted) per metre of wheel travel -- MEASURE THIS

#define CAL_SPIN_PWM 70          // wheel PWM while spinning to record the sensor white/black range
#define CAL_TIME_MS 3000

// ------------------------------------------------------------------ brain tunables
// These override the defaults in bot_core.h (defining BOT_V_START skips that whole block, so every value is
// listed here).  All speeds are wheel surface speeds in m/s.
//   BOT_V_*   scouting (dry) run: 75 % of the earlier slow setting, so pivots and branches are seen reliably
//   BOT_MV_*  main run: straights at the original full speed, pivots about twice the scouting pivots
// ---- scouting (dry) run speeds, m/s.  Slow, so that pivots and branches are seen reliably.
#define BOT_V_START         0.19f   // m/s accelerating from the start, all sensors on white
#define BOT_V_EXPLORE       0.45f   // m/s on unknown lines
#define BOT_V_KNOWN         0.49f   // m/s on already-measured lines (backtracking)
#define BOT_V_FAST          0.49f   // (main run only, see BOT_MV_FAST)
#define BOT_V_APPROACH      0.26f   // m/s when a known junction is near
#define BOT_V_JUNC          0.225f  // m/s passing a junction before a pivot
#define BOT_V_JUNC_STRAIGHT 0.30f   // m/s passing straight through a known junction
#define BOT_V_TURN          0.21f   // wheel speed while pivoting (fast phase)
#define BOT_V_TURN_SLOW     0.0675f // wheel speed for the last degrees onto the line
#define BOT_V_LOST          0.11f
#define BOT_V_FINISH        0.11f
// ---- main run speeds, m/s.  Straights at the original full speed, pivots about twice the scouting pivots.
#define BOT_MV_START        0.50f
#define BOT_MV_EXPLORE      0.45f   // only if the main run has to explore after all
#define BOT_MV_KNOWN        1.30f
#define BOT_MV_FAST         1.50f   // straights on the known route
#define BOT_MV_APPROACH     0.70f
#define BOT_MV_JUNC         0.60f
#define BOT_MV_JUNC_STRAIGHT 0.90f
#define BOT_MV_TURN         0.42f
#define BOT_MV_TURN_SLOW    0.135f
#define BOT_MV_LOST         0.30f
#define BOT_MV_FINISH       0.30f
// ---- braking and pivots
#define BOT_DECEL           1.5f    // m/s^2 the bot can really slow down by; braking starts v^2/(2*DECEL) before a junction
#define BOT_BRAKE_MARGIN    0.05f   // m kept in hand before the junction
#define BOT_TURN_SLOW_ANGLE 30.0f   // deg left to go when we slow the pivot
#define BOT_TURN_WINDOW     40.0f   // deg, accept the line this close to the target heading
#define BOT_DEADEND_ACCEPT  100.0f  // deg, a U-turn at a dead end takes the first line seen after this much rotation
#define BOT_CAL_TIMEOUT     14.0f   // s allowed per pivot-calibration spin
// ---- everything else
#define BOT_YAW_SLEW        80.0f   // rad/s^2, how fast the yaw rate can change
#define BOT_HEADING_TAU     0.4f    // s, straight lines pull the heading estimate back
#define BOT_EXPECT_R        0.35f   // m, match radius for the node expected at the end of a known edge
#define BOT_ACCEL_UP        3.0f    // m/s^2 ramp of the commanded speed
#define BOT_KP              0.10f   // m/s wheel difference per cm of line error
#define BOT_KD              0.0025f // m/s per cm/s
#define BOT_JUNC_ADVANCE    0.150f  // m from first edge hit until the axle sits on the junction
#define BOT_JUNC_COMP       0.5f    // fraction of the predicted stopping distance taken off
#define BOT_END_LEN         0.06f   // m of "all seven black" => finish box
#define BOT_LOST_LEN        0.04f   // m of "nothing" => dead end
#define BOT_MATCH_R         0.16f   // m, same node if within this distance
#define BOT_DRY_BUDGET      105.0f  // s, stop exploring and head home after this
#define BOT_PRUNE           1       // skip exits that cannot be on a shorter route
#define BOT_PRUNE_MARGIN_MM 300     // mm of safety on that bound
#include "bot_core.h"

// ------------------------------------------------------------------ EEPROM layout
struct CalData { uint16_t magic; int16_t minV[7], maxV[7]; float rate[4]; };   // rate: measured pivot deg/s
struct MapHeader { uint16_t magic; uint8_t nNodes, nEdges, startNode, endNode; };
#define CAL_MAGIC 0xCA1C
#define MAP_MAGIC 0x4C46
#define EE_CAL 0
#define EE_HDR (EE_CAL + sizeof(CalData))
#define EE_NODES (EE_HDR + sizeof(MapHeader))
#define EE_EDGES (EE_NODES + BOT_MAX_NODES * sizeof(BotNode))
static_assert(EE_EDGES + BOT_MAX_EDGES * sizeof(BotEdge) <= 1024, "graph does not fit in the Nano's 1 KB EEPROM");

// ------------------------------------------------------------------ state
BotCore bot;
CalData cal;
bool calibrated = false, haveMap = false;
enum Mode : uint8_t { WAIT, COUNTDOWN, RUN };
Mode mode = WAIT;
unsigned long tLoop = 0, tMode = 0, tStatus = 0;
float cmdL = 0, cmdR = 0;

#if USE_ENCODERS
volatile long encL = 0, encR = 0;
long encLPrev = 0, encRPrev = 0;
float vlMeas = 0, vrMeas = 0;
void isrL() { encL++; }
ISR(PCINT0_vect) { encR++; }
#endif

// ------------------------------------------------------------------ debug
#if DEBUG
void logLine(const char *s) {
  Serial.print(bot.t, 2);
  Serial.print(F("s  "));
  Serial.println(s);
}
#endif

// ------------------------------------------------------------------ sensors
// reading normalised to 0..1000 with the calibration, > 500 = on the line
int sensorNorm(uint8_t i) {
  long v = analogRead(PIN_SENS[i]);
  long lo = cal.minV[i], hi = cal.maxV[i];
  if (hi - lo < 20) return 0;                 // sensor never saw both colours
  v = (v - lo) * 1000 / (hi - lo);
  if (v < 0) v = 0;
  if (v > 1000) v = 1000;
  return IS_BLACK_LINE ? (int)v : (int)(1000 - v);
}

void readSensors(bool *on) {
  for (uint8_t i = 0; i < 7; i++) on[i] = sensorNorm(i) > 500;
}

// ------------------------------------------------------------------ motors (TB6612FNG)
void motorRun(uint8_t in1, uint8_t in2, uint8_t pwmPin, int pwm) {   // pwm -255..255, 0 = short brake
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  if (pwm > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    analogWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -pwm);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

int speedToPwm(float v) {                       // m/s -> signed PWM through the measured wheel speed
  float mag = fabsf(v);
  if (mag < 0.02f) return 0;
  float p = PWM_MIN + (255 - PWM_MIN) * (mag / WHEEL_V_MAX);
  int pwm = p >= 255 ? 255 : (int)p;
  return v > 0 ? pwm : -pwm;
}

void motorsSet(float vl, float vr) {
  int pl = speedToPwm(vl), pr = speedToPwm(vr);
  if (pl != 0 && pr != 0 && (pl > 0) != (pr > 0)) {       // spinning on the spot: friction needs a stronger push
    if (abs(pl) < PWM_MIN_PIVOT) pl = pl > 0 ? PWM_MIN_PIVOT : -PWM_MIN_PIVOT;
    if (abs(pr) < PWM_MIN_PIVOT) pr = pr > 0 ? PWM_MIN_PIVOT : -PWM_MIN_PIVOT;
  }
  motorRun(AIN1, AIN2, PWMA, L_REVERSED ? -pl : pl);
  motorRun(BIN1, BIN2, PWMB, R_REVERSED ? -pr : pr);
}

void motorsOff() {
  motorRun(AIN1, AIN2, PWMA, 0);
  motorRun(BIN1, BIN2, PWMB, 0);
}

// ------------------------------------------------------------------ calibration
// Put the bot with its axle (the point between the two wheels) over a straight line at least 30 cm long.
// Part A (as in the old code): spin and record the lowest and highest reading of every sensor.
// Part B: spin on the spot at each of the four pivot speeds.  The centre sensor passes over the line every
// 180 degrees, so the time between two passes is the time of a half turn: that gives the real turning rate
// (friction included), which the brain then uses to know how far it has really turned.
void calibrate() {
#if DEBUG
  Serial.println(F("calibrating: A) sensor range"));
#endif
  for (uint8_t i = 0; i < 7; i++) { cal.minV[i] = analogRead(PIN_SENS[i]); cal.maxV[i] = cal.minV[i]; }
  motorRun(AIN1, AIN2, PWMA, L_REVERSED ? CAL_SPIN_PWM : -CAL_SPIN_PWM);
  motorRun(BIN1, BIN2, PWMB, R_REVERSED ? -CAL_SPIN_PWM : CAL_SPIN_PWM);
  unsigned long t0 = millis();
  while (millis() - t0 < CAL_TIME_MS) {
    digitalWrite(PIN_LED, (millis() / 50) & 1);
    for (uint8_t i = 0; i < 7; i++) {
      int v = analogRead(PIN_SENS[i]);
      if (v < cal.minV[i]) cal.minV[i] = v;
      if (v > cal.maxV[i]) cal.maxV[i] = v;
    }
  }
  motorsOff();
  cal.magic = CAL_MAGIC;
  calibrated = true;                          // sensorNorm() can be used from here on
#if DEBUG
  Serial.print(F("thresholds:"));
  for (uint8_t i = 0; i < 7; i++) { Serial.print(' '); Serial.print((cal.minV[i] + cal.maxV[i]) / 2); }
  Serial.println();
  Serial.println(F("calibrating: B) pivot rate"));
#endif
  delay(300);
  bot.pivotCalStart();
  unsigned long tPrev = micros();
  float vl, vr;
  while (true) {
    unsigned long now = micros();
    float dt = (now - tPrev) * 1e-6f;
    tPrev = now;
    if (dt > 0.05f) dt = 0.05f;
    if (dt < 0.0001f) dt = 0.0001f;
    if (!bot.pivotCalStep(sensorNorm(3) > 500, dt, vl, vr)) break;
    motorsSet(vl, vr);
    digitalWrite(PIN_LED, (millis() / 80) & 1);
  }
  motorsOff();
  digitalWrite(PIN_LED, LOW);
  for (uint8_t i = 0; i < 4; i++) cal.rate[i] = bot.pivotRates()[i];
  EEPROM.put(EE_CAL, cal);
#if DEBUG
  Serial.print(F("pivot deg/s (scout fast, scout slow, main fast, main slow):"));
  for (uint8_t i = 0; i < 4; i++) { Serial.print(' '); Serial.print(cal.rate[i], 0); }
  Serial.println();
  for (uint8_t i = 0; i < 4; i++) if (cal.rate[i] <= 0) Serial.println(F("WARNING: a pivot speed saw no line crossing (axle not over a line, or the bot does not turn). Raise PWM_MIN_PIVOT or retry."));
#endif
}

// ------------------------------------------------------------------ map in EEPROM
void saveMap() {
  MapHeader h = {MAP_MAGIC, bot.nNodes, bot.nEdges, bot.startNode, bot.endNode};
  EEPROM.put(EE_HDR, h);
  for (uint8_t i = 0; i < bot.nNodes; i++) EEPROM.put(EE_NODES + i * sizeof(BotNode), bot.nodes[i]);
  for (uint8_t i = 0; i < bot.nEdges; i++) EEPROM.put(EE_EDGES + i * sizeof(BotEdge), bot.edges[i]);
}

bool loadMap() {
  MapHeader h;
  EEPROM.get(EE_HDR, h);
  if (h.magic != MAP_MAGIC || h.nNodes > BOT_MAX_NODES || h.nEdges > BOT_MAX_EDGES || h.endNode == BOT_NONE) return false;
  bot.begin();
  bot.nNodes = h.nNodes;
  bot.nEdges = h.nEdges;
  bot.startNode = h.startNode;
  bot.endNode = h.endNode;
  for (uint8_t i = 0; i < bot.nNodes; i++) EEPROM.get(EE_NODES + i * sizeof(BotNode), bot.nodes[i]);
  for (uint8_t i = 0; i < bot.nEdges; i++) EEPROM.get(EE_EDGES + i * sizeof(BotEdge), bot.edges[i]);
  return true;
}

void clearMap() {
  MapHeader h = {0, 0, 0, 0, 0};
  EEPROM.put(EE_HDR, h);
}

// ------------------------------------------------------------------ buttons / LED
bool btnDown(uint8_t pin) { return digitalRead(pin) == LOW; }

bool btnPressed(uint8_t pin, bool &was, unsigned long &tChange) {   // once per press, on release, debounced
  bool now = btnDown(pin);
  if (now != was && millis() - tChange > 30) {
    was = now;
    tChange = millis();
    if (!now) return true;
  }
  return false;
}
bool wasCal = false, wasStart = false;
unsigned long tCal = 0, tStart = 0;
bool calPressed() { return btnPressed(PIN_BTN_CAL, wasCal, tCal); }
bool startPressed() { return btnPressed(PIN_BTN_START, wasStart, tStart); }

void blink(uint8_t n, unsigned int ms) {
  for (uint8_t i = 0; i < n; i++) {
    digitalWrite(PIN_LED, HIGH); delay(ms);
    digitalWrite(PIN_LED, LOW); delay(ms);
  }
}

// ------------------------------------------------------------------ setup
void setup() {
  ADCSRA = (ADCSRA & ~0x07) | 0x04;    // ADC prescaler 16 (as before): ~20 us per analogRead
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  motorsOff();
  pinMode(PIN_BTN_CAL, INPUT_PULLUP);
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
#if USE_ENCODERS
  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrL, CHANGE);
  PCICR |= (1 << PCIE0);               // pin change interrupt on D8 (PCINT0)
  PCMSK0 |= (1 << PCINT0);
#endif
#if DEBUG
  Serial.begin(115200);
  bot.logFn = logLine;
  Serial.print(F("maze bot  nodes/edges max "));
  Serial.print(BOT_MAX_NODES); Serial.print('/'); Serial.println(BOT_MAX_EDGES);
#endif

  // hold START while powering on => forget the map
  if (btnDown(PIN_BTN_START)) {
    unsigned long t0 = millis();
    while (btnDown(PIN_BTN_START) && millis() - t0 < 2000) {}
    if (millis() - t0 >= 2000) {
      clearMap();
      blink(10, 50);
#if DEBUG
      Serial.println(F("map cleared"));
#endif
    }
    while (btnDown(PIN_BTN_START)) {}
  }
  EEPROM.get(EE_CAL, cal);
  calibrated = cal.magic == CAL_MAGIC;
  if (calibrated) bot.setPivotRates(cal.rate);
  haveMap = loadMap();
  if (!haveMap) bot.begin();
  blink(haveMap ? 2 : 1, 200);
#if DEBUG
  Serial.println(calibrated ? F("calibration loaded") : F("NOT CALIBRATED: press D11 on the line"));
  Serial.println(haveMap ? F("map restored: START = main run") : F("fresh: START = dry run"));
#endif
  tLoop = micros();
}

// ------------------------------------------------------------------ loop
void loop() {
  bool on[7];

  // ---------------------------------------------------------------- WAIT
  if (mode == WAIT) {
    motorsOff();
    if (!calibrated) digitalWrite(PIN_LED, (millis() / 100) & 1);
    else digitalWrite(PIN_LED, bot.led ? HIGH : LOW);
    if (calPressed()) { delay(1000); calibrate(); }   // axle over a straight line first!
    if (startPressed() && calibrated) {
      mode = COUNTDOWN;
      tMode = millis();
    }
#if DEBUG
    if (calibrated && millis() - tStatus > 500) {      // sensor test while waiting: 0..1000, * = black
      tStatus = millis();
      Serial.print(F("sensors"));
      for (uint8_t i = 0; i < 7; i++) {
        int v = sensorNorm(i);
        Serial.print(' '); Serial.print(v); Serial.print(v > 500 ? '*' : ' ');
      }
      Serial.println();
    }
#endif
    return;
  }

  // ---------------------------------------------------------------- COUNTDOWN
  if (mode == COUNTDOWN) {
    digitalWrite(PIN_LED, (millis() / 100) & 1);
    if (millis() - tMode >= 1000) {
      if (haveMap) bot.newRun(); else bot.begin();
#if DEBUG
      Serial.println(haveMap ? F("MAIN RUN") : F("DRY RUN"));
#endif
#if USE_ENCODERS
      noInterrupts(); encLPrev = encL; encRPrev = encR; interrupts();
      vlMeas = vrMeas = 0;
#endif
      cmdL = cmdR = 0;
      mode = RUN;
      tLoop = micros();
      digitalWrite(PIN_LED, LOW);
    }
    return;
  }

  // ---------------------------------------------------------------- RUN
  unsigned long now = micros();
  float dt = (now - tLoop) * 1e-6f;
  tLoop = now;
  if (dt > 0.05f) dt = 0.05f;
  if (dt < 0.0001f) dt = 0.0001f;

#if USE_ENCODERS
  long l, r;
  noInterrupts(); l = encL; r = encR; interrupts();
  float dl = (l - encLPrev) / ENC_TICKS_PER_M, dr = (r - encRPrev) / ENC_TICKS_PER_M;
  encLPrev = l; encRPrev = r;
  if (cmdL < 0) dl = -dl;                     // single-channel encoders: direction from the command
  if (cmdR < 0) dr = -dr;
  float a = dt / 0.02f; if (a > 1) a = 1;      // 20 ms smoothing of the tick rate
  vlMeas += (dl / dt - vlMeas) * a;
  vrMeas += (dr / dt - vrMeas) * a;
  bot.setMeasured(vlMeas, vrMeas);
#endif

  readSensors(on);
  bot.update(on, dt, cmdL, cmdR);
  if (cmdL > WHEEL_V_MAX) cmdL = WHEEL_V_MAX; else if (cmdL < -WHEEL_V_MAX) cmdL = -WHEEL_V_MAX;
  if (cmdR > WHEEL_V_MAX) cmdR = WHEEL_V_MAX; else if (cmdR < -WHEEL_V_MAX) cmdR = -WHEEL_V_MAX;
  motorsSet(cmdL, cmdR);
  digitalWrite(PIN_LED, bot.led ? HIGH : LOW);

  bool stopped = bot.state == ST_STOPPED;
  if (stopped || startPressed()) {
    motorsOff();
#if DEBUG
    Serial.print(stopped ? F("run finished") : F("ABORTED"));
    Serial.print(F(" at ")); Serial.print(bot.t, 1); Serial.print(F(" s, nodes "));
    Serial.print(bot.nNodes); Serial.print(F(" edges ")); Serial.println(bot.nEdges);
#endif
    if (stopped && bot.run == RUN_DRY && bot.endNode != BOT_NONE) {
      saveMap();
      haveMap = true;
#if DEBUG
      Serial.println(F("map saved: START = main run"));
#endif
    }
    mode = WAIT;
    return;
  }

#if DEBUG
  if (millis() - tStatus > 500) {
    tStatus = millis();
    Serial.print(F("t ")); Serial.print(bot.t, 1);
    Serial.print(F(" st ")); Serial.print(bot.state);
    Serial.print(F(" pos ")); Serial.print(bot.posX(), 2); Serial.print(' '); Serial.print(bot.posY(), 2);
    Serial.print(F(" hd ")); Serial.print((int)bot.heading());
    Serial.print(F(" cmd ")); Serial.print(cmdL, 2); Serial.print(' '); Serial.print(cmdR, 2);
    Serial.print(F(" dt_us ")); Serial.println((unsigned long)(dt * 1e6f));
  }
#endif
}
