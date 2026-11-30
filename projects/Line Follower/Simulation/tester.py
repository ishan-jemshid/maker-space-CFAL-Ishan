#!/usr/bin/env python3
"""
tester.py  --  PART 3: THE TESTER (the simulated "real world" + the referee)

One MATCH on a map = two rounds with the same bot object (its memory survives):
  DRY RUN : bot explores, finds the goal, works out the fastest route.
  MAIN RUN: bot is put back on the start (bot.new_run() = pressing its start
            button) and drives the route it chose as fast as it can.

Each round, at 3000 Hz:
  [1] the bot gets its 7 IR readings  (LSen_Edge, LSen_2, LSen_1, CentSen, RSen_1, RSen_2, RSen_Edge)
      True = sensor sees black.
  [2] the bot returns (Left_Wheel, Right_Wheel) in m/s, clamped to +-1.5
  [3] the bot moves: motor lag, traction limit, a tiny bit of lateral slip on
      turns / hard accelerations.
A round ends after 2.5 min, or when the bot has not moved for 3 s.
"Completed" = all 7 sensors on the black finish box when the bot stops.

Score = A (25 x checkpoints, hit in either round) + B (30 dry run completed) + C (180 - dry time)
      + S (30 shortest path completed) + L (5 LED) + T (150 - main time, only on
      the shortest path) - P (penalties: none can occur in the sim, so 0)

Output per map, in results/<map>/ :
  dry_trail.png / main_trail.png   path taken, coloured by speed
  dry_log.csv   / main_log.csv     t, x, y, heading, speed, wheel commands, sensors (30 Hz)
and one line per match appended to results/scores.csv.

Usage:  python3 tester.py --map maps/01_fork.json      |  python3 tester.py --all
        --runs dry|main|both   --bot-debug   --jitter [--seed N]   --max-time S
        --bot c [--bot-hz 1000]      run the Arduino C++ core (arduino/bot/bot_core.h) instead of bot.py
"""
import argparse, csv, glob, heapq, json, math, os, random, sys, time
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bot import Bot                                             # noqa: E402

# ------------------------------------------------------------------ constants
SIM_HZ = 3000
LOG_HZ = 30
STEPS_PER_LOG = SIM_HZ // LOG_HZ
DEFAULT_MAX_T = 150.0
STOP_T = 3.0                               # round ends after this long without moving
G = 9.81
YAW_GAIN = 1.0                             # real yaw rate / commanded yaw rate (high friction => < 1), set by --yaw-gain

# the physical bot (owned by the tester)
SENSOR_FWD = 0.135                         # centre sensor is 13.5 cm ahead of the axle midpoint
# (forward offset from the centre sensor, lateral offset; +lateral = left)
SENSORS = [("LSen_Edge", -0.003, 0.038), ("LSen_2", -0.001, 0.020), ("LSen_1", -0.001, 0.010),
           ("CentSen", 0.0, 0.0),
           ("RSen_1", -0.001, -0.010), ("RSen_2", -0.001, -0.020), ("RSen_Edge", -0.003, -0.038)]
SENSOR_SPOT = 0.001                        # 2 mm sensor -> +-1 mm sampling
TRACK_W = 0.155                            # wheel centre to wheel centre
BODY = 0.2032                              # 8 inch square body
MAX_WHEEL = 1.5

# physics
TAU_MOTOR = 0.04                           # s, wheel speed response
A_MOTOR = 25.0                             # m/s^2, max wheel surface acceleration
RG2 = 0.0067                               # m^2, radius of gyration^2
K_SLIP = 0.004                             # s, tiny lateral creep per unit of centripetal demand
TAU_LAT = 0.01
SLIP_GRIP = 0.7
START_GAP = 0.06                           # sensors start this far behind the start bar (all on white)
RASTER_RES = 0.002
IMG_PX = 900
HUD_PX = 110


# ------------------------------------------------------------------ the map (as the world sees it)
class MapModel:
    def __init__(self, path):
        with open(path) as f:
            self.m = json.load(f)
        m = self.m
        self.name = m["name"]
        self.arena = float(m["arena_size_m"][0])
        self.line_w = float(m["line_width_m"])
        self.mu0 = float(m["friction"])
        self.mu_var = float(m.get("friction_variation", 0.0))
        self.segments = [[tuple(p) for p in s] for s in m["segments"]]
        self.bar = [tuple(p) for p in m["start"]["bar"]]
        self.start_pt = tuple(m["start"]["point"])
        self.start_heading = math.radians(m["start"]["heading_deg"])
        self.fin_c = tuple(m["finish"]["center"])
        self.fin_half = float(m["finish"]["size_m"]) / 2
        self.fin_ang = math.radians(m["finish"]["angle_deg"])
        self.fin_corners = [tuple(p) for p in m["finish"]["corners"]]
        # referee data
        self.nodes = {k: tuple(v) for k, v in m["nodes"].items()}
        self.edges = m["edges"]
        self.shortest_nodes = list(m["shortest_path"]["nodes"])
        self.shortest_len = float(m["shortest_path"]["length"])
        self.checkpoints = [tuple(p) for p in m["checkpoints"]]
        self._rasterize()

    def _rasterize(self):
        res = RASTER_RES
        n = int(round(self.arena / res)) + 1
        img = Image.new("L", (n, n), 0)
        d = ImageDraw.Draw(img)
        P = lambda p: (p[0] / res, (self.arena - p[1]) / res)
        w = max(1, int(round(self.line_w / res)))
        for seg in self.segments:
            d.line([P(p) for p in seg], fill=255, width=w, joint="curve")
        d.line([P(self.bar[0]), P(self.bar[1])], fill=255, width=w)
        d.polygon([P(c) for c in self.fin_corners], fill=255)
        self.raster = img.tobytes()
        self.rn = n
        self.inv_res = 1.0 / res

    def is_black(self, x, y):
        if x < 0.0 or y < 0.0 or x >= self.arena or y >= self.arena:
            return False
        return self.raster[int((self.arena - y) * self.inv_res) * self.rn + int(x * self.inv_res)] > 127

    def friction(self, x, y):
        return self.mu0 * (1.0 + self.mu_var * (0.5 * math.sin(2 * math.pi * x / 0.83 + 0.7)
                                                + 0.5 * math.cos(2 * math.pi * y / 1.1 + 2.1)))

    def in_finish(self, x, y):
        dx, dy = x - self.fin_c[0], y - self.fin_c[1]
        c, s = math.cos(-self.fin_ang), math.sin(-self.fin_ang)
        return abs(dx * c - dy * s) <= self.fin_half and abs(dx * s + dy * c) <= self.fin_half

    def path_length(self, node_seq):
        L = 0.0
        for a, b in zip(node_seq, node_seq[1:]):
            best = None
            for e in self.edges:
                if {e["a"], e["b"]} == {a, b}:
                    best = e["length"] if best is None else min(best, e["length"])
            if best is None:
                return None
            L += best
        return L


# ------------------------------------------------------------------ one round
def simulate(mp, bot, max_t, jitter=None, bot_div=1):
    """bot_div: the bot's update() is called every bot_div-th sim step (a slower real loop)."""
    dt = 1.0 / SIM_HZ
    c0, s0 = math.cos(mp.start_heading), math.sin(mp.start_heading)
    back = SENSOR_FWD + START_GAP
    x = mp.start_pt[0] - c0 * back
    y = mp.start_pt[1] - s0 * back
    th = mp.start_heading
    if jitter is not None:
        lat = jitter.uniform(-0.015, 0.015)
        x += -s0 * lat
        y += c0 * lat
        th += math.radians(jitter.uniform(-4.0, 4.0))
    v = vlat = w = wL = wR = 0.0

    is_black = mp.is_black
    in_finish = mp.in_finish
    friction = mp.friction
    arena = mp.arena
    sp = SENSOR_SPOT
    soff = [(SENSOR_FWD + f, l) for (_, f, l) in SENSORS]
    nodes = list(mp.nodes.items())
    cps = list(mp.checkpoints)
    cp_hit = [False] * len(cps)
    node_seq = []
    log = []
    t = 0.0
    still_steps = 0
    t_box = None                 # when all 7 sensors last became "all on the box"
    all_box = False
    cmdL = cmdR = 0.0
    outcome = "TIMEOUT"
    slip_steps = 0
    max_steps = int(max_t * SIM_HZ)
    step = 0

    def sense(px, py):
        return (is_black(px, py) + is_black(px + sp, py) + is_black(px - sp, py)
                + is_black(px, py + sp) + is_black(px, py - sp)) >= 3

    for step in range(max_steps):
        c_, s_ = math.cos(th), math.sin(th)
        spos = [(x + f * c_ - l * s_, y + f * s_ + l * c_) for (f, l) in soff]
        sens = [sense(px, py) for (px, py) in spos]

        # ---- [1][2] the only data exchanged with the bot
        if step % bot_div == 0:
            cmdL, cmdR = bot.update(*sens)
        cmdL = -MAX_WHEEL if cmdL < -MAX_WHEEL else (MAX_WHEEL if cmdL > MAX_WHEEL else cmdL)
        cmdR = -MAX_WHEEL if cmdR < -MAX_WHEEL else (MAX_WHEEL if cmdR > MAX_WHEEL else cmdR)

        # ---- [3] motors
        lim = A_MOTOR * dt
        d = (cmdL - wL) * (dt / TAU_MOTOR)
        wL += -lim if d < -lim else (lim if d > lim else d)
        d = (cmdR - wR) * (dt / TAU_MOTOR)
        wR += -lim if d < -lim else (lim if d > lim else d)
        v_des = 0.5 * (wL + wR)
        w_des = (wR - wL) / TRACK_W * YAW_GAIN
        # traction
        amax = friction(x, y) * G
        lim = amax * dt
        d = v_des - v
        slip_long = d > lim or d < -lim
        v += -lim if d < -lim else (lim if d > lim else d)
        alim = amax * (TRACK_W * 0.5) / RG2 * dt
        d = w_des - w
        slip_yaw = d > alim or d < -alim
        w += -alim if d < -alim else (alim if d > alim else d)
        # lateral
        lat_cap = amax * (SLIP_GRIP if (slip_long or slip_yaw) else 1.0)
        vw = v * w
        F = (-K_SLIP * vw - vlat) / TAU_LAT + vw
        slip_lat = F > lat_cap or F < -lat_cap
        F = -lat_cap if F < -lat_cap else (lat_cap if F > lat_cap else F)
        vlat += (F - vw) * dt
        if slip_long or slip_lat:
            slip_steps += 1
        # integrate
        x += (v * c_ - vlat * s_) * dt
        y += (v * s_ + vlat * c_) * dt
        th += w * dt
        t += dt

        # ---- referee bookkeeping
        ab = all(in_finish(px, py) for (px, py) in spos)
        if ab and not all_box:
            t_box = t
        all_box = ab
        if step % 30 == 0:
            for i, (nid, (nx, ny)) in enumerate(nodes):
                if (nx - x) ** 2 + (ny - y) ** 2 < 0.12 ** 2:
                    if not node_seq or node_seq[-1] != nid:
                        node_seq.append(nid)
                    break
            cx, cy = spos[3]
            for i, (px, py) in enumerate(cps):
                if not cp_hit[i] and (px - cx) ** 2 + (py - cy) ** 2 < 0.12 ** 2:
                    cp_hit[i] = True
        if step % STEPS_PER_LOG == 0:
            log.append((t, x, y, th, v, vlat, w, cmdL, cmdR, sens))

        # ---- end of round
        if x < 0.0 or y < 0.0 or x > arena or y > arena:
            outcome = "OUT_OF_ARENA"
            break
        if abs(v) + abs(vlat) < 0.01 and abs(w) < 0.05 and t > 0.5:
            still_steps += 1
            if still_steps >= int(STOP_T * SIM_HZ):
                outcome = "STOPPED"
                break
        else:
            still_steps = 0

    log.append((t, x, y, th, v, vlat, w, cmdL, cmdR, sens))
    completed = outcome == "STOPPED" and all_box
    return {
        "outcome": outcome,
        "completed": completed,
        "t_complete": round(t_box, 3) if (completed and t_box is not None) else None,
        "t_end": round(t, 3),
        "checkpoints_hit": sum(cp_hit),
        "cp_hit": cp_hit,
        "node_seq": node_seq,
        "slip_pct": round(100.0 * slip_steps / max(1, step + 1), 2),
        "led": bool(getattr(bot, "led", False)),
    }, log


# ------------------------------------------------------------------ drawing
def _font(size):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:
        return ImageFont.load_default()


def speed_colour(v):
    f = max(0.0, min(1.0, abs(v) / MAX_WHEEL))
    if f < 0.5:                                   # blue -> green
        g = f * 2
        return (int(40 * (1 - g)), int(60 + 180 * g), int(220 * (1 - g) + 40 * g))
    g = (f - 0.5) * 2                             # green -> red
    return (int(240 * g + 40 * (1 - g)), int(240 * (1 - g)), 40)


class Renderer:
    def __init__(self, mp):
        self.mp = mp
        self.S = IMG_PX / mp.arena
        self.W = IMG_PX
        self.H = IMG_PX + HUD_PX
        self.font = _font(17)
        self.small = _font(13)
        self.base = self._base()

    def P(self, x, y):
        return (x * self.S, (self.mp.arena - y) * self.S)

    def _base(self):
        mp = self.mp
        img = Image.new("RGB", (self.W, self.H), (248, 248, 248))
        d = ImageDraw.Draw(img)
        ft = 0.3048
        for k in range(13):
            d.line([(k * ft * self.S, 0), (k * ft * self.S, self.W)], fill=(222, 222, 222))
            d.line([(0, k * ft * self.S), (self.W, k * ft * self.S)], fill=(222, 222, 222))
        w = max(2, int(round(mp.line_w * self.S)))
        for seg in mp.segments:
            d.line([self.P(*p) for p in seg], fill=(30, 30, 30), width=w, joint="curve")
        d.line([self.P(*mp.bar[0]), self.P(*mp.bar[1])], fill=(30, 30, 30), width=w)
        d.polygon([self.P(*c) for c in mp.fin_corners], fill=(30, 30, 30))
        for a, b in zip(mp.shortest_nodes, mp.shortest_nodes[1:]):
            d.line([self.P(*mp.nodes[a]), self.P(*mp.nodes[b])], fill=(150, 230, 150), width=3)
        for (px, py) in mp.checkpoints:
            x, y = self.P(px, py)
            d.ellipse([x - 8, y - 8, x + 8, y + 8], outline=(0, 120, 255), width=3)
        d.text((self.P(*mp.start_pt)[0] + 8, self.P(*mp.start_pt)[1] + 6), "START", fill=(220, 40, 40), font=self.small)
        d.text((self.P(*mp.fin_c)[0] + 14, self.P(*mp.fin_c)[1] + 14), "FINISH", fill=(220, 40, 40), font=self.small)
        d.rectangle([0, self.W, self.W, self.H], fill=(32, 32, 32))
        return img

    def draw_bot(self, d, x, y, th, sens):
        c, s = math.cos(th), math.sin(th)
        body = [(0.153, 0.1016), (0.153, -0.1016), (-0.05, -0.1016), (-0.05, 0.1016)]
        poly = [self.P(x + fx * c - fy * s, y + fx * s + fy * c) for (fx, fy) in body]
        d.polygon(poly, outline=(40, 120, 255), width=3)
        for side in (1, -1):
            wx, wy = x - s * side * TRACK_W / 2, y + c * side * TRACK_W / 2
            d.line([self.P(wx - 0.02 * c, wy - 0.02 * s), self.P(wx + 0.02 * c, wy + 0.02 * s)], fill=(40, 120, 255), width=6)
        px, py = self.P(x, y)
        d.ellipse([px - 3, py - 3, px + 3, py + 3], fill=(40, 120, 255))
        for (_, f, l), on in zip(SENSORS, sens):
            sx, sy = x + (SENSOR_FWD + f) * c - l * s, y + (SENSOR_FWD + f) * s + l * c
            px, py = self.P(sx, sy)
            d.ellipse([px - 4, py - 4, px + 4, py + 4], fill=(230, 30, 30) if on else (30, 200, 60), outline=(255, 255, 0))

    def trail_png(self, log, res, title, path):
        img = self.base.copy()
        d = ImageDraw.Draw(img)
        for a, b in zip(log, log[1:]):
            d.line([self.P(a[1], a[2]), self.P(b[1], b[2])], fill=speed_colour(a[4]), width=3)
        for k in range(0, len(log), LOG_HZ * 5):                      # a time stamp every 5 s
            px, py = self.P(log[k][1], log[k][2])
            d.text((px + 5, py - 14), f"{log[k][0]:.0f}s", fill=(90, 90, 90), font=self.small)
        last = log[-1]
        self.draw_bot(d, last[1], last[2], last[3], last[9])
        # legend
        for i in range(150):
            d.line([(self.W - 170 + i, 14), (self.W - 170 + i, 26)], fill=speed_colour(MAX_WHEEL * i / 150))
        d.text((self.W - 172, 28), "0", fill=(60, 60, 60), font=self.small)
        d.text((self.W - 40, 28), f"{MAX_WHEEL} m/s", fill=(60, 60, 60), font=self.small)
        y0 = self.W + 8
        d.text((12, y0), title, fill=(240, 240, 240), font=self.font)
        tc = f"{res['t_complete']:.2f} s" if res["t_complete"] is not None else "-"
        d.text((12, y0 + 26), f"{res['outcome']}   completed: {res['completed']}   time to finish box: {tc}   "
                              f"round ended at {res['t_end']:.1f} s", fill=(200, 200, 200), font=self.small)
        d.text((12, y0 + 46), f"checkpoints hit {res['checkpoints_hit']}/{len(self.mp.checkpoints)}   "
                              f"slip {res['slip_pct']}% of steps   LED {'on' if res['led'] else 'off'}",
               fill=(200, 200, 200), font=self.small)
        d.text((12, y0 + 66), "nodes passed: " + " ".join(res["node_seq"])[:150], fill=(170, 170, 170), font=self.small)
        d.text((12, y0 + 86), "trail colour = speed (blue slow, red fast); green = shortest route; blue rings = checkpoints",
               fill=(150, 150, 150), font=self.small)
        img.save(path)


def write_log(log, path):
    with open(path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t_s", "x_m", "y_m", "heading_deg", "speed_mps", "lateral_mps", "yaw_radps",
                     "Left_Wheel", "Right_Wheel"] + [s[0] for s in SENSORS])
        for (t, x, y, th, v, vlat, w, cl, cr, sens) in log:
            wr.writerow([f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{math.degrees(th) % 360:.1f}", f"{v:.3f}",
                         f"{vlat:.3f}", f"{w:.2f}", f"{cl:.3f}", f"{cr:.3f}"] + [int(s) for s in sens])


# ------------------------------------------------------------------ scoring
def score_match(mp, dry, main):
    hits = [False] * len(mp.checkpoints)
    for r in (dry, main):
        if r:
            hits = [a or b for a, b in zip(hits, r["cp_hit"])]
    A = 25 * sum(hits)
    B = 30 if (dry and dry["completed"]) else 0
    C = round(180 - dry["t_complete"], 2) if (dry and dry["completed"]) else 0
    used_shortest = False
    main_len = None
    if main and main["completed"]:
        seq = [n for n in main["node_seq"]]
        main_len = mp.path_length(seq)
        used_shortest = (seq == mp.shortest_nodes) or (main_len is not None and main_len <= mp.shortest_len * 1.01)
    S = 30 if used_shortest else 0
    L = 5 if ((main and main["led"]) or (dry and dry["led"])) else 0
    T = round(150 - main["t_complete"], 2) if (used_shortest and main and main["completed"]) else 0
    P = 0
    return {"A": A, "B": B, "C": C, "S": S, "L": L, "T": T, "P": P, "score": round(A + B + C + S + L + T - P, 2),
            "used_shortest": used_shortest, "main_path_len": None if main_len is None else round(main_len, 3)}


# ------------------------------------------------------------------ pivot calibration stand-in
def calibrate_pivot(bot, bot_div):
    """The real bot is put on a straight line and spins on the spot while it times two crossings of the line with
    its centre sensor.  Stand-in for that: the axle sits on a line through the origin, the centre sensor sweeps
    a circle of radius SENSOR_FWD, the yaw follows the motors with the same lag and YAW_GAIN as the main physics."""
    dt = 1.0 / SIM_HZ
    th, w, wL, wR = 0.0, 0.0, 0.0, 0.0
    cmdL = cmdR = 0.0
    bot.pivot_cal_start()
    for step in range(int(80 * SIM_HZ)):
        # centre sensor lateral offset from the line (line is the x axis, half width 1.5 cm, either side of the axle)
        on = abs(SENSOR_FWD * math.sin(th)) < 0.015
        if step % bot_div == 0:
            running, cmdL, cmdR = bot.pivot_cal_step(on, dt * bot_div)
            if not running:
                break
        wL += (cmdL - wL) * dt / TAU_MOTOR
        wR += (cmdR - wR) * dt / TAU_MOTOR
        w = (wR - wL) / TRACK_W * YAW_GAIN
        th += w * dt
    return bot.pivot_rates


# ------------------------------------------------------------------ runner
def run_match(map_path, args):
    mp = MapModel(map_path)
    out = os.path.join(HERE, "results", mp.name)
    os.makedirs(out, exist_ok=True)
    rend = Renderer(mp)
    bot_div = max(1, SIM_HZ // args.bot_hz)
    if args.bot == "c":
        from bot_c import Bot as BotC
        bot = BotC(loop_hz=SIM_HZ // bot_div, debug=args.bot_debug)
    else:
        bot = Bot(loop_hz=SIM_HZ // bot_div, debug=args.bot_debug)
    jit = random.Random(args.seed) if args.jitter else None
    if args.bot == "c" and args.calibrate:
        rates = calibrate_pivot(bot, bot_div)
        print("  pivot calibration (deg/s): " + "  ".join(f"{r:.0f}" for r in rates))
    rounds = {}
    wall0 = time.time()
    for rnd in (["dry", "main"] if args.runs == "both" else [args.runs]):
        if rnd == "main":
            bot.new_run()
        res, log = simulate(mp, bot, args.max_time, jitter=jit, bot_div=bot_div)
        rounds[rnd] = res
        rend.trail_png(log, res, f"{mp.name}  -  {rnd.upper()} RUN", os.path.join(out, f"{rnd}_trail.png"))
        write_log(log, os.path.join(out, f"{rnd}_log.csv"))
        tc = f"{res['t_complete']:6.2f}s" if res["t_complete"] is not None else "   -   "
        print(f"  {rnd:4s} {res['outcome']:<12s} completed={str(res['completed']):5s} time {tc}  "
              f"ended {res['t_end']:6.1f}s  checkpoints {res['checkpoints_hit']}/{len(mp.checkpoints)}  "
              f"slip {res['slip_pct']}%  nodes {' '.join(res['node_seq'])[:90]}")
        if args.bot_debug:
            for line in bot.log[-args.debug_lines:] if args.debug_lines else bot.log:
                print("      " + line)
            bot.log.clear()
    dry, main = rounds.get("dry"), rounds.get("main")
    sc = score_match(mp, dry, main)
    wall = time.time() - wall0
    print(f"[{mp.name}] SCORE {sc['score']:7.2f}   A={sc['A']} B={sc['B']} C={sc['C']} S={sc['S']} L={sc['L']} "
          f"T={sc['T']} P={sc['P']}   shortest {mp.shortest_len:.2f} m, main path "
          f"{sc['main_path_len']} m, used_shortest={sc['used_shortest']}   ({wall:.1f}s wall)")
    with open(os.path.join(HERE, "results", "scores.csv"), "a", newline="") as f:
        wr = csv.writer(f)
        if f.tell() == 0:
            wr.writerow(["timestamp", "map", "dry_completed", "dry_time_s", "checkpoints", "main_completed",
                         "main_time_s", "used_shortest", "led", "A", "B", "C", "S", "L", "T", "P", "score"])
        wr.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), mp.name,
                     dry["completed"] if dry else "", dry["t_complete"] if dry else "",
                     dry["checkpoints_hit"] if dry else "", main["completed"] if main else "",
                     main["t_complete"] if main else "", sc["used_shortest"], sc["L"] == 5,
                     sc["A"], sc["B"], sc["C"], sc["S"], sc["L"], sc["T"], sc["P"], sc["score"]])
    return sc


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--runs", choices=["both", "dry", "main"], default="both")
    ap.add_argument("--jitter", action="store_true")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--bot-debug", action="store_true")
    ap.add_argument("--debug-lines", type=int, default=0, help="only print the last N bot log lines")
    ap.add_argument("--max-time", type=float, default=DEFAULT_MAX_T)
    ap.add_argument("--bot", choices=["py", "c"], default="py", help="py: bot.py, c: the Arduino C++ core")
    ap.add_argument("--yaw-gain", type=float, default=1.0,
                    help="real yaw rate / commanded (0.8 = pivots turn only 80%% as much as the wheels say)")
    ap.add_argument("--calibrate", action="store_true", help="run the bot's pivot calibration first (--bot c only)")
    ap.add_argument("--bot-hz", type=int, default=SIM_HZ, help="bot loop rate (sim stays at 3000 Hz)")
    args = ap.parse_args()
    global YAW_GAIN
    YAW_GAIN = args.yaw_gain
    maps = sorted(glob.glob(os.path.join(HERE, "maps", "*.json"))) if args.all else ([args.map] if args.map else [])
    if not maps:
        ap.error("give --map FILE or --all")
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    scores = [run_match(m, args) for m in maps]
    if len(scores) > 1:
        print(f"\nTOTAL over {len(scores)} maps: {sum(s['score'] for s in scores):.2f}")


if __name__ == "__main__":
    main()
