
import csv
import math
import os
import random

from config import (STATIONS, STATION_BY_ID, UNMAPPED, PANEL_Z_SHOWN, PANEL_Z_HIDDEN,
                    OBST_CLEAR_TARGET, OBST_CLEAR_ROBOT, OBST_CLEAR_EACH, OBST_ON_ROUTE,
                    PARK_POS, INFLATE, BELT_START, BELT_LENGTH, BELT_SPEED, BELT_Y, BELT_Z,
                    FAN_SPEED, STATUS_RGB, SAMPLES_PER_VISIT)
from navigation import OccupancyGrid, all_reachable, route_points, mission_targets

# Machine condition model
DAY_TEMP_SD, DAY_VIB_SD = 1.5, 0.10       
SAMPLE_TEMP_SD, SAMPLE_VIB_SD = 0.8, 0.08 
OVERHEAT_RANGE = (14.0, 32.0)             
VIBRATION_RANGE = (2.0, 4.0)              
P_PANEL, P_OVERHEAT, P_VIBRATION = 0.30, 0.25, 0.20     
P_NEW_FAULT, P_REPAIRED = 0.20, 0.40      


BASELINE_CONDITION = {
    "S1": (False, 0.0, 1.0), "S2": (True, 32.0, 1.0), "S3": (True, 0.0, 1.0),
    "S4": (False, 0.0, 4.0), "S5": (False, 0.0, 1.0), "S6": (False, 0.0, 1.0),
}


def healthy_visit(st, rng, n=SAMPLES_PER_VISIT):
    
    return visit_samples(st, rng, 0.0, 1.0, n)


def visit_samples(st, rng, overheat, vib_factor, n):
    day_t = rng.gauss(0, DAY_TEMP_SD)
    day_v = rng.gauss(0, DAY_VIB_SD)
    out = []
    for _ in range(n):
        t = st["temp_nominal"] + day_t + overheat + rng.gauss(0, SAMPLE_TEMP_SD)
        v = (st["vib_nominal"] + day_v) * vib_factor + rng.gauss(0, SAMPLE_VIB_SD)
        out.append((round(t, 2), round(max(0.0, v), 2)))
    return out


def generate_baseline(path, visits=150, seed=2024):
    import statistics
    rng = random.Random(seed)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["station_id", "equipment", "visit", "temperature_C", "vibration_mm_s"])
        for st in STATIONS:
            for k in range(1, visits + 1):
                s = healthy_visit(st, rng)
                w.writerow([st["id"], st["equipment"], k,
                            round(statistics.median(t for t, _ in s), 2),
                            round(statistics.median(v for _, v in s), 2)])


class Factory:
    def __init__(self, robot):
        self.robot = robot
        self.condition = {}
        self.panels = {s["id"]: robot.getFromDef(f"WARN_{s['id']}") for s in STATIONS}
        for sid, node in self.panels.items():
            if node is None:
                print(f"[WORLD] Warning panel WARN_{sid} missing from the world")
        self.obstacles = []
        for def_name, radius in UNMAPPED:
            node = robot.getFromDef(def_name)
            if node is None:
                print(f"[WORLD] {def_name} missing from the world - it will not be moved")
                continue
            t = node.getField("translation").getSFVec3f()
            self.obstacles.append({"name": def_name, "node": node, "radius": radius,
                                   "z": t[2], "home": (t[0], t[1])})
        self.belt = [n.getField("translation") for n in
                     (robot.getFromDef(f"BELT_BOX_{i}") for i in range(1, 4)) if n]
        fan = robot.getFromDef("S1_FAN") or robot.getFromDef("S1_MOTOR.S1_FAN")
        self.fan_rotation = fan.getField("rotation") if fan else None
        self.beacons = {}
        self.blink_on = None
        self.set_condition_baseline()

    def set_condition_baseline(self):
        self.condition = {sid: {"panel": p, "overheat": o, "vib_factor": v}
                          for sid, (p, o, v) in BASELINE_CONDITION.items()}
        self.apply_panels()

    def randomise_condition(self, rng):
        for st in STATIONS:
            self.condition[st["id"]] = {
                "panel": rng.random() < P_PANEL,
                "overheat": rng.uniform(*OVERHEAT_RANGE) if rng.random() < P_OVERHEAT else 0.0,
                "vib_factor": rng.uniform(*VIBRATION_RANGE) if rng.random() < P_VIBRATION else 1.0}
        self.apply_panels()

    def evolve_condition(self, rng):
        changes = []
        for st in STATIONS:
            sid, c = st["id"], self.condition[st["id"]]
            faulty = c["panel"] or c["overheat"] > 0 or c["vib_factor"] > 1
            if faulty and rng.random() < P_REPAIRED:
                self.condition[sid] = {"panel": False, "overheat": 0.0, "vib_factor": 1.0}
                changes.append(f"{sid} repaired")
            elif not faulty and rng.random() < P_NEW_FAULT:
                kind = rng.choice(["panel", "overheat", "vibration", "overheat+panel"])
                if "panel" in kind:
                    c["panel"] = True
                if "overheat" in kind:
                    c["overheat"] = rng.uniform(*OVERHEAT_RANGE)
                if kind == "vibration":
                    c["vib_factor"] = rng.uniform(*VIBRATION_RANGE)
                changes.append(f"{sid} developed {kind}")
        self.apply_panels()
        return changes

    def apply_panels(self):
        for st in STATIONS:
            node = self.panels.get(st["id"])
            if node is None:
                continue
            field = node.getField("translation")
            x, y, _ = field.getSFVec3f()
            shown = self.condition[st["id"]]["panel"]
            field.setSFVec3f([x, y, PANEL_Z_SHOWN if shown else PANEL_Z_HIDDEN])

    def truth(self, sid):
        c = self.condition[sid]
        return {"panel": c["panel"], "sensor_fault": c["overheat"] > 0 or c["vib_factor"] > 1}

    def describe(self):
        out = []
        for st in STATIONS:
            c, parts = self.condition[st["id"]], []
            if c["panel"]:
                parts.append("panel")
            if c["overheat"] > 0:
                parts.append(f"overheat+{c['overheat']:.0f}C")
            if c["vib_factor"] > 1:
                parts.append(f"vibration x{c['vib_factor']:.1f}")
            out.append(f"{st['id']}:{'+'.join(parts) or 'healthy'}")
        return " ".join(out)

    def read_sensors(self, sid, rng, n, fail=False):
        """The condition sensor at a station. fail=True simulates a broken sensor (NaN)."""
        c = self.condition[sid]
        samples = visit_samples(STATION_BY_ID[sid], rng, c["overheat"], c["vib_factor"], n)
        if fail:
            samples = [(float("nan"), v) for _, v in samples]
        return samples
    def _move(self, ob, x, y, yaw=0.0):
        ob["node"].getField("translation").setSFVec3f([x, y, ob["z"]])
        ob["node"].getField("rotation").setSFRotation([0, 0, 1, yaw])
        ob["node"].resetPhysics()

    def restore_obstacles(self):
        for ob in self.obstacles:
            self._move(ob, *ob["home"])
        return "original world layout"

    def place_obstacles(self, rng, start, blocked_sid=None):
        base = OccupancyGrid()
        route = route_points(base, start)
        check, placed, todo = base.copy(), [], list(self.obstacles)
        if blocked_sid:        # test case: deliberately block one inspection point
            ob = min(todo, key=lambda o: o["radius"])
            todo.remove(ob)
            spot = STATION_BY_ID[blocked_sid]["inspect"]
            self._move(ob, *spot, rng.uniform(0, math.pi))
            placed.append((ob, spot))
        for ob in todo:
            spot = self._find_spot(rng, ob, start, route, base, check, placed)
            if spot is None:
                self._move(ob, *PARK_POS[self.obstacles.index(ob) % len(PARK_POS)])
                print(f"  [WORLD] {ob['name']}: no safe spot found, not used this round")
                continue
            check.add_circle(spot[0], spot[1], ob["radius"] + INFLATE)
            self._move(ob, spot[0], spot[1], rng.uniform(0, math.pi))
            placed.append((ob, spot))
        return "; ".join(f"{o['name']}@({p[0]:.2f},{p[1]:.2f})" for o, p in placed) or "none"

    def _find_spot(self, rng, ob, start, route, base, check, placed):
        for _ in range(300):
            if route and rng.random() < OBST_ON_ROUTE:
                px, py = rng.choice(route)
                x, y = px + rng.uniform(-0.06, 0.06), py + rng.uniform(-0.06, 0.06)
            else:
                x, y = rng.uniform(-1.8, 1.8), rng.uniform(-1.8, 1.8)
            if not base.circle_free(x, y, ob["radius"]):
                continue
            if any(math.hypot(x - t[0], y - t[1]) < OBST_CLEAR_TARGET for t in mission_targets()):
                continue
            if math.hypot(x - start[0], y - start[1]) < OBST_CLEAR_ROBOT:
                continue
            if any(math.hypot(x - p[0], y - p[1]) < OBST_CLEAR_EACH for _, p in placed):
                continue
            trial = check.copy()
            trial.add_circle(x, y, ob["radius"] + INFLATE)
            if all_reachable(trial, start):
                return x, y
        return None

    def random_start(self, rng):
        grid = OccupancyGrid()
        for _ in range(500):
            x, y = rng.uniform(-1.7, 1.7), rng.uniform(-1.7, 1.7)
            if grid.circle_free(x, y, 0.10) and all_reachable(grid, (x, y)):
                return x, y, rng.uniform(-math.pi, math.pi)
        return None

    def teleport_robot(self, x, y, heading):
        node = self.robot.getSelf()
        node.getField("translation").setSFVec3f([x, y, 0.0])
        node.getField("rotation").setSFRotation([0, 0, 1, heading])
        node.resetPhysics()

 
    def set_beacon(self, sid, status, glow=True):
        if sid not in self.beacons:
            st = STATION_BY_ID[sid]
            self.beacons[sid] = (self.robot.getFromDef(f"{sid}_LIGHT")
                                 or self.robot.getFromDef(f"{st['node']}.{sid}_LIGHT"))
        node = self.beacons[sid]
        if node is None:
            return
        rgb = list(STATUS_RGB[status])
        lit = glow and status != "Pending"
        node.getField("baseColor").setSFColor(rgb)
        node.getField("emissiveColor").setSFColor(rgb if lit else [0.0, 0.0, 0.0])

    def animate(self, status):
        t = self.robot.getTime()
        gap = BELT_LENGTH / max(1, len(self.belt))
        for i, field in enumerate(self.belt):
            field.setSFVec3f([BELT_START + ((t * BELT_SPEED + i * gap) % BELT_LENGTH),
                              BELT_Y, BELT_Z])
        if self.fan_rotation is not None:
            self.fan_rotation.setSFRotation([1, 0, 0, (t * FAN_SPEED) % (2 * math.pi)])
        on = int(t * 2) % 2 == 0                      # High Priority beacons flash at 1 Hz
        if on != self.blink_on:
            self.blink_on = on
            for sid, stt in status.items():
                if stt == "High Priority":
                    self.set_beacon(sid, stt, glow=on)
