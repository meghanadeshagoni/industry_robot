# Industry Guard AI - Meghana Deshagoni
import math
import os
import random
import sys

WEBOTS_HOME = os.environ.get("WEBOTS_HOME", "")
if not WEBOTS_HOME:
    for path in (os.path.expandvars(r"%LOCALAPPDATA%\Programs\Webots"),
                 r"C:\Program Files\Webots"):
        if os.path.isdir(path):
            WEBOTS_HOME = path
            break
if WEBOTS_HOME:
    os.environ["WEBOTS_HOME"] = WEBOTS_HOME
    sys.path.append(os.path.join(WEBOTS_HOME, "lib", "controller", "python"))

import cv2
import numpy as np
from controller import Supervisor

import reporting
from anomaly import ConditionMonitor, aggregate
from config import (MAX_SPEED, CRUISE_SPEED, TURN_GAIN, ACCEL, WAYPOINT_TOL, GOAL_TOL,
                    FRONT_THRESHOLD, OBSTACLE_AHEAD, OBSTACLE_RADIUS, SENSOR_BEARING,
                    HUD_EVERY, SAMPLES_PER_VISIT, STATIONS, HOME, HOME_HEADING, DOCK_HEADING,
                    TEST_SCENARIOS, IMG_ROOT, MAP_DIR, OUT_DIR, BASELINE_CSV, parse_settings)
from decision import classify, explain, expected_status
from display import Hud, save_mission_map
from factory import Factory, generate_baseline
from navigation import OccupancyGrid, plan
from vision import analyse_frame, save_evidence


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v):
    return max(-MAX_SPEED, min(MAX_SPEED, v))


class IndustryGuard:
    def __init__(self):
        self.robot = Supervisor()
        self.ts = int(self.robot.getBasicTimeStep())
        self.cfg = parse_settings(self.robot.getCustomData())

        self.lm = self.robot.getDevice("left wheel motor")
        self.rm = self.robot.getDevice("right wheel motor")
        for m in (self.lm, self.rm):
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.cmd = [0.0, 0.0]
        self.ps = [self.robot.getDevice(f"ps{i}") for i in range(8)]
        for s in self.ps:
            s.enable(self.ts)
        self.cam = self.robot.getDevice("camera")
        self.gps = self.robot.getDevice("gps")
        self.imu = self.robot.getDevice("inertial unit")
        for dev in (self.cam, self.gps, self.imu):
            dev.enable(self.ts)
        self.leds = [self.robot.getDevice(f"led{i}") for i in range(10)]
        self.kb = self.robot.getKeyboard()
        self.kb.enable(self.ts)

        if not os.path.exists(BASELINE_CSV):
            print("[ANOMALY] Healthy baseline file missing - regenerating it")
            generate_baseline(BASELINE_CSV)
        self.monitor = ConditionMonitor.from_file(BASELINE_CSV)
        self.factory = Factory(self.robot)
        self.hud = Hud(self.robot.getDevice("display"))

        self.paused = not self.cfg["autostart"]
        self.paused_time = 0.0
        self.prev_keys = set()
        self.recheck_now = False
        self.end_requested = False

        self.round, self.test_total = 0, self.cfg["runs"]
        self.scenario, self.inject = self.cfg["mode"], {}
        self.rng = random.Random(7)
        self.history = {}
        self.task = "Initialising"
        self.step_count = 0
        self.img_dir = os.path.join(IMG_ROOT, "startup")
        self.reset_mission_state()

        for _ in range(10):
            self.tick()
        self.hud.build_background(self.grid)
        for s in STATIONS:
            self.factory.set_beacon(s["id"], "Pending")
        self.set_led(8, 1)

    def reset_mission_state(self):
        self.grid = OccupancyGrid()
        self.status = {s["id"]: "Pending" for s in STATIONS}
        self.reasons = {}
        self.visual = {}
        self.sensor = {}
        self.method = {}
        self.trail, self.path_world, self.detected = [], [], []
        self.distance, self.replans, self.realignments = 0.0, 0, 0
        self.blocked_sensor = 0

    def tick(self):
        if self.robot.step(self.ts) == -1:
            raise SystemExit
        self.step_count += 1
        self.handle_keys()
        if self.paused:
            self.hold_while_paused()
        x, y, _ = self.pose()
        if not math.isnan(x):
            if not self.trail:
                self.trail.append((x, y))
            elif math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.02:
                self.distance += math.hypot(x - self.trail[-1][0], y - self.trail[-1][1])
                self.trail.append((x, y))
        self.factory.animate(self.status)
        if self.step_count % HUD_EVERY == 0:
            self.draw_hud()

    def wait(self, seconds):
        for _ in range(int(seconds * 1000 / self.ts)):
            self.tick()

    def hold_while_paused(self):
        """STOP: wheels off and the mission frozen exactly where it is until G is pressed."""
        self.lm.setVelocity(0.0)
        self.rm.setVelocity(0.0)
        n = 0
        while self.paused:
            if self.robot.step(self.ts) == -1:
                raise SystemExit
            self.paused_time += self.ts / 1000.0
            self.handle_keys()
            self.factory.animate(self.status)
            n += 1
            if n % HUD_EVERY == 0:
                self.draw_hud()
        self.lm.setVelocity(self.cmd[0])          # carry on with the same motion
        self.rm.setVelocity(self.cmd[1])

    def handle_keys(self):
        keys, k = set(), self.kb.getKey()
        while k != -1:
            keys.add(k & 0xFFFF)
            k = self.kb.getKey()
        new_keys, self.prev_keys = keys - self.prev_keys, keys    # react once per press
        for k in new_keys:
            c = chr(k).upper() if 0 < k < 128 else ""
            if c == "S" or (c == " " and not self.paused):
                if not self.paused:
                    self.paused = True
                    print("[CONTROL] Robot STOPPED - press G (or SPACE) to start again")
            elif c in ("G", " ") and self.paused:
                self.paused = False
                print("[CONTROL] Robot STARTED")
            elif c == "R":
                self.recheck_now = True
                print("[CONTROL] Re-check requested - next round starts as soon as possible")
            elif c == "E":
                self.end_requested = True
                print("[CONTROL] Patrol will end after the current round")

    def draw_hud(self):
        header = (f"TEST {self.round}/{self.test_total}" if self.cfg["mode"] == "test"
                  else f"{self.cfg['mode'].upper()} R{self.round}")
        self.hud.draw({"pose": self.pose(), "status": self.status, "trail": self.trail,
                       "path": self.path_world, "detected": self.detected, "task": self.task,
                       "header": header, "paused": self.paused,
                       "time": self.robot.getTime(), "distance": self.distance})

    def pose(self):
        x, y, _ = self.gps.getValues()
        return x, y, self.imu.getRollPitchYaw()[2]

    def front_obstacle(self):
        """Index of the front IR sensor that sees something closer than ~6 cm, or None."""
        value, idx = max((self.ps[i].getValue(), i) for i in (0, 1, 6, 7))
        return idx if value > FRONT_THRESHOLD else None

    def capture(self, sid):
        raw = self.cam.getImage()
        if not raw:
            return None
        img = np.frombuffer(raw, np.uint8).reshape((self.cam.getHeight(), self.cam.getWidth(), 4))
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
        if self.inject.get("camera") == sid:
            img = np.zeros_like(img)                       
        return img

    def set_speed(self, left, right, smooth=True):
        target = [clip(left), clip(right)]
        if smooth:                                        
            for i in range(2):
                self.cmd[i] += max(-ACCEL, min(ACCEL, target[i] - self.cmd[i]))
        else:
            self.cmd = target
        self.lm.setVelocity(self.cmd[0])
        self.rm.setVelocity(self.cmd[1])

    def brake(self):
        while abs(self.cmd[0]) > 0.05 or abs(self.cmd[1]) > 0.05:
            self.set_speed(0, 0)
            self.tick()
        self.set_speed(0, 0, smooth=False)

    def set_led(self, i, value):
        if 0 <= i < len(self.leds) and self.leds[i] is not None:
            self.leds[i].set(value)

    def rotate_to(self, target_yaw, tol=0.04):
        for _ in range(int(10000 / self.ts)):
            self.tick()
            err = wrap_angle(target_yaw - self.pose()[2])
            if abs(err) < tol:
                break
            s = max(0.6, min(2.5, 4.0 * abs(err))) * (1 if err > 0 else -1)
            self.set_speed(-s, s, smooth=False)
        self.set_speed(0, 0, smooth=False)

    def drive_to(self, goal, final):
        tol = GOAL_TOL if final else WAYPOINT_TOL
        for _ in range(int(60000 / self.ts)):
            self.tick()
            x, y, yaw = self.pose()
            dist = math.hypot(goal[0] - x, goal[1] - y)
            err = wrap_angle(math.atan2(goal[1] - y, goal[0] - x) - yaw)
            if dist < tol or (final and dist < 0.06 and abs(err) > 1.0):
                if final:
                    self.brake()
                return "ARRIVED"
            sensor = self.front_obstacle()
            if sensor is not None:
                self.set_speed(0, 0, smooth=False)
                self.blocked_sensor = sensor
                return "BLOCKED"
            if abs(err) > 1.9:                            
                s = 2.5 if err > 0 else -2.5
                self.set_speed(-s, s)
            else:
                base = CRUISE_SPEED * max(0.0, math.cos(err))
                if final:                                  
                    base = min(base, max(1.0, CRUISE_SPEED * dist / 0.25))
                self.set_speed(base - TURN_GAIN * err, base + TURN_GAIN * err)
        self.set_speed(0, 0, smooth=False)
        return "TIMEOUT"

    def back_up(self, seconds=1.2):
        self.set_speed(-3.0, -3.0, smooth=False)
        for _ in range(int(seconds * 1000 / self.ts)):
            self.tick()
        self.set_speed(0, 0, smooth=False)

  
    def mark_obstacle(self):
       
        x, y, yaw = self.pose()
        bearing = SENSOR_BEARING.get(self.blocked_sensor, 0.0)
        ox = x + OBSTACLE_AHEAD * math.cos(yaw + bearing)
        oy = y + OBSTACLE_AHEAD * math.sin(yaw + bearing)
        self.grid.add_circle(ox, oy, OBSTACLE_RADIUS)
        if all(math.hypot(ox - a, oy - b) > 0.15 for a, b in self.detected):
            self.detected.append((ox, oy))
        print(f"  [SENSORS] Unmapped obstacle near ({ox:.2f}, {oy:.2f}) - map updated, replanning")
        self.task = "Obstacle detected! Replanning"
        self.hud.build_background(self.grid)

    def navigate(self, goal, label):
        """Plan with A*, drive the waypoints, replan when blocked. True = goal reached."""
        for attempt in range(1, 8):
            if self.grid.blocked(*self.grid.to_cell(*goal)):
                print(f"  [A*] {label}: target point is blocked")
                return False
            x, y, _ = self.pose()
            path, waypoints = plan(self.grid, (x, y), goal)
            if path is None:
                print(f"  [A*] No path to {label} (attempt {attempt}); backing up")
                self.back_up(0.6)
                continue
            self.path_world = list(waypoints)
            print(f"  [A*] Route to {label}: {len(path)} grid cells -> "
                  f"{len(waypoints)} smoothed waypoints")
            for i, wp in enumerate(waypoints):
                result = self.drive_to(wp, final=(i == len(waypoints) - 1))
                if result != "ARRIVED":
                    self.replans += 1
                    if result == "BLOCKED":
                        self.mark_obstacle()
                        self.back_up()
                    else:
                        print("  [NAV] Waypoint timeout; replanning")
                    break
                self.path_world = waypoints[i + 1:]
            else:
                self.path_world = []
                return True
        return False

   
    def face(self, st):
        x, y, _ = self.pose()
        self.rotate_to(math.atan2(st["pos"][1] - y, st["pos"][0] - x))

    def realign(self, st, why):
        """AI result -> action: a poor or unclear view makes the robot reposition and look again."""
        self.realignments += 1
        print(f"  [VISION] {why} - re-aligning with {st['id']} and looking again")
        self.task = f"Re-aligning with {st['id']}"
        self.back_up(0.4)
        self.navigate(st["inspect"], st["id"])
        self.face(st)
        self.wait(0.3)

    def look(self, st):
        """Capture and analyse frames until the view is clear (fault or ok)."""
        sid, result, frame = st["id"], None, None
        for attempt in range(2):
            for _ in range(2):
                frame = self.capture(sid)
                if frame is None:
                    self.wait(0.3)
                    continue
                result = analyse_frame(frame)
                if result["visual"] in ("fault", "ok"):
                    save_evidence(frame, result, sid, self.img_dir)
                    return result
                if result["visual"] == "uncertain":
                    break
                print(f"  [CAMERA] {result['reason']} - retrying")
                self.wait(0.4)
            if attempt == 0:
                self.realign(st, result["reason"] if result else "no camera frame")
        if frame is not None and result is not None:
            save_evidence(frame, result, sid, self.img_dir)
        return result or {"visual": "unusable", "reason": "no camera frame", "red_ratio": "",
                          "panels": [], "brightness": "", "contrast": ""}

    def measure(self, st):
        """Take several readings, keep the median of the valid ones, run the Isolation Forest."""
        sid = st["id"]
        for attempt in range(2):
            samples = self.factory.read_sensors(sid, self.rng, SAMPLES_PER_VISIT,
                                                fail=self.inject.get("sensor") == sid)
            temp, vib, n_valid = aggregate(samples)
            if temp is not None:
                return temp, vib, n_valid, self.monitor.assess(sid, temp, vib)
            print(f"  [SENSORS] Only {n_valid}/{SAMPLES_PER_VISIT} valid readings - reading again")
            self.wait(0.5)
        return None, None, n_valid, None

    def scan_animation(self, seconds):
        steps = int(seconds * 1000 / self.ts)
        for k in range(steps):
            for i in range(8):
                self.set_led(i, 1 if i == (k // 3) % 8 else 0)
            self.tick()
        for i in range(8):
            self.set_led(i, 0)

    def inspect(self, st):
        sid = st["id"]
        self.task = f"Inspecting {sid} {st['equipment']}"
        self.face(st)
        x, y, _ = self.pose()
        self.status[sid] = "Scanning"
        self.factory.set_beacon(sid, "Scanning")
        self.scan_animation(1.0)

        vision = self.look(st)
        temp, vib, n_valid, sensor = self.measure(st)

        notes = []
        if vision["visual"] in ("unusable", "uncertain"):
            notes.append(f"visual check incomplete ({vision['visual']})")
        if sensor is None:
            notes.append("sensor reading failed")
        visual_fault = vision["visual"] == "fault"
        anomaly = bool(sensor and sensor["anomaly"])
        status = classify(visual_fault, anomaly, evidence_complete=not notes)
        reason = explain(status, vision["reason"],
                         sensor["reason"] if sensor else "no valid readings", notes)

        change = ""
        if temp is not None:
            if sid in self.history:
                change = round(temp - self.history[sid], 2)
            self.history[sid] = temp
        self.status[sid], self.reasons[sid] = status, reason
        self.visual[sid] = vision["visual"]
        self.sensor[sid] = "yes" if anomaly else ("no" if sensor else "failed")
        self.method[sid] = sensor["method"] if sensor else ""
        self.factory.set_beacon(sid, status)
        reporting.log_inspection({
            "mode": self.cfg["mode"], "round": self.round, "scenario": self.scenario,
            "station_id": sid, "equipment": st["equipment"],
            "robot_x": round(x, 3), "robot_y": round(y, 3),
            "visual_result": vision["visual"], "red_area_ratio": vision["red_ratio"],
            "panel_count": len(vision["panels"]), "brightness": vision["brightness"],
            "contrast": vision["contrast"], "samples_valid": n_valid,
            "temperature_C": temp, "vibration_mm_s": vib, "temp_change_C": change,
            "anomaly_score": sensor["score"] if sensor else "",
            "temp_z": sensor["z_temp"] if sensor else "", "vib_z": sensor["z_vib"] if sensor else "",
            "sensor_anomaly": anomaly if sensor else "",
            "detected_by": sensor["method"] if sensor else "", "status": status, "reason": reason})
        print(f"  [INSPECT] {sid} {st['equipment']}: T={temp} C, V={vib} mm/s -> {reason}")
        self.wait(0.5)

   
    def run_mission(self, label):
        """Visit every station, inspect it and return to the dock."""
        self.reset_mission_state()
        self.img_dir = os.path.join(IMG_ROOT, label)
        for s in STATIONS:
            self.factory.set_beacon(s["id"], "Pending")
        self.hud.build_background(self.grid)
        t0, p0 = self.robot.getTime(), self.paused_time
        print(f"\n=== Industry Guard AI: {label} started ===")
        for st in STATIONS:
            sid = st["id"]
            self.task = f"Navigating to {sid} {st['equipment']}"
            print(f"\n-> Heading to {sid} ({st['equipment']})")
            if self.navigate(st["inspect"], sid):
                self.inspect(st)
                continue
            print(f"  [NAV] {sid} unreachable; logged as Not Inspected")
            self.status[sid] = "Not Inspected"
            self.reasons[sid] = "Not Inspected - station could not be reached"
            self.visual[sid] = self.sensor[sid] = "not inspected"
            self.factory.set_beacon(sid, "Not Inspected")
            reporting.log_inspection({"mode": self.cfg["mode"], "round": self.round,
                                      "scenario": self.scenario, "station_id": sid,
                                      "equipment": st["equipment"], "status": "Not Inspected",
                                      "reason": self.reasons[sid]})

        self.task = "Returning to charging dock"
        print("\n-> No stations left. Returning to charging dock")
        docked = self.navigate(HOME, "DOCK")
        if docked:
            self.rotate_to(DOCK_HEADING)
        self.task = "Docked" if docked else "Mission complete (not docked)"
        res = {"docked": docked, "time": self.robot.getTime() - t0 - (self.paused_time - p0),
               "distance": self.distance, "detected": len(self.detected),
               "replans": self.replans, "realignments": self.realignments,
               "status": dict(self.status), "reasons": dict(self.reasons),
               "visual": dict(self.visual), "sensor": dict(self.sensor),
               "method": dict(self.method)}
        print("\n" + "\n".join(reporting.mission_summary(label, self.scenario, res)))
        save_mission_map(os.path.join(MAP_DIR, f"{label}.png"), f"Industry Guard AI - {label}",
                         self.grid, self.trail, self.detected, self.status)
        self.draw_hud()
        return res

  
    def wait_for_next_round(self):
        remaining = self.cfg["interval"]
        print(f"\n[PATROL] Docked. Next re-check in {remaining:.0f} s "
              f"(R = re-check now, S = stop, E = end patrol)")
        while remaining > 0 and not self.recheck_now and not self.end_requested:
            self.task = f"Docked - next patrol in {remaining:3.0f}s"
            self.tick()                              # tick() blocks while stopped,
            remaining -= self.ts / 1000.0            # so the countdown pauses too
        self.recheck_now = False

    def run_patrol(self, max_rounds):
        while True:
            self.round += 1
            self.scenario = "patrol"
            if self.round > 1:
                changes = self.factory.evolve_condition(self.rng)
                x, y, _ = self.pose()
                layout = self.factory.place_obstacles(self.rng, (x, y))
                print(f"\n[SIMULATION] Round {self.round}: machine changes (hidden from the "
                      f"robot): {', '.join(changes) or 'none'}")
                print(f"[SIMULATION] New obstacle layout: {layout}")
            self.run_mission(f"round_{self.round:02d}")
            if self.end_requested or (max_rounds and self.round >= max_rounds):
                break
            self.wait_for_next_round()
            if self.end_requested:
                break
        print("\n[PATROL] Patrol finished - robot parked at the dock")
        self.task = "Patrol finished - docked"

    def setup_test_run(self, name, opts):
        """Prepare the world for one test run. Returns (start pose, obstacle text)."""
        if name == "baseline":
            self.factory.set_condition_baseline()
            start = (HOME[0], HOME[1], HOME_HEADING)
            layout = self.factory.restore_obstacles()
        else:
            self.factory.randomise_condition(self.rng)
            start = self.factory.random_start(self.rng) or (HOME[0], HOME[1], HOME_HEADING)
            layout = self.factory.place_obstacles(self.rng, start[:2], opts.get("blocked"))
        self.set_speed(0, 0, smooth=False)
        self.factory.teleport_robot(*start)        # obstacles first, so the robot never lands in one
        for _ in range(5):
            self.tick()
        return start, layout

    def run_tests(self):
        scenarios = list(TEST_SCENARIOS[:self.cfg["runs"]])
        scenarios += [("random", {})] * (self.cfg["runs"] - len(scenarios))
        self.test_total = len(scenarios)
        runs, stations = [], []
        for run, (name, opts) in enumerate(scenarios, 1):
            self.round, self.scenario, self.inject = run, name, dict(opts)
            seed = 100 + run
            self.rng = random.Random(seed)
            self.history = {}
            print(f"\n[TEST] Run {run}/{len(scenarios)}: {name} (seed {seed})")
            start, layout = self.setup_test_run(name, opts)
            condition = self.factory.describe()
            print(f"[SIMULATION] Machine condition (hidden from the robot): {condition}")
            print(f"[SIMULATION] Obstacles: {layout}")
            res = self.run_mission(f"test_{run:02d}_{name}")

            wrong, rows = [], []
            for st in STATIONS:
                sid = st["id"]
                truth = self.factory.truth(sid)
                exp, got = expected_status(truth, self.inject, sid), res["status"][sid]
                if exp != got:
                    wrong.append(f"{sid} expected {exp} got {got}")
                rows.append({"run": run, "scenario": name, "station_id": sid,
                             "true_panel": "yes" if truth["panel"] else "no",
                             "true_sensor_fault": "yes" if truth["sensor_fault"] else "no",
                             "visual_result": res["visual"][sid],
                             "sensor_anomaly": res["sensor"][sid],
                             "detected_by": res["method"].get(sid, ""),
                             "expected_status": exp, "robot_status": got,
                             "correct": "yes" if exp == got else "no"})
            inspected = sum(v != "Not Inspected" for v in res["status"].values())
            row = {"run": run, "scenario": name, "seed": seed,
                   "start_x": round(start[0], 2), "start_y": round(start[1], 2),
                   "start_heading_deg": round(math.degrees(start[2])), "obstacles": layout,
                   "machine_condition": condition,
                   "stations_inspected": f"{inspected}/{len(STATIONS)}",
                   "statuses_correct": f"{len(STATIONS) - len(wrong)}/{len(STATIONS)}",
                   "returned_to_dock": "yes" if res["docked"] else "no",
                   "mission_time_s": round(res["time"], 1), "distance_m": round(res["distance"], 2),
                   "obstacles_detected": res["detected"], "replans": res["replans"],
                   "realignments": res["realignments"],
                   "result": "PASS" if not wrong and res["docked"] else "FAIL",
                   "details": "; ".join(wrong) or "all statuses as expected"}
            reporting.log_test_run(row, rows)
            runs.append(row)
            stations += rows
            print(f"[TEST] Run {run}: {row['result']} - {row['details']}")
        self.inject = {}
        lines, passed = reporting.test_summary(runs, stations)
        print("\n" + "\n".join(lines))
        self.task = f"Tests done: {passed}/{len(runs)} passed"

    def run(self):
        mode = self.cfg["mode"]
        reporting.start_logs(mode == "test")
        print(f"[SETTINGS] mode={mode} interval={self.cfg['interval']:.0f}s "
              f"rounds={self.cfg['rounds'] or 'unlimited'} runs={self.cfg['runs']}")
        print("[CONTROL] Click the 3D view, then: S = stop, G = start, SPACE = toggle, "
              "R = re-check now, E = end patrol")
        if self.paused:
            print("[CONTROL] Waiting - press G to start the robot")
            self.task = "Waiting - press G to start"
            self.tick()
        if mode == "test":
            self.run_tests()
        else:
            self.run_patrol(max_rounds=1 if mode == "single" else self.cfg["rounds"])
        print(f"\nOutputs saved in: {OUT_DIR}")
        self.draw_hud()
        while True:
            self.tick()


if __name__ == "__main__":
    try:
        IndustryGuard().run()
    except SystemExit:
        pass
