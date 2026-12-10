
import csv
import os
import statistics
from collections import Counter
from datetime import datetime

from config import (OUT_DIR, CSV_PATH, SUMMARY_PATH, TEST_CSV_PATH, TEST_STATION_CSV_PATH,
                    TEST_SUMMARY_PATH, STATUSES)

INSPECTION_FIELDS = [
    "timestamp", "mode", "round", "scenario", "station_id", "equipment", "robot_x", "robot_y",
    "visual_result", "red_area_ratio", "panel_count", "brightness", "contrast",
    "samples_valid", "temperature_C", "vibration_mm_s", "temp_change_C",
    "anomaly_score", "temp_z", "vib_z", "sensor_anomaly", "detected_by",
    "status", "reason"]
TEST_FIELDS = [
    "run", "scenario", "seed", "start_x", "start_y", "start_heading_deg", "obstacles",
    "machine_condition", "stations_inspected", "statuses_correct", "returned_to_dock",
    "mission_time_s", "distance_m", "obstacles_detected", "replans", "realignments",
    "result", "details"]
STATION_FIELDS = [
    "run", "scenario", "station_id", "true_panel", "true_sensor_fault", "visual_result",
    "sensor_anomaly", "detected_by", "expected_status", "robot_status", "correct"]


def now():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def _append(path, fields, row):
    with open(path, "a", newline="") as f:
        csv.DictWriter(f, fieldnames=fields, restval="").writerow(row)


def _new(path, fields):
    with open(path, "w", newline="") as f:
        csv.DictWriter(f, fieldnames=fields).writeheader()


def start_logs(test_mode):
    os.makedirs(OUT_DIR, exist_ok=True)
    _new(CSV_PATH, INSPECTION_FIELDS)
    open(SUMMARY_PATH, "w").close()
    if test_mode:
        _new(TEST_CSV_PATH, TEST_FIELDS)
        _new(TEST_STATION_CSV_PATH, STATION_FIELDS)


def log_inspection(row):
    _append(CSV_PATH, INSPECTION_FIELDS, dict(row, timestamp=now()))


def mission_summary(label, scenario, res):
    counts = {s: sum(1 for v in res["status"].values() if v == s) for s in STATUSES}
    lines = [f"=== MISSION SUMMARY: {label} ({scenario}) ===",
             f"Finished: {now()}",
             f"Mission time (simulated, stops excluded): {res['time']:.1f} s",
             f"Distance travelled: {res['distance']:.2f} m",
             f"Unmapped obstacles detected: {res['detected']}",
             f"Route replans: {res['replans']}   Camera re-alignments: {res['realignments']}",
             f"Returned to dock: {'yes' if res['docked'] else 'no'}"]
    for sid, reason in res["reasons"].items():
        lines.append(f"  {sid}  {reason}")
    lines.append("  ".join(f"{s}: {counts[s]}" for s in STATUSES))
    with open(SUMMARY_PATH, "a") as f:
        f.write("\n".join(lines) + "\n\n")
    return lines


def log_test_run(row, station_rows):
    _append(TEST_CSV_PATH, TEST_FIELDS, row)
    for r in station_rows:
        _append(TEST_STATION_CSV_PATH, STATION_FIELDS, r)


def _prf(pairs):
    """pairs: list of (truth, predicted) booleans -> precision, recall, accuracy, counts."""
    tp = sum(t and p for t, p in pairs)
    fp = sum(p and not t for t, p in pairs)
    fn = sum(t and not p for t, p in pairs)
    tn = sum(not t and not p for t, p in pairs)
    prec = tp / (tp + fp) if tp + fp else 1.0
    rec = tp / (tp + fn) if tp + fn else 1.0
    acc = (tp + tn) / len(pairs) if pairs else 1.0
    return prec, rec, acc, (tp, fp, fn, tn)


def test_summary(runs, stations):

    n = len(runs)
    passed = sum(r["result"] == "PASS" for r in runs)
    correct = sum(s["correct"] == "yes" for s in stations)
    times = [r["mission_time_s"] for r in runs]
    # detectors are scored only where their input was available
    vis = [(s["true_panel"] == "yes", s["visual_result"] == "fault") for s in stations
           if s["visual_result"] in ("fault", "ok", "uncertain")]
    sen = [(s["true_sensor_fault"] == "yes", s["sensor_anomaly"] == "yes") for s in stations
           if s["sensor_anomaly"] in ("yes", "no")]
    vp, vr, va, vc = _prf(vis)
    sp, sr, sa, sc = _prf(sen)
    labels = list(STATUSES)
    matrix = {e: {g: 0 for g in labels} for e in labels}
    for s in stations:
        matrix[s["expected_status"]][s["robot_status"]] += 1

    lines = ["=== TEST SUMMARY ===",
             f"Runs: {n}   Passed: {passed}   Success rate: {100 * passed / n:.0f}%",
             f"Station verdicts correct: {correct}/{len(stations)} "
             f"({100 * correct / len(stations):.1f}%)",
             f"Returned to dock: {sum(r['returned_to_dock'] == 'yes' for r in runs)}/{n}",
             f"Mission time: mean {statistics.mean(times):.1f} s, sd "
             f"{statistics.pstdev(times):.1f} s, range {min(times):.1f}-{max(times):.1f} s",
             f"Distance: mean {statistics.mean(r['distance_m'] for r in runs):.2f} m",
             f"Unmapped obstacles detected: {sum(r['obstacles_detected'] for r in runs)}   "
             f"Replans: {sum(r['replans'] for r in runs)}   "
             f"Camera re-alignments: {sum(r['realignments'] for r in runs)}",
             "",
             f"Vision (warning panel): precision {vp:.2f}  recall {vr:.2f}  accuracy {va:.2f}  "
             f"(TP {vc[0]}, FP {vc[1]}, FN {vc[2]}, TN {vc[3]})",
             f"Sensor anomaly (Isolation Forest + range check): precision {sp:.2f}  "
             f"recall {sr:.2f}  accuracy {sa:.2f}  (TP {sc[0]}, FP {sc[1]}, FN {sc[2]}, TN {sc[3]})",
             "  alarms raised by: " + ", ".join(
                 f"{m} {c}" for m, c in Counter(s["detected_by"] for s in stations
                                                if s["sensor_anomaly"] == "yes").most_common()),
             "",
             "Status confusion matrix (rows = expected, columns = robot):",
             f"{'':<16}" + "".join(f"{l[:14]:>16}" for l in labels)]
    for e in labels:
        lines.append(f"{e:<16}" + "".join(f"{matrix[e][g]:>16}" for g in labels))
    lines.append("")
    for r in runs:
        lines.append(f"Run {r['run']:>2}: {r['scenario']:<16} {r['result']}  "
                     f"time {r['mission_time_s']} s, verdicts {r['statuses_correct']}, "
                     f"dock {r['returned_to_dock']} - {r['details']}")
    with open(TEST_SUMMARY_PATH, "w") as f:
        f.write("\n".join(lines) + "\n")
    return lines, passed
