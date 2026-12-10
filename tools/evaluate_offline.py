

import argparse
import csv
import glob
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "controllers", "industry_guard"))

import cv2                                                      # noqa: E402
import numpy as np                                              # noqa: E402

import config                                                   # noqa: E402
from anomaly import ConditionMonitor, aggregate, load_baseline  # noqa: E402
from decision import classify                                   # noqa: E402
from factory import visit_samples, OVERHEAT_RANGE, VIBRATION_RANGE   # noqa: E402
from navigation import OccupancyGrid, astar                     # noqa: E402
from vision import analyse_frame                                # noqa: E402

OUT = []


def say(line=""):
    print(line)
    OUT.append(line)


def evaluate_anomaly(visits=200, seed=999):
    mon = ConditionMonitor(load_baseline(config.BASELINE_CSV))
    rng = random.Random(seed)
    cases = {"healthy": lambda: (0.0, 1.0),
             "overheating": lambda: (rng.uniform(*OVERHEAT_RANGE), 1.0),
             "vibration": lambda: (0.0, rng.uniform(*VIBRATION_RANGE)),
             "mild overheating (+14..18 C)": lambda: (rng.uniform(14, 18), 1.0),
             "mild vibration (x2.0..2.4)": lambda: (0.0, rng.uniform(2.0, 2.4))}
    say("1. ANOMALY DETECTION - fresh validation data "
        f"({visits} visits x {len(config.STATIONS)} machines per case, seed {seed})")
    say(f"   {'case':<30}{'forest only':>14}{'forest + range':>16}")
    for name, make in cases.items():
        forest = combined = 0
        for st in config.STATIONS:
            x = []
            for _ in range(visits):
                o, v = make()
                t, vb, _ = aggregate(visit_samples(st, rng, o, v, config.SAMPLES_PER_VISIT))
                x.append((t, vb))
            x = np.array(x)
            scores = mon.models[st["id"]].decision_function(x)
            lo, hi = mon.envelope[st["id"]]
            outside = np.any((x < lo) | (x > hi), axis=1)
            forest += int((scores < 0).sum())
            combined += int(((scores < 0) | outside).sum())
        n = visits * len(config.STATIONS)
        label = "false alarm rate" if name == "healthy" else "detection rate"
        say(f"   {name:<30}{100 * forest / n:>12.1f} %{100 * combined / n:>14.1f} %   ({label})")
    say()


def evaluate_decision():
    say("2. DECISION RULES")
    cases = [(True, True, True, "High Priority"), (True, False, True, "Check Required"),
             (False, True, True, "Check Required"), (False, False, True, "Normal"),
             (False, False, False, "Check Required"), (True, True, False, "High Priority")]
    ok = 0
    for vis, sen, complete, want in cases:
        got = classify(vis, sen, complete)
        ok += got == want
        say(f"   visual={vis!s:<5} sensor={sen!s:<5} complete={complete!s:<5} -> {got:<15}"
            f"{'OK' if got == want else 'WRONG (expected ' + want + ')'}")
    say(f"   {ok}/{len(cases)} correct")
    say()


def evaluate_astar():
    say("3. A* ROUTES ON THE KNOWN MAP")
    grid = OccupancyGrid()
    targets = [("DOCK", config.HOME)] + [(s["id"], s["inspect"]) for s in config.STATIONS]
    total = found = 0
    for a, pa in targets:
        for b, pb in targets:
            if a == b:
                continue
            total += 1
            found += astar(grid, grid.nearest_free(grid.to_cell(*pa)), grid.to_cell(*pb)) is not None
    say(f"   routes found between all target pairs: {found}/{total}")
    say()


def evaluate_images(folder):
    say(f"4. VISION ON SAVED FRAMES ({folder})")
    labels = {}
    for path in glob.glob(os.path.join(folder, "**", "test_station_results.csv"), recursive=True):
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                labels[(f"test_{int(r['run']):02d}_{r['scenario']}", r["station_id"])] = \
                    r["true_panel"] == "yes"
    frames = sorted(glob.glob(os.path.join(folder, "**", "S?_1_raw.png"), recursive=True))
    tp = fp = fn = tn = 0
    for path in frames:
        run, sid = os.path.basename(os.path.dirname(path)), os.path.basename(path)[:2]
        if (run, sid) not in labels:
            continue
        found = analyse_frame(cv2.imread(path))["visual"] == "fault"
        truth = labels[(run, sid)]
        tp += truth and found
        fp += found and not truth
        fn += truth and not found
        tn += not truth and not found
    n = tp + fp + fn + tn
    if n:
        say(f"   frames scored: {n}   TP {tp}  FP {fp}  FN {fn}  TN {tn}   "
            f"accuracy {(tp + tn) / n:.3f}")
    else:
        say("   no labelled frames found")
    say()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", help="folder with saved inspection images to score")
    args = ap.parse_args()
    say("Industry Guard AI - offline evaluation")
    say()
    evaluate_anomaly()
    evaluate_decision()
    evaluate_astar()
    if args.images:
        evaluate_images(args.images)
    with open(os.path.join(HERE, "offline_evaluation.txt"), "w") as f:
        f.write("\n".join(OUT) + "\n")
