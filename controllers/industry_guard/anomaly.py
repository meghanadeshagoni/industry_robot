

import csv
import statistics

import numpy as np
from sklearn.ensemble import IsolationForest

from config import (BASELINE_CSV, IFOREST_TREES, IFOREST_CONTAMINATION, TEMP_RANGE,
                    VIB_RANGE, MIN_VALID_SAMPLES)

Z_REPORT = 3.0        
ENVELOPE_MARGIN = 1.0  


def reading_valid(temp, vib):
    """False for NaN (all comparisons with NaN are False) and physically impossible values."""
    return TEMP_RANGE[0] < temp < TEMP_RANGE[1] and VIB_RANGE[0] <= vib < VIB_RANGE[1]


def aggregate(samples):
    """Median of the valid samples (robust to a single noisy reading).
    Returns (temp, vib, n_valid) or (None, None, n_valid) if too few are valid."""
    valid = [(t, v) for t, v in samples if reading_valid(t, v)]
    if len(valid) < MIN_VALID_SAMPLES:
        return None, None, len(valid)
    return (round(statistics.median(t for t, _ in valid), 2),
            round(statistics.median(v for _, v in valid), 2), len(valid))


def load_baseline(path=BASELINE_CSV):
    data = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            data.setdefault(row["station_id"], []).append(
                (float(row["temperature_C"]), float(row["vibration_mm_s"])))
    return data


class ConditionMonitor:
    def __init__(self, baseline):
        self.models, self.stats, self.envelope = {}, {}, {}
        for sid, rows in baseline.items():
            x = np.array(rows)
            model = IsolationForest(n_estimators=IFOREST_TREES,
                                    contamination=IFOREST_CONTAMINATION, random_state=42)
            model.fit(x)
            self.models[sid] = model
            mean, sd = x.mean(axis=0), x.std(axis=0)
            self.stats[sid] = (mean, sd)
            self.envelope[sid] = (x.min(axis=0) - ENVELOPE_MARGIN * sd,
                                  x.max(axis=0) + ENVELOPE_MARGIN * sd)

    @classmethod
    def from_file(cls, path=BASELINE_CSV):
        baseline = load_baseline(path)
        print(f"[ANOMALY] Isolation Forest trained per machine on "
              f"{sum(len(v) for v in baseline.values())} healthy readings "
              f"({', '.join(f'{k}:{len(v)}' for k, v in sorted(baseline.items()))})")
        return cls(baseline)

    def assess(self, sid, temp, vib):
        """Returns dict(anomaly, method, score, z_temp, z_vib, reason)."""
        x = np.array([[temp, vib]])
        score = float(self.models[sid].decision_function(x)[0])
        forest = score < 0
        lo, hi = self.envelope[sid]
        outside = bool(np.any(x[0] < lo) or np.any(x[0] > hi))
        (mt, mv), (st, sv) = self.stats[sid]
        z_t, z_v = (temp - mt) / st, (vib - mv) / sv
        method = " + ".join(m for m, on in (("isolation forest", forest),
                                            ("outside healthy range", outside)) if on)
        if not method:
            reason = "temperature and vibration within this machine's normal range"
        else:
            parts = []
            if abs(z_t) >= Z_REPORT:
                parts.append(f"temperature {temp:.1f} C is {z_t:+.1f} sd from normal {mt:.1f} C")
            if abs(z_v) >= Z_REPORT:
                parts.append(f"vibration {vib:.2f} mm/s is {z_v:+.1f} sd from normal {mv:.2f}")
            reason = ("; ".join(parts) or "unusual combination of temperature and vibration") \
                + f" [{method}, score {score:+.3f}]"
        return {"anomaly": bool(method), "method": method or "none", "score": round(score, 4),
                "z_temp": round(z_t, 1), "z_vib": round(z_v, 1), "reason": reason}
