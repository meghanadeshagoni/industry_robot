def classify(visual_fault, sensor_anomaly, evidence_complete=True):
    if visual_fault and sensor_anomaly:
        return "High Priority"
    if visual_fault or sensor_anomaly:
        return "Check Required"
    if not evidence_complete:
        return "Check Required"
    return "Normal"


def explain(status, visual_reason, sensor_reason, notes):
    parts = [f"vision: {visual_reason}", f"sensors: {sensor_reason}"] + list(notes)
    return f"{status} - " + " | ".join(parts)


def expected_status(truth, inject, sid):
    """Ground truth used ONLY by test mode to score the robot (the robot never sees it)."""
    if inject.get("blocked") == sid:
        return "Not Inspected"
    camera_ok = inject.get("camera") != sid
    sensor_ok = inject.get("sensor") != sid
    return classify(truth["panel"] and camera_ok, truth["sensor_fault"] and sensor_ok,
                    evidence_complete=camera_ok and sensor_ok)
