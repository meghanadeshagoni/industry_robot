

import os

import cv2
import numpy as np

from config import (MIN_BRIGHTNESS, MAX_BRIGHTNESS, MIN_CONTRAST, RED_HSV_RANGES,
                    MIN_PANEL_AREA, MIN_RECTANGULARITY, MIN_PANEL_ASPECT, UNCERTAIN_RED)

KERNEL = np.ones((3, 3), np.uint8)


def image_quality(gray):
    """Return (ok, brightness, contrast, reason). Bad frames are not analysed."""
    brightness, contrast = float(gray.mean()), float(gray.std())
    if brightness < MIN_BRIGHTNESS:
        return False, brightness, contrast, "too dark"
    if brightness > MAX_BRIGHTNESS:
        return False, brightness, contrast, "over-exposed"
    if contrast < MIN_CONTRAST:
        return False, brightness, contrast, "no detail (blank frame)"
    return True, brightness, contrast, ""


def red_mask(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in RED_HSV_RANGES:
        mask |= cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)


def find_panels(mask):
    """Contours that look like a warning panel: big enough, rectangular and wider than tall."""
    h, w = mask.shape
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    panels = []
    for c in contours:
        area = cv2.contourArea(c)
        x, y, bw, bh = cv2.boundingRect(c)
        if area < MIN_PANEL_AREA * w * h or bh == 0:
            continue
        rectangularity = area / float(bw * bh)
        aspect = bw / float(bh)
        if rectangularity >= MIN_RECTANGULARITY and aspect >= MIN_PANEL_ASPECT:
            panels.append({"contour": c, "box": (x, y, bw, bh), "area": area,
                           "rectangularity": rectangularity, "aspect": aspect})
    return panels


def analyse_frame(bgr):
    """Analyse one BGR frame. Returns a dict with the visual result and its features."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok, brightness, contrast, why = image_quality(gray)
    result = {"gray": gray, "brightness": round(brightness, 1), "contrast": round(contrast, 1),
              "red_ratio": 0.0, "panels": [], "mask": None}
    if not ok:
        result.update(visual="unusable", reason=f"camera frame {why}")
        return result

    mask = red_mask(bgr)
    red_ratio = cv2.countNonZero(mask) / float(mask.size)
    panels = find_panels(mask)
    result.update(mask=mask, red_ratio=round(red_ratio, 4), panels=panels)
    if panels:
        biggest = max(p["area"] for p in panels) / mask.size
        result.update(visual="fault",
                      reason=f"red warning panel detected ({biggest * 100:.1f}% of view)")
    elif red_ratio >= UNCERTAIN_RED:
        result.update(visual="uncertain",
                      reason=f"red area {red_ratio * 100:.1f}% but no clear panel shape")
    else:
        result.update(visual="ok", reason="no warning signs visible")
    return result


def save_evidence(bgr, result, station_id, img_dir):
    """Save the processing steps so every verdict can be checked by a person."""
    os.makedirs(img_dir, exist_ok=True)
    annotated = bgr.copy()
    h = annotated.shape[0]
    for p in result["panels"]:
        x, y, bw, bh = p["box"]
        cv2.drawContours(annotated, [p["contour"]], -1, (0, 255, 0), 1)
        cv2.rectangle(annotated, (x, y), (x + bw - 1, y + bh - 1), (0, 255, 255), 1)
    cv2.putText(annotated, f"{station_id} VISUAL {result['visual'].upper()}", (3, 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
    cv2.putText(annotated, f"red {result['red_ratio'] * 100:.1f}%  panels {len(result['panels'])}",
                (3, h - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
    cv2.imwrite(os.path.join(img_dir, f"{station_id}_1_raw.png"), bgr)
    cv2.imwrite(os.path.join(img_dir, f"{station_id}_2_gray.png"), result["gray"])
    if result["mask"] is not None:
        cv2.imwrite(os.path.join(img_dir, f"{station_id}_3_red_mask.png"), result["mask"])
    cv2.imwrite(os.path.join(img_dir, f"{station_id}_4_annotated.png"), annotated)
