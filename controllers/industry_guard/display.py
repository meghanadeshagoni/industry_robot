import math
import os

import cv2
import numpy as np

from config import ARENA_HALF, MAP_PX, FIXTURES, STATIONS, HOME, STATUS_HEX, STATUS_BGR, SHORT


def w2p(x, y, size=MAP_PX):
    k = size / (2 * ARENA_HALF)
    return int((x + ARENA_HALF) * k), int((ARENA_HALF - y) * k)


def station_rect(st, size=MAP_PX):
    (cx, cy), (sx, sy) = st["pos"], st["size"]
    return w2p(cx - sx / 2, cy + sy / 2, size), w2p(cx + sx / 2, cy - sy / 2, size)


class Hud:
    def __init__(self, display):
        self.d = display
        self.bg = None
        if self.d:
            self.d.setFont("Arial", 10, True)

    def build_background(self, grid):
        d = self.d
        if d is None:
            return
        d.setColor(0x0B1118)
        d.fillRectangle(0, 0, d.getWidth(), d.getHeight())
        d.setColor(0x15212C)
        for k in range(9):
            v = int(k * (MAP_PX - 1) / 8)
            d.drawLine(v, 0, v, MAP_PX - 1)
            d.drawLine(0, v, MAP_PX - 1, v)
        n, s = grid.n, MAP_PX / grid.n
        d.setColor(0x223140)
        for r in range(n):
            row, c = grid.grid[r], 0
            while c < n:
                if row[c]:
                    c0 = c
                    while c < n and row[c]:
                        c += 1
                    d.fillRectangle(int(c0 * s), int((n - 1 - r) * s),
                                    max(1, int(round((c - c0) * s))), max(1, int(round(s))))
                else:
                    c += 1
        d.setColor(0x5B6B7A)
        for cx, cy, sx, sy in FIXTURES:
            (x0, y0), (x1, y1) = w2p(cx - sx / 2, cy + sy / 2), w2p(cx + sx / 2, cy - sy / 2)
            d.fillRectangle(x0, y0, max(1, x1 - x0), max(1, y1 - y0))
        hx, hy = w2p(*HOME)
        d.setColor(0x1DB954)
        d.drawRectangle(hx - 5, hy - 5, 10, 10)
        if self.bg is not None:
            d.imageDelete(self.bg)
        self.bg = d.imageCopy(0, 0, MAP_PX, MAP_PX)

    def draw(self, s):
        d = self.d
        if d is None or self.bg is None or math.isnan(s["pose"][0]):
            return
        x, y, yaw = s["pose"]
        d.imagePaste(self.bg, 0, 0, False)
        d.setColor(0xFF8C00)
        for ox, oy in s["detected"]:
            px, py = w2p(ox, oy)
            d.fillOval(px, py, 5, 5)
        for st in STATIONS:
            (x0, y0), (x1, y1) = station_rect(st)
            d.setColor(STATUS_HEX[s["status"][st["id"]]])
            d.fillRectangle(x0, y0, max(2, x1 - x0), max(2, y1 - y0))
            d.setColor(0xFFFFFF)
            d.drawText(st["id"], x0 + 1, y0 + 1)
        trail = s["trail"]
        if len(trail) > 1:
            d.setColor(0xE8EEF2)
            pts = trail[::max(1, len(trail) // 200)] + [trail[-1]]
            for a, b in zip(pts, pts[1:]):
                d.drawLine(*w2p(*a), *w2p(*b))
        if s["path"]:
            d.setColor(0x00E5FF)
            pts = [(x, y)] + s["path"]
            for a, b in zip(pts, pts[1:]):
                d.drawLine(*w2p(*a), *w2p(*b))
        px, py = w2p(x, y)
        d.setColor(0xFFD400)
        d.fillOval(px, py, 4, 4)
        d.drawLine(px, py, px + int(10 * math.cos(yaw)), py - int(10 * math.sin(yaw)))
        if s["paused"]:
            d.setColor(0xFF2222)
            d.fillRectangle(40, MAP_PX // 2 - 14, MAP_PX - 80, 28)
            d.setColor(0xFFFFFF)
            d.drawText("STOPPED - press G", 62, MAP_PX // 2 - 6)

        W, H = d.getWidth(), d.getHeight()
        d.setColor(0x0B1118)
        d.fillRectangle(0, MAP_PX, W, H - MAP_PX)
        d.setColor(0xFF4444 if s["paused"] else 0x00E5FF)
        d.drawText(f"INDUSTRY GUARD AI | {s['header']}" + ("  STOPPED" if s["paused"] else ""),
                   4, MAP_PX + 4)
        d.setColor(0xFFFFFF)
        d.drawText(s["task"][:36], 4, MAP_PX + 18)
        d.setColor(0x9FB0C0)
        d.drawText(f"t={s['time']:6.1f}s   dist={s['distance']:5.2f} m", 4, MAP_PX + 32)
        for i, st in enumerate(STATIONS):
            stt = s["status"][st["id"]]
            d.setColor(STATUS_HEX[stt])
            d.drawText(f"{st['id']} {SHORT[stt]}", 4 + (i % 2) * 118, MAP_PX + 48 + (i // 2) * 13)
        d.setColor(0x6F8293)
        d.drawText("S stop  G start  R re-check", 4, MAP_PX + 94)
        d.drawText("E end patrol  (click 3D view)", 4, MAP_PX + 108)


def save_mission_map(path, title, grid, trail, detected, status):
    S = 5
    size = grid.n * S
    P = lambda x, y: w2p(x, y, size)
    img = np.full((size, size, 3), (24, 17, 11), np.uint8)
    for i in range(9):
        v = int(i * (size - 1) / 8)
        cv2.line(img, (v, 0), (v, size - 1), (44, 33, 21), 1)
        cv2.line(img, (0, v), (size - 1, v), (44, 33, 21), 1)
    occ = np.kron(np.flipud(grid.grid), np.ones((S, S), np.uint8)).astype(bool)
    img[occ] = (64, 49, 34)
    for cx, cy, sx, sy in FIXTURES:
        cv2.rectangle(img, P(cx - sx / 2, cy + sy / 2), P(cx + sx / 2, cy - sy / 2),
                      (122, 107, 91), -1)
    for ox, oy in detected:
        cv2.circle(img, P(ox, oy), 9, (0, 140, 255), -1)
    if len(trail) > 1:
        cv2.polylines(img, [np.array([P(x, y) for x, y in trail], np.int32)], False,
                      (242, 238, 232), 2, cv2.LINE_AA)
    for st in STATIONS:
        stt = status[st["id"]]
        cv2.rectangle(img, *station_rect(st, size), STATUS_BGR[stt], -1)
        text = f"{st['id']} {SHORT[stt]}"
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
        ix, iy = P(*st["inspect"])
        cv2.putText(img, text, (min(max(2, ix - tw // 2), size - tw - 2), min(iy + th + 12, size - 24)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    hx, hy = P(*HOME)
    cv2.rectangle(img, (hx - 8, hy - 8), (hx + 8, hy + 8), (84, 185, 29), 2)
    cv2.putText(img, title, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 229, 0), 1, cv2.LINE_AA)
    cv2.putText(img, "white: robot trail   orange: unmapped obstacles", (8, size - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1, cv2.LINE_AA)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img)
