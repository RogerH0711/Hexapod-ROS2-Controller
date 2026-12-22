"""Fake hv_chase.py output for developing hv_web.py without the robot.

Same (frame, info) pairs that `hv_chase.py --web` hands to pub.publish() every frame
(HexaVision_demo_web_spec v0.2, section 4.2 / 4.4). Plays one scripted round, then repeats:
lost -> search -> chase -> arrived -> aim-L -> walk-L -> stop-L -> KICK-L -> BACK -> ... -> KICK-R
-> LOCK-HOT (overheat) -> unlocked; the second half of each round pretends to be old firmware
(tel.ok = False, no status). Only needs numpy + opencv.

    from hv_info_fake import fake_stream
    for frame, info in fake_stream():          # ~10 per second, forever
        pub.publish(frame, info)

    python3 hv_info_fake.py            # runs hv_web.start(8080) and publishes into it
    python3 hv_info_fake.py --print    # just print a few info dicts as JSON
"""
import json, math, sys, time

import numpy as np
import cv2

W, H = 640, 360
LIFT_IDS = [1, 4, 5, 7, 9, 11]
HIP_IDS = [2, 3, 6, 8, 10, 12]

# (state, seconds, ball cx at start -> end, ball ymin start -> end (None = no ball), vx, w, cmd)
SCRIPT = [
    ("lost", 1.5, None, None, 0.0, 0.0, "W"),
    ("search", 3.0, None, None, 0.0, 0.8, "W"),
    ("turn", 1.5, (560, 380), (40, 40), 0.0, 0.5, "W"),
    ("chase", 5.0, (380, 330), (40, 118), 1.0, 0.1, "W"),
    ("arrived", 1.0, (330, 330), (120, 120), 0.0, 0.0, "W"),
    ("aim-L", 2.0, (330, 272), (120, 120), 0.0, -0.25, "W"),
    ("walk-L", 6.0, (272, 200), (120, 301), 0.8, 0.1, "W"),
    ("stop-L", 0.6, (200, 200), (301, 301), 0.0, 0.0, "W"),
    ("KICK-L", 1.8, (200, 230), (301, 60), 0.0, 0.0, "K L"),
    ("arrived", 1.0, (300, 300), (122, 122), 0.0, 0.0, "W"),
    ("aim-R", 2.0, (300, 446), (122, 122), 0.0, 0.3, "W"),
    ("walk-R", 6.0, (446, 514), (122, 302), 0.8, 0.1, "W"),
    ("stop-R", 0.6, (514, 514), (302, 302), 0.0, 0.0, "W"),
    ("KICK-R", 1.8, (514, 514), (302, 360), 0.0, 0.0, "K R"),
    ("BACK", 1.0, None, None, -0.6, 0.0, "W"),
    ("LOCK-HOT", 4.0, (320, 320), (120, 120), 0.0, 0.0, "W"),
]
AIM = {"L": (270, 200), "R": (445, 514)}       # aim-cx / aim-near as in kick_demo.ipynb
AIM_YMIN, KICK_YMIN = 120, 300


def _lerp(a, b, k):
    return a + (b - a) * k


def _target(leg, ymin):
    a, n = AIM[leg]
    k = min(max((ymin - AIM_YMIN) / (KICK_YMIN - AIM_YMIN), 0.0), 1.2)
    return int(a + (n - a) * k)


def _frame(cx, ymin, rad):
    f = np.full((H, W, 3), (40, 70, 60), np.uint8)              # carpet-ish
    f[:] += np.random.randint(0, 25, (H, W, 1), dtype=np.uint8)
    if cx is not None:
        cv2.circle(f, (int(cx), int(ymin + rad)), int(rad), (200, 90, 20), -1)   # blue ball (BGR)
    return f


def fake_stream(fps=10.0, realtime=True):
    t0 = time.time()
    k_round = 0
    last_sent = last_reply = ""
    n_err = 0
    while True:
        old_fw = k_round % 2 == 1                # every other round: old firmware, no status
        for state, dur, cxs, ys, vx, w, cmd in SCRIPT:
            steps = max(1, int(dur * fps))
            for i in range(steps):
                k = i / max(1, steps - 1)
                now = time.time() - t0
                if cxs is not None:
                    cx = _lerp(*cxs, k)
                    ymin = _lerp(*ys, k)
                    rad = 20 + 0.55 * ymin           # bigger when closer (roughly like the real camera)
                    ymax = min(H - 1, int(ymin + 2 * rad))
                    xmin, xmax = int(cx - rad), int(cx + rad)
                    n = int(math.pi * rad * rad * min(1.0, (H - ymin) / (2 * rad)))
                    has = ymin < H - 5
                else:
                    cx = ymin = None
                    has = False
                frame = _frame(cx if has else None, ymin or 0, rad if has else 0)
                leg = state[-1] if state[-2:] in ("-L", "-R") else "L"
                lock = "HOT" if state == "LOCK-HOT" else ""
                # one command every 2nd frame (200 ms at 10 fps), K only once at the start of KICK
                sent = reply = ""
                uart_ms = None
                if i % 2 == 0:
                    if cmd.startswith("K"):
                        sent = cmd if i == 0 else "PING"
                        reply = "OK KICK" if i == 0 else "PONG"
                    else:
                        sent = f"W {vx:.2f} {w:.2f}"
                        reply = ("ERR LOCK HOT 61" if not old_fw else "ERR 過熱鎖定中") if (lock and vx) else \
                            ("OK WALK" if vx or w else "OK IDLE")
                    uart_ms = 6.5 + np.random.rand()
                    last_sent, last_reply = sent, reply
                    if not reply.startswith("OK") and reply != "PONG":
                        n_err += 1
                hot = 61 if lock else 44 + int(8 * k) if state.startswith("walk") else 44
                tel = {"ok": False, "t0": {}, "t0_age": None, "joints": {}, "j_age": {}} if old_fw else {
                    "ok": True,
                    "t0": {"eng": "1", "mode": "WALK" if vx else "IDLE", "lock": lock or "-", "bat": "11.08",
                           "pct": "29", "max": str(hot), "warn": "60", "sit": "65", "gear": "F"},
                    "t0_age": 0.4,
                    "joints": {**{j: [f"{-85.0 - (5 if j == 1 else 0):.1f}", str(hot if j == 5 else 40)] for j in LIFT_IDS},
                               **{j: [f"{(12.3 if vx else 0.0):.1f}", "36" if j != 10 else "-"] for j in HIP_IDS}},
                    "j_age": {j: 0.8 for j in LIFT_IDS + HIP_IDS}}
                if not old_fw:
                    tel["joints"][10][0] = "-"           # one joint not read yet: page must show "-"
                kick_leg = state in ("aim-L", "walk-L", "stop-L", "KICK-L", "aim-R", "walk-R", "stop-R", "KICK-R")
                info = {
                    "t": now, "found": has, "has_target": has, "n": n if has else 0,
                    "cx": int(cx) if has else None, "cy": int(ymin + rad) if has else None,
                    "bbox": [xmin, int(ymin), xmax, ymax] if has else [0, 0, 0, 0],
                    "bbox_w": xmax - xmin + 1 if has else 0, "fill": 0.66 if has else 0.0,
                    "state": state, "vx": vx, "w": w, "sent": sent, "reply": reply,
                    "last_sent": last_sent, "last_reply": last_reply, "go": True, "kick_mode": "leg",
                    "leg_next": leg,
                    "target_cx": _target(leg, ymin if has else AIM_YMIN) if kick_leg or state == "arrived" else _target(leg, AIM_YMIN),
                    "kick_ymin": KICK_YMIN, "fps": fps, "frame_ms": 96.0,
                    "timing": {"fill": 35.9, "ctrl": 0.2, "dma": 1.6, "wait_done": 1.3, "read": 0.2, "total": 39.2},
                    "uart_ms": uart_ms, "n_err": n_err, "lock": lock, "tel": tel,
                }
                yield frame, info
                if realtime:
                    time.sleep(1.0 / fps)
        k_round += 1


if __name__ == "__main__":
    if "--print" in sys.argv:
        for i, (fr, inf) in enumerate(fake_stream(realtime=False)):
            if i % 25 == 0:
                print(json.dumps(inf, ensure_ascii=False))
            if i > 200:
                break
        sys.exit(0)
    import hv_web
    pub = hv_web.start(port=8080)
    print("fake info -> hv_web on :8080, Ctrl+C to stop")
    try:
        for fr, inf in fake_stream():
            pub.publish(fr, inf)
    except KeyboardInterrupt:
        pass
    finally:
        pub.close()
