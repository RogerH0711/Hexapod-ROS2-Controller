"""HexaVision ball chase on PYNQ-Z2: camera -> PL (vision_core) -> W commands to the ESP32.

ROG Eye S (YUYV 640x360) -> pl_driver.VisionCore (PR #14 hexavision.bit)
-> axi_uartlite_0 (0x42C00000, Pmod A Pin3, one-wire half duplex, 115200) -> hexapod_fw.
The ESP32 must run hexapod_fw with the PYNQ link (pynq_link.cpp): PING / W <vx> <w> / STOP / STATS.

Run on the board (Jupyter Terminal):
    source /etc/profile.d/pynq_venv.sh
    cd <this folder>
    python3 hv_chase.py              # DRY RUN: camera + PING only, prints the W it WOULD send
    python3 hv_chase.py --go         # really sends W (robot must be standing; web page "站立")
    python3 hv_chase.py --go --no-search   # never turn on the spot when the ball is lost
Ctrl+C sends STOP. If this script dies, the ESP32 watchdog stops walking after 500 ms anyway.
Every tick is written to chase_<time>.csv in this folder.
"""
import argparse, csv, glob, os, shutil, signal, subprocess, sys, time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser()
ap.add_argument("--go", action="store_true", help="really send W commands (default: dry run)")
ap.add_argument("--dev", default=None)
ap.add_argument("--exposure", type=int, default=156)
ap.add_argument("--wb", type=int, default=6000)
ap.add_argument("--h", type=int, nargs=2, default=[105, 120])
ap.add_argument("--s", type=int, nargs=2, default=[160, 255])
ap.add_argument("--v", type=int, nargs=2, default=[25, 255])
ap.add_argument("--period", type=float, default=0.2, help="seconds between W commands (watchdog is 0.5)")
ap.add_argument("--stop-w", type=int, default=200, help="bbox width at which we stop walking forward")
ap.add_argument("--stop-hyst", type=int, default=25, help="once arrived, start walking again only when bbox width < stop_w - this")
ap.add_argument("--min-w", type=int, default=35, help="bbox width needed to count as the ball")
ap.add_argument("--min-n", type=int, default=1000, help="... or this many pixels")
ap.add_argument("--min-fill", type=float, default=0.35, help="pixels / bbox area; a ball is ~0.6-0.78, scattered noise is far lower")
ap.add_argument("--vx", type=float, default=0.8, help="forward speed when the ball is far (0..1); hip swing = vx * 40 deg total")
ap.add_argument("--vx-min", type=float, default=0.4, help="never chase slower than this: below ~0.3 the hips barely move (walks on the spot)")
ap.add_argument("--slow-w", type=int, default=0, help="start slowing down (vx -> vx-min) only once the bbox is this wide (0 = --min-w, i.e. slow down the whole way)")
ap.add_argument("--kp", type=float, default=0.8, help="turn gain: w = kp * (cx-320)/320")
ap.add_argument("--wmax", type=float, default=0.6, help="max turn rate")
ap.add_argument("--dead", type=float, default=0.08, help="no turning inside this |error|")
ap.add_argument("--turn-first", type=float, default=0.45, help="|error| above this: turn in place, no forward")
ap.add_argument("--no-search", action="store_true", help="ball lost: just W 0 0")
ap.add_argument("--search-w", type=float, default=0.25, help="turn rate while searching")
ap.add_argument("--search-after", type=float, default=1.5, help="seconds lost before searching")
ap.add_argument("--search-max", type=float, default=10.0, help="give up searching after this many seconds")
ap.add_argument("--flip-turn", action="store_true", help="swap left/right if the robot turns away")
ap.add_argument("--show", action="store_true",
                help="Jupyter (%%run): live camera view with bbox / state / target lines, updated in place; fewer text lines")
ap.add_argument("--show-ms", type=int, default=300, help="--show: update the picture at most this often (ms)")
ap.add_argument("--show-scale", type=float, default=0.75, help="--show: picture size (1 = 640x360)")
ap.add_argument("--no-tel", action="store_true", help="do not ask the ESP32 for status (T 0/1/2)")
ap.add_argument("--tel-every", type=int, default=2, help="ask one status part (T 0, T 1, T 2 in turn) every N W periods")
ap.add_argument("--web", action="store_true",
                help="also publish every frame + info to hv_web.py (teammate's web page, separate process)")
ap.add_argument("--web-port", type=int, default=8080, help="--web: port for hv_web.start()")
ap.add_argument("--max-sec", type=float, default=0, help="stop after this many seconds (0 = until Ctrl+C)")
ap.add_argument("--kick", action="store_true", help="when arrived and centred, charge forward to push the ball, then chase again")
ap.add_argument("--kick-vx", type=float, default=1.0, help="forward speed of the charge")
ap.add_argument("--kick-push", type=float, default=2.5, help="keep charging this long after the ball disappears under the camera")
ap.add_argument("--kick-max", type=float, default=10.0, help="longest a charge may last")
ap.add_argument("--kick-back", type=float, default=2.0, help="after the charge, walk backwards this long (stops early once the ball is seen)")
ap.add_argument("--kick-back-vx", type=float, default=0.6, help="backwards speed")
ap.add_argument("--kick-aim", type=float, default=0.15, help="|cx error| (0..1) that counts as centred")
ap.add_argument("--kick-hold", type=float, default=0.6, help="must stay arrived and centred this long before kicking")
ap.add_argument("--kick-cool", type=float, default=2.0, help="no new kick for this long after one")
ap.add_argument("--kick-mode", choices=["charge", "leg"], default="charge",
                help="charge: walk through the ball (old --kick); leg: stop, line the ball up with a front foot, "
                     "send K L / K R, alternating feet (needs hexapod_fw with the K command)")
ap.add_argument("--kick-first", choices=["L", "R"], default="L", help="leg mode: which front foot kicks first")
ap.add_argument("--aim-cx-l", type=int, default=250, help="leg mode: ball cx when it sits in front of the LEFT front foot (measure!)")
ap.add_argument("--aim-cx-r", type=int, default=390, help="leg mode: ball cx when it sits in front of the RIGHT front foot (measure!)")
ap.add_argument("--kick-w", type=int, default=0, help="leg mode: bbox width needed before kicking (0 = same as --stop-w)")
ap.add_argument("--kick-tol", type=int, default=25, help="leg mode: |cx - aim-cx| in px that counts as lined up")
ap.add_argument("--kick-turn-min", type=float, default=0.15, help="leg mode: smallest turn rate while lining up (below ~0.1 it barely turns)")
ap.add_argument("--kick-wait", type=float, default=1.8, help="leg mode: seconds to wait after K before walking again")
ap.add_argument("--kick-ymin", type=int, default=300,
                help="leg mode: after lining up, walk on (steering) until the ball's top edge (median ymin) "
                     "reaches this row, or the ball leaves the bottom of the frame; then stop and kick. 0 = kick where lined up")
ap.add_argument("--kick-approach-vx", type=float, default=0.8, help="leg mode: forward speed of that approach (>= ~0.3 or it steps in place)")
ap.add_argument("--kick-approach-max", type=float, default=20.0,
                help="leg mode: give up the approach after this many seconds (no kick, line up again)")
ap.add_argument("--walk-trim", type=float, default=0.1, help="leg mode: turn rate added while walking straight (+ = right) to cancel drift")
ap.add_argument("--walk-kp", type=float, default=2.0, help="leg mode: steering gain while approaching: w = trim + walk-kp*(cx-target)/320")
ap.add_argument("--walk-wmax", type=float, default=0.3, help="leg mode: max |turn rate| while approaching")
ap.add_argument("--aim-ymin", type=int, default=120, help="leg mode: ball ymin at which --aim-cx-l/-r hold (about the --stop-w distance)")
ap.add_argument("--aim-near-l", type=int, default=126, help="leg mode: LEFT foot target cx when ymin = --kick-ymin (geometry guess)")
ap.add_argument("--aim-near-r", type=int, default=514, help="leg mode: RIGHT foot target cx when ymin = --kick-ymin (geometry guess)")
ap.add_argument("--kick-leg-back", type=float, default=1.0,
                help="leg mode: after the kick, if the ball is not in view, walk backwards this long "
                     "(at --kick-back-vx, stops early once seen), then search")
A = ap.parse_args()
if A.kick_mode == "leg":
    A.kick = True
THRESH = dict(h=tuple(A.h), s=tuple(A.s), v=tuple(A.v))
W, H = 640, 360

import numpy as np
import cv2
from pynq import Overlay, allocate, Clocks
import pl_driver as D


def sh(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception as e:
        return f"({e})"


# ------------------------------------------------------------------ overlay (once, for both IPs)
ol = Overlay(os.path.join(HERE, "hexavision.bit"))
Clocks.fclk0_mhz = 100.0                    # this board leaves FCLK0 at 62.5 MHz
print(f"FCLK0 = {Clocks.fclk0_mhz:.3f} MHz")
if abs(Clocks.fclk0_mhz - 100) > 1:
    sys.exit("FCLK0 is not 100 MHz, stop")
core = D.VisionCore(ol.vision_core_0, ol.axi_dma_0, allocate, thresh=THRESH)
uart = ol.axi_uartlite_0
print("UART Lite at", hex(ol.ip_dict.get("axi_uartlite_0", {}).get("phys_addr", 0)))

# ------------------------------------------------------------------ UART link (same as esp32_echo_test.py)
RX_FIFO, TX_FIFO, STAT, CTRL = 0x0, 0x4, 0x8, 0xC
RX_VALID, TX_FULL = 1 << 0, 1 << 3


def read_until(n_or_newline, timeout):
    buf, t_end = bytearray(), time.time() + timeout
    while time.time() < t_end:
        if uart.read(STAT) & RX_VALID:
            b = uart.read(RX_FIFO) & 0xFF
            buf.append(b)
            if n_or_newline is None and b == 0x0A:
                break
            if isinstance(n_or_newline, int) and len(buf) >= n_or_newline:
                break
    return bytes(buf)


def flush_rx():
    uart.write(CTRL, 0b11)                  # reset FIFOs
    read_until(10_000, 0.05)


def transact(line, timeout=0.3):
    """Send one line, swallow our own echo, return (echo_ok, reply)."""
    data = (line + "\n").encode()
    echo, i, t_end = bytearray(), 0, time.time() + timeout
    while len(echo) < len(data) and time.time() < t_end:
        st = uart.read(STAT)
        if st & RX_VALID:
            echo.append(uart.read(RX_FIFO) & 0xFF)
        elif i < len(data) and not st & TX_FULL:
            uart.write(TX_FIFO, data[i])
            i += 1
    reply = read_until(None, timeout)
    return bytes(echo) == data, reply.decode("utf-8", errors="replace").strip()


flush_rx()
for k in range(5):
    ok, rep = transact("PING")
    print(f"PING -> {rep!r} (echo_ok={ok})")
    if rep == "PONG":
        break
    flush_rx()
    time.sleep(0.2)
else:
    sys.exit("no PONG: is hexapod_fw (with pynq_link) on the ESP32, HAT switch on ESP32, "
             "wire Pmod A Pin3 <-> HAT Pin10 and GND? (USB console: 'link on')")
print("ESP32:", transact("STATS")[1])

# ------------------------------------------------------------------ camera
devs = sorted(glob.glob("/dev/video*"), key=lambda p: int(p.replace("/dev/video", "") or 0))
HAVE_V4L2CTL = shutil.which("v4l2-ctl") is not None


def open_cam(dev):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    ok, f = cap.read()
    if not ok or f is None:
        cap.release()
        return None
    return cap


def apply_controls(cap, dev):
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
    cap.set(cv2.CAP_PROP_EXPOSURE, A.exposure)
    cap.set(cv2.CAP_PROP_AUTO_WB, 0)
    cap.set(cv2.CAP_PROP_WB_TEMPERATURE, A.wb)
    if HAVE_V4L2CTL:
        sh(f"v4l2-ctl -d {dev} -c auto_exposure=1 -c exposure_auto=1")
        sh(f"v4l2-ctl -d {dev} -c exposure_time_absolute={A.exposure} -c exposure_absolute={A.exposure}")
        sh(f"v4l2-ctl -d {dev} -c white_balance_automatic=0 -c white_balance_temperature_auto=0")
        sh(f"v4l2-ctl -d {dev} -c white_balance_temperature={A.wb}")


cap = dev = None
for d in ([A.dev] if A.dev else devs):
    cap = open_cam(d)
    if cap:
        dev = d
        break
if cap is None:
    sys.exit("no camera gives frames (another script still running? kill it first)")
apply_controls(cap, dev)
for _ in range(15):
    cap.read()
apply_controls(cap, dev)                  # some UVC cams reset controls when streaming starts
for _ in range(5):
    cap.read()
print(f"camera {dev}: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}")


def grab():
    ok, f = cap.read()
    if not ok or f is None:
        raise RuntimeError("camera read failed")
    if f.shape[:2] != (H, W):
        f = cv2.resize(f, (W, H), interpolation=cv2.INTER_AREA)
    return f


# ------------------------------------------------------------------ control
def clamp(x, lo, hi):
    return max(lo, min(hi, x))


hist = deque(maxlen=3)                    # last 3 detections: (cx, bbox_w, n, ymax)
last_seen_t, last_side = 0.0, 1.0
prev = None                               # (cx, n) of the previous frame
was_arrived = False
last_err = 0.0


def fill(r):
    if not r.has_target:
        return 0.0
    return r.n / float((r.xmax - r.xmin + 1) * (r.ymax - r.ymin + 1))


def decide(r, now):
    """Return (vx, w, state) from one FrameResult."""
    global last_seen_t, last_side, prev
    bw = r.xmax - r.xmin + 1 if r.has_target else 0
    seen = r.has_target and fill(r) >= A.min_fill and (bw >= A.min_w or r.n >= A.min_n)
    if seen:
        hist.append((r.cx, bw, r.n, r.ymax))
        last_seen_t = now
    elif r.has_target and (ref := hist[-1][::2] if hist else (prev if r.n >= A.min_n else None)) \
            and 0.7 * ref[1] <= r.n <= 1.4 * ref[1] and abs(r.cx - ref[0]) < 60:
        # A few stray pixels (often in the top rows) stretch the bbox, so fill drops, but the
        # centroid is still the ball's. Same pixel count and nearly the same cx as the last
        # frame we kept (or, with nothing kept yet, as the previous frame and n >= min_n)
        # -> keep the ball: use this cx, and estimate the width from the pixel count
        # (ball blob measured n ~= 0.75 * w^2), so the distance still updates.
        hist.append((r.cx, int((r.n / 0.75) ** 0.5), r.n, r.ymax))
        last_seen_t = now
    elif hist and now - last_seen_t > 0.4:
        hist.clear()                      # stale: do not steer on old frames
    prev = (r.cx, r.n) if r.has_target else None

    if not hist:
        lost = now - last_seen_t if last_seen_t else 1e9
        if A.no_search or lost < A.search_after or lost > A.search_after + A.search_max:
            return 0.0, 0.0, "lost"
        return 0.0, A.search_w * last_side, "search"

    cx = float(np.median([h[0] for h in hist]))
    bw_med = float(np.median([h[1] for h in hist]))
    err = (cx - W / 2) / (W / 2)                    # -1 (left) .. +1 (right)
    if A.flip_turn:
        err = -err
    global last_err, was_arrived
    last_err = err
    last_side = 1.0 if err >= 0 else -1.0
    w = 0.0 if abs(err) < A.dead else clamp(A.kp * err, -A.wmax, A.wmax)

    stop_at = A.stop_w - A.stop_hyst if was_arrived else A.stop_w   # hysteresis: no chase/arrived flicker
    edge_at = H - 1 - (15 if was_arrived else 0)    # same idea for "touches the bottom row"
    near_edge = max(h[3] for h in hist) >= edge_at  # very close (also a sliver leaving the bottom)
    was_arrived = bw_med >= stop_at or near_edge
    if was_arrived:
        return 0.0, w, "arrived"
    if abs(err) > A.turn_first:
        return 0.0, w, "turn"
    # slow down as the ball grows: vx at min_w, down to vx_min near stop_w
    slow_from = A.slow_w or A.min_w                 # full --vx until the bbox is this wide
    k = clamp((A.stop_w - bw_med) / max(1, A.stop_w - slow_from), 0.0, 1.0)
    return A.vx_min + (A.vx - A.vx_min) * k, w, "chase"


kick_state, kick_t, aim_since, kick_gone_t = "", 0.0, None, None


def kick_filter(vx, w, state, now, r):
    """--kick: arrived + centred for kick_hold s -> charge at kick_vx until the ball has
    gone under the camera (bottom edge, then gone), push kick_push s more, then back up
    kick_back s so the ball comes back into view, then cool down."""
    global kick_state, kick_t, aim_since, kick_gone_t
    seen = r.has_target and r.n >= 300
    if kick_state == "kick" and now - kick_t >= A.kick_max:
        # ball still at our feet -> no need to back up, just pause and aim again
        kick_state, kick_t = ("cool" if seen else "back"), now
    if kick_state == "kick":
        if seen and state in ("chase", "turn") and now - kick_t > 1.0:
            kick_state, kick_t = "cool", now          # ball rolled away ahead: just chase it
            return vx, w, state
        if seen:
            kick_gone_t = None
            # steer a little while the ball is still visible
            return A.kick_vx, (w if abs(last_err) > A.dead else 0.0), "KICK"
        if kick_gone_t is None:
            kick_gone_t = now
        if now - kick_gone_t < A.kick_push:
            return A.kick_vx, 0.0, "KICK"
        kick_state, kick_t = "back", now
    if kick_state == "back":
        if now - kick_t < A.kick_back and not (seen and state != "arrived"):
            return -A.kick_back_vx, 0.0, "BACK"
        kick_state, kick_t = "cool", now
    if kick_state == "cool" and now - kick_t >= A.kick_cool:
        kick_state = ""
    if kick_state == "" and state == "arrived" and abs(last_err) <= A.kick_aim:
        if aim_since is None:
            aim_since = now
        elif now - aim_since >= A.kick_hold:
            kick_state, kick_t, aim_since, kick_gone_t = "kick", now, None, None
            return A.kick_vx, 0.0, "KICK"
        return 0.0, w, "aim"
    aim_since = None
    return vx, w, state


# ------------------------------------------------------------------ leg kick (alternating front feet)
leg_next = A.kick_first
leg_cmd = None            # a K command waiting to be sent instead of W
leg_state, leg_t = "", 0.0
last_reply = ""
leg_obs = deque(maxlen=5)  # recent good detections (ymin, cx, ymax): median kills one-frame outliers
leg_obs_t = 0.0
leg_last = None            # last (median ymin, median cx, max ymax) seen, kept after the ball vanishes
leg_info = ""


leg_ref = None             # (n, cx, ymin) of the last frame we kept (ymin may be an estimate)
# ball bbox width -> ymin (top edge) while the whole ball is in view; from the camera geometry
# (f ~585 px, tilt ~19 deg, camera ~24.7 cm up, ball ~15 cm). Only differences are used, so the
# absolute error does not matter much.
_W2Y = ([141, 166, 193, 210, 225, 254, 267, 289, 314, 333], [79, 98, 119, 132, 144, 169, 181, 203, 229, 251])


def ymin_from_n(n):
    return float(np.interp((n / 0.75) ** 0.5, *_W2Y))


def leg_observe(r, now):
    """Keep good detections. A frame with stray pixels at the top edge (huge bbox, low fill) but the
    same pixel count and nearly the same cx as the last kept one is still the ball: its ymin is
    rubbish, so estimate it from the last kept ymin plus the change the pixel count implies
    (or just hold it while the ball is cut off by the bottom edge, where n no longer grows)."""
    global leg_obs_t, leg_last, leg_ref
    if r.has_target and r.n >= A.min_n and fill(r) >= 0.25:
        leg_obs.append((r.ymin, r.cx, r.ymax))
        leg_obs_t = now
        leg_ref = (r.n, r.cx, r.ymin)
    elif r.has_target and r.n >= A.min_n and leg_ref and now - leg_obs_t < 1.0 \
            and 0.7 * leg_ref[0] <= r.n <= 1.4 * leg_ref[0] and abs(r.cx - leg_ref[1]) < 60:
        if r.ymax >= H - 6:
            ym = leg_ref[2]
        else:
            ym = max(leg_ref[2], leg_ref[2] + ymin_from_n(r.n) - ymin_from_n(leg_ref[0]))
        ym = int(round(ym))
        leg_obs.append((ym, r.cx, r.ymax))
        leg_obs_t = now
        leg_ref = (r.n, r.cx, ym)
    elif leg_obs and now - leg_obs_t > 0.4:
        leg_obs.clear()
    if leg_obs:
        ys = sorted(o[0] for o in leg_obs)
        cs = sorted(o[1] for o in leg_obs)
        leg_last = (ys[len(ys) // 2], cs[len(cs) // 2], max(o[2] for o in leg_obs))


def leg_target(ymin):
    """Ball cx that puts it in front of the next foot. The foot is a fixed distance off the centre
    line, so in the image it moves outwards as the ball gets closer (ymin grows): straight line
    from (aim-ymin, aim-cx) to (kick-ymin, aim-near)."""
    a, n = (A.aim_cx_l, A.aim_near_l) if leg_next == "L" else (A.aim_cx_r, A.aim_near_r)
    if A.kick_ymin <= A.aim_ymin:
        return float(a)
    k = clamp((ymin - A.aim_ymin) / float(A.kick_ymin - A.aim_ymin), 0.0, 1.2)
    return a + (n - a) * k


def leg_turn(err_px):
    k = err_px / (W / 2)
    return A.kp * (-k if A.flip_turn else k)


def leg_reached(now):
    """Approach: (vx, w, state) to keep walking, or None once close enough. Raises nothing;
    sets leg_state = '' itself on timeout / ball gone."""
    global leg_state, aim_since
    if leg_obs:
        ym, cx, _ = leg_last
        if ym >= A.kick_ymin:
            return None
        err = (cx - leg_target(ym)) / (W / 2)
        wt = clamp(A.walk_trim + A.walk_kp * (-err if A.flip_turn else err), -A.walk_wmax, A.walk_wmax)
    else:
        # ball gone (no target / too few pixels for 0.4 s): only counts as "slid out under the
        # camera" if its last top edge was already close to kick-ymin
        if leg_last and leg_last[0] >= A.kick_ymin - 60:
            return None
        if now - leg_obs_t > 0.6:
            print("  approach: ball lost far from the feet -> line up again")
            leg_state, aim_since = "", None
            return "abort"
        wt = A.walk_trim
    if now - leg_t > A.kick_approach_max:
        print(f"  approach: {A.kick_approach_max:.0f}s and ymin still {leg_last[0] if leg_last else '-'} "
              f"< {A.kick_ymin} -> no kick, line up again")
        leg_state, aim_since = "", None
        return "abort"
    return A.kick_approach_vx, wt, "walk-" + leg_next


def leg_go_stop(now):
    global leg_state, leg_t, leg_info
    leg_state, leg_t = "stop", now
    if leg_last:
        ym, cx, _ = leg_last
        leg_info = f"ymin={ym} cx={cx} target={leg_target(ym):.0f}"
    else:
        leg_info = "ball not seen"
    return 0.0, 0.0, "stop-" + leg_next


def leg_filter(vx, w, state, now, r):
    """arrived -> turn in place until the ball sits in front of the next foot -> walk on, steering
    the ball onto that foot's line, until its top edge reaches kick-ymin (or it leaves the bottom
    of the frame) -> W 0 0 until the ESP32 says OK IDLE -> K L/R -> wait kick_wait (send PING) ->
    ball not in view: back up kick_leg_back s -> cool -> other foot."""
    global leg_next, leg_cmd, leg_state, leg_t, aim_since, last_seen_t
    leg_observe(r, now)
    if leg_state == "walk":
        res = leg_reached(now)
        if res is None:
            return leg_go_stop(now)
        if res != "abort":
            return res
    if leg_state == "stop":
        # waiting for the gait to finish its last step; a real reply says OK IDLE
        if (A.go and last_reply == "OK IDLE") or (not A.go and now - leg_t > 0.6):
            leg_cmd, leg_state, leg_t = "K " + leg_next, "kick", now
            print(f"  >>> K {leg_next}: {leg_info}")
            return 0.0, 0.0, "KICK-" + leg_next
        return 0.0, 0.0, "stop-" + leg_next
    if leg_state == "kick":
        if now - leg_t < A.kick_wait:
            return 0.0, 0.0, "KICK-" + leg_next
        leg_next = "R" if leg_next == "L" else "L"
        leg_state, leg_t = ("back" if state in ("lost", "search") and A.kick_leg_back > 0 else "cool"), now
    if leg_state == "back":
        if now - leg_t < A.kick_leg_back and state in ("lost", "search"):
            return -A.kick_back_vx, 0.0, "BACK"
        leg_state, leg_t = "cool", now
        if state in ("lost", "search"):
            last_seen_t = now - A.search_after    # still nothing: start searching right away
    if leg_state == "cool":
        if now - leg_t < A.kick_cool:
            return vx, w, state
        leg_state = ""
    bw = r.xmax - r.xmin + 1 if r.has_target else 0
    need_w = A.kick_w or A.stop_w
    near = r.has_target and r.ymax >= H - 6          # cut off by the bottom edge: close, w unreliable
    if state != "arrived" or (bw < need_w - A.stop_hyst and not near):
        aim_since = None
        return vx, w, state
    ym, cx = (leg_last[0], leg_last[1]) if leg_obs else (r.ymin, r.cx)
    err_px = cx - leg_target(ym)
    if abs(err_px) > A.kick_tol:
        aim_since = None
        wt = clamp(leg_turn(err_px), -A.wmax, A.wmax)
        if abs(wt) < A.kick_turn_min:
            wt = A.kick_turn_min if wt > 0 else -A.kick_turn_min
        return 0.0, wt, "aim-" + leg_next
    if aim_since is None:
        aim_since = now
    if now - aim_since < A.kick_hold:
        return 0.0, 0.0, "aim-" + leg_next
    aim_since = None
    if A.kick_ymin > 0 and ym < A.kick_ymin:
        leg_state, leg_t = "walk", now
        res = leg_reached(now)
        if res is not None and res != "abort":
            return res
        if res == "abort":
            return 0.0, 0.0, "aim-" + leg_next
    return leg_go_stop(now)                          # already close (e.g. after a miss): no extra steps


# ------------------------------------------------------------------ ESP32 status (T 0/1/2) and safety lock
# Needs hexapod_fw with the T command; older firmware answers ERR UNKNOWN -> we stop asking and show "-".
tel = {"ok": None, "fails": 0, "t0": {}, "t0_t": 0.0, "joints": {}, "j_t": {}, "part": 0, "n": 0}
LIFT_IDS = [1, 4, 5, 7, 9, 11]            # = config.h (leg 1..6); only used to lay out the table
HIP_IDS = [2, 3, 6, 8, 10, 12]
lock = ""                                 # "HOT" / "BAT" while the ESP32 is locked: no W (except 0 0) and no K


def tel_parse(rep_, now):
    if rep_.startswith("T0 "):
        tel["t0"] = dict(kv.split("=", 1) for kv in rep_.split()[1:] if "=" in kv)
        tel["t0_t"] = now
        return True
    if rep_.startswith(("T1 ", "T2 ")):
        for tok in rep_.split()[1:]:
            parts = tok.split(":")
            if len(parts) == 3 and parts[0].isdigit():
                tel["joints"][int(parts[0])] = (parts[1], parts[2])
                tel["j_t"][int(parts[0])] = now
        return True
    return False


def tel_poll(now):
    """Ask for one part. Returns the reply (or "")."""
    if A.no_tel or tel["ok"] is False:
        return ""
    part = tel["part"]
    _, rep_ = transact(f"T {part}")
    if tel_parse(rep_, now):
        tel["ok"], tel["fails"] = True, 0
        tel["part"] = (part + 1) % 3
    else:
        tel["fails"] += 1
        if tel["ok"] is None and tel["fails"] >= 2:
            tel["ok"] = False
            print(f"  ESP32 has no status command (T -> {rep_!r}); showing '-' (flash the newer hexapod_fw for it)")
    return rep_


def lock_check(rep_, now):
    """Latch the lock from an ERR reply (new: ERR LOCK HOT/BAT, old firmware: Chinese text) or from T0;
    clear it only when T0 says lock=-."""
    global lock
    new = lock
    if rep_.startswith("ERR LOCK HOT") or ("過熱" in rep_):
        new = "HOT"
    elif rep_.startswith("ERR LOCK BAT") or ("電量過低" in rep_):
        new = "BAT"
    elif rep_.startswith("T0 "):
        lk = tel["t0"].get("lock", "-")
        new = "" if lk == "-" else lk
    if new != lock:
        if new:
            print(f"  !!! ESP32 locked ({'overheat' if new == 'HOT' else 'battery low'}): "
                  f"no more walking / kicking, sending W 0 0 only (max temp {tel['t0'].get('max', '?')} C)")
        else:
            print("  ESP32 lock cleared: carrying on")
        lock = new


# ------------------------------------------------------------------ --show (Jupyter live view)
show_h = None              # IPython display handle, updated in place
show_fail = 0
if A.show:
    try:
        from IPython.display import display as _ip_display, Image as _ip_Image
        get_ipython()                                   # noqa: F821  (only exists inside IPython)
    except Exception:
        print("--show needs Jupyter/IPython (%run hv_chase.py ... --show); showing nothing")
        A.show = False

STATE_COL = {"chase": (0, 200, 0), "turn": (0, 200, 200), "arrived": (255, 160, 0), "lost": (128, 128, 128),
             "search": (200, 0, 200), "BACK": (0, 128, 255)}


PANEL_W = 330


def temp_col(t, warn):
    if t is None:
        return (160, 160, 160)
    if t >= warn:
        return (0, 0, 255)                # red: at / over the lock threshold
    if t >= warn - 8:
        return (0, 165, 255)              # orange: getting close
    return (0, 220, 0)


def status_panel(now):
    """ESP32 status like the phone page: load / mode / lock, 6 legs x (lift, hip) angle + temp,
    battery, max temp. '-' when there is no (fresh) data."""
    p = np.zeros((H, PANEL_W, 3), np.uint8)
    fnt, white, grey = cv2.FONT_HERSHEY_SIMPLEX, (255, 255, 255), (160, 160, 160)
    t0 = tel["t0"] if now - tel["t0_t"] < 5.0 else {}
    warn = int(t0.get("warn", 60)) if t0.get("warn", "").isdigit() else 60
    mx = int(t0["max"]) if t0.get("max", "").isdigit() and int(t0["max"]) > 0 else None
    if lock or t0.get("lock", "-") != "-":
        lk = lock or t0.get("lock")
        cv2.rectangle(p, (0, 0), (PANEL_W - 1, 34), (0, 0, 200), -1)
        cv2.putText(p, "OVERHEAT - STOPPED" if lk == "HOT" else "BATTERY LOW - STOPPED", (8, 24), fnt, 0.6, white, 2)
    elif mx is not None and mx >= warn - 8:
        cv2.rectangle(p, (0, 0), (PANEL_W - 1, 34), (0, 120, 255), -1)
        cv2.putText(p, f"HOT {mx} C (lock at {warn})", (8, 24), fnt, 0.6, white, 2)
    else:
        cv2.putText(p, "ESP32 status" if t0 else "ESP32 status: -", (8, 24), fnt, 0.6, white, 1)
    eng = {"1": "ON", "0": "OFF"}.get(t0.get("eng"), "-")
    gear = {"N": "normal", "F": "fast"}.get(t0.get("gear"), "-")
    cv2.putText(p, f"load {eng}  mode {t0.get('mode', '-')}  gear {gear}  lock {t0.get('lock', '-')}", (8, 56), fnt, 0.45, white, 1)
    bat = t0.get("bat", "-")
    try:
        batv = float(bat)
        bat_s = f"{batv:.2f} V ({t0.get('pct', '?')}%)" if batv > 0 else "-"
        bcol = (0, 0, 255) if 0 < batv < 10.5 else white
    except ValueError:
        bat_s, bcol = "-", white
    cv2.putText(p, f"battery {bat_s}", (8, 78), fnt, 0.45, bcol, 1)
    cv2.putText(p, f"max temp {mx if mx is not None else '-'} C", (180, 78), fnt, 0.45, temp_col(mx, warn), 1)
    for txt, x in (("leg", 6), ("lift id", 44), ("deg", 92), ("C", 148), ("hip id", 186), ("deg", 232), ("C", 288)):
        cv2.putText(p, txt, (x, 104), fnt, 0.4, grey, 1)
    for i in range(6):
        y = 128 + i * 26
        cv2.putText(p, str(i + 1), (12, y), fnt, 0.5, white, 1)
        for k, jid in enumerate((LIFT_IDS[i], HIP_IDS[i])):
            x = 52 + k * 140
            deg, tc = tel["joints"].get(jid, ("-", "-")) if now - tel["j_t"].get(jid, 0) < 6.0 else ("-", "-")
            tv = int(tc) if tc.isdigit() else None
            cv2.putText(p, f"{jid:2d}", (x, y), fnt, 0.45, grey, 1)
            cv2.putText(p, f"{deg:>6s}", (x + 22, y), fnt, 0.45, white, 1)
            cv2.putText(p, f"{tc:>3s}", (x + 90, y), fnt, 0.45, temp_col(tv, warn), 1)
    note = "" if tel["ok"] is not False else "(firmware has no T command)"
    if A.no_tel:
        note = "(--no-tel)"
    cv2.putText(p, note, (8, H - 12), fnt, 0.4, grey, 1)
    return p


def cur_target(r):
    """Where the target cx line is right now (leg mode: moves with the ball's distance)."""
    if A.kick_mode != "leg":
        return W // 2
    ym = leg_last[0] if leg_obs else (r.ymin if r.has_target else A.aim_ymin)
    return int(leg_target(ym))


def show_frame(f, r, state, sent, reply, fps, t):
    """Draw the overlay and push it to the notebook. Never raises: three failures turn --show off."""
    global show_h, show_fail
    try:
        img = f.copy()
        col = STATE_COL.get(state, (0, 0, 255) if state.startswith(("KICK", "stop", "LOCK")) else (0, 255, 255))
        if A.kick_mode == "leg":
            if A.kick_ymin > 0:
                cv2.line(img, (0, A.kick_ymin), (W - 1, A.kick_ymin), (0, 0, 255), 1)
                cv2.putText(img, f"kick-ymin {A.kick_ymin}", (W - 150, A.kick_ymin - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            tx = cur_target(r)
            cv2.line(img, (tx, 0), (tx, H - 1), (0, 255, 255), 1)
            cv2.putText(img, f"target {leg_next} {tx}", (min(tx + 4, W - 120), 68),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        else:
            cv2.line(img, (W // 2, 0), (W // 2, H - 1), (0, 255, 255), 1)
        if r.has_target:
            cv2.rectangle(img, (r.xmin, r.ymin), (r.xmax, r.ymax), (0, 255, 0), 2)
            cv2.circle(img, (int(r.cx), int(r.cy) if hasattr(r, "cy") else (r.ymin + r.ymax) // 2), 5, (0, 0, 255), -1)
            info = f"cx={r.cx} w={r.xmax - r.xmin + 1} ymin={r.ymin} fill={fill(r):.2f}"
        else:
            info = "no ball"
        cv2.rectangle(img, (0, 0), (250, 48), (0, 0, 0), -1)
        cv2.putText(img, state, (6, 38), cv2.FONT_HERSHEY_SIMPLEX, 1.2, col, 3)
        cv2.rectangle(img, (0, H - 44), (W - 1, H - 1), (0, 0, 0), -1)
        cv2.putText(img, f"{t:6.1f}s  {fps:4.1f} fps  {info}", (6, H - 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(img, f"sent: {sent or '-'}   ESP32: {reply or ('-' if A.go else 'dry run')}", (6, H - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        img = np.hstack([img, status_panel(time.time())])
        if A.show_scale != 1.0:
            img = cv2.resize(img, None, fx=A.show_scale, fy=A.show_scale, interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            raise RuntimeError("imencode failed")
        pic = _ip_Image(data=buf.tobytes(), format="jpeg")
        if show_h is None:
            show_h = _ip_display(pic, display_id=True)
        else:
            show_h.update(pic)
        show_fail = 0
    except Exception as e:                              # the robot matters more than the picture
        show_fail += 1
        print("  --show error:", repr(e))
        if show_fail >= 3:
            print("  --show off after 3 errors; control keeps running")
            A.show = False


# ------------------------------------------------------------------ --web (hv_web.py, separate process)
# Interface agreed in HexaVision_demo_web_spec v0.2 section 4: pub = hv_web.start(port); pub.publish(frame, info)
# every frame (must not block); pub.close() at the end. Any error there only turns --web off.
pub = None
web_fail = 0
web_warn_t = [0.0]
if A.web:
    try:
        import hv_web
        pub = hv_web.start(port=A.web_port)
        print(f"--web: hv_web started on port {A.web_port}")
    except Exception as e:
        print("--web: could not start hv_web:", repr(e), "-> running without the web page")
        pub = None


def tel_info(now):
    """ESP32 status for the web page (spec 4.4). Copies, so the other process never sees a dict we
    are still changing."""
    return {"ok": False if A.no_tel else tel["ok"],
            "t0": dict(tel["t0"]),
            "t0_age": (now - tel["t0_t"]) if tel["t0_t"] else None,
            "joints": {j: list(v) for j, v in tel["joints"].items()},
            "j_age": {j: now - t_ for j, t_ in tel["j_t"].items()}}


def make_info(now, r, state, vx, w, sent, reply, uart_ms, frame_ms):
    has = bool(r.has_target)
    return {"t": now - t0, "found": bool(r.found), "has_target": has, "n": int(r.n),
            "cx": r.cx if has else None, "cy": r.cy if has else None,
            "bbox": [int(r.xmin), int(r.ymin), int(r.xmax), int(r.ymax)],
            "bbox_w": int(r.xmax - r.xmin + 1) if has else 0, "fill": float(fill(r)),
            "state": state, "vx": float(vx), "w": float(w), "sent": sent, "reply": reply,
            "last_sent": last_sent, "last_reply": last_reply, "go": bool(A.go), "kick_mode": A.kick_mode if A.kick else "chase",
            "leg_next": leg_next, "target_cx": cur_target(r), "kick_ymin": A.kick_ymin if A.kick_mode == "leg" else 0,
            "fps": float(fps), "frame_ms": float(frame_ms),
            "timing": {k: v * 1000.0 for k, v in getattr(r, "timing", {}).items()},
            "uart_ms": uart_ms, "n_err": n_err, "lock": lock, "tel": tel_info(now)}


def web_publish(f, info):
    global pub, web_fail
    try:
        t_ = time.perf_counter()
        pub.publish(f, info)
        dt = (time.perf_counter() - t_) * 1e3
        if dt > 20 and time.time() - web_warn_t[0] > 5.0:     # at most one warning per 5 s
            web_warn_t[0] = time.time()
            print(f"  --web: publish() took {dt:.0f} ms (should be < 1 ms; it must not block)")
        web_fail = 0
    except Exception as e:
        web_fail += 1
        print("  --web error:", repr(e))
        if web_fail >= 3:
            print("  --web off after 3 errors; control keeps running")
            web_close()


def web_close():
    global pub
    if pub is not None:
        try:
            pub.close()
        except Exception as e:
            print("  --web close error:", repr(e))
        pub = None


running = True


def on_sigint(sig, frm):
    global running
    running = False


old_sigint = signal.signal(signal.SIGINT, on_sigint)   # restored at the end (Jupyter kernel needs its own back)

out = open(os.path.join(HERE, time.strftime("chase_%m%d_%H%M%S.csv")), "w", newline="")
wr = csv.writer(out)
wr.writerow(["t", "found", "n", "cx", "bbox_w", "ymin", "ymax", "fill", "state", "vx", "w", "sent", "reply", "frame_ms"])

if A.kick_mode == "leg":
    print(f"LEG KICK: first {A.kick_first}, line up at bbox w >= {A.kick_w or A.stop_w}: cx L={A.aim_cx_l} R={A.aim_cx_r} "
          f"(+-{A.kick_tol}px, at ymin {A.aim_ymin}); "
          + (f"then walk vx {A.kick_approach_vx:.2f} (trim {A.walk_trim:+.2f}) until ymin >= {A.kick_ymin} "
             f"(cx L={A.aim_near_l} R={A.aim_near_r}), max {A.kick_approach_max:.0f}s"
             if A.kick_ymin > 0 else "kick where lined up") + f"; back {A.kick_leg_back:.1f}s if lost after")
print("=" * 60)
print("GO: sending W every %.0f ms" % (A.period * 1e3) if A.go else "DRY RUN: nothing moves (add --go)")
print("Ctrl+C to stop")
t0 = last_send = time.time()
n_frames = n_err = 0
last_reply = ""
last_show = last_print = 0.0
last_printed_state = ""
fps, fps_t, fps_n = 0.0, t0, 0
last_sent = ""
n_periods = 0
try:
    while running:
        tf = time.time()
        f = grab()
        r = core.process(f)
        now = time.time()
        n_frames += 1
        if n_frames == 1:                 # first frame with its bbox, to see what the PL found
            snap = f.copy()
            if r.has_target:
                cv2.rectangle(snap, (r.xmin, r.ymin), (r.xmax, r.ymax), (0, 0, 255), 2)
            cv2.imwrite(os.path.join(HERE, "chase_start.jpg"), snap)
        vx, w, state = decide(r, now)
        if A.kick_mode == "leg":
            vx, w, state = leg_filter(vx, w, state, now, r)
        elif A.kick:
            vx, w, state = kick_filter(vx, w, state, now, r)
        if lock:                                        # ESP32 locked: stand still, no kicks
            vx, w, state = 0.0, 0.0, "LOCK-" + lock
            leg_cmd, leg_state, aim_since = None, "", None
        sent, reply, uart_ms = "", "", None
        if leg_cmd or now - last_send >= A.period:
            last_send = now
            if leg_cmd:
                sent, leg_cmd = leg_cmd, None
            elif state.startswith("KICK-"):
                sent = "PING"                         # W would be refused while the leg moves
            else:
                sent = f"W {vx:.2f} {w:.2f}"
            if A.go:
                t_u = time.perf_counter()
                ok, reply = transact(sent)
                uart_ms = (time.perf_counter() - t_u) * 1e3
                if sent.startswith("K ") and not reply.startswith("OK"):
                    leg_state, leg_t = "cool", now        # kick refused: wait, then line up again
                if not reply.startswith("OK") and reply != "PONG":
                    n_err += 1
                if reply != last_reply and not reply.startswith("OK"):
                    print("  ESP32:", reply or "(no reply)")
                last_reply = reply
                lock_check(reply, now)
            n_periods += 1
            if not leg_cmd and n_periods % max(1, A.tel_every) == 0 and not sent.startswith("K "):
                trep = tel_poll(now)
                if trep:
                    lock_check(trep, now)
            last_sent = sent
            bw = r.xmax - r.xmin + 1 if r.has_target else 0
            if not A.show or state != last_printed_state or now - last_print >= 2.0:
                last_print, last_printed_state = now, state
                print(f"{now - t0:6.1f}s {state:7s} n={r.n:6d} cx={r.cx if r.has_target else '-':>4} "
                  f"w={bw:3d} y={r.ymin:3d}-{r.ymax:3d} fill={fill(r):.2f} -> {sent:16s} {reply}")
        wr.writerow([f"{now - t0:.3f}", int(r.has_target), r.n, r.cx, r.xmax - r.xmin + 1 if r.has_target else 0,
                     r.ymin, r.ymax, f"{fill(r):.3f}", state, f"{vx:.2f}", f"{w:.2f}", sent, reply, f"{(now - tf) * 1e3:.0f}"])
        fps_n += 1
        if now - fps_t >= 1.0:
            fps, fps_t, fps_n = fps_n / (now - fps_t), now, 0
        if pub is not None:
            web_publish(f, make_info(now, r, state, vx, w, sent, reply, uart_ms, (time.time() - tf) * 1e3))
        if A.show and now - last_show >= A.show_ms / 1000.0:
            last_show = now
            show_frame(f, r, state, last_sent, last_reply, fps, now - t0)
        if A.max_sec and now - t0 > A.max_sec:
            break
finally:
    if A.go:
        for _ in range(3):
            ok, rep = transact("STOP")
            if rep.startswith("OK"):
                break
        print("STOP ->", rep)
        print("ESP32:", transact("STATS")[1])
    web_close()
    cap.release()
    out.close()
    signal.signal(signal.SIGINT, old_sigint)
    try:
        core.buf.freebuffer()                # give the DMA buffer back so the cell can be re-run
    except Exception:
        pass
    dt = time.time() - t0
    print(f"{n_frames} frames in {dt:.1f}s ({n_frames / max(dt, 1e-6):.1f} fps), {n_err} non-OK replies")
