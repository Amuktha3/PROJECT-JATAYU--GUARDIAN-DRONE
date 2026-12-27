import os
os.environ.setdefault("MAVLINK20", "1")

import argparse
import csv
import glob
import json
import math
import queue
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from pymavlink import mavutil
try:
    from pymavlink import DFReader
except Exception:
    DFReader = None
from hailo_platform import (
    HEF,
    ConfigureParams,
    FormatType,
    HailoStreamInterface,
    InferVStreams,
    InputVStreamParams,
    OutputVStreamParams,
    VDevice,
)

# =====================================================
# CONFIGURATION
# =====================================================
HEF_PATH = "/usr/share/hailo-models/yolov8s_h8l.hef"
CAM_W, CAM_H = 640, 480
CAM_FPS = 30
MODEL_W, MODEL_H = 640, 640
CONF_THRESH = 0.45
MIN_BOX_AREA_RATIO = 0.008

AWB_MODE = "auto"           # "auto", "incandescent", "fluorescent", "daylight", "cloudy"
AWB_GAINS = ""              # optional "R,B" e.g. "1.8,1.5" (overrides AWB if set)
TUNING_FILE = ""            # optional path to libcamera/rpicam JSON tuning file
SWAP_RB_STREAM = False      # keep False unless MJPEG output itself has R/B swapped

STREAM_HOST = "0.0.0.0"
STREAM_PORT = 8080
STREAM_FPS = 20
JPEG_QUALITY = 72

# "UART_AUTO" for GPIO14/15 / serial-by-id, "udpin:0.0.0.0:14553" for MAVProxy forward,
# or "BENCH_NO_FC" for stationary camera bench testing with zero MAVLink traffic.
UART_CONN = "udpin:0.0.0.0:14553"
UART_BAUD = 115200          # FC: SERIALx_PROTOCOL=2 (MAVLink2), SERIALx_BAUD=115
HB_PROBE_SEC = 5.0

COMPANION_SYSID = 1
COMPANION_COMPID = 191      # MAV_COMP_ID_ONBOARD_COMPUTER (avoids clashing with Mission Planner 255/190)

# False = rotate body velocity to LOCAL_NED using FC yaw (avoids ArduPilot BODY_OFFSET_NED yaw quirks)
USE_BODY_OFFSET_FRAME = False

GCS_FORWARD_ENABLE = False
GCS_LISTEN_PORT = 14550
GCS_TARGETS = [
    ("10.69.1.60", 14550),   # Ground Station 1: Mission Planner
    ("10.69.1.165", 14550),  # Ground Station 2: monitoring laptop (receive-only)
]
GCS_UPLINK_ALLOW = {"10.69.1.60"}   # only these IPs may send packets through to the FC
MIRROR_TX_TO_GCS = True             # copy every Pi setpoint to the ground stations

ENABLE_VELOCITY_TX = True           # True = send SET_POSITION_TARGET_LOCAL_NED to FC when gated
ALLOW_TX_WHEN_DISARMED_BENCH = False  # True ONLY on bench with props OFF
REQUIRE_GUIDED_FOR_BENCH_PREVIEW = True  # True = real FC gating; False = preview kinematics while disarmed/non-GUIDED
PRINT_EVERY_TX_CMD = True
LOG_TX_CSV = True
TX_CSV_PATH = ""                    # generated per run in main()
LOG_FC_TARGET = True                  # log FC-reported POSITION_TARGET_LOCAL_NED (what GUIDED is actually using)
FC_TARGET_LOG_WINDOW_SEC = 2.0        # keep logging this long after the last Pi setpoint

GUIDED_MODES = {"GUIDED"}

MAX_CENTROID_DIST = 170.0
MAX_MISSED_FRAMES = 60

# ---- ArduPilot DataFlash (.bin) distance analysis ----
EARTH_RADIUS_M = 6_371_000.0
BIN_LOG_PATH = ""
BIN_GPS_INSTANCE = 0
BIN_MIN_GPS_STATUS = 3
BIN_USE_3D = False
BIN_FALLBACK_TO_POS = True
BIN_SUMMARY_OUT = ""

# ---- Camera intrinsics (from camera_calibration.yaml, measured at 1640x1232) ----
CAM_SENSOR_MODE = "1640:1232"   # full-FOV mode that was calibrated; do not remove
CALIB_W, CALIB_H = 1640, 1232
CALIB_FX, CALIB_FY = 1178.0827, 1177.6596
CALIB_CX, CALIB_CY = 784.6949, 567.2852
DIST_COEFFS = np.array([0.028559, -0.140755, -0.002642, -0.006890, 0.065931])
CAM_MATRIX = np.array([
    [CALIB_FX * CAM_W / CALIB_W, 0.0, CALIB_CX * CAM_W / CALIB_W],
    [0.0, CALIB_FY * CAM_H / CALIB_H, CALIB_CY * CAM_H / CALIB_H],
    [0.0, 0.0, 1.0],
])
CAM_PITCH_DOWN_DEG = 0      # measured camera tilt below body horizontal on your mount

# ---- Follow geometry ----
PERSON_HEIGHT_M = 1.70
PERSON_WIDTH_M = 0.48       # starting guess; refined live when the full body is visible
CHEST_BELOW_HEAD_M = 0.40   # aim point that is kept at frame centre
FOLLOW_RANGE_M = 2.5        # desired horizontal standoff (m)
MIN_STANDOFF_M = 1.5        # actively back away inside this (m)
BENCH_FOLLOW_RANGE_M = FOLLOW_RANGE_M
BENCH_MIN_STANDOFF_M = MIN_STANDOFF_M
MIN_RANGE_M = 0.6
MAX_RANGE_M = 10.0

K_RANGE = 0.45              # (m/s) per m of range error
K_YAW = 1.0                 # (rad/s) per rad of bearing error
K_VERT = 0.4                # (m/s) per m of vertical centring error
YAW_DEADBAND_DEG = 4.0
RANGE_DEADBAND_M = 0.35
VERT_DEADBAND_M = 0.25
MAX_ADVANCE_BEARING_DEG = 30.0  # turn first, only then move forward
MAX_TARGET_FF = 0.35        # cap on target-velocity feedforward (m/s)
RANGE_ALPHA = 0.35          # alpha-beta filter on range
RANGE_BETA = 0.08
ATT_STALE_SEC = 0.8

MAX_VX_FWD = 0.5
MAX_VX_BACK = 0.4
MAX_VY = 0.25
MAX_VZ = 0.25
MAX_YAW_RATE = 0.55
CMD_SMOOTH_ALPHA = 0.35

VERTICAL_CENTERING = False  # keep False until horizontal follow & yaw are verified in flight
VERT_TRAVEL_M = 0.4         # max altitude excursion from the altitude at GUIDED engage
MIN_REL_ALT_M = 1.5         # no descent commands below this
MAX_REL_ALT_M = 3.0         # no climb commands above this
ALT_STALE_SEC = 2.0         # vz forced to 0 if altitude older than this

SETPOINT_HZ = 10.0
CMD_STALE_SEC = 0.5         # vision loop stalled -> stop sending
LOST_TARGET_HOLD_SEC = 1.2
HB_GRACE_SEC = 3.0
RECONNECT_INTERVAL_SEC = 0.5
CAMERA_RETRY_SEC = 1.0

EMPTY_METRICS = {
    "center_x": None,
    "center_y": None,
    "box_ratio": None,
    "range_m": None,
    "bearing_deg": None,
}

latest_jpeg = None
jpeg_lock = threading.Lock()

telemetry_lock = threading.Lock()
latest_telemetry = {
    "mode": "BENCH" if UART_CONN == "BENCH_NO_FC" else "UNKNOWN",
    "armed": False,
    "guided_mode": False,
    "hb_ok": False,
    "gate": False,
    "tx_enabled": ENABLE_VELOCITY_TX,
    "state": "SEARCH_RETRY",
    "direction": "NONE",
    "target_id": None,
    "confidence": None,
    "center_x": None,
    "center_y": None,
    "box_ratio": None,
    "range_m": None,
    "bearing_deg": None,
    "rel_alt_m": None,
    "bin_total_distance_m": None,
    "bin_max_home_distance_m": None,
    "vx": 0.0,
    "vy": 0.0,
    "vz": 0.0,
    "yaw_rate": 0.0,
    "fps": 0.0,
    "updated_at": 0.0,
}

DASHBOARD_HTML = """<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>Avarodhak Kinematic Follower</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 16px; }
    .wrap { max-width: 1140px; margin: 0 auto; display: grid; grid-template-columns: 2fr 1fr; gap: 16px; }
    .card { background: #1e293b; border-radius: 10px; padding: 14px; border: 1px solid #334155; }
    img { width: 100%; border-radius: 8px; background: #020617; display: block; }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 10px; }
    .kv { background: #0f172a; padding: 10px; border-radius: 8px; }
    .k { font-size: 11px; color: #94a3b8; text-transform: uppercase; }
    .v { font-size: 18px; font-weight: 700; margin-top: 2px; color: #38bdf8; }
    .dir { font-size: 22px; color: #4ade80; }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="card">
      <img src="/stream.mjpg" alt="Live Kinematic Tracking Stream">
    </div>
    <div class="card">
      <div class="k">Kinematic Direction</div>
      <div id="direction" class="v dir">NONE</div>
      <div class="grid">
        <div class="kv"><div class="k">State</div><div id="state" class="v">-</div></div>
        <div class="kv"><div class="k">Target ID</div><div id="target_id" class="v">-</div></div>
        <div class="kv"><div class="k">vx (fwd/back)</div><div id="vx" class="v">0.00</div></div>
        <div class="kv"><div class="k">vy (right/left)</div><div id="vy" class="v">0.00</div></div>
        <div class="kv"><div class="k">vz (down/up)</div><div id="vz" class="v">0.00</div></div>
        <div class="kv"><div class="k">yaw_rate</div><div id="yaw_rate" class="v">0.00</div></div>
        <div class="kv"><div class="k">Range Est</div><div id="range_m" class="v">-</div></div>
        <div class="kv"><div class="k">Bearing</div><div id="bearing_deg" class="v">-</div></div>
        <div class="kv"><div class="k">Box Ratio</div><div id="box_ratio" class="v">-</div></div>
        <div class="kv"><div class="k">BIN Dist / Home</div><div id="bin_dist" class="v">-</div></div>
        <div class="kv"><div class="k">Mode / Gate / FPS</div><div id="mode_gate" class="v">-</div></div>
      </div>
    </div>
  </div>
  <script>
    async function poll() {
      try {
        const r = await fetch('/status.json', { cache: 'no-store' });
        const d = await r.json();
        for (const id of ['direction', 'state', 'target_id']) {
          document.getElementById(id).textContent = d[id] ?? '-';
        }
        for (const id of ['vx', 'vy', 'vz', 'yaw_rate']) {
          document.getElementById(id).textContent = Number(d[id] || 0).toFixed(2);
        }
        document.getElementById('range_m').textContent =
          d.range_m == null ? '-' : Number(d.range_m).toFixed(2) + ' m';
        document.getElementById('bearing_deg').textContent =
          d.bearing_deg == null ? '-' : Number(d.bearing_deg).toFixed(1) + '°';
        document.getElementById('box_ratio').textContent =
          d.box_ratio == null ? '-' : Number(d.box_ratio).toFixed(3);
        document.getElementById('bin_dist').textContent =
          d.bin_total_distance_m == null
            ? '-'
            : Number(d.bin_total_distance_m).toFixed(1) + ' / ' + Number(d.bin_max_home_distance_m || 0).toFixed(1) + ' m';
        document.getElementById('mode_gate').textContent =
          (d.mode || '-') + ' / ' + (d.gate ? 'TX:ON' : (d.tx_enabled ? 'GATE:OFF' : 'BENCH')) + ' / ' + Number(d.fps || 0).toFixed(1);
      } catch (e) {}
    }
    setInterval(poll, 200);
    poll();
  </script>
</body>
</html>
"""


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    return 2.0 * EARTH_RADIUS_M * math.asin(math.sqrt(min(1.0, max(0.0, a))))


def analyze_ardupilot_bin(
    bin_path: str,
    gps_instance: int = BIN_GPS_INSTANCE,
    min_gps_status: int = BIN_MIN_GPS_STATUS,
    use_3d: bool = BIN_USE_3D,
    fallback_to_pos: bool = BIN_FALLBACK_TO_POS,
) -> dict:
    if DFReader is None:
        raise RuntimeError("pymavlink.DFReader is unavailable; cannot parse .bin log")

    path = Path(bin_path).expanduser()
    if not path.exists():
        raise FileNotFoundError(f"Log file not found: {bin_path}")

    log = DFReader.DFReader_binary(str(path))

    home_lat = home_lon = home_alt = None
    prev_gps_lat = prev_gps_lon = prev_gps_alt = None
    prev_pos_lat = prev_pos_lon = prev_pos_alt = None

    gps_total_m = gps_max_home_m = 0.0
    pos_total_m = pos_max_home_m = 0.0
    gps_samples = pos_samples = 0

    rfnd_samples = 0
    rfnd_min_m = rfnd_max_m = None
    msg_counts: dict[str, int] = {}

    while True:
        msg = log.recv_msg()
        if msg is None:
            break

        msg_type = msg.get_type()
        msg_counts[msg_type] = msg_counts.get(msg_type, 0) + 1

        if msg_type == "GPS":
            inst = int(getattr(msg, "I", 0))
            status = int(getattr(msg, "Status", 0))
            lat = float(getattr(msg, "Lat", 0.0))
            lon = float(getattr(msg, "Lng", 0.0))
            alt = float(getattr(msg, "Alt", 0.0))

            if inst != gps_instance or status < min_gps_status:
                continue
            if (lat == 0.0 and lon == 0.0) or abs(lat) > 90.0 or abs(lon) > 180.0:
                continue

            if home_lat is None:
                home_lat, home_lon, home_alt = lat, lon, alt

            d_home = haversine_m(home_lat, home_lon, lat, lon)
            if use_3d:
                d_home = math.hypot(d_home, alt - home_alt)
            gps_max_home_m = max(gps_max_home_m, d_home)

            if prev_gps_lat is not None:
                seg = haversine_m(prev_gps_lat, prev_gps_lon, lat, lon)
                if use_3d:
                    seg = math.hypot(seg, alt - prev_gps_alt)
                gps_total_m += seg

            prev_gps_lat, prev_gps_lon, prev_gps_alt = lat, lon, alt
            gps_samples += 1

        elif msg_type == "POS":
            lat = float(getattr(msg, "Lat", 0.0))
            lon = float(getattr(msg, "Lng", 0.0))
            alt = float(getattr(msg, "Alt", getattr(msg, "RelHomeAlt", 0.0)))

            if (lat == 0.0 and lon == 0.0) or abs(lat) > 90.0 or abs(lon) > 180.0:
                continue

            if home_lat is None:
                home_lat, home_lon, home_alt = lat, lon, alt

            d_home = haversine_m(home_lat, home_lon, lat, lon)
            if use_3d:
                d_home = math.hypot(d_home, alt - home_alt)
            pos_max_home_m = max(pos_max_home_m, d_home)

            if prev_pos_lat is not None:
                seg = haversine_m(prev_pos_lat, prev_pos_lon, lat, lon)
                if use_3d:
                    seg = math.hypot(seg, alt - prev_pos_alt)
                pos_total_m += seg

            prev_pos_lat, prev_pos_lon, prev_pos_alt = lat, lon, alt
            pos_samples += 1

        elif msg_type == "RFND":
            stat = int(getattr(msg, "Stat", 0))
            dist = float(getattr(msg, "Dist", 0.0))
            if stat > 0 and dist > 0.0:
                rfnd_samples += 1
                rfnd_min_m = dist if rfnd_min_m is None else min(rfnd_min_m, dist)
                rfnd_max_m = dist if rfnd_max_m is None else max(rfnd_max_m, dist)

    if gps_samples > 0:
        source, total_m, max_home_m, samples = "GPS", gps_total_m, gps_max_home_m, gps_samples
    elif fallback_to_pos and pos_samples > 0:
        source, total_m, max_home_m, samples = "POS", pos_total_m, pos_max_home_m, pos_samples
    else:
        source, total_m, max_home_m, samples = "NONE", 0.0, 0.0, 0

    return {
        "file": str(path),
        "source_used": source,
        "use_3d": use_3d,
        "samples": samples,
        "total_distance_m": round(total_m, 3),
        "total_distance_km": round(total_m / 1000.0, 6),
        "max_distance_from_home_m": round(max_home_m, 3),
        "gps_samples": gps_samples,
        "pos_samples": pos_samples,
        "rangefinder": {
            "samples": rfnd_samples,
            "min_m": None if rfnd_min_m is None else round(rfnd_min_m, 3),
            "max_m": None if rfnd_max_m is None else round(rfnd_max_m, 3),
        },
        "message_counts_top": dict(
            sorted(msg_counts.items(), key=lambda x: x[1], reverse=True)[:15]
        ),
    }


class StreamHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path.startswith("/index"):
            body = DASHBOARD_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/status.json":
            with telemetry_lock:
                body = json.dumps(latest_telemetry).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path != "/stream.mjpg":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        min_interval = 1.0 / max(1, STREAM_FPS)
        try:
            while True:
                t_start = time.monotonic()
                with jpeg_lock:
                    frame = latest_jpeg
                if frame is not None:
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(frame)).encode("ascii")
                        + b"\r\n\r\n"
                        + frame
                        + b"\r\n"
                    )
                    self.wfile.flush()
                elapsed = time.monotonic() - t_start
                if elapsed < min_interval:
                    time.sleep(min_interval - elapsed)
        except Exception:
            pass

    def log_message(self, *args):
        pass


class LatestCameraGrabber:
    def __init__(self, width, height, fps, awb_mode="auto", awb_gains="", tuning_file="", swap_rb=False):
        self.width = width
        self.height = height
        self.fps = fps
        self.awb_mode = awb_mode
        self.awb_gains = awb_gains
        self.tuning_file = tuning_file
        self.swap_rb = swap_rb
        self.frame_size = width * height * 3 // 2
        self.proc = None
        self.thread = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.latest_yuv = None
        self.frame_seq = 0
        self.error = None

    def start(self):
        self.stop_event.clear()
        self.error = None
        cmd = [
            "rpicam-vid", "-t", "0", "--nopreview", "--mode", CAM_SENSOR_MODE,
            "--width", str(self.width), "--height", str(self.height),
            "--framerate", str(self.fps),
            "--codec", "yuv420", "-o", "-",
        ]
        if self.awb_gains:
            cmd += ["--awbgains", self.awb_gains]
        else:
            cmd += ["--awb", self.awb_mode]
        if self.tuning_file:
            cmd += ["--tuning-file", self.tuning_file]
        self.proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=self.frame_size * 2
        )
        self.thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.thread.start()

    def _read_exact(self, stream, size):
        buf = bytearray()
        while len(buf) < size and not self.stop_event.is_set():
            chunk = stream.read(size - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf) if len(buf) == size else None

    def _reader_loop(self):
        while not self.stop_event.is_set():
            if self.proc is None or self.proc.stdout is None:
                self.error = "Camera stdout unavailable"
                break
            if self.proc.poll() is not None:
                err_msg = ""
                try:
                    if self.proc.stderr is not None:
                        err_msg = self.proc.stderr.read().decode("utf-8", errors="ignore").strip()
                except Exception:
                    pass
                self.error = f"rpicam-vid exited (code={self.proc.returncode}) {err_msg}".strip()
                break
            raw = self._read_exact(self.proc.stdout, self.frame_size)
            if raw is None:
                if not self.stop_event.is_set():
                    self.error = "Camera stream EOF / short read"
                break
            yuv = np.frombuffer(raw, dtype=np.uint8).reshape((self.height * 3 // 2, self.width)).copy()
            with self.lock:
                self.latest_yuv = yuv
                self.frame_seq += 1

    def get_latest_bgr(self, last_seen_seq=0, timeout=0.25):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not self.stop_event.is_set():
            if self.error is not None:
                raise RuntimeError(self.error)
            with self.lock:
                if self.latest_yuv is not None and self.frame_seq != last_seen_seq:
                    yuv_copy = self.latest_yuv
                    seq = self.frame_seq
                else:
                    yuv_copy = None
            if yuv_copy is not None:
                bgr = cv2.cvtColor(yuv_copy, cv2.COLOR_YUV2BGR_I420)
                return bgr, seq
            time.sleep(0.005)
        if self.error is not None:
            raise RuntimeError(self.error)
        return None, last_seen_seq

    def stop(self):
        self.stop_event.set()
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=2.0)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
            self.proc = None
        if self.thread is not None:
            self.thread.join(timeout=1.0)
            self.thread = None


def _box_iou(a, b):
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    if ix2 <= ix1 or iy2 <= iy1:
        return 0.0
    inter = (ix2 - ix1) * (iy2 - iy1)
    area_a = max(1, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / float(area_a + area_b - inter)


class PersistentCentroidTracker:
    def __init__(self, max_dist=170.0, max_missed=60):
        self.next_id = 1
        self.centroids = {}
        self.boxes = {}
        self.missed = {}
        self.max_dist = max_dist
        self.max_missed = max_missed

    def reset(self):
        self.next_id = 1
        self.centroids.clear()
        self.boxes.clear()
        self.missed.clear()

    def _prune_expired(self):
        for tid in list(self.missed.keys()):
            if self.missed[tid] > self.max_missed:
                self.centroids.pop(tid, None)
                self.boxes.pop(tid, None)
                self.missed.pop(tid, None)

    def _new_track(self, det, c, active_boxes):
        tid = self.next_id
        self.next_id += 1
        self.centroids[tid] = c
        self.boxes[tid] = det
        self.missed[tid] = 0
        active_boxes[tid] = det

    def update(self, detections):
        active_boxes = {}
        if not detections:
            for tid in list(self.missed.keys()):
                self.missed[tid] += 1
            self._prune_expired()
            return active_boxes

        det_centroids = [((d[0] + d[2]) * 0.5, (d[1] + d[3]) * 0.5) for d in detections]

        if not self.centroids:
            for det, c in zip(detections, det_centroids):
                self._new_track(det, c, active_boxes)
            return active_boxes

        tids = list(self.centroids.keys())
        pairs = []
        for i, tid in enumerate(tids):
            ox, oy = self.centroids[tid]
            old_box = self.boxes[tid]
            for j, (nx, ny) in enumerate(det_centroids):
                dist = math.hypot(ox - nx, oy - ny)
                iou = _box_iou(old_box, detections[j])
                cost = dist * (1.0 - 0.5 * iou)
                if dist <= self.max_dist or iou >= 0.35:
                    pairs.append((cost, dist, i, j))
        pairs.sort(key=lambda x: x[0])

        matched_old, matched_new = set(), set()
        for _, _, i, j in pairs:
            if i in matched_old or j in matched_new:
                continue
            tid = tids[i]
            self.centroids[tid] = det_centroids[j]
            self.boxes[tid] = detections[j]
            self.missed[tid] = 0
            active_boxes[tid] = detections[j]
            matched_old.add(i)
            matched_new.add(j)

        for i, tid in enumerate(tids):
            if i not in matched_old:
                self.missed[tid] += 1
        self._prune_expired()

        for j, (det, c) in enumerate(zip(detections, det_centroids)):
            if j not in matched_new:
                self._new_track(det, c, active_boxes)
        return active_boxes


class Shared:
    def __init__(self):
        self.state_lock = threading.Lock()
        self.fc = {
            "mode": "BENCH" if UART_CONN == "BENCH_NO_FC" else "UNKNOWN",
            "armed": False,
            "guided_mode": False,
            "sys_id": 1,
            "last_hb": 0.0,
            "rel_alt": None,
            "rel_alt_t": 0.0,
            "vn": None,
            "ve": None,
            "roll": None,
            "pitch": None,
            "yaw": None,
            "att_t": 0.0,
            "endpoint": "",
        }
        self.cmd_lock = threading.Lock()
        self.follow_active = False
        self.desired_cmd = (0.0, 0.0, 0.0, 0.0)
        self.smoothed_cmd = (0.0, 0.0, 0.0, 0.0)
        self.cmd_time = 0.0
        self.target_id = None
        self.follow_state = "IDLE"
        self.metrics = dict(EMPTY_METRICS)

    def fc_snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.state_lock:
            s = dict(self.fc)
        s["hb_ok"] = s["last_hb"] > 0 and (now - s["last_hb"]) <= HB_GRACE_SEC
        s["gate"] = s["hb_ok"] and s["guided_mode"] and (s["armed"] or ALLOW_TX_WHEN_DISARMED_BENCH)
        return s

    def clear_cmd(self, state_label):
        with self.cmd_lock:
            self.follow_active = False
            self.desired_cmd = (0.0, 0.0, 0.0, 0.0)
            self.smoothed_cmd = (0.0, 0.0, 0.0, 0.0)
            self.target_id = None
            self.follow_state = state_label
            self.metrics.update(EMPTY_METRICS)


def check_calibration():
    hfov = 2 * math.degrees(math.atan(CAM_W * 0.5 / CAM_MATRIX[0, 0]))
    vfov = 2 * math.degrees(math.atan(CAM_H * 0.5 / CAM_MATRIX[1, 1]))
    print(
        f"[CAL] mode={CAM_SENSOR_MODE} HFOV={hfov:.1f} VFOV={vfov:.1f} tilt={CAM_PITCH_DOWN_DEG}deg "
        f"| follow={FOLLOW_RANGE_M}m standoff={MIN_STANDOFF_M}m alt window={MIN_REL_ALT_M}-{MAX_REL_ALT_M}m "
        f"| frame={'BODY_OFFSET_NED' if USE_BODY_OFFSET_FRAME else 'LOCAL_NED_YAW_ROT'}"
    )
    if not (MIN_RANGE_M < MIN_STANDOFF_M < FOLLOW_RANGE_M):
        print("[CAL ERROR] need MIN_RANGE_M < MIN_STANDOFF_M < FOLLOW_RANGE_M")
        return False
    return True


def get_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


def uart_candidates():
    if UART_CONN != "UART_AUTO":
        return [UART_CONN]
    cands = sorted(glob.glob("/dev/serial/by-id/*rossflight*")) + sorted(glob.glob("/dev/serial/by-id/*rossFlight*"))
    for c in ("/dev/ttyAMA0", "/dev/serial0", "/dev/ttyACM0"):
        if os.path.exists(c) and os.path.realpath(c) not in {os.path.realpath(x) for x in cands}:
            cands.append(c)
    return cands or ["/dev/ttyAMA0"]


def open_mavlink(endpoint):
    kw = dict(source_system=COMPANION_SYSID, source_component=COMPANION_COMPID)
    if endpoint.startswith(("udp:", "udpin:", "udpout:", "tcp:", "tcpin:", "tcpout:")):
        return mavutil.mavlink_connection(endpoint, **kw)
    return mavutil.mavlink_connection(endpoint, baud=UART_BAUD, autoreconnect=False, **kw)


def prepare_input(bgr_frame, is_bgr=True):
    rgb = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2RGB) if is_bgr else bgr_frame
    scale = min(MODEL_W / float(CAM_W), MODEL_H / float(CAM_H))
    nw = max(1, int(round(CAM_W * scale)))
    nh = max(1, int(round(CAM_H * scale)))
    resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((MODEL_H, MODEL_W, 3), 114, dtype=np.uint8)
    ox = (MODEL_W - nw) // 2
    oy = (MODEL_H - nh) // 2
    canvas[oy:oy + nh, ox:ox + nw] = resized
    return np.ascontiguousarray(np.expand_dims(canvas, axis=0), dtype=np.uint8)


def _safe_float_row(row):
    if isinstance(row, np.ndarray):
        flat = row.reshape(-1)
        if flat.size < 5:
            return None
        return [float(flat[i]) for i in range(5)]
    if isinstance(row, (list, tuple)):
        if len(row) < 5:
            return None
        vals = []
        for item in row[:5]:
            if isinstance(item, (list, tuple, np.ndarray)):
                arr = np.asarray(item, dtype=np.float32).reshape(-1)
                if arr.size == 0:
                    return None
                vals.append(float(arr[0]))
            else:
                vals.append(float(item))
        return vals
    return None


def parse_humans(results):
    if not results:
        return []
    tensor = results.get("yolov8s/yolov8_nms_postprocess")
    if tensor is None:
        tensor = next(iter(results.values()), None)
    if tensor is None:
        return []
    try:
        person_entries = tensor[0][0]
    except Exception:
        return []
    if person_entries is None:
        return []

    if isinstance(person_entries, np.ndarray):
        if person_entries.size == 0:
            return []
        if person_entries.ndim == 1 and person_entries.size >= 5:
            rows_iter = [person_entries[:5]]
        elif person_entries.ndim >= 2:
            rows_iter = person_entries.reshape(-1, person_entries.shape[-1])
        else:
            return []
    elif isinstance(person_entries, (list, tuple)):
        rows_iter = person_entries
    else:
        return []

    scale = min(MODEL_W / float(CAM_W), MODEL_H / float(CAM_H))
    pad_x = (MODEL_W - CAM_W * scale) / 2.0
    pad_y = (MODEL_H - CAM_H * scale) / 2.0
    frame_area = float(CAM_W * CAM_H)

    boxes = []
    for raw_row in rows_iter:
        vals = _safe_float_row(raw_row)
        if vals is None:
            continue
        ymin, xmin, ymax, xmax, score = vals
        if score < CONF_THRESH:
            continue
        if max(abs(ymin), abs(xmin), abs(ymax), abs(xmax)) <= 1.5:
            xmin, xmax, ymin, ymax = xmin * MODEL_W, xmax * MODEL_W, ymin * MODEL_H, ymax * MODEL_H
        x1 = max(0, min(CAM_W - 1, int(round((xmin - pad_x) / scale))))
        y1 = max(0, min(CAM_H - 1, int(round((ymin - pad_y) / scale))))
        x2 = max(0, min(CAM_W - 1, int(round((xmax - pad_x) / scale))))
        y2 = max(0, min(CAM_H - 1, int(round((ymax - pad_y) / scale))))
        if x2 > x1 and y2 > y1:
            if ((x2 - x1) * (y2 - y1)) / frame_area < MIN_BOX_AREA_RATIO:
                continue
            boxes.append((x1, y1, x2, y2, score))
    return boxes


class FollowKinematics:
    """Pixel box -> undistorted, attitude-levelled rays -> range -> body-frame velocity."""

    def __init__(self):
        self.alt_ref = None
        self.width_m = PERSON_WIDTH_M
        self.reset()

    def reset(self):
        self.r = None
        self.rdot = 0.0
        self.t = None

    def _ray(self, u, v, roll, pitch):
        pt = np.array([[[u, v]]], dtype=np.float64)
        xn, yn = cv2.undistortPoints(pt, CAM_MATRIX, DIST_COEFFS)[0, 0]
        x, y, z = 1.0, float(xn), float(yn)
        tilt = math.radians(CAM_PITCH_DOWN_DEG)
        x, z = x * math.cos(tilt) - z * math.sin(tilt), x * math.sin(tilt) + z * math.cos(tilt)
        y, z = y * math.cos(roll) - z * math.sin(roll), y * math.sin(roll) + z * math.cos(roll)
        x, z = x * math.cos(pitch) + z * math.sin(pitch), -x * math.sin(pitch) + z * math.cos(pitch)
        return x, y, z

    def _slope(self, u, v, roll, pitch):
        x, y, z = self._ray(u, v, roll, pitch)
        return z / max(math.hypot(x, y), 1e-6)

    def _bearing(self, u, v, roll, pitch):
        x, y, _ = self._ray(u, v, roll, pitch)
        return math.atan2(y, x)

    def _measure_range(self, box, roll, pitch):
        x1, y1, x2, y2, _ = box
        u, vm = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
        box_h_ratio = (y2 - y1) / float(CAM_H)
        head_vis, feet_vis = y1 > 3, y2 < CAM_H - 4
        sides_vis = x1 > 3 and x2 < CAM_W - 4

        span_v = self._slope(u, y2, roll, pitch) - self._slope(u, y1, roll, pitch)
        span_h = abs(math.tan(self._bearing(x2, vm, roll, pitch)) - math.tan(self._bearing(x1, vm, roll, pitch)))
        r_h = PERSON_HEIGHT_M / span_v if span_v > 1e-3 else None
        r_w = self.width_m / span_h if span_h > 1e-3 else None

        if head_vis and feet_vis and r_h is not None:
            if sides_vis and span_h > 1e-3:
                w = float(np.clip(r_h * span_h, 0.3, 0.7))
                self.width_m += 0.05 * (w - self.width_m)
            r = r_h
        elif sides_vis and r_w is not None:
            r = min(r_w, r_h) if r_h is not None else r_w
        else:
            bounds = [v for v in (r_h, r_w) if v is not None]
            r = min(bounds) if bounds else None

        if r is not None and box_h_ratio > 0.75:
            r = min(r, MIN_STANDOFF_M * 0.85)
        return None if r is None else float(np.clip(r, MIN_RANGE_M, MAX_RANGE_M))

    def update(self, box, fc, now):
        att_ok = fc["roll"] is not None and (now - fc["att_t"]) <= ATT_STALE_SEC
        roll = fc["roll"] if att_ok else 0.0
        pitch = fc["pitch"] if att_ok else 0.0
        alt_ok = fc["rel_alt"] is not None and (now - fc["rel_alt_t"]) <= ALT_STALE_SEC
        alt = fc["rel_alt"] if alt_ok else None

        x1, y1, x2, y2, _ = box
        u = 0.5 * (x1 + x2)
        az = self._bearing(u, 0.5 * (y1 + y2), roll, pitch)
        r_meas = self._measure_range(box, roll, pitch)

        if self.t is not None and now - self.t > LOST_TARGET_HOLD_SEC:
            self.reset()
        if r_meas is not None:
            if self.r is None:
                self.r, self.rdot = r_meas, 0.0
            else:
                dt = min(max(now - self.t, 1e-3), 0.5)
                r_pred = self.r + self.rdot * dt
                res = r_meas - r_pred
                self.r = float(np.clip(r_pred + RANGE_ALPHA * res, MIN_RANGE_M, MAX_RANGE_M))
                self.rdot = float(np.clip(self.rdot + (RANGE_BETA / dt) * res, -MAX_TARGET_FF, MAX_TARGET_FF))
            self.t = now

        vert_err = None
        if self.r is not None:
            tilt = math.radians(CAM_PITCH_DOWN_DEG)
            head_vis, feet_vis = y1 > 3, y2 < CAM_H - 4
            slope = None
            if head_vis:
                slope = self._slope(u, y1, roll, pitch) + CHEST_BELOW_HEAD_M / max(self.r, MIN_RANGE_M)
            elif feet_vis:
                slope = self._slope(u, y2, roll, pitch) - (PERSON_HEIGHT_M - CHEST_BELOW_HEAD_M) / max(self.r, MIN_RANGE_M)
            if slope is not None:
                vert_err = self.r * (slope - math.tan(tilt))

        v_toward = None
        if att_ok and fc["vn"] is not None and alt_ok:
            yaw = fc["yaw"]
            v_fwd = fc["vn"] * math.cos(yaw) + fc["ve"] * math.sin(yaw)
            v_rgt = -fc["vn"] * math.sin(yaw) + fc["ve"] * math.cos(yaw)
            v_toward = v_fwd * math.cos(az) + v_rgt * math.sin(az)
        return az, self.r, self.rdot, v_toward, att_ok, alt, vert_err


def compute_follow_setpoint(
    kin, tracked_box, is_tracking, fc, now_mono, last_track_time,
    use_bench_range=False, bench_preview=False,
):
    target_range = BENCH_FOLLOW_RANGE_M if use_bench_range else FOLLOW_RANGE_M
    min_standoff = BENCH_MIN_STANDOFF_M if use_bench_range else MIN_STANDOFF_M

    alt_now = fc["rel_alt"] if fc["rel_alt"] is not None and (now_mono - fc["rel_alt_t"]) <= ALT_STALE_SEC else None
    if not fc["gate"]:
        kin.alt_ref = None
    elif kin.alt_ref is None:
        kin.alt_ref = alt_now

    if is_tracking and tracked_box is not None:
        az, rng, rdot, v_toward, att_ok, alt, vert_err = kin.update(tracked_box, fc, now_mono)

        yr = 0.0 if abs(az) < math.radians(YAW_DEADBAND_DEG) else K_YAW * az
        yr = float(np.clip(yr, -MAX_YAW_RATE, MAX_YAW_RATE))

        v_los = 0.0
        if rng is not None:
            err = rng - target_range
            if abs(err) >= RANGE_DEADBAND_M:
                ff = 0.0
                if v_toward is not None:
                    ff = float(np.clip(rdot + v_toward, -MAX_TARGET_FF, MAX_TARGET_FF))
                v_los = float(np.clip(K_RANGE * err + ff, -MAX_VX_BACK, MAX_VX_FWD))
            if rng < min_standoff:
                v_los = min(v_los, -0.25)
            elif rng > target_range + RANGE_DEADBAND_M and v_los < 0.0:
                v_los = 0.15
        if not att_ok and not bench_preview:
            v_los = min(v_los, 0.0)
        if v_los > 0.0 and abs(az) > math.radians(MAX_ADVANCE_BEARING_DEG):
            v_los = 0.0

        vx = float(np.clip(v_los * math.cos(az), -MAX_VX_BACK, MAX_VX_FWD))
        vy = float(np.clip(v_los * math.sin(az), -MAX_VY, MAX_VY))

        vz = 0.0
        if VERTICAL_CENTERING and vert_err is not None and abs(vert_err) >= VERT_DEADBAND_M:
            vz = float(np.clip(K_VERT * vert_err, -MAX_VZ, MAX_VZ))
            if not bench_preview:
                if alt is None or kin.alt_ref is None:
                    vz = 0.0
                elif vz < 0.0 and alt >= kin.alt_ref + VERT_TRAVEL_M:
                    vz = 0.0
                elif vz > 0.0 and alt <= kin.alt_ref - VERT_TRAVEL_M:
                    vz = 0.0

        if rng is None:
            state = "TRACKING_YAW_ONLY"
        elif rng < min_standoff:
            state = "TOO_CLOSE_BACKOFF"
        else:
            state = "TRACKING_FOLLOW"
        return vx, vy, vz, yr, state, rng, math.degrees(az)

    if (now_mono - last_track_time) <= LOST_TARGET_HOLD_SEC:
        return 0.0, 0.0, 0.0, 0.0, "HOLD_TARGET", None, None
    kin.reset()
    return 0.0, 0.0, 0.0, 0.0, "SEARCH_RETRY", None, None


def classify_direction(vx, vy, vz, yaw_rate):
    parts = []
    if abs(yaw_rate) >= 0.05:
        parts.append("YAW_RIGHT" if yaw_rate > 0 else "YAW_LEFT")
    if vx >= 0.08:
        parts.append("FORWARD")
    elif vx <= -0.08:
        parts.append("BACKWARD")
    if abs(vy) >= 0.08:
        parts.append("STRAFE_RIGHT" if vy > 0 else "STRAFE_LEFT")
    if vz >= 0.05:
        parts.append("DESCEND")
    elif vz <= -0.05:
        parts.append("CLIMB")
    return " + ".join(parts) if parts else "HOLD"


def limit_vz_by_altitude(vz, fc, now):
    if not VERTICAL_CENTERING:
        return 0.0
    alt = fc["rel_alt"]
    if alt is None or (now - fc["rel_alt_t"]) > ALT_STALE_SEC:
        return 0.0
    if vz > 0.0 and alt <= MIN_REL_ALT_M:
        return 0.0
    if vz < 0.0 and alt >= MAX_REL_ALT_M:
        return 0.0
    return vz


def send_body_velocity(mav, sys_id, vx, vy, vz, yaw_rate, yaw_rad=None):
    type_mask = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    )
    if USE_BODY_OFFSET_FRAME or yaw_rad is None:
        frame = mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
        tx, ty = float(vx), float(vy)
    else:
        frame = mavutil.mavlink.MAV_FRAME_LOCAL_NED
        cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
        tx = float(vx * cy - vy * sy)
        ty = float(vx * sy + vy * cy)

    msg = mav.mav.set_position_target_local_ned_encode(
        int(time.monotonic() * 1000) & 0xFFFFFFFF,
        sys_id, 1,
        frame,
        type_mask,
        0.0, 0.0, 0.0,
        tx, ty, float(vz),
        0.0, 0.0, 0.0,
        0.0, float(yaw_rate),
    )
    mav.mav.send(msg)
    return bytes(msg.get_msgbuf())


def drain(q):
    while True:
        try:
            q.get_nowait()
        except queue.Empty:
            return


def put_latest(q, item):
    try:
        q.put_nowait(item)
    except queue.Full:
        try:
            q.get_nowait()
            q.put_nowait(item)
        except Exception:
            pass


CSV_HEADER = [
    "iso_time", "mono_s", "event", "source", "frame", "sys_id", "target_id", "state",
    "center_x_px", "center_y_px", "box_ratio", "range_m", "bearing_deg", "rel_alt_m",
    "vx_mps", "vy_mps", "vz_mps", "yaw_rate_rps",
]


class TxRecorder:
    def __init__(self, csv_path):
        self.lock = threading.Lock()
        self.file = None
        self.writer = None
        if not LOG_TX_CSV or not csv_path:
            return
        if os.path.exists(csv_path) and os.path.getsize(csv_path) > 0:
            with open(csv_path, newline="", encoding="utf-8") as fh:
                old_header = next(csv.reader(fh), [])
            if old_header != CSV_HEADER:
                archived = f"{csv_path}.{time.strftime('%Y%m%d_%H%M%S')}.old"
                os.rename(csv_path, archived)
                print(f"[CSV] Header changed; archived old log to {archived}")
        new_file = not os.path.exists(csv_path) or os.path.getsize(csv_path) == 0
        self.file = open(csv_path, mode="a", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        if new_file:
            self.writer.writerow(CSV_HEADER)
            self.file.flush()
        print(f"[CSV] Logging to {csv_path}")

    def record(self, event, sys_id, tid, state, vx, vy, vz, yr, meta=None, alt=None,
               source="PI", frame="LOCAL_NED"):
        m = meta or EMPTY_METRICS
        if PRINT_EVERY_TX_CMD and source == "PI":
            print(
                f"[{event}] sys={sys_id} id={tid} state={state} R={m['range_m']} brg={m['bearing_deg']} "
                f"alt={alt} -> vx={vx:+.2f} vy={vy:+.2f} vz={vz:+.2f} yr={yr:+.2f} (local write, not FC ack)"
            )
        if self.writer is None:
            return
        f = lambda v, p: "" if v is None else f"{v:.{p}f}"
        with self.lock:
            self.writer.writerow([
                time.strftime("%Y-%m-%dT%H:%M:%S%z"), f"{time.monotonic():.3f}", event, source, frame,
                sys_id, "" if tid is None else tid, state,
                f(m["center_x"], 1), f(m["center_y"], 1), f(m["box_ratio"], 4),
                f(m["range_m"], 2), f(m["bearing_deg"], 2), f(alt, 2),
                f"{vx:.4f}", f"{vy:.4f}", f"{vz:.4f}", f"{yr:.4f}",
            ])
            self.file.flush()

    def close(self):
        if self.file is not None:
            try:
                self.file.close()
            except Exception:
                pass


def uart_host_loop(sh, tx_queue, note_queue, stop_event, rec):
    gcs_sock = None
    gcs_peers = set(GCS_TARGETS)
    if GCS_FORWARD_ENABLE:
        gcs_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        gcs_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        gcs_sock.bind(("0.0.0.0", GCS_LISTEN_PORT))
        gcs_sock.setblocking(False)
        print(f"[GCS] Relay on UDP {GCS_LISTEN_PORT} -> {', '.join(f'{h}:{p}' for h, p in GCS_TARGETS)}")

    def to_gcs(buf):
        if gcs_sock is None:
            return
        for peer in tuple(gcs_peers):
            try:
                gcs_sock.sendto(buf, peer)
            except OSError:
                pass

    blocked_logged = set()
    last_pi_tx = 0.0
    mav = None
    cand_idx = 0
    last_err_log = 0.0
    opened_at = 0.0
    last_hb_notice = 0.0
    last_comp_hb = 0.0
    saw_hb = False
    was_sending = False
    endpoint = ""

    while not stop_event.is_set():
        try:
            if mav is None:
                cands = uart_candidates()
                endpoint = cands[cand_idx % len(cands)]
                mav = open_mavlink(endpoint)
                opened_at = time.monotonic()
                last_hb_notice = 0.0
                saw_hb = False
                with sh.state_lock:
                    sh.fc["endpoint"] = endpoint
                print(
                    f"[UART-HOST] Opened {endpoint} "
                    f"(device={os.path.realpath(endpoint) if endpoint.startswith('/') else endpoint}, baud={UART_BAUD})"
                )

            now = time.monotonic()
            if now - last_comp_hb >= 1.0:
                mav.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
                last_comp_hb = now

            msg = mav.recv_match(blocking=True, timeout=0.02)
            if msg is not None and msg.get_type() != "BAD_DATA":
                to_gcs(msg.get_msgbuf())
                mtype = msg.get_type()
                if (
                    mtype == "HEARTBEAT"
                    and msg.get_srcComponent() == 1
                    and msg.type != mavutil.mavlink.MAV_TYPE_GCS
                    and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
                ):
                    mode_str = mavutil.mode_string_v10(msg)
                    with sh.state_lock:
                        sh.fc["mode"] = mode_str
                        sh.fc["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        sh.fc["guided_mode"] = mode_str in GUIDED_MODES
                        sh.fc["sys_id"] = msg.get_srcSystem()
                        sh.fc["last_hb"] = time.monotonic()
                    if not saw_hb:
                        saw_hb = True
                        v2 = msg.get_msgbuf()[0] == 0xFD
                        print(
                            f"[UART-HOST] Autopilot HEARTBEAT on {endpoint} (sys={msg.get_srcSystem()}, "
                            f"mode={mode_str}, {'MAVLink2' if v2 else 'MAVLink1'})"
                        )
                        if not v2:
                            print("[UART-HOST WARNING] FC port is sending MAVLink1; set SERIALx_PROTOCOL=2.")
                        for mid, us in (
                            (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000),
                            (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50000),
                            (mavutil.mavlink.MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED, 200000),
                        ):
                            mav.mav.command_long_send(
                                msg.get_srcSystem(), 1,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                mid, us, 0, 0, 0, 0, 0,
                            )
                elif mtype == "GLOBAL_POSITION_INT":
                    with sh.state_lock:
                        sh.fc["rel_alt"] = msg.relative_alt / 1000.0
                        sh.fc["vn"] = msg.vx / 100.0
                        sh.fc["ve"] = msg.vy / 100.0
                        sh.fc["rel_alt_t"] = time.monotonic()
                elif mtype == "ATTITUDE":
                    with sh.state_lock:
                        sh.fc["roll"] = msg.roll
                        sh.fc["pitch"] = msg.pitch
                        sh.fc["yaw"] = msg.yaw
                        sh.fc["att_t"] = time.monotonic()
                elif mtype == "POSITION_TARGET_LOCAL_NED":
                    if LOG_FC_TARGET and time.monotonic() - last_pi_tx <= FC_TARGET_LOG_WINDOW_SEC:
                        fc = sh.fc_snapshot()
                        rec.record(
                            "FC_TARGET", msg.get_srcSystem(), None, fc["mode"],
                            msg.vx, msg.vy, msg.vz, msg.yaw_rate, alt=fc["rel_alt"],
                            source="FC", frame=f"FRAME_{msg.coordinate_frame}",
                        )
                elif mtype == "STATUSTEXT":
                    print(f"[FC] {msg.text.strip()}")

            if gcs_sock is not None:
                while True:
                    try:
                        data, addr = gcs_sock.recvfrom(4096)
                    except (BlockingIOError, InterruptedError):
                        break
                    if addr[0] not in GCS_UPLINK_ALLOW:
                        if addr[0] not in blocked_logged:
                            print(f"[GCS] Dropping uplink from {addr[0]} (not in GCS_UPLINK_ALLOW)")
                            blocked_logged.add(addr[0])
                        continue
                    gcs_peers.add(addr)
                    mav.write(data)

            now = time.monotonic()
            if not saw_hb and now - opened_at >= HB_PROBE_SEC:
                if UART_CONN == "UART_AUTO" and len(uart_candidates()) > 1:
                    print(f"[UART-HOST] No autopilot HEARTBEAT on {endpoint}; trying next port.")
                    mav.close()
                    mav = None
                    cand_idx += 1
                    continue
                if now - last_hb_notice >= 10.0:
                    print("[UART-HOST NO HEARTBEAT] Check SERIALx_PROTOCOL=2, baud, TX/RX crossover, GND, and that MAVProxy is not running.")
                    last_hb_notice = now

            while True:
                try:
                    text = note_queue.get_nowait()
                except queue.Empty:
                    break
                print(f"[PI] {text}")
                if gcs_sock is not None and mav is not None:
                    st = mav.mav.statustext_encode(mavutil.mavlink.MAV_SEVERITY_NOTICE, ("PI: " + text)[:50].encode())
                    to_gcs(st.pack(mav.mav))

            while True:
                try:
                    item = tx_queue.get_nowait()
                except queue.Empty:
                    break
                if not ENABLE_VELOCITY_TX:
                    continue
                sys_id, tid, state_label, vx, vy, vz, yr, active, meta, alt = item
                fc_now = sh.fc_snapshot()
                frame_name = "BODY_OFFSET_NED" if USE_BODY_OFFSET_FRAME else "LOCAL_NED"
                if active:
                    if not fc_now["gate"]:
                        continue
                    buf = send_body_velocity(mav, sys_id, vx, vy, vz, yr, yaw_rad=fc_now["yaw"])
                    rec.record("PI_WRITE", sys_id, tid, state_label, vx, vy, vz, yr, meta, alt, frame=frame_name)
                    was_sending = True
                elif was_sending:
                    buf = send_body_velocity(mav, sys_id, 0.0, 0.0, 0.0, 0.0, yaw_rad=fc_now["yaw"])
                    rec.record("STOP_ZERO", sys_id, tid, state_label, 0.0, 0.0, 0.0, 0.0, meta, alt, frame=frame_name)
                    was_sending = False
                else:
                    continue
                last_pi_tx = time.monotonic()
                if MIRROR_TX_TO_GCS:
                    to_gcs(buf)

        except Exception as exc:
            now_e = time.monotonic()
            if not stop_event.is_set() and now_e - last_err_log >= 5.0:
                print(f"[UART-HOST READ GLITCH] {exc}")
                last_err_log = now_e
            with sh.state_lock:
                sh.fc.update(mode="UNKNOWN", armed=False, guided_mode=False, last_hb=0.0)
            sh.clear_cmd("UART_DISCONNECTED")
            drain(tx_queue)
            if mav is not None:
                try:
                    mav.close()
                except Exception:
                    pass
                mav = None
            if UART_CONN == "UART_AUTO":
                cand_idx += 1
            was_sending = False
            time.sleep(RECONNECT_INTERVAL_SEC)

    if mav is not None:
        try:
            if ENABLE_VELOCITY_TX and was_sending:
                fc_now = sh.fc_snapshot()
                sys_id = fc_now["sys_id"]
                buf = send_body_velocity(mav, sys_id, 0.0, 0.0, 0.0, 0.0, yaw_rad=fc_now["yaw"])
                rec.record("SHUTDOWN_ZERO", sys_id, None, "SHUTDOWN", 0.0, 0.0, 0.0, 0.0)
                if MIRROR_TX_TO_GCS:
                    to_gcs(buf)
        except Exception:
            pass
        try:
            mav.close()
        except Exception:
            pass
    if gcs_sock is not None:
        gcs_sock.close()


def setpoint_producer_loop(sh, tx_queue, stop_event):
    period = 1.0 / SETPOINT_HZ
    prev_active = False
    while not stop_event.is_set():
        t0 = time.monotonic()
        fc = sh.fc_snapshot(t0)
        with sh.cmd_lock:
            fresh = (t0 - sh.cmd_time) <= CMD_STALE_SEC
            active = sh.follow_active and fresh and fc["gate"]
            if active:
                tx, ty, tz, tyr = sh.desired_cmd
                sx, sy, sz, syr = sh.smoothed_cmd
                a = CMD_SMOOTH_ALPHA
                sh.smoothed_cmd = (sx + a * (tx - sx), sy + a * (ty - sy), sz + a * (tz - sz), syr + a * (tyr - syr))
            else:
                sh.smoothed_cmd = (0.0, 0.0, 0.0, 0.0)
            vx, vy, vz, yr = sh.smoothed_cmd
            tid = sh.target_id
            label = sh.follow_state
            meta = dict(sh.metrics)

        if active:
            vz = limit_vz_by_altitude(vz, fc, t0)
            put_latest(tx_queue, (fc["sys_id"], tid, label, vx, vy, vz, yr, True, meta, fc["rel_alt"]))
            prev_active = True
        elif prev_active:
            put_latest(tx_queue, (fc["sys_id"], tid, label, 0.0, 0.0, 0.0, 0.0, False, meta, fc["rel_alt"]))
            prev_active = False

        elapsed = time.monotonic() - t0
        if elapsed < period:
            time.sleep(period - elapsed)


def parse_cli():
    ap = argparse.ArgumentParser(description="Person follower + ArduPilot .bin distance analyzer")
    ap.add_argument("--awb", default=AWB_MODE, help="rpicam-vid AWB mode (auto, incandescent, fluorescent, daylight)")
    ap.add_argument("--awb-gains", default=AWB_GAINS, help="Manual rpicam-vid AWB gains as 'R,B' (e.g. 1.8,1.5)")
    ap.add_argument("--tuning-file", default=TUNING_FILE, help="Optional rpicam-vid tuning JSON path")
    ap.add_argument("--swap-rb", action="store_true", help="swap R/B on MJPEG stream output only if driver build is inverted")
    ap.add_argument("--bin-log", default=BIN_LOG_PATH, help="Path to ArduPilot DataFlash .bin log for distance analysis")
    ap.add_argument("--bin-gps-instance", type=int, default=BIN_GPS_INSTANCE, help="GPS instance I (default: 0)")
    ap.add_argument("--bin-min-status", type=int, default=BIN_MIN_GPS_STATUS, help="Minimum GPS Status (default: 3)")
    ap.add_argument("--bin-3d", action="store_true", default=BIN_USE_3D, help="Include altitude in .bin distance")
    ap.add_argument("--no-bin-pos-fallback", action="store_true", help="Do not fall back to POS in .bin analysis")
    ap.add_argument("--bin-out", default=BIN_SUMMARY_OUT, help="Optional JSON output path for .bin summary")
    return ap.parse_args()


def main():
    global latest_jpeg, TX_CSV_PATH, AWB_MODE, AWB_GAINS, TUNING_FILE, SWAP_RB_STREAM
    args = parse_cli()
    AWB_MODE = args.awb
    AWB_GAINS = args.awb_gains
    TUNING_FILE = args.tuning_file
    SWAP_RB_STREAM = args.swap_rb or SWAP_RB_STREAM
    TX_CSV_PATH = os.path.expanduser(f"~/fc_tx_commands_{time.strftime('%Y%m%d_%H%M%S')}.csv")

    bin_summary = None
    if args.bin_log:
        try:
            bin_summary = analyze_ardupilot_bin(
                bin_path=args.bin_log,
                gps_instance=args.bin_gps_instance,
                min_gps_status=args.bin_min_status,
                use_3d=args.bin_3d,
                fallback_to_pos=not args.no_bin_pos_fallback,
            )
            print(
                f"[BIN] src={bin_summary['source_used']} samples={bin_summary['samples']} "
                f"total={bin_summary['total_distance_m']:.2f}m max_home={bin_summary['max_distance_from_home_m']:.2f}m"
            )
            if args.bin_out:
                Path(args.bin_out).expanduser().write_text(json.dumps(bin_summary, indent=2), encoding="utf-8")
                print(f"[BIN] Saved summary to {args.bin_out}")
            with telemetry_lock:
                latest_telemetry["bin_total_distance_m"] = bin_summary["total_distance_m"]
                latest_telemetry["bin_max_home_distance_m"] = bin_summary["max_distance_from_home_m"]
        except Exception as exc:
            print(f"[BIN ERROR] {exc}")

    stop_event = threading.Event()
    sh = Shared()
    tx_queue = queue.Queue(maxsize=20)
    note_queue = queue.Queue(maxsize=50)
    rec = TxRecorder(TX_CSV_PATH)
    server = None
    uart_thread = None
    producer_thread = None

    def notify(text):
        put_latest(note_queue, text)

    if not check_calibration():
        print("[CAL] Fix the configuration above. Exiting.")
        rec.close()
        return

    try:
        ThreadingHTTPServer.allow_reuse_address = True
        server = ThreadingHTTPServer((STREAM_HOST, STREAM_PORT), StreamHandler)
        threading.Thread(target=server.serve_forever, daemon=True).start()

        if UART_CONN != "BENCH_NO_FC":
            uart_thread = threading.Thread(
                target=uart_host_loop, args=(sh, tx_queue, note_queue, stop_event, rec), daemon=True
            )
            uart_thread.start()

            if ENABLE_VELOCITY_TX:
                producer_thread = threading.Thread(
                    target=setpoint_producer_loop, args=(sh, tx_queue, stop_event), daemon=True
                )
                producer_thread.start()
                print(f"[UART] Velocity TX enabled (bench_allow_disarmed={ALLOW_TX_WHEN_DISARMED_BENCH}, csv={LOG_TX_CSV})")
            else:
                print("[UART] Read-only monitoring (velocity TX disabled)")
        else:
            print("[BENCH] Running with UART_CONN='BENCH_NO_FC' (no MAVLink I/O, no TX)")

        hef = HEF(HEF_PATH)
        input_name = hef.get_input_vstream_infos()[0].name
        ip = get_ip()
        print(
            f"[WEB] http://{ip}:{STREAM_PORT}/  (awb={AWB_MODE}, awb_gains={AWB_GAINS or 'auto'}, "
            f"tuning={TUNING_FILE or 'default'}, swap_rb_stream={SWAP_RB_STREAM})"
        )

        while not stop_event.is_set():
            tracker = PersistentCentroidTracker(MAX_CENTROID_DIST, MAX_MISSED_FRAMES)
            kin = FollowKinematics()
            locked_id = None
            last_track_time = 0.0
            prev_gate = None
            prev_lock = None
            bench_smoothed = (0.0, 0.0, 0.0, 0.0)
            grabber = LatestCameraGrabber(
                CAM_W, CAM_H, CAM_FPS,
                awb_mode=AWB_MODE,
                awb_gains=AWB_GAINS,
                tuning_file=TUNING_FILE,
                swap_rb=False,
            )
            grabber.start()
            seen_seq = 0
            t_prev = time.perf_counter()
            fps_smooth = 0.0
            tick = 0
            try:
                with VDevice() as vdev:
                    cfg = ConfigureParams.create_from_hef(hef, HailoStreamInterface.PCIe)
                    ng = vdev.configure(hef, cfg)[0]
                    in_p = InputVStreamParams.make(ng, format_type=FormatType.UINT8)
                    out_p = OutputVStreamParams.make(ng, format_type=FormatType.FLOAT32)
                    with InferVStreams(ng, in_p, out_p) as pipe, ng.activate(ng.create_params()):
                        print("[VISION] Camera + Hailo running (video always on; TX gated on GUIDED+ARMED+HB)")
                        while not stop_event.is_set():
                            frame, seen_seq = grabber.get_latest_bgr(seen_seq, timeout=0.3)
                            if frame is None:
                                continue

                            detections = parse_humans(pipe.infer({input_name: prepare_input(frame, is_bgr=True)}))
                            active_boxes = tracker.update(detections)
                            now_mono = time.monotonic()
                            fc = sh.fc_snapshot(now_mono)
                            is_bench_no_fc = UART_CONN == "BENCH_NO_FC"
                            gate = fc["gate"] if not is_bench_no_fc else False
                            bench_preview = is_bench_no_fc or (not REQUIRE_GUIDED_FOR_BENCH_PREVIEW)

                            if gate != prev_gate:
                                notify(
                                    "FOLLOW TX ENABLED"
                                    if gate
                                    else f"FOLLOW TX OFF ({fc['mode']}, armed={fc['armed']}, hb={fc['hb_ok']})"
                                )
                                prev_gate = gate

                            if locked_id is not None and locked_id in active_boxes:
                                is_tracking = True
                                last_track_time = now_mono
                            else:
                                locked_id = None
                                if active_boxes:
                                    locked_id = max(
                                        active_boxes,
                                        key=lambda k: (active_boxes[k][2] - active_boxes[k][0]) * (active_boxes[k][3] - active_boxes[k][1]),
                                    )
                                    is_tracking = True
                                    last_track_time = now_mono
                                else:
                                    is_tracking = False

                            if locked_id != prev_lock:
                                notify(f"LOCK ID {locked_id}" if locked_id is not None else "TARGET LOST")
                                prev_lock = locked_id

                            tracked_box = active_boxes.get(locked_id) if is_tracking else None
                            vx, vy, vz, yr, follow_state, rng, brg = compute_follow_setpoint(
                                kin, tracked_box, is_tracking, fc, now_mono, last_track_time,
                                use_bench_range=is_bench_no_fc,
                                bench_preview=bench_preview,
                            )
                            if not gate:
                                follow_state = ("BENCH_" if is_bench_no_fc else "STANDBY_") + follow_state

                            if is_tracking:
                                sx, sy, sz, syr = bench_smoothed
                                a = CMD_SMOOTH_ALPHA
                                bench_smoothed = (
                                    sx + a * (vx - sx),
                                    sy + a * (vy - sy),
                                    sz + a * (vz - sz),
                                    syr + a * (yr - syr),
                                )
                            else:
                                bench_smoothed = (0.0, 0.0, 0.0, 0.0)

                            with sh.cmd_lock:
                                sh.follow_active = is_tracking and gate and ENABLE_VELOCITY_TX
                                sh.target_id = locked_id
                                sh.follow_state = follow_state
                                sh.cmd_time = now_mono
                                if is_tracking:
                                    sh.desired_cmd = (vx, vy, vz, yr)
                                    sh.metrics["center_x"] = 0.5 * (tracked_box[0] + tracked_box[2])
                                    sh.metrics["center_y"] = 0.5 * (tracked_box[1] + tracked_box[3])
                                    sh.metrics["box_ratio"] = (tracked_box[3] - tracked_box[1]) / float(CAM_H)
                                    sh.metrics["range_m"] = rng
                                    sh.metrics["bearing_deg"] = brg
                                else:
                                    sh.desired_cmd = (0.0, 0.0, 0.0, 0.0)
                                    sh.metrics.update(EMPTY_METRICS)
                                cmd_tuple = sh.smoothed_cmd if (gate and ENABLE_VELOCITY_TX) else bench_smoothed
                                svx, svy, svz, syr = cmd_tuple
                                if gate and ENABLE_VELOCITY_TX:
                                    svz = limit_vz_by_altitude(svz, fc, now_mono)

                            direction = classify_direction(svx, svy, svz, syr) if is_tracking else "NONE"

                            for tid, (x1, y1, x2, y2, score) in active_boxes.items():
                                is_locked = tid == locked_id
                                color = (0, 255, 0) if is_locked else (255, 180, 0)
                                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 3 if is_locked else 2)
                                cv2.putText(
                                    frame, f"{'LOCK ' if is_locked else ''}ID:{tid} ({score:.2f})",
                                    (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2,
                                )
                                if is_locked:
                                    cx, cy = int((x1 + x2) * 0.5), int((y1 + y2) * 0.5)
                                    tip_x = int(np.clip(cx + syr * 160 + svy * 90, 10, CAM_W - 10))
                                    tip_y = int(np.clip(cy + svz * 140 - svx * 80, 10, CAM_H - 10))
                                    cv2.arrowedLine(frame, (cx, cy), (tip_x, tip_y), (0, 255, 255), 3, tipLength=0.3)

                            t_now = time.perf_counter()
                            inst_fps = 1.0 / max(t_now - t_prev, 1e-6)
                            fps_smooth = inst_fps if fps_smooth == 0.0 else (0.85 * fps_smooth + 0.15 * inst_fps)
                            t_prev = t_now
                            tick += 1

                            alt_txt = "--" if fc["rel_alt"] is None else f"{fc['rel_alt']:.1f}m"
                            tx_txt = "TX:ON" if (gate and ENABLE_VELOCITY_TX) else "TX:OFF"
                            cv2.putText(
                                frame, f"MODE:{fc['mode']} ARM:{fc['armed']} HB:{fc['hb_ok']} ALT:{alt_txt} {tx_txt}",
                                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 2,
                            )
                            rng_txt = "--" if rng is None else f"{rng:.1f}m"
                            brg_txt = "--" if brg is None else f"{brg:+.1f}d"
                            bin_txt = "" if bin_summary is None else f" BIN:{bin_summary['total_distance_m']:.0f}m"
                            cv2.putText(
                                frame, f"{follow_state} DIR:{direction} ID:{locked_id or 'NONE'} R:{rng_txt} BRG:{brg_txt}{bin_txt} {fps_smooth:.1f}FPS",
                                (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 2,
                            )
                            cv2.putText(
                                frame, f"vx={svx:+.2f} vy={svy:+.2f} vz={svz:+.2f} yr={syr:+.2f}",
                                (10, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 2,
                            )

                            stream_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB) if SWAP_RB_STREAM else frame
                            ok, jpg = cv2.imencode(".jpg", stream_frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                            if ok:
                                with jpeg_lock:
                                    latest_jpeg = jpg.tobytes()

                            conf = active_boxes[locked_id][4] if (locked_id in active_boxes) else None
                            box_ratio = (tracked_box[3] - tracked_box[1]) / float(CAM_H) if tracked_box is not None else None
                            with telemetry_lock:
                                latest_telemetry.update({
                                    "mode": fc["mode"],
                                    "armed": fc["armed"],
                                    "guided_mode": fc["guided_mode"],
                                    "hb_ok": fc["hb_ok"],
                                    "gate": gate and ENABLE_VELOCITY_TX,
                                    "tx_enabled": ENABLE_VELOCITY_TX,
                                    "state": follow_state,
                                    "direction": direction,
                                    "target_id": locked_id,
                                    "confidence": conf,
                                    "center_x": 0.5 * (tracked_box[0] + tracked_box[2]) if tracked_box is not None else None,
                                    "center_y": 0.5 * (tracked_box[1] + tracked_box[3]) if tracked_box is not None else None,
                                    "box_ratio": box_ratio,
                                    "range_m": rng,
                                    "bearing_deg": brg,
                                    "rel_alt_m": fc["rel_alt"],
                                    "vx": svx,
                                    "vy": svy,
                                    "vz": svz,
                                    "yaw_rate": syr,
                                    "fps": fps_smooth,
                                    "updated_at": time.time(),
                                })

                            if tick % 25 == 0:
                                print(
                                    f"[{follow_state}] dir={direction} mode={fc['mode']} armed={fc['armed']} alt={alt_txt} "
                                    f"dets={len(detections)} id={locked_id} R={rng_txt} brg={brg_txt} "
                                    f"cmd=(vx={svx:+.2f}, vy={svy:+.2f}, vz={svz:+.2f}, yr={syr:+.2f}) fps={fps_smooth:.1f}"
                                )
            except RuntimeError as exc:
                print(f"[VISION ERROR] {exc}; restarting in {CAMERA_RETRY_SEC}s")
                notify("VISION ERROR - RESTARTING")
                time.sleep(CAMERA_RETRY_SEC)
            finally:
                sh.clear_cmd("STANDBY")
                grabber.stop()
                tracker.reset()
                with jpeg_lock:
                    latest_jpeg = None

    except KeyboardInterrupt:
        print("\n[STOP] Interrupted by user")
    except Exception as exc:
        print(f"[ERROR] {exc}")
    finally:
        sh.clear_cmd("SHUTDOWN")
        time.sleep(2.0 / SETPOINT_HZ)
        stop_event.set()
        if producer_thread is not None:
            producer_thread.join(timeout=1.5)
        if uart_thread is not None:
            uart_thread.join(timeout=1.5)
        if server is not None:
            try:
                server.shutdown()
                server.server_close()
            except Exception:
                pass
        rec.close()
        print("[STOP] Cleanup complete.")


if __name__ == "__main__":
    main()