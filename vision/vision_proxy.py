#!/usr/bin/env python3
"""
Mars Pathfinder Mini - Vision Proxy Server

Connects to ESP32-CAM stream and ESP32 DevKit telemetry, provides:
- MJPEG streaming with configurable FPS/quality
- OpenCV obstacle/marker detection (HSV/contour + proximity box + center-zone alert)
- Automatic mock/test frame generator when camera is offline
- Snapshot capture on obstacle/events
- /stats endpoint with bandwidth/telemetry fusion
- Event triage logging to CSV
"""

import os
import sys
import time
import json
import threading
import argparse
import logging
from datetime import datetime
from collections import deque
from dataclasses import dataclass, asdict
from typing import Optional, Tuple, Dict, Any

import cv2
import numpy as np
import requests
from flask import Flask, Response, jsonify, request, send_file
from flask_cors import CORS

# =============================================================================
# Configuration
# =============================================================================

@dataclass
class Config:
    cam_url: str = "http://10.17.215.8:81/stream"
    telemetry_url: str = "http://10.17.215.78/telemetry"
    host: str = "0.0.0.0"
    port: int = 5000
    mock_mode: bool = False
    log_dir: str = "data"
    snapshot_dir: str = "data/snapshots"
    max_snapshots: int = 50
    default_fps: int = 10
    default_quality: int = 70
    bandwidth_cap_mb: float = 100.0  # Data cap in MB
    triage_csv: str = "data/telemetry_triage_sample.csv"

    @classmethod
    def from_env(cls):
        return cls(
            cam_url=os.getenv("CAM_URL", cls.cam_url),
            telemetry_url=os.getenv("TELEMETRY_URL", cls.telemetry_url),
            host=os.getenv("HOST", cls.host),
            port=int(os.getenv("PORT", cls.port)),
            mock_mode=os.getenv("MOCK_MODE", "false").lower() == "true",
            log_dir=os.getenv("LOG_DIR", cls.log_dir),
            snapshot_dir=os.getenv("SNAPSHOT_DIR", cls.snapshot_dir),
            max_snapshots=int(os.getenv("MAX_SNAPSHOTS", cls.max_snapshots)),
            default_fps=int(os.getenv("DEFAULT_FPS", cls.default_fps)),
            default_quality=int(os.getenv("DEFAULT_QUALITY", cls.default_quality)),
            bandwidth_cap_mb=float(os.getenv("BANDWIDTH_CAP_MB", cls.bandwidth_cap_mb)),
            triage_csv=os.getenv("TRIAGE_CSV", cls.triage_csv),
        )

# =============================================================================
# Data Structures
# =============================================================================

@dataclass
class Telemetry:
    v: float = 0.0      # Pack voltage (V)
    i: float = 0.0      # Pack current (mA)
    p: float = 0.0      # Pack power (mW)
    d: int = 0          # ToF distance (mm)
    pitch: float = 0.0  # Pitch (deg)
    roll: float = 0.0   # Roll (deg)
    lowBat: bool = False
    timestamp: str = ""

@dataclass
class CVResult:
    obstacle_detected: bool = False
    obstacle_area_pct: float = 0.0
    obstacle_bbox: Optional[Tuple[int, int, int, int]] = None  # x, y, w, h
    center_zone_alert: bool = False
    marker_detected: bool = False
    marker_bbox: Optional[Tuple[int, int, int, int]] = None
    processed_frame: Optional[np.ndarray] = None
    triage_action: str = "NORMAL_CRUISE"
    transmit_priority: int = 1  # 1=low, 2=med, 3=high
    save_snapshot: bool = False

@dataclass
class Stats:
    bytes_sent: int = 0
    bytes_received: int = 0
    frames_served: int = 0
    event_snapshots: int = 0
    kbps: float = 0.0
    telemetry: Telemetry = None
    cv_result: CVResult = None
    uptime_sec: float = 0.0
    current_fps: int = 10
    current_quality: int = 70

# =============================================================================
# Mock Frame Generator
# =============================================================================

class MockFrameGenerator:
    """Generates realistic test frames when camera is offline."""

    def __init__(self, width: int = 640, height: int = 480):
        self.width = width
        self.height = height
        self.frame_count = 0
        self.obstacle_phase = 0
        self.marker_phase = 0

    def generate(self) -> np.ndarray:
        """Generate a synthetic Mars-like terrain frame."""
        frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)

        # Mars-like gradient background
        for y in range(self.height):
            intensity = int(30 + 40 * (y / self.height))
            frame[y, :] = [intensity // 3, intensity // 2, intensity]

        # Add terrain texture (noise)
        noise = np.random.randint(0, 15, (self.height, self.width), dtype=np.uint8)
        frame = cv2.add(frame, cv2.cvtColor(noise, cv2.COLOR_GRAY2BGR))

        # Simulate moving obstacle (rock) approaching
        self.obstacle_phase = (self.obstacle_phase + 0.02) % (2 * np.pi)
        obs_x = int(self.width * 0.5 + 100 * np.sin(self.obstacle_phase))
        obs_y = int(self.height * 0.6 + 50 * np.cos(self.obstacle_phase * 0.5))
        obs_size = int(40 + 30 * (1 + np.sin(self.obstacle_phase)) / 2)

        # Draw obstacle (rock)
        cv2.circle(frame, (obs_x, obs_y), obs_size, (40, 30, 20), -1)
        cv2.circle(frame, (obs_x, obs_y), obs_size, (60, 45, 30), 2)

        # Add highlights/shadows for 3D effect
        cv2.circle(frame, (obs_x - obs_size//3, obs_y - obs_size//3),
                   obs_size//4, (80, 60, 40), -1)

        # Simulate marker (Apriltag-like) occasionally
        self.marker_phase = (self.marker_phase + 0.01) % (2 * np.pi)
        if np.sin(self.marker_phase) > 0.5:
            m_x, m_y = int(self.width * 0.8), int(self.height * 0.3)
            cv2.rectangle(frame, (m_x, m_y), (m_x + 60, m_y + 60), (200, 200, 200), -1)
            cv2.rectangle(frame, (m_x + 10, m_y + 10), (m_x + 50, m_y + 50), (20, 20, 20), -1)
            cv2.rectangle(frame, (m_x + 20, m_y + 20), (m_x + 40, m_y + 40), (200, 200, 200), -1)

        # Add telemetry overlay
        cv2.putText(frame, f"MOCK FRAME #{self.frame_count}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(frame, f"Obstacle@({obs_x},{obs_y}) size={obs_size}", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, "Mars Pathfinder Mini - Vision Proxy", (10, self.height - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        self.frame_count += 1
        return frame

# =============================================================================
# CV Processor
# =============================================================================

class CVProcessor:
    """OpenCV obstacle/marker detection for Mars rover."""

    def __init__(self):
        # HSV ranges for obstacle detection (rocks - brown/orange tones)
        self.obstacle_lower = np.array([5, 50, 30])
        self.obstacle_upper = np.array([25, 255, 200])

        # HSV ranges for marker detection (high contrast - white/black)
        self.marker_lower = np.array([0, 0, 180])
        self.marker_upper = np.array([180, 50, 255])

        # Center zone (middle 40% of frame)
        self.center_zone_ratio = 0.4

        # Minimum contour area to consider
        self.min_obstacle_area = 500
        self.min_marker_area = 200

    def process(self, frame: np.ndarray) -> CVResult:
        """Process frame and return detection results."""
        result = CVResult()
        h, w = frame.shape[:2]

        # Convert to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # --- Obstacle Detection ---
        obstacle_mask = cv2.inRange(hsv, self.obstacle_lower, self.obstacle_upper)
        obstacle_mask = cv2.morphologyEx(obstacle_mask, cv2.MORPH_OPEN,
                                          np.ones((5, 5), np.uint8))
        obstacle_mask = cv2.morphologyEx(obstacle_mask, cv2.MORPH_CLOSE,
                                          np.ones((10, 10), np.uint8))

        contours, _ = cv2.findContours(obstacle_mask, cv2.RETR_EXTERNAL,
                                        cv2.CHAIN_APPROX_SIMPLE)

        max_obstacle_area = 0
        best_obstacle_bbox = None

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > self.min_obstacle_area and area > max_obstacle_area:
                max_obstacle_area = area
                x, y, bw, bh = cv2.boundingRect(cnt)
                best_obstacle_bbox = (x, y, bw, bh)

        if best_obstacle_bbox:
            result.obstacle_detected = True
            result.obstacle_area_pct = (max_obstacle_area / (w * h)) * 100
            result.obstacle_bbox = best_obstacle_bbox

            # Check if obstacle is in center zone
            cx, cy = best_obstacle_bbox[0] + best_obstacle_bbox[2] // 2, \
                     best_obstacle_bbox[1] + best_obstacle_bbox[3] // 2
            cz_w = int(w * self.center_zone_ratio)
            cz_h = int(h * self.center_zone_ratio)
            cz_x = (w - cz_w) // 2
            cz_y = (h - cz_h) // 2

            if cz_x <= cx <= cz_x + cz_w and cz_y <= cy <= cz_y + cz_h:
                result.center_zone_alert = True

        # --- Marker Detection ---
        marker_mask = cv2.inRange(hsv, self.marker_lower, self.marker_upper)
        marker_mask = cv2.morphologyEx(marker_mask, cv2.MORPH_OPEN,
                                        np.ones((3, 3), np.uint8))

        contours, _ = cv2.findContours(marker_mask, cv2.RETR_EXTERNAL,
                                        cv2.CHAIN_APPROX_SIMPLE)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > self.min_marker_area:
                x, y, bw, bh = cv2.boundingRect(cnt)
                aspect = bw / bh if bh > 0 else 0
                if 0.7 <= aspect <= 1.3:  # Roughly square
                    result.marker_detected = True
                    result.marker_bbox = (x, y, bw, bh)
                    break

        # --- Triage Logic ---
        result.triage_action, result.transmit_priority, result.save_snapshot = \
            self._triage(result)

        # --- Visualize on frame ---
        result.processed_frame = self._visualize(frame, result)

        return result

    def _triage(self, result: CVResult) -> Tuple[str, int, bool]:
        """Determine triage action, transmit priority, and snapshot need."""
        if result.center_zone_alert and result.obstacle_area_pct > 5:
            return "OBSTACLE_BRAKE_OR_REROUTE", 3, True
        elif result.obstacle_detected and result.obstacle_area_pct > 3:
            return "OBSTACLE_BRAKE_OR_REROUTE", 2, True
        elif result.marker_detected:
            return "EVENT_SNAPSHOT_CAPTURED", 2, True
        else:
            return "NORMAL_CRUISE", 1, False

    def _visualize(self, frame: np.ndarray, result: CVResult) -> np.ndarray:
        """Draw detection overlays on frame."""
        vis = frame.copy()
        h, w = vis.shape[:2]

        # Center zone indicator
        cz_w = int(w * self.center_zone_ratio)
        cz_h = int(h * self.center_zone_ratio)
        cz_x = (w - cz_w) // 2
        cz_y = (h - cz_h) // 2
        cv2.rectangle(vis, (cz_x, cz_y), (cz_x + cz_w, cz_y + cz_h),
                      (0, 255, 255), 2)
        cv2.putText(vis, "CENTER ZONE", (cz_x + 5, cz_y + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        # Obstacle bbox
        if result.obstacle_detected and result.obstacle_bbox:
            x, y, bw, bh = result.obstacle_bbox
            color = (0, 0, 255) if result.center_zone_alert else (0, 165, 255)
            cv2.rectangle(vis, (x, y), (x + bw, y + bh), color, 2)
            cv2.putText(vis, f"OBSTACLE {result.obstacle_area_pct:.1f}%",
                        (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        # Marker bbox
        if result.marker_detected and result.marker_bbox:
            x, y, bw, bh = result.marker_bbox
            cv2.rectangle(vis, (x, y), (x + bw, y + bh), (255, 0, 255), 2)
            cv2.putText(vis, "MARKER", (x, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)

        # Triage status
        triage_colors = {
            "NORMAL_CRUISE": (0, 255, 0),
            "OBSTACLE_BRAKE_OR_REROUTE": (0, 0, 255),
            "HIGH_TILT_CAUTION": (0, 165, 255),
            "POWER_SAVE_THROTTLE": (255, 0, 255),
            "EVENT_SNAPSHOT_CAPTURED": (255, 255, 0),
        }
        color = triage_colors.get(result.triage_action, (255, 255, 255))
        cv2.putText(vis, f"TRIAGE: {result.triage_action}", (10, h - 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        cv2.putText(vis, f"Priority: {result.transmit_priority} | Snapshot: {result.save_snapshot}",
                    (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        return vis

# =============================================================================
# Telemetry Fetcher
# =============================================================================

class TelemetryFetcher:
    """Fetches telemetry from ESP32 DevKit."""

    def __init__(self, url: str, mock: bool = False):
        self.url = url
        self.mock = mock
        self.latest = Telemetry()
        self.lock = threading.Lock()
        self.running = False
        self.thread = None
        self.mock_base = {"v": 7.8, "i": 1250, "p": 9750, "d": 450,
                          "pitch": 2.3, "roll": -1.1, "lowBat": False}

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=2)

    def _loop(self):
        while self.running:
            try:
                if self.mock:
                    self._generate_mock()
                else:
                    resp = requests.get(self.url, timeout=2)
                    if resp.status_code == 200:
                        data = resp.json()
                        with self.lock:
                            self.latest = Telemetry(
                                v=data.get("v", 0),
                                i=data.get("i", 0),
                                p=data.get("p", 0),
                                d=data.get("d", 0),
                                pitch=data.get("pitch", 0),
                                roll=data.get("roll", 0),
                                lowBat=data.get("lowBat", False),
                                timestamp=datetime.utcnow().isoformat() + "Z"
                            )
            except Exception as e:
                logging.debug(f"Telemetry fetch error: {e}")
            time.sleep(0.4)  # 400ms poll rate

    def _generate_mock(self):
        """Generate mock telemetry for testing."""
        import random
        self.mock_base["v"] = max(6.6, self.mock_base["v"] - random.uniform(0, 0.002))
        self.mock_base["i"] = random.uniform(50, 1600) if random.random() > 0.3 else random.uniform(50, 200)
        self.mock_base["p"] = self.mock_base["v"] * self.mock_base["i"]
        self.mock_base["d"] = max(20, self.mock_base["d"] + random.uniform(-30, 20))
        self.mock_base["pitch"] = random.uniform(-10, 10)
        self.mock_base["roll"] = random.uniform(-10, 10)
        self.mock_base["lowBat"] = self.mock_base["v"] < 7.0

        with self.lock:
            self.latest = Telemetry(**self.mock_base, timestamp=datetime.utcnow().isoformat() + "Z")

    def get(self) -> Telemetry:
        with self.lock:
            return self.latest

# =============================================================================
# Camera Stream Handler
# =============================================================================

class CameraStream:
    """Handles ESP32-CAM MJPEG stream with mock fallback."""

    def __init__(self, url: str, mock: bool = False):
        self.url = url
        self.mock = mock
        self.mock_gen = MockFrameGenerator()
        self.cv_processor = CVProcessor()
        self.session = None
        self.stream_bytes = b""
        self.running = False
        self.frame = None
        self.frame_lock = threading.Lock()
        self.cv_result = CVResult()
        self.bytes_received = 0
        self.connected = False

    def start(self):
        self.running = True
        if not self.mock:
            threading.Thread(target=self._fetch_loop, daemon=True).start()
        else:
            threading.Thread(target=self._mock_loop, daemon=True).start()

    def stop(self):
        self.running = False
        if self.session:
            self.session.close()

    def _fetch_loop(self):
        """Fetch MJPEG stream from ESP32-CAM."""
        while self.running:
            try:
                self.session = requests.get(self.url, stream=True, timeout=5)
                if self.session.status_code == 200:
                    self.connected = True
                    self.bytes_received = 0
                    for chunk in self.session.iter_content(chunk_size=1024):
                        if not self.running:
                            break
                        if chunk:
                            self.stream_bytes += chunk
                            self.bytes_received += len(chunk)
                            self._parse_mjpeg()
                else:
                    self.connected = False
            except Exception as e:
                logging.warning(f"Camera stream error: {e}")
                self.connected = False
            if self.running:
                time.sleep(2)  # Reconnect delay

    def _mock_loop(self):
        """Generate mock frames when camera unavailable."""
        self.connected = True
        while self.running:
            frame = self.mock_gen.generate()
            self.cv_result = self.cv_processor.process(frame)
            with self.frame_lock:
                self.frame = self.cv_result.processed_frame
            time.sleep(0.1)  # ~10 FPS

    def _parse_mjpeg(self):
        """Parse MJPEG frames from stream buffer."""
        while True:
            start = self.stream_bytes.find(b'\xff\xd8')
            end = self.stream_bytes.find(b'\xff\xd9')
            if start != -1 and end != -1 and end > start:
                jpg = self.stream_bytes[start:end + 2]
                self.stream_bytes = self.stream_bytes[end + 2:]

                # Decode and process
                frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    self.cv_result = self.cv_processor.process(frame)
                    with self.frame_lock:
                        self.frame = self.cv_result.processed_frame
            else:
                break

    def get_frame(self) -> Optional[np.ndarray]:
        with self.frame_lock:
            return self.frame.copy() if self.frame is not None else None

    def get_cv_result(self) -> CVResult:
        return self.cv_result

    def get_bytes_received(self) -> int:
        return self.bytes_received

# =============================================================================
# Snapshot Manager
# =============================================================================

class SnapshotManager:
    """Manages event-triggered snapshot saving."""

    def __init__(self, snapshot_dir: str, max_snapshots: int):
        self.snapshot_dir = snapshot_dir
        self.max_snapshots = max_snapshots
        os.makedirs(snapshot_dir, exist_ok=True)
        self.snapshots = deque(maxlen=max_snapshots)
        self.count = 0

    def maybe_save(self, frame: np.ndarray, cv_result: CVResult,
                   telemetry: Telemetry, fps: int, quality: int) -> bool:
        """Save snapshot if event triggered."""
        if not cv_result.save_snapshot:
            return False

        timestamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        filename = f"snap_{timestamp}_{cv_result.triage_action}.jpg"
        filepath = os.path.join(self.snapshot_dir, filename)

        # Save high quality (95)
        cv2.imwrite(filepath, frame, [cv2.IMWRITE_JPEG_QUALITY, 95])

        meta = {
            "file": filename,
            "timestamp": timestamp,
            "triage": cv_result.triage_action,
            "priority": cv_result.transmit_priority,
            "obstacle_pct": cv_result.obstacle_area_pct,
            "telemetry": asdict(telemetry),
            "stream_fps": fps,
            "stream_quality": quality
        }
        self.snapshots.append(meta)
        self.count += 1

        # Cleanup old if over limit
        while len(self.snapshots) > self.max_snapshots:
            old = self.snapshots.popleft()
            old_path = os.path.join(self.snapshot_dir, old["file"])
            if os.path.exists(old_path):
                os.remove(old_path)

        return True

    def list_snapshots(self) -> list:
        return list(self.snapshots)

# =============================================================================
# Triage Logger
# =============================================================================

class TriageLogger:
    """Logs triage events to CSV for Adaption dataset."""

    def __init__(self, csv_path: str):
        self.csv_path = csv_path
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        self._init_csv()

    def _init_csv(self):
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, "w") as f:
                f.write("timestamp,tof_mm,pitch_deg,roll_deg,pack_v,current_ma,power_w,"
                        "cv_obstacle_area_pct,bandwidth_util_pct,action,transmit_priority,save_snapshot\n")

    def log(self, telemetry: Telemetry, cv_result: CVResult, bandwidth_util_pct: float):
        row = f"{telemetry.timestamp},{telemetry.d},{telemetry.pitch:.1f},{telemetry.roll:.1f}," \
              f"{telemetry.v:.2f},{telemetry.i:.1f},{telemetry.p:.1f}," \
              f"{cv_result.obstacle_area_pct:.2f},{bandwidth_util_pct:.2f}," \
              f"{cv_result.triage_action},{cv_result.transmit_priority},{int(cv_result.save_snapshot)}\n"
        with open(self.csv_path, "a") as f:
            f.write(row)

# =============================================================================
# Bandwidth Manager
# =============================================================================

class BandwidthManager:
    """Manages bandwidth throttling and data cap."""

    def __init__(self, cap_mb: float):
        self.cap_bytes = cap_mb * 1024 * 1024
        self.bytes_sent = 0
        self.bytes_received = 0
        self.last_reset = time.time()
        self.current_fps = 10
        self.current_quality = 70
        self.auto_throttle = True
        self.lock = threading.Lock()

    def add_sent(self, n: int):
        with self.lock:
            self.bytes_sent += n

    def add_received(self, n: int):
        with self.lock:
            self.bytes_received += n

    def get_kbps(self) -> float:
        with self.lock:
            elapsed = time.time() - self.last_reset
            if elapsed > 0:
                return (self.bytes_sent / 1024) / elapsed
            return 0.0

    def get_used_mb(self) -> float:
        with self.lock:
            return self.bytes_sent / (1024 * 1024)

    def get_cap_mb(self) -> float:
        return self.cap_bytes / (1024 * 1024)

    def get_utilization_pct(self) -> float:
        with self.lock:
            if self.cap_bytes > 0:
                return (self.bytes_sent / self.cap_bytes) * 100
            return 0.0

    def set_profile(self, profile: str):
        """Set bandwidth profile: Eco, Balanced, Inspect."""
        with self.lock:
            if profile == "Eco":
                self.current_fps = 5
                self.current_quality = 50
            elif profile == "Balanced":
                self.current_fps = 10
                self.current_quality = 70
            elif profile == "Inspect":
                self.current_fps = 20
                self.current_quality = 90

    def set_auto_throttle(self, enabled: bool):
        with self.lock:
            self.auto_throttle = enabled

    def maybe_throttle(self, latency_ms: float = 0):
        """Auto-adjust FPS/quality based on cap utilization and latency."""
        with self.lock:
            if not self.auto_throttle:
                return

            util = self.get_utilization_pct()
            if util > 90 or latency_ms > 500:
                self.current_fps = max(2, self.current_fps - 1)
                self.current_quality = max(30, self.current_quality - 5)
            elif util < 50 and latency_ms < 100:
                self.current_fps = min(20, self.current_fps + 1)
                self.current_quality = min(90, self.current_quality + 5)

    def get_settings(self) -> Tuple[int, int]:
        with self.lock:
            return self.current_fps, self.current_quality

    def reset_counters(self):
        with self.lock:
            self.bytes_sent = 0
            self.bytes_received = 0
            self.last_reset = time.time()

# =============================================================================
# Flask App Factory
# =============================================================================

def create_app(config: Config) -> Flask:
    app = Flask(__name__)
    CORS(app)

    # Initialize components
    bw_mgr = BandwidthManager(config.bandwidth_cap_mb)
    telemetry_fetcher = TelemetryFetcher(config.telemetry_url, config.mock_mode)
    camera = CameraStream(config.cam_url, config.mock_mode)
    snapshot_mgr = SnapshotManager(config.snapshot_dir, config.max_snapshots)
    triage_logger = TriageLogger(config.triage_csv)

    telemetry_fetcher.start()
    camera.start()

    start_time = time.time()
    frame_interval = 1.0 / config.default_fps
    last_frame_time = 0

    def gen_mjpeg():
        nonlocal last_frame_time
        while True:
            fps, quality = bw_mgr.get_settings()
            frame_interval = 1.0 / fps

            # Rate limiting
            now = time.time()
            elapsed = now - last_frame_time
            if elapsed < frame_interval:
                time.sleep(frame_interval - elapsed)
            last_frame_time = time.time()

            frame = camera.get_frame()
            if frame is None:
                # Generate placeholder
                frame = np.zeros((480, 640, 3), dtype=np.uint8)
                cv2.putText(frame, "WAITING FOR CAMERA...", (150, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 1, (100, 100, 100), 2)

            cv_result = camera.get_cv_result()
            telemetry = telemetry_fetcher.get()

            # Save snapshot if event
            snapshot_mgr.maybe_save(frame, cv_result, telemetry, fps, quality)

            # Log triage
            bw_util = bw_mgr.get_utilization_pct()
            triage_logger.log(telemetry, cv_result, bw_util)

            # Encode
            ret, buf = cv2.imencode('.jpg', frame,
                                     [cv2.IMWRITE_JPEG_QUALITY, quality])
            if not ret:
                continue

            jpg_bytes = buf.tobytes()
            bw_mgr.add_sent(len(jpg_bytes))

            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n'
                   b'Content-Length: ' + str(len(jpg_bytes)).encode() + b'\r\n\r\n'
                   + jpg_bytes + b'\r\n')

    # =========================================================================
    # Routes
    # =========================================================================

    @app.route("/")
    def index():
        return jsonify({
            "name": "Mars Pathfinder Mini - Vision Proxy",
            "version": "1.0.0",
            "endpoints": {
                "/stream": "MJPEG stream (?fps=N&quality=N)",
                "/snapshot": "Latest high-quality snapshot",
                "/snapshots": "List all saved snapshots",
                "/stats": "Bandwidth, telemetry, CV stats",
                "/config": "Current config (GET) / Update config (POST)",
            },
            "status": "running"
        })

    @app.route("/stream")
    def stream():
        # Allow per-request FPS/quality override
        req_fps = request.args.get("fps", type=int)
        req_quality = request.args.get("quality", type=int)
        if req_fps:
            bw_mgr.current_fps = max(1, min(30, req_fps))
        if req_quality:
            bw_mgr.current_quality = max(10, min(95, req_quality))

        return Response(gen_mjpeg(),
                        mimetype='multipart/x-mixed-replace; boundary=frame')

    @app.route("/snapshot")
    def snapshot():
        frame = camera.get_frame()
        if frame is None:
            return jsonify({"error": "No frame available"}), 503

        ret, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        if not ret:
            return jsonify({"error": "Encode failed"}), 500

        bw_mgr.add_sent(len(buf))
        return Response(buf.tobytes(), mimetype='image/jpeg',
                        headers={"Content-Disposition": "inline; filename=snapshot.jpg"})

    @app.route("/snapshots")
    def snapshots():
        return jsonify(snapshot_mgr.list_snapshots())

    @app.route("/stats")
    def stats():
        telemetry = telemetry_fetcher.get()
        cv_result = camera.get_cv_result()
        fps, quality = bw_mgr.get_settings()

        return jsonify({
            "bandwidth": {
                "bytes_sent": bw_mgr.bytes_sent,
                "bytes_received": camera.get_bytes_received(),
                "used_mb": round(bw_mgr.get_used_mb(), 2),
                "cap_mb": round(bw_mgr.get_cap_mb(), 2),
                "utilization_pct": round(bw_mgr.get_utilization_pct(), 1),
                "kbps": round(bw_mgr.get_kbps(), 1),
            },
            "stream": {
                "fps": fps,
                "quality": quality,
                "frames_served": bw_mgr.bytes_sent,  # approximate
                "event_snapshots": snapshot_mgr.count,
            },
            "telemetry": asdict(telemetry),
            "cv": {
                "obstacle_detected": cv_result.obstacle_detected,
                "obstacle_area_pct": round(cv_result.obstacle_area_pct, 2),
                "center_zone_alert": cv_result.center_zone_alert,
                "marker_detected": cv_result.marker_detected,
                "triage_action": cv_result.triage_action,
                "transmit_priority": cv_result.transmit_priority,
                "save_snapshot": cv_result.save_snapshot,
            },
            "camera_connected": camera.connected,
            "uptime_sec": round(time.time() - start_time, 1),
            "mock_mode": config.mock_mode,
        })

    @app.route("/config", methods=["GET", "POST"])
    def config_route():
        if request.method == "GET":
            return jsonify({
                "cam_url": config.cam_url,
                "telemetry_url": config.telemetry_url,
                "default_fps": config.default_fps,
                "default_quality": config.default_quality,
                "bandwidth_cap_mb": config.bandwidth_cap_mb,
                "mock_mode": config.mock_mode,
            })
        else:
            data = request.get_json() or {}
            if "fps" in data:
                bw_mgr.current_fps = max(1, min(30, int(data["fps"])))
            if "quality" in data:
                bw_mgr.current_quality = max(10, min(95, int(data["quality"])))
            if "profile" in data:
                bw_mgr.set_profile(data["profile"])
            if "auto_throttle" in data:
                bw_mgr.set_auto_throttle(bool(data["auto_throttle"]))
            return jsonify({"status": "updated", "fps": bw_mgr.current_fps,
                            "quality": bw_mgr.current_quality})

    @app.route("/health")
    def health():
        return jsonify({
            "status": "ok",
            "camera_connected": camera.connected,
            "telemetry_ok": telemetry_fetcher.latest.timestamp != "",
            "uptime_sec": round(time.time() - start_time, 1)
        })

    # Graceful shutdown
    import atexit
    @atexit.register
    def shutdown():
        telemetry_fetcher.stop()
        camera.stop()

    return app

# =============================================================================
# Main Entry Point
# =============================================================================

def main():
    parser = argparse.ArgumentParser(description="Mars Pathfinder Mini Vision Proxy")
    parser.add_argument("--cam-url", default=os.getenv("CAM_URL"),
                        help="ESP32-CAM MJPEG stream URL")
    parser.add_argument("--telemetry-url", default=os.getenv("TELEMETRY_URL"),
                        help="ESP32 DevKit telemetry URL")
    parser.add_argument("--host", default=os.getenv("HOST", "0.0.0.0"))
    parser.add_argument("--port", type=int, default=int(os.getenv("PORT", 5000)))
    parser.add_argument("--mock", action="store_true",
                        help="Run in mock mode (no hardware needed)")
    parser.add_argument("--cap-mb", type=float, default=100.0,
                        help="Data cap in MB")
    args = parser.parse_args()

    config = Config(
        cam_url=args.cam_url or "http://10.17.215.8:81/stream",
        telemetry_url=args.telemetry_url or "http://10.17.215.78/telemetry",
        host=args.host,
        port=args.port,
        mock_mode=args.mock,
        bandwidth_cap_mb=args.cap_mb,
    )

    logging.basicConfig(level=logging.INFO,
                        format='%(asctime)s %(levelname)s: %(message)s')
    logging.info(f"Starting Vision Proxy on {config.host}:{config.port}")
    logging.info(f"CAM: {config.cam_url}")
    logging.info(f"TELEMETRY: {config.telemetry_url}")
    logging.info(f"MOCK MODE: {config.mock_mode}")

    app = create_app(config)
    app.run(host=config.host, port=config.port, threaded=True)

if __name__ == "__main__":
    main()