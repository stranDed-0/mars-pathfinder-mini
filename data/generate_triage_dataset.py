#!/usr/bin/env python3
"""
Mars Pathfinder Mini - Triage Dataset Generator

Generates balanced datasets for Adaption fine-tuning:
  - data/telemetry_triage_dataset.csv
  - data/telemetry_triage_dataset.jsonl

Inputs:  tof_mm, pitch_deg, roll_deg, pack_v, current_ma, power_w,
         cv_obstacle_area_pct, bandwidth_util_pct, link_rtt_ms
Outputs: action (NORMAL_CRUISE, OBSTACLE_REROUTE, HIGH_TILT_CAUTION, POWER_SAVE_THROTTLE),
         stream_profile (ECO, BALANCED, INSPECT),
         save_highres_snapshot (true/false)

Can be used for fine-tuning/evaluation on Adaption (paired with public
Mars terrain datasets like AI4MARS if desired).
"""

import os
import sys
import csv
import json
import random
import argparse
from datetime import datetime
from dataclasses import dataclass
from typing import List, Tuple

# =============================================================================
# Configuration
# =============================================================================

@dataclass
class GenConfig:
    num_samples: int = 300
    output_csv: str = "data/telemetry_triage_dataset.csv"
    output_jsonl: str = "data/telemetry_triage_dataset.jsonl"
    seed: int = 42
    # Scenario weights (must sum to 1.0) - balanced for training
    weight_normal: float = 0.35
    weight_obstacle: float = 0.25
    weight_high_tilt: float = 0.15
    weight_power_save: float = 0.15
    weight_event: float = 0.10

# =============================================================================
# Triage Logic (deterministic, matches vision_proxy.py + new outputs)
# =============================================================================

ACTIONS = [
    "NORMAL_CRUISE",
    "OBSTACLE_REROUTE",
    "HIGH_TILT_CAUTION",
    "POWER_SAVE_THROTTLE"
]

STREAM_PROFILES = ["ECO", "BALANCED", "INSPECT"]

def triage_logic(
    obstacle_pct: float,
    center_alert: bool,
    pitch: float,
    roll: float,
    pack_v: float,
    bandwidth_pct: float,
    marker: bool,
    link_rtt_ms: float
) -> Tuple[str, str, bool]:
    """
    Deterministic triage logic.
    Returns: (action, stream_profile, save_highres_snapshot)
    """
    max_tilt = max(abs(pitch), abs(roll))

    # High tilt takes precedence if severe
    if max_tilt > 25:
        return "HIGH_TILT_CAUTION", "INSPECT", True

    # Power save if low voltage or high bandwidth
    if pack_v < 7.0 or bandwidth_pct > 85:
        return "POWER_SAVE_THROTTLE", "ECO", False

    # Obstacle in center zone = emergency reroute
    if center_alert and obstacle_pct > 5:
        return "OBSTACLE_REROUTE", "INSPECT", True

    # Obstacle detected but not center
    if obstacle_pct > 3:
        return "OBSTACLE_REROUTE", "BALANCED", True

    # Marker detection = event snapshot with high-res
    if marker:
        return "NORMAL_CRUISE", "BALANCED", True

    # Normal cruise - choose profile based on link quality
    if link_rtt_ms > 200:
        return "NORMAL_CRUISE", "ECO", False
    elif link_rtt_ms > 100:
        return "NORMAL_CRUISE", "BALANCED", False
    else:
        return "NORMAL_CRUISE", "INSPECT", False


# =============================================================================
# Scenario Generators (realistic rover states)
# =============================================================================

def gen_normal() -> dict:
    """Normal cruising - flat terrain, no obstacles, good power."""
    rtt = random.uniform(20, 150)
    return {
        "tof_mm": random.randint(800, 3000),
        "pitch_deg": round(random.uniform(-3, 3), 1),
        "roll_deg": round(random.uniform(-3, 3), 1),
        "pack_v": round(random.uniform(7.4, 8.3), 2),
        "current_ma": round(random.uniform(200, 800), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 1.5), 2),
        "bandwidth_util_pct": round(random.uniform(10, 50), 1),
        "link_rtt_ms": round(rtt, 1),
        "center_alert": False,
        "marker": False
    }

def gen_obstacle() -> dict:
    """Obstacle encounter - rock/crater ahead."""
    obstacle_pct = random.uniform(2, 15)
    center = random.random() < 0.4
    rtt = random.uniform(30, 200)
    return {
        "tof_mm": random.randint(50, 300) if center else random.randint(100, 800),
        "pitch_deg": round(random.uniform(-5, 5), 1),
        "roll_deg": round(random.uniform(-5, 5), 1),
        "pack_v": round(random.uniform(7.0, 8.2), 2),
        "current_ma": round(random.uniform(600, 1500), 1),
        "cv_obstacle_area_pct": round(obstacle_pct, 2),
        "bandwidth_util_pct": round(random.uniform(30, 80), 1),
        "link_rtt_ms": round(rtt, 1),
        "center_alert": center,
        "marker": random.random() < 0.1
    }

def gen_high_tilt() -> dict:
    """High tilt - climbing steep slope or stuck."""
    pitch = random.uniform(-35, 35)
    roll = random.uniform(-35, 35)
    rtt = random.uniform(40, 300)
    return {
        "tof_mm": random.randint(200, 1500),
        "pitch_deg": round(pitch, 1),
        "roll_deg": round(roll, 1),
        "pack_v": round(random.uniform(6.8, 8.0), 2),
        "current_ma": round(random.uniform(1000, 2000), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 5), 2),
        "bandwidth_util_pct": round(random.uniform(20, 70), 1),
        "link_rtt_ms": round(rtt, 1),
        "center_alert": False,
        "marker": False
    }

def gen_power_save() -> dict:
    """Low power or high bandwidth - need to conserve."""
    rtt = random.uniform(50, 250)
    return {
        "tof_mm": random.randint(500, 2500),
        "pitch_deg": round(random.uniform(-5, 5), 1),
        "roll_deg": round(random.uniform(-5, 5), 1),
        "pack_v": round(random.uniform(6.6, 7.2), 2),
        "current_ma": round(random.uniform(300, 1000), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 2), 2),
        "bandwidth_util_pct": round(random.uniform(70, 95), 1),
        "link_rtt_ms": round(rtt, 1),
        "center_alert": False,
        "marker": False
    }

def gen_event() -> dict:
    """Scientific event - marker/sample detected."""
    rtt = random.uniform(30, 180)
    return {
        "tof_mm": random.randint(300, 1500),
        "pitch_deg": round(random.uniform(-2, 2), 1),
        "roll_deg": round(random.uniform(-2, 2), 1),
        "pack_v": round(random.uniform(7.2, 8.3), 2),
        "current_ma": round(random.uniform(400, 1000), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 1), 2),
        "bandwidth_util_pct": round(random.uniform(20, 60), 1),
        "link_rtt_ms": round(rtt, 1),
        "center_alert": False,
        "marker": True
    }

SCENARIOS = [
    ("normal", gen_normal),
    ("obstacle", gen_obstacle),
    ("high_tilt", gen_high_tilt),
    ("power_save", gen_power_save),
    ("event", gen_event),
]

# =============================================================================
# Main Generation
# =============================================================================

def generate_dataset(config: GenConfig) -> List[dict]:
    random.seed(config.seed)

    weights = [
        config.weight_normal,
        config.weight_obstacle,
        config.weight_high_tilt,
        config.weight_power_save,
        config.weight_event
    ]
    total = sum(weights)
    weights = [w/total for w in weights]

    counts = [int(config.num_samples * w) for w in weights]
    counts[0] += config.num_samples - sum(counts)

    rows = []
    for (name, gen_fn), count in zip(SCENARIOS, counts):
        for i in range(count):
            base = gen_fn()

            base["power_w"] = round(base["pack_v"] * base["current_ma"] / 1000, 1)

            action, stream_profile, save_highres = triage_logic(
                base["cv_obstacle_area_pct"],
                base["center_alert"],
                base["pitch_deg"],
                base["roll_deg"],
                base["pack_v"],
                base["bandwidth_util_pct"],
                base["marker"],
                base["link_rtt_ms"]
            )

            row = {
                "timestamp": datetime.utcnow().isoformat() + "Z",
                "tof_mm": base["tof_mm"],
                "pitch_deg": base["pitch_deg"],
                "roll_deg": base["roll_deg"],
                "pack_v": base["pack_v"],
                "current_ma": base["current_ma"],
                "power_w": base["power_w"],
                "cv_obstacle_area_pct": base["cv_obstacle_area_pct"],
                "bandwidth_util_pct": base["bandwidth_util_pct"],
                "link_rtt_ms": base["link_rtt_ms"],
                "action": action,
                "stream_profile": stream_profile,
                "save_highres_snapshot": save_highres
            }
            rows.append(row)

    random.shuffle(rows)
    return rows

def write_csv(rows: List[dict], path: str):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fieldnames = [
        "timestamp", "tof_mm", "pitch_deg", "roll_deg",
        "pack_v", "current_ma", "power_w",
        "cv_obstacle_area_pct", "bandwidth_util_pct", "link_rtt_ms",
        "action", "stream_profile", "save_highres_snapshot"
    ]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"✅ Generated {len(rows)} samples → {path}")

def write_jsonl(rows: List[dict], path: str):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        for row in rows:
            f.write(json.dumps(row) + "\n")
    print(f"✅ Generated {len(rows)} samples → {path}")

def print_stats(rows: List[dict]):
    from collections import Counter
    actions = Counter(r["action"] for r in rows)
    profiles = Counter(r["stream_profile"] for r in rows)
    snapshots = Counter(r["save_highres_snapshot"] for r in rows)

    print("\n📊 Action Distribution:")
    for action, count in actions.most_common():
        pct = count / len(rows) * 100
        print(f"  {action:30s} {count:4d} ({pct:5.1f}%)")

    print("\n📊 Stream Profile Distribution:")
    for profile, count in profiles.most_common():
        pct = count / len(rows) * 100
        print(f"  {profile:10s} {count:4d} ({pct:5.1f}%)")

    print("\n📊 High-Res Snapshot:")
    for snap, count in snapshots.most_common():
        pct = count / len(rows) * 100
        print(f"  {str(snap):5s} {count:4d} ({pct:5.1f}%)")

    print("\n📈 Feature Ranges:")
    for key in ["tof_mm", "pitch_deg", "roll_deg", "pack_v", "current_ma",
                "power_w", "cv_obstacle_area_pct", "bandwidth_util_pct", "link_rtt_ms"]:
        vals = [r[key] for r in rows]
        print(f"  {key:30s} min={min(vals):>8}  max={max(vals):>8}  mean={sum(vals)/len(vals):>8.2f}")

def main():
    parser = argparse.ArgumentParser(description="Generate triage dataset for Mars Pathfinder Mini")
    parser.add_argument("-n", "--num-samples", type=int, default=300,
                        help="Number of samples to generate (default: 300 balanced)")
    parser.add_argument("-o", "--output", default="data/telemetry_triage_dataset.csv",
                        help="Output CSV path")
    parser.add_argument("--jsonl", default="data/telemetry_triage_dataset.jsonl",
                        help="Output JSONL path")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    parser.add_argument("--stats", action="store_true", help="Print statistics")
    args = parser.parse_args()

    config = GenConfig(
        num_samples=args.num_samples,
        output_csv=args.output,
        output_jsonl=args.jsonl,
        seed=args.seed
    )

    print(f"🌌 Generating {config.num_samples} balanced triage samples...")
    rows = generate_dataset(config)
    write_csv(rows, config.output_csv)
    write_jsonl(rows, config.output_jsonl)

    if args.stats:
        print_stats(rows)

if __name__ == "__main__":
    main()