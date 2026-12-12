#!/usr/bin/env python3
"""
Mars Pathfinder Mini - Triage Dataset Generator

Generates `data/telemetry_triage_sample.csv` with features:
  tof_mm, pitch_deg, roll_deg, pack_v, current_ma, power_w,
  cv_obstacle_area_pct, bandwidth_util_pct
  -> action, transmit_priority, save_snapshot

Actions: NORMAL_CRUISE, OBSTACLE_BRAKE_OR_REROUTE, HIGH_TILT_CAUTION,
         POWER_SAVE_THROTTLE, EVENT_SNAPSHOT_CAPTURED

Can be used for fine-tuning/evaluation on Adaption (paired with public
Mars terrain datasets like AI4MARS if desired).
"""

import os
import sys
import csv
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
    num_samples: int = 5000
    output_csv: str = "data/telemetry_triage_sample.csv"
    seed: int = 42
    # Scenario weights (must sum to 1.0)
    weight_normal: float = 0.50
    weight_obstacle: float = 0.25
    weight_high_tilt: float = 0.10
    weight_power_save: float = 0.10
    weight_event: float = 0.05

# =============================================================================
# Triage Logic (must match vision_proxy.py)
# =============================================================================

ACTIONS = [
    "NORMAL_CRUISE",
    "OBSTACLE_BRAKE_OR_REROUTE",
    "HIGH_TILT_CAUTION",
    "POWER_SAVE_THROTTLE",
    "EVENT_SNAPSHOT_CAPTURED"
]

def triage_logic(obstacle_pct: float, center_alert: bool,
                 pitch: float, roll: float,
                 pack_v: float, bandwidth_pct: float,
                 marker: bool) -> Tuple[str, int, bool]:
    """
    Replicates the triage logic from vision_proxy.py CVProcessor._triage()
    Returns: (action, transmit_priority, save_snapshot)
    """
    # High tilt takes precedence if severe
    max_tilt = max(abs(pitch), abs(roll))
    if max_tilt > 25:
        return "HIGH_TILT_CAUTION", 3, True

    # Power save if low voltage or high bandwidth
    if pack_v < 7.0 or bandwidth_pct > 85:
        return "POWER_SAVE_THROTTLE", 2, False

    # Obstacle in center zone = emergency
    if center_alert and obstacle_pct > 5:
        return "OBSTACLE_BRAKE_OR_REROUTE", 3, True

    # Obstacle detected but not center
    if obstacle_pct > 3:
        return "OBSTACLE_BRAKE_OR_REROUTE", 2, True

    # Marker detection = event snapshot
    if marker:
        return "EVENT_SNAPSHOT_CAPTURED", 2, True

    # Normal cruise
    return "NORMAL_CRUISE", 1, False

# =============================================================================
# Scenario Generators
# =============================================================================

def gen_normal() -> dict:
    """Normal cruising - flat terrain, no obstacles, good power."""
    return {
        "tof_mm": random.randint(800, 3000),
        "pitch_deg": round(random.uniform(-3, 3), 1),
        "roll_deg": round(random.uniform(-3, 3), 1),
        "pack_v": round(random.uniform(7.4, 8.3), 2),
        "current_ma": round(random.uniform(200, 800), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 1.5), 2),
        "bandwidth_util_pct": round(random.uniform(10, 50), 1),
        "center_alert": False,
        "marker": False
    }

def gen_obstacle() -> dict:
    """Obstacle encounter - rock/crater ahead."""
    obstacle_pct = random.uniform(2, 15)
    center = random.random() < 0.4  # 40% center zone
    return {
        "tof_mm": random.randint(50, 300) if center else random.randint(100, 800),
        "pitch_deg": round(random.uniform(-5, 5), 1),
        "roll_deg": round(random.uniform(-5, 5), 1),
        "pack_v": round(random.uniform(7.0, 8.2), 2),
        "current_ma": round(random.uniform(600, 1500), 1),
        "cv_obstacle_area_pct": round(obstacle_pct, 2),
        "bandwidth_util_pct": round(random.uniform(30, 80), 1),
        "center_alert": center,
        "marker": random.random() < 0.1
    }

def gen_high_tilt() -> dict:
    """High tilt - climbing steep slope or stuck."""
    pitch = random.uniform(-35, 35)
    roll = random.uniform(-35, 35)
    return {
        "tof_mm": random.randint(200, 1500),
        "pitch_deg": round(pitch, 1),
        "roll_deg": round(roll, 1),
        "pack_v": round(random.uniform(6.8, 8.0), 2),
        "current_ma": round(random.uniform(1000, 2000), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 5), 2),
        "bandwidth_util_pct": round(random.uniform(20, 70), 1),
        "center_alert": False,
        "marker": False
    }

def gen_power_save() -> dict:
    """Low power or high bandwidth - need to conserve."""
    return {
        "tof_mm": random.randint(500, 2500),
        "pitch_deg": round(random.uniform(-5, 5), 1),
        "roll_deg": round(random.uniform(-5, 5), 1),
        "pack_v": round(random.uniform(6.6, 7.2), 2),  # Low voltage
        "current_ma": round(random.uniform(300, 1000), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 2), 2),
        "bandwidth_util_pct": round(random.uniform(70, 95), 1),  # High bandwidth
        "center_alert": False,
        "marker": False
    }

def gen_event() -> dict:
    """Scientific event - marker/sample detected."""
    return {
        "tof_mm": random.randint(300, 1500),
        "pitch_deg": round(random.uniform(-2, 2), 1),
        "roll_deg": round(random.uniform(-2, 2), 1),
        "pack_v": round(random.uniform(7.2, 8.3), 2),
        "current_ma": round(random.uniform(400, 1000), 1),
        "cv_obstacle_area_pct": round(random.uniform(0, 1), 2),
        "bandwidth_util_pct": round(random.uniform(20, 60), 1),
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

    # Calculate sample counts per scenario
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
    # Adjust for rounding
    counts[0] += config.num_samples - sum(counts)

    rows = []
    for (name, gen_fn), count in zip(SCENARIOS, counts):
        for i in range(count):
            base = gen_fn()

            # Compute derived fields
            base["power_w"] = round(base["pack_v"] * base["current_ma"] / 1000, 1)

            # Triage decision
            action, priority, save_snap = triage_logic(
                base["cv_obstacle_area_pct"],
                base["center_alert"],
                base["pitch_deg"],
                base["roll_deg"],
                base["pack_v"],
                base["bandwidth_util_pct"],
                base["marker"]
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
                "action": action,
                "transmit_priority": priority,
                "save_snapshot": int(save_snap)
            }
            rows.append(row)

    # Shuffle to mix scenarios
    random.shuffle(rows)
    return rows

def write_csv(rows: List[dict], path: str):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fieldnames = [
        "timestamp", "tof_mm", "pitch_deg", "roll_deg",
        "pack_v", "current_ma", "power_w",
        "cv_obstacle_area_pct", "bandwidth_util_pct",
        "action", "transmit_priority", "save_snapshot"
    ]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"✅ Generated {len(rows)} samples → {path}")

def print_stats(rows: List[dict]):
    from collections import Counter
    actions = Counter(r["action"] for r in rows)
    print("\n📊 Action Distribution:")
    for action, count in actions.most_common():
        pct = count / len(rows) * 100
        print(f"  {action:35s} {count:5d} ({pct:5.1f}%)")

    # Feature stats
    print("\n📈 Feature Ranges:")
    for key in ["tof_mm", "pitch_deg", "roll_deg", "pack_v", "current_ma",
                "power_w", "cv_obstacle_area_pct", "bandwidth_util_pct"]:
        vals = [r[key] for r in rows]
        print(f"  {key:30s} min={min(vals):>8}  max={max(vals):>8}  mean={sum(vals)/len(vals):>8.2f}")

def main():
    parser = argparse.ArgumentParser(description="Generate triage dataset for Mars Pathfinder Mini")
    parser.add_argument("-n", "--num-samples", type=int, default=5000,
                        help="Number of samples to generate")
    parser.add_argument("-o", "--output", default="data/telemetry_triage_sample.csv",
                        help="Output CSV path")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    parser.add_argument("--stats", action="store_true", help="Print statistics")
    args = parser.parse_args()

    config = GenConfig(
        num_samples=args.num_samples,
        output_csv=args.output,
        seed=args.seed
    )

    print(f"🌌 Generating {config.num_samples} triage samples...")
    rows = generate_dataset(config)
    write_csv(rows, config.output_csv)

    if args.stats:
        print_stats(rows)

if __name__ == "__main__":
    main()