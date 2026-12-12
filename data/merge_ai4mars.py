#!/usr/bin/env python3
"""
Mars Pathfinder Mini - AI4MARS Dataset Merger

Joins triage dataset with AI4MARS terrain labels on nearest timestamp.
AI4MARS provides Curiosity/Perseverance terrain classifications:
  - bedrock, sand, big_rock, soil

Usage:
  python data/merge_ai4mars.py \
    --triage data/telemetry_triage_sample.csv \
    --ai4mars ai4mars_raw/labels.csv \
    --out data/telemetry_triage_ai4mars.csv
"""

import argparse
import pandas as pd
import numpy as np
from pathlib import Path

def merge_datasets(triage_path: str, ai4mars_path: str, out_path: str, time_tol_sec: float = 30.0):
    print(f"📥 Loading triage: {triage_path}")
    triage = pd.read_csv(triage_path)
    triage['ts'] = pd.to_datetime(triage['timestamp'], utc=True)

    print(f"📥 Loading AI4MARS: {ai4mars_path}")
    ai4mars = pd.read_csv(ai4mars_path)
    # AI4MARS typical columns: image_id, sol, timestamp, terrain_class, x, y, heading
    if 'timestamp' in ai4mars.columns:
        ai4mars['ts'] = pd.to_datetime(ai4mars['timestamp'], utc=True)
    elif 'sol' in ai4mars.columns:
        # Approximate: sol * 88775 sec (Mars day) + random offset
        # This is a placeholder - real AI4MARS has Earth-receive timestamps
        ai4mars['ts'] = pd.Timestamp('2021-01-01', tz='UTC') + pd.to_timedelta(ai4mars['sol'] * 88775, unit='s')

    # Sort for merge_asof
    triage = triage.sort_values('ts')
    ai4mars = ai4mars.sort_values('ts')

    print("🔗 Merging on nearest timestamp...")
    merged = pd.merge_asof(
        triage,
        ai4mars[['ts', 'terrain_class', 'x', 'y', 'heading']],
        on='ts',
        direction='nearest',
        tolerance=pd.Timedelta(seconds=time_tol_sec)
    )

    # Fill missing terrain with 'unknown'
    merged['terrain_class'] = merged['terrain_class'].fillna('unknown')

    # Create combined action label
    merged['action_terrain'] = merged['action'] + '_ON_' + merged['terrain_class'].str.upper()

    # Drop helper columns
    merged = merged.drop(columns=['ts'])

    print(f"💾 Writing: {out_path}")
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    merged.to_csv(out_path, index=False)

    print(f"✅ Merged {len(merged)} rows")
    print(f"   Terrain distribution: {merged['terrain_class'].value_counts().to_dict()}")
    print(f"   Action+Terrain classes: {merged['action_terrain'].nunique()}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Merge triage dataset with AI4MARS labels")
    parser.add_argument("--triage", required=True, help="Path to telemetry_triage_sample.csv")
    parser.add_argument("--ai4mars", required=True, help="Path to AI4MARS labels.csv")
    parser.add_argument("--out", required=True, help="Output CSV path")
    parser.add_argument("--tolerance", type=float, default=30.0, help="Time tolerance in seconds")
    args = parser.parse_args()

    merge_datasets(args.triage, args.ai4mars, args.out, args.tolerance)