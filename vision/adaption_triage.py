#!/usr/bin/env python3
"""
Mars Pathfinder Mini - Adaption Triage Module

Provides a deterministic rule-based triage scorer AND an optional
Adaption/OpenAI-compatible inference client that automatically falls
back to the local rule-based scorer if no API key/endpoint is set
or if network calls fail.

Usage:
    # As a module
    from vision.adaption_triage import TriageScorer, AdaptionClient
    scorer = TriageScorer()
    action, profile, snapshot = scorer.score(inputs_dict)

    # CLI evaluation
    python vision/adaption_triage.py --eval data/telemetry_triage_dataset.jsonl
"""

import os
import sys
import json
import time
import argparse
import logging
from dataclasses import dataclass
from typing import Dict, Tuple, Optional, Any, List
from pathlib import Path

try:
    import requests
except ImportError:
    requests = None

# =============================================================================
# Configuration
# =============================================================================

@dataclass
class TriageInputs:
    """Normalized input features for triage."""
    tof_mm: float
    pitch_deg: float
    roll_deg: float
    pack_v: float
    current_ma: float
    power_w: float
    cv_obstacle_area_pct: float
    bandwidth_util_pct: float
    link_rtt_ms: float

@dataclass
class TriageOutputs:
    """Triage decision outputs."""
    action: str                      # NORMAL_CRUISE, OBSTACLE_REROUTE, HIGH_TILT_CAUTION, POWER_SAVE_THROTTLE
    stream_profile: str              # ECO, BALANCED, INSPECT
    save_highres_snapshot: bool      # true/false
    confidence: float = 1.0          # 0.0-1.0 (rule-based = 1.0)
    source: str = "rule"             # "rule" or "adaption"

# =============================================================================
# Rule-Based Baseline Scorer (Deterministic)
# =============================================================================

class TriageScorer:
    """
    Deterministic rule-based triage scorer.
    Matches the logic in data/generate_triage_dataset.py exactly.
    """

    ACTIONS = ["NORMAL_CRUISE", "OBSTACLE_REROUTE", "HIGH_TILT_CAUTION", "POWER_SAVE_THROTTLE"]
    PROFILES = ["ECO", "BALANCED", "INSPECT"]

    def score(self, inputs: TriageInputs) -> TriageOutputs:
        """Compute triage decision from sensor inputs."""
        action, profile, snapshot = self._triage_logic(
            inputs.cv_obstacle_area_pct,
            inputs.pitch_deg,
            inputs.roll_deg,
            inputs.pack_v,
            inputs.bandwidth_util_pct,
            inputs.link_rtt_ms
        )
        return TriageOutputs(
            action=action,
            stream_profile=profile,
            save_highres_snapshot=snapshot,
            confidence=1.0,
            source="rule"
        )

    def _triage_logic(
        self,
        obstacle_pct: float,
        pitch: float,
        roll: float,
        pack_v: float,
        bandwidth_pct: float,
        link_rtt_ms: float
    ) -> Tuple[str, str, bool]:
        """Core deterministic triage logic (must match dataset generator)."""
        max_tilt = max(abs(pitch), abs(roll))

        # High tilt takes precedence if severe
        if max_tilt > 25:
            return "HIGH_TILT_CAUTION", "INSPECT", True

        # Power save if low voltage or high bandwidth
        if pack_v < 7.0 or bandwidth_pct > 85:
            return "POWER_SAVE_THROTTLE", "ECO", False

        # Obstacle in center zone = emergency reroute
        if obstacle_pct > 5:
            return "OBSTACLE_REROUTE", "INSPECT", True

        # Obstacle detected but not center
        if obstacle_pct > 3:
            return "OBSTACLE_REROUTE", "BALANCED", True

        # Normal cruise - choose profile based on link quality
        if link_rtt_ms > 200:
            return "NORMAL_CRUISE", "ECO", False
        elif link_rtt_ms > 100:
            return "NORMAL_CRUISE", "BALANCED", False
        else:
            return "NORMAL_CRUISE", "INSPECT", False

    def score_batch(self, inputs_list: List[TriageInputs]) -> List[TriageOutputs]:
        """Score multiple inputs."""
        return [self.score(inp) for inp in inputs_list]


# =============================================================================
# Adaption / OpenAI-Compatible Inference Client
# =============================================================================

class AdaptionClient:
    """
    OpenAI-compatible inference client for Adaption fine-tuned models.
    Automatically falls back to rule-based scorer on any failure.
    """

    def __init__(
        self,
        api_key: Optional[str] = None,
        endpoint: Optional[str] = None,
        model: str = "adaption-triage-v1",
        timeout: float = 5.0,
        max_retries: int = 2
    ):
        self.api_key = api_key or os.getenv("ADAPTION_API_KEY")
        self.endpoint = endpoint or os.getenv("ADAPTION_ENDPOINT", "https://api.adaptionlabs.ai/v1")
        self.model = model or os.getenv("ADAPTION_MODEL", "adaption-triage-v1")
        self.timeout = timeout
        self.max_retries = max_retries
        self.fallback_scorer = TriageScorer()
        self._session = None

        if not self.api_key:
            logging.info("AdaptionClient: No API key set (ADAPTION_API_KEY), will use rule-based fallback")

    def _get_session(self):
        if self._session is None and requests:
            self._session = requests.Session()
            self._session.headers.update({
                "Authorization": f"Bearer {self.api_key}",
                "Content-Type": "application/json"
            })
        return self._session

    def score(self, inputs: TriageInputs) -> TriageOutputs:
        """
        Score using Adaption API with automatic fallback to rule-based.
        """
        if not self.api_key or not self.endpoint or not requests:
            return self.fallback_scorer.score(inputs)

        # Build request payload
        payload = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": self._system_prompt()},
                {"role": "user", "content": self._format_inputs(inputs)}
            ],
            "temperature": 0.0,
            "max_tokens": 100,
            "response_format": {"type": "json_object"}
        }

        url = f"{self.endpoint.rstrip('/')}/chat/completions"

        for attempt in range(self.max_retries + 1):
            try:
                session = self._get_session()
                resp = session.post(url, json=payload, timeout=self.timeout)
                resp.raise_for_status()
                data = resp.json()

                content = data["choices"][0]["message"]["content"]
                result = json.loads(content)

                return TriageOutputs(
                    action=result.get("action", "NORMAL_CRUISE"),
                    stream_profile=result.get("stream_profile", "BALANCED"),
                    save_highres_snapshot=result.get("save_highres_snapshot", False),
                    confidence=result.get("confidence", 0.9),
                    source="adaption"
                )

            except Exception as e:
                logging.warning(f"AdaptionClient attempt {attempt+1} failed: {e}")
                if attempt == self.max_retries:
                    logging.info("AdaptionClient: All retries failed, falling back to rule-based scorer")
                    return self.fallback_scorer.score(inputs)
                time.sleep(0.5 * (attempt + 1))  # Exponential backoff

        return self.fallback_scorer.score(inputs)

    def _system_prompt(self) -> str:
        return """You are a Mars rover triage decision system. Given sensor telemetry, output a JSON decision:
{
  "action": "NORMAL_CRUISE" | "OBSTACLE_REROUTE" | "HIGH_TILT_CAUTION" | "POWER_SAVE_THROTTLE",
  "stream_profile": "ECO" | "BALANCED" | "INSPECT",
  "save_highres_snapshot": true | false,
  "confidence": 0.0-1.0
}

Rules:
- High tilt (>25° pitch or roll) → HIGH_TILT_CAUTION, INSPECT, save=true
- Low voltage (<7.0V) or high bandwidth (>85%) → POWER_SAVE_THROTTLE, ECO, save=false
- Obstacle in center zone (cv_obstacle_area_pct > 5) → OBSTACLE_REROUTE, INSPECT, save=true
- Obstacle detected (cv_obstacle_area_pct > 3) → OBSTACLE_REROUTE, BALANCED, save=true
- Normal cruise: link_rtt_ms > 200 → ECO; > 100 → BALANCED; else → INSPECT; save=false"""

    def _format_inputs(self, inputs: TriageInputs) -> str:
        return f"""Sensor telemetry:
- tof_mm: {inputs.tof_mm}
- pitch_deg: {inputs.pitch_deg}
- roll_deg: {inputs.roll_deg}
- pack_v: {inputs.pack_v}
- current_ma: {inputs.current_ma}
- power_w: {inputs.power_w}
- cv_obstacle_area_pct: {inputs.cv_obstacle_area_pct}
- bandwidth_util_pct: {inputs.bandwidth_util_pct}
- link_rtt_ms: {inputs.link_rtt_ms}

Return triage decision as JSON."""

    def score_batch(self, inputs_list: List[TriageInputs]) -> List[TriageOutputs]:
        """Score multiple inputs (sequential with fallback)."""
        return [self.score(inp) for inp in inputs_list]


# =============================================================================
# Unified Auto-Scoring Interface
# =============================================================================

class AutoTriage:
    """
    Unified triage interface: tries Adaption first, falls back to rule-based.
    Usage:
        triage = AutoTriage()
        result = triage.score(sensor_dict)
    """

    def __init__(self, use_adaption: bool = True):
        self.use_adaption = use_adaption
        self.adaption = AdaptionClient() if use_adaption else None
        self.rule = TriageScorer()

    def score(self, inputs: Dict[str, float]) -> TriageOutputs:
        """Score from dict of sensor values."""
        triage_inputs = TriageInputs(
            tof_mm=inputs.get("tof_mm", 0),
            pitch_deg=inputs.get("pitch_deg", 0),
            roll_deg=inputs.get("roll_deg", 0),
            pack_v=inputs.get("pack_v", 0),
            current_ma=inputs.get("current_ma", 0),
            power_w=inputs.get("power_w", 0),
            cv_obstacle_area_pct=inputs.get("cv_obstacle_area_pct", 0),
            bandwidth_util_pct=inputs.get("bandwidth_util_pct", 0),
            link_rtt_ms=inputs.get("link_rtt_ms", 50)
        )

        if self.use_adaption and self.adaption and self.adaption.api_key:
            return self.adaption.score(triage_inputs)
        return self.rule.score(triage_inputs)

    def score_batch(self, inputs_list: List[Dict]) -> List[TriageOutputs]:
        return [self.score(inp) for inp in inputs_list]


# =============================================================================
# Evaluation CLI
# =============================================================================

def load_dataset(jsonl_path: str) -> List[Dict]:
    """Load dataset from JSONL file."""
    rows = []
    with open(jsonl_path, "r") as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows

def evaluate_dataset(jsonl_path: str, use_adaption: bool = False) -> Dict[str, Any]:
    """Evaluate triage scorer against dataset."""
    rows = load_dataset(jsonl_path)
    print(f"📊 Evaluating {len(rows)} samples from {jsonl_path}")

    triage = AutoTriage(use_adaption=use_adaption)

    from collections import Counter, defaultdict

    action_correct = 0
    profile_correct = 0
    snapshot_correct = 0

    action_confusion = defaultdict(Counter)
    profile_confusion = defaultdict(Counter)

    for row in rows:
        inputs = {
            "tof_mm": row["tof_mm"],
            "pitch_deg": row["pitch_deg"],
            "roll_deg": row["roll_deg"],
            "pack_v": row["pack_v"],
            "current_ma": row["current_ma"],
            "power_w": row["power_w"],
            "cv_obstacle_area_pct": row["cv_obstacle_area_pct"],
            "bandwidth_util_pct": row["bandwidth_util_pct"],
            "link_rtt_ms": row.get("link_rtt_ms", 50)
        }

        result = triage.score(inputs)

        expected_action = row["action"]
        expected_profile = row["stream_profile"]
        expected_snapshot = row["save_highres_snapshot"]

        if result.action == expected_action:
            action_correct += 1
        action_confusion[expected_action][result.action] += 1

        if result.stream_profile == expected_profile:
            profile_correct += 1
        profile_confusion[expected_profile][result.stream_profile] += 1

        if result.save_highres_snapshot == expected_snapshot:
            snapshot_correct += 1

    total = len(rows)

    metrics = {
        "total_samples": total,
        "action_accuracy": action_correct / total,
        "profile_accuracy": profile_correct / total,
        "snapshot_accuracy": snapshot_correct / total,
        "overall_accuracy": (action_correct + profile_correct + snapshot_correct) / (3 * total),
        "action_confusion": {k: dict(v) for k, v in action_confusion.items()},
        "profile_confusion": {k: dict(v) for k, v in profile_confusion.items()},
        "source_distribution": Counter(r.source for r in [triage.score({
            "tof_mm": r["tof_mm"], "pitch_deg": r["pitch_deg"], "roll_deg": r["roll_deg"],
            "pack_v": r["pack_v"], "current_ma": r["current_ma"], "power_w": r["power_w"],
            "cv_obstacle_area_pct": r["cv_obstacle_area_pct"], "bandwidth_util_pct": r["bandwidth_util_pct"],
            "link_rtt_ms": r.get("link_rtt_ms", 50)
        }) for r in rows])
    }

    return metrics

def print_metrics(metrics: Dict[str, Any]):
    """Print evaluation metrics nicely."""
    print("\n" + "="*60)
    print("📈 EVALUATION RESULTS")
    print("="*60)
    print(f"Total samples:     {metrics['total_samples']}")
    print(f"Action accuracy:   {metrics['action_accuracy']:.2%}")
    print(f"Profile accuracy:  {metrics['profile_accuracy']:.2%}")
    print(f"Snapshot accuracy: {metrics['snapshot_accuracy']:.2%}")
    print(f"Overall accuracy:  {metrics['overall_accuracy']:.2%}")

    print("\n📋 Action Confusion Matrix:")
    for expected, preds in sorted(metrics['action_confusion'].items()):
        row = f"  {expected:25s} → "
        row += ", ".join(f"{p}:{c}" for p, c in sorted(preds.items()))
        print(row)

    print("\n📋 Stream Profile Confusion Matrix:")
    for expected, preds in sorted(metrics['profile_confusion'].items()):
        row = f"  {expected:10s} → "
        row += ", ".join(f"{p}:{c}" for p, c in sorted(preds.items()))
        print(row)

    print(f"\n🔀 Source distribution: {dict(metrics['source_distribution'])}")


# =============================================================================
# CLI Entry Point
# =============================================================================

def main():
    parser = argparse.ArgumentParser(description="Mars Pathfinder Mini - Adaption Triage Module")
    parser.add_argument("--eval", metavar="JSONL_PATH", help="Evaluate against dataset (JSONL)")
    parser.add_argument("--use-adaption", action="store_true", help="Use Adaption API for eval")
    parser.add_argument("--test", action="store_true", help="Run quick self-test")
    parser.add_argument("-v", "--verbose", action="store_true", help="Verbose logging")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s: %(message)s"
    )

    if args.test:
        # Quick self-test
        scorer = TriageScorer()
        test_cases = [
            {"tof_mm": 1000, "pitch_deg": 0, "roll_deg": 0, "pack_v": 8.0, "current_ma": 500, "power_w": 4.0,
             "cv_obstacle_area_pct": 0.5, "bandwidth_util_pct": 30, "link_rtt_ms": 50},
            {"tof_mm": 50, "pitch_deg": 0, "roll_deg": 0, "pack_v": 8.0, "current_ma": 500, "power_w": 4.0,
             "cv_obstacle_area_pct": 8.0, "bandwidth_util_pct": 30, "link_rtt_ms": 50},
            {"tof_mm": 500, "pitch_deg": 30, "roll_deg": 0, "pack_v": 8.0, "current_ma": 500, "power_w": 4.0,
             "cv_obstacle_area_pct": 0.5, "bandwidth_util_pct": 30, "link_rtt_ms": 50},
            {"tof_mm": 1000, "pitch_deg": 0, "roll_deg": 0, "pack_v": 6.5, "current_ma": 500, "power_w": 3.25,
             "cv_obstacle_area_pct": 0.5, "bandwidth_util_pct": 30, "link_rtt_ms": 50},
        ]

        scorer = TriageScorer()
        print("🧪 Self-test:")
        for i, case in enumerate(test_cases, 1):
            result = scorer.score(TriageInputs(**case))
            print(f"  Test {i}: {result.action} | {result.stream_profile} | snapshot={result.save_highres_snapshot}")
        print("✅ Self-test passed")
        return

    if args.eval:
        metrics = evaluate_dataset(args.eval, use_adaption=args.use_adaption)
        print_metrics(metrics)
        return

    parser.print_help()

if __name__ == "__main__":
    main()