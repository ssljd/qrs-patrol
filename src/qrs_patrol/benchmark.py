"""Four-scene benchmark planning and independent acceptance auditing."""

from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import yaml


REQUIRED_SCENES = (
    "substation_room",
    "manufacturing_floor",
    "warehouse_park",
    "underground_passage",
)
REQUIRED_CONDITIONS = ("C0", "C1", "C2", "C3", "C4")
REQUIRED_EPISODE_FIELDS = (
    "scene",
    "condition",
    "profile",
    "applied_perturbations",
    "perturbation_evidence",
    "seed",
    "episode",
    "locomotion_success",
    "fell",
    "route_completed",
    "checkpoint_errors_m",
    "collision",
    "minimum_clearance_m",
    "replanning_latencies_seconds",
    "anomaly_counts",
    "inference_frequency_hz",
    "real_time_factor",
    "cpu_percent",
    "memory_percent",
    "gpu_percent",
    "fault_expected",
    "fault_detected",
    "fault_response_seconds",
    "fault_recovered",
)


def repository_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _mapping(value: Any, name: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(name + " must be a mapping")
    return value


def _resolve_inside(root: Path, raw: Any, name: str) -> Path:
    if not isinstance(raw, str) or not raw.strip():
        raise ValueError(name + " must be a non-empty path")
    path = (root / raw).resolve()
    try:
        path.relative_to(root)
    except ValueError as exc:
        raise ValueError(name + " leaves the project root: " + raw) from exc
    if not path.is_file():
        raise FileNotFoundError(name + " is missing: " + str(path))
    return path


def load_scene_catalog(path: Path, project_root: Optional[Path] = None) -> Dict[str, Any]:
    root = (project_root or repository_root()).resolve()
    document = yaml.safe_load(path.resolve().read_text(encoding="utf-8"))
    if not isinstance(document, Mapping) or int(document.get("schema_version", 0)) != 1:
        raise ValueError("scene catalog schema_version must be 1")
    raw_scenes = _mapping(document.get("scenes"), "scenes")
    if set(raw_scenes) != set(REQUIRED_SCENES):
        raise ValueError("scene catalog must contain exactly the four P01 scenes")
    default_scene = str(document.get("default_scene", ""))
    if default_scene not in raw_scenes:
        raise ValueError("default_scene must name a declared scene")
    scenes: Dict[str, Dict[str, Any]] = {}
    for scene_id, raw_scene in raw_scenes.items():
        scene = _mapping(raw_scene, "scene " + str(scene_id))
        scenes[str(scene_id)] = {
            "title": str(scene.get("title", scene_id)),
            "description": str(scene.get("description", "")),
            "world": str(_resolve_inside(root, scene.get("world"), "scene world")),
            "map": str(_resolve_inside(root, scene.get("map"), "scene map")),
            "route": str(_resolve_inside(root, scene.get("route"), "scene route")),
        }
    return {
        "schema_version": 1,
        "default_scene": default_scene,
        "scenes": scenes,
        "source": str(path.resolve()),
    }


def load_benchmark_protocol(path: Path) -> Dict[str, Any]:
    document = yaml.safe_load(path.resolve().read_text(encoding="utf-8"))
    if not isinstance(document, Mapping) or int(document.get("schema_version", 0)) != 1:
        raise ValueError("benchmark protocol schema_version must be 1")
    if document.get("project") != "P01":
        raise ValueError("benchmark protocol must identify P01")
    tiers = _mapping(document.get("tiers"), "tiers")
    for tier_id, minimum_episodes, minimum_seeds in (("M0", 10, 3), ("M1", 30, 5)):
        tier = _mapping(tiers.get(tier_id), "tier " + tier_id)
        seeds = tier.get("seeds")
        if int(tier.get("episodes_per_scene", 0)) < minimum_episodes:
            raise ValueError(tier_id + " episode budget is below the required minimum")
        if int(tier.get("minimum_seeds_per_scene", 0)) < minimum_seeds:
            raise ValueError(tier_id + " seed budget is below the required minimum")
        if not isinstance(seeds, list) or len(set(int(seed) for seed in seeds)) < minimum_seeds:
            raise ValueError(tier_id + " does not declare enough unique seeds")
    conditions = _mapping(document.get("conditions"), "conditions")
    if set(conditions) != set(REQUIRED_CONDITIONS):
        raise ValueError("benchmark protocol must contain exactly C0 through C4")
    for condition_id, raw_condition in conditions.items():
        condition = _mapping(raw_condition, "condition " + str(condition_id))
        requirements = condition.get("requirements")
        if not isinstance(requirements, list) or not requirements or not all(
            isinstance(item, str) and item for item in requirements
        ):
            raise ValueError("condition requirements must be a non-empty string list")
        if len(requirements) != len(set(requirements)):
            raise ValueError("condition requirements must not contain duplicates")
    profiles = _mapping(document.get("profiles"), "profiles")
    by_condition: Dict[str, set] = defaultdict(set)
    for profile_id, raw_profile in profiles.items():
        profile = _mapping(raw_profile, "profile " + str(profile_id))
        condition_id = str(profile.get("condition", ""))
        perturbations = profile.get("perturbations")
        if condition_id not in REQUIRED_CONDITIONS:
            raise ValueError("benchmark profile has an unknown condition")
        if not isinstance(perturbations, list) or not perturbations or not all(
            isinstance(item, str) and item for item in perturbations
        ):
            raise ValueError("profile perturbations must be a non-empty string list")
        if len(perturbations) != len(set(perturbations)):
            raise ValueError("profile perturbations must not contain duplicates")
        unknown = set(perturbations) - set(conditions[condition_id]["requirements"])
        if unknown:
            raise ValueError("profile declares perturbations outside its condition")
        by_condition[condition_id].update(str(item) for item in perturbations)
    for condition_id in REQUIRED_CONDITIONS:
        required = set(str(item) for item in conditions[condition_id]["requirements"])
        if by_condition[condition_id] != required:
            raise ValueError("benchmark profiles do not cover " + condition_id)
    thresholds = _mapping(_mapping(document.get("metrics"), "metrics").get("thresholds"), "thresholds")
    required_thresholds = {
        "locomotion_success_rate_min",
        "fall_rate_max",
        "route_completion_rate_min",
        "checkpoint_arrival_error_m_max",
        "collision_episode_rate_max",
        "replanning_latency_seconds_max",
        "anomaly_macro_f1_min",
        "inference_frequency_hz_min",
        "real_time_factor_min",
        "fault_detection_rate_min",
        "fault_response_seconds_max",
        "fault_recovery_rate_min",
        "continuous_run_seconds_min",
        "unhandled_exceptions_max",
    }
    missing = sorted(required_thresholds - set(thresholds))
    if missing:
        raise ValueError("benchmark thresholds are incomplete: " + ", ".join(missing))
    result = dict(document)
    result["_config_path"] = str(path.resolve())
    return result


def build_episode_plan(
    catalog: Mapping[str, Any], protocol: Mapping[str, Any], tier: str
) -> List[Dict[str, Any]]:
    if tier not in {"M0", "M1"}:
        raise ValueError("tier must be M0 or M1")
    budget = _mapping(protocol["tiers"][tier], "tier " + tier)
    count = int(budget["episodes_per_scene"])
    seeds = [int(value) for value in budget["seeds"]]
    plan = []
    profiles_by_condition = {
        condition_id: [
            str(profile_id)
            for profile_id, profile in protocol["profiles"].items()
            if str(profile["condition"]) == condition_id
        ]
        for condition_id in REQUIRED_CONDITIONS
    }
    condition_counts = {condition_id: 0 for condition_id in REQUIRED_CONDITIONS}
    for scene_id in REQUIRED_SCENES:
        if scene_id not in catalog["scenes"]:
            raise ValueError("catalog is missing scene: " + scene_id)
        for episode_index in range(count):
            condition = REQUIRED_CONDITIONS[episode_index % len(REQUIRED_CONDITIONS)]
            profiles = profiles_by_condition[condition]
            profile = profiles[condition_counts[condition] % len(profiles)]
            condition_counts[condition] += 1
            plan.append(
                {
                    "project": "P01",
                    "tier": tier,
                    "scene": scene_id,
                    "condition": condition,
                    "profile": profile,
                    "planned_perturbations": list(
                        protocol["profiles"][profile]["perturbations"]
                    ),
                    "seed": seeds[episode_index % len(seeds)],
                    "episode": episode_index + 1,
                }
            )
    return plan


def profile_perturbations(
    protocol: Mapping[str, Any], profile_id: str, condition: Optional[str] = None
) -> Tuple[str, ...]:
    """Return a validated frozen perturbation tuple for one runtime profile."""

    profiles = _mapping(protocol.get("profiles"), "profiles")
    if profile_id not in profiles:
        raise ValueError("unknown benchmark profile: " + str(profile_id))
    profile = _mapping(profiles[profile_id], "profile " + str(profile_id))
    profile_condition = str(profile.get("condition", ""))
    if condition is not None and profile_condition != condition:
        raise ValueError("benchmark profile does not belong to " + str(condition))
    perturbations = profile.get("perturbations")
    if not isinstance(perturbations, list) or not perturbations:
        raise ValueError("benchmark profile has no perturbations")
    return tuple(str(item) for item in perturbations)


def _rate(values: Iterable[bool]) -> float:
    items = list(values)
    return sum(1 for value in items if value) / float(len(items)) if items else 0.0


def _percentile(values: Iterable[float], fraction: float) -> Optional[float]:
    ordered = sorted(float(value) for value in values)
    if not ordered:
        return None
    index = max(0, min(len(ordered) - 1, int(math.ceil(fraction * len(ordered))) - 1))
    return ordered[index]


def _macro_f1(
    episodes: Sequence[Mapping[str, Any]], classes: Sequence[str]
) -> Tuple[float, Dict[str, Dict[str, float]]]:
    per_class: Dict[str, Dict[str, float]] = {}
    scores = []
    for label in classes:
        tp = fp = fn = 0
        for episode in episodes:
            counts = _mapping(episode.get("anomaly_counts", {}), "anomaly_counts")
            values = _mapping(counts.get(label, {}), "anomaly count " + label)
            tp += int(values.get("tp", 0))
            fp += int(values.get("fp", 0))
            fn += int(values.get("fn", 0))
        precision = tp / float(tp + fp) if tp + fp else 0.0
        recall = tp / float(tp + fn) if tp + fn else 0.0
        f1 = 2.0 * precision * recall / (precision + recall) if precision + recall else 0.0
        per_class[label] = {
            "tp": tp,
            "fp": fp,
            "fn": fn,
            "precision": precision,
            "recall": recall,
            "f1": f1,
        }
        scores.append(f1)
    return statistics.mean(scores) if scores else 0.0, per_class


def audit_campaign(
    catalog: Mapping[str, Any], protocol: Mapping[str, Any], campaign: Mapping[str, Any]
) -> Dict[str, Any]:
    tier_id = str(campaign.get("tier", ""))
    if tier_id not in {"M0", "M1"}:
        raise ValueError("campaign tier must be M0 or M1")
    episodes = campaign.get("episodes")
    if not isinstance(episodes, list) or not all(isinstance(item, Mapping) for item in episodes):
        raise ValueError("campaign episodes must be a list of mappings")
    budget = protocol["tiers"][tier_id]
    thresholds = protocol["metrics"]["thresholds"]
    checks: Dict[str, bool] = {}
    by_scene: Dict[str, List[Mapping[str, Any]]] = defaultdict(list)
    identities = set()
    for episode in episodes:
        missing_fields = sorted(set(REQUIRED_EPISODE_FIELDS) - set(episode))
        if missing_fields:
            raise ValueError("episode fields are incomplete: " + ", ".join(missing_fields))
        scene = str(episode.get("scene", ""))
        condition = str(episode.get("condition", ""))
        if scene not in catalog["scenes"] or condition not in REQUIRED_CONDITIONS:
            raise ValueError("episode contains an unknown scene or condition")
        profile_id = str(episode["profile"])
        if profile_id not in protocol["profiles"]:
            raise ValueError("episode contains an unknown benchmark profile")
        profile = protocol["profiles"][profile_id]
        if str(profile["condition"]) != condition:
            raise ValueError("episode profile does not belong to its condition")
        applied = episode["applied_perturbations"]
        if not isinstance(applied, list) or not all(
            isinstance(item, str) and item for item in applied
        ):
            raise ValueError("applied_perturbations must be a non-empty list of strings")
        evidence = _mapping(episode["perturbation_evidence"], "perturbation_evidence")
        if set(evidence) != set(applied):
            raise ValueError("perturbation evidence must match applied perturbations")
        for perturbation, raw_evidence in evidence.items():
            item_evidence = _mapping(raw_evidence, "perturbation evidence " + perturbation)
            if item_evidence.get("observed") is not True:
                raise ValueError("perturbation is missing observed evidence: " + perturbation)
        planned_perturbations = {str(item) for item in profile["perturbations"]}
        if not planned_perturbations.issubset(set(applied)):
            missing = sorted(planned_perturbations - set(applied))
            raise ValueError(
                "episode condition {} is missing perturbations: {}".format(
                    condition, ", ".join(missing)
                )
            )
        identity = (scene, condition, int(episode.get("seed", -1)), int(episode.get("episode", -1)))
        if identity in identities:
            raise ValueError("duplicate episode identity: " + repr(identity))
        identities.add(identity)
        for name in ("checkpoint_errors_m", "replanning_latencies_seconds"):
            values = episode[name]
            if not isinstance(values, list) or not values:
                raise ValueError(name + " must be a non-empty list in every episode")
            if not all(math.isfinite(float(value)) and float(value) >= 0.0 for value in values):
                raise ValueError(name + " contains an invalid value")
        for name in (
            "minimum_clearance_m",
            "inference_frequency_hz",
            "real_time_factor",
            "cpu_percent",
            "memory_percent",
            "gpu_percent",
        ):
            if not math.isfinite(float(episode[name])):
                raise ValueError(name + " must be finite")
        counts = _mapping(episode["anomaly_counts"], "anomaly_counts")
        if set(counts) != set(str(item) for item in protocol["metrics"]["anomaly_classes"]):
            raise ValueError("anomaly_counts must contain every declared anomaly class")
        for label, values in counts.items():
            values = _mapping(values, "anomaly count " + str(label))
            if set(values) != {"tp", "fp", "fn"} or any(int(value) < 0 for value in values.values()):
                raise ValueError("invalid anomaly counts for " + str(label))
        if bool(episode["fault_expected"]) and episode["fault_response_seconds"] is None:
            raise ValueError("fault_response_seconds is required for a fault episode")
        by_scene[scene].append(episode)

    checks["all_scenes_present"] = set(by_scene) == set(REQUIRED_SCENES)
    for scene_id in REQUIRED_SCENES:
        scene_episodes = by_scene.get(scene_id, [])
        prefix = "scene." + scene_id + "."
        checks[prefix + "episode_budget"] = len(scene_episodes) >= int(budget["episodes_per_scene"])
        checks[prefix + "seed_budget"] = len({int(item["seed"]) for item in scene_episodes}) >= int(
            budget["minimum_seeds_per_scene"]
        )
        checks[prefix + "condition_coverage"] = {
            str(item["condition"]) for item in scene_episodes
        } == set(REQUIRED_CONDITIONS)
        for condition_id in REQUIRED_CONDITIONS:
            condition_episodes = [
                item for item in scene_episodes if str(item["condition"]) == condition_id
            ]
            applied = {
                str(value)
                for item in condition_episodes
                for value in item["applied_perturbations"]
            }
            required = {
                str(value)
                for value in protocol["conditions"][condition_id]["requirements"]
            }
            checks[prefix + "perturbation_coverage." + condition_id] = required.issubset(
                applied
            )

    checkpoint_errors = [
        float(value) for item in episodes for value in item.get("checkpoint_errors_m", [])
    ]
    replanning = [
        float(value) for item in episodes for value in item.get("replanning_latencies_seconds", [])
    ]
    fault_episodes = [item for item in episodes if bool(item.get("fault_expected"))]
    inference = [float(item.get("inference_frequency_hz", 0.0)) for item in episodes]
    realtime = [float(item.get("real_time_factor", 0.0)) for item in episodes]
    macro_f1, anomaly_classes = _macro_f1(
        episodes, [str(item) for item in protocol["metrics"]["anomaly_classes"]]
    )
    metrics = {
        "episode_count": len(episodes),
        "locomotion_success_rate": _rate(bool(item.get("locomotion_success")) for item in episodes),
        "fall_rate": _rate(bool(item.get("fell")) for item in episodes),
        "route_completion_rate": _rate(bool(item.get("route_completed")) for item in episodes),
        "checkpoint_arrival_error_m_mean": statistics.mean(checkpoint_errors) if checkpoint_errors else None,
        "checkpoint_arrival_error_m_max": max(checkpoint_errors) if checkpoint_errors else None,
        "collision_episode_rate": _rate(bool(item.get("collision")) for item in episodes),
        "minimum_obstacle_clearance_m": min(
            (float(item["minimum_clearance_m"]) for item in episodes), default=None
        ),
        "replanning_latency_seconds_p95": _percentile(replanning, 0.95),
        "replanning_latency_seconds_max": max(replanning) if replanning else None,
        "anomaly_macro_f1": macro_f1,
        "anomaly_classes": anomaly_classes,
        "inference_frequency_hz_min": min(inference) if inference else 0.0,
        "real_time_factor_min": min(realtime) if realtime else 0.0,
        "cpu_percent_max": max((float(item.get("cpu_percent", 0.0)) for item in episodes), default=0.0),
        "memory_percent_max": max((float(item.get("memory_percent", 0.0)) for item in episodes), default=0.0),
        "gpu_percent_max": max((float(item.get("gpu_percent", 0.0)) for item in episodes), default=0.0),
        "fault_detection_rate": _rate(bool(item.get("fault_detected")) for item in fault_episodes),
        "fault_response_seconds_max": max(
            (float(item["fault_response_seconds"]) for item in fault_episodes if item.get("fault_response_seconds") is not None),
            default=None,
        ),
        "fault_recovery_rate": _rate(bool(item.get("fault_recovered")) for item in fault_episodes),
        "continuous_run_seconds": float(campaign.get("continuous_run_seconds", 0.0)),
        "unhandled_exceptions": int(campaign.get("unhandled_exceptions", 0)),
    }
    checks.update(
        {
            "metric.locomotion_success_rate": metrics["locomotion_success_rate"] >= float(thresholds["locomotion_success_rate_min"]),
            "metric.fall_rate": metrics["fall_rate"] <= float(thresholds["fall_rate_max"]),
            "metric.route_completion_rate": metrics["route_completion_rate"] >= float(thresholds["route_completion_rate_min"]),
            "metric.checkpoint_arrival_error": metrics["checkpoint_arrival_error_m_max"] is not None and metrics["checkpoint_arrival_error_m_max"] <= float(thresholds["checkpoint_arrival_error_m_max"]),
            "metric.collision_episode_rate": metrics["collision_episode_rate"] <= float(thresholds["collision_episode_rate_max"]),
            "metric.replanning_latency": metrics["replanning_latency_seconds_max"] is not None and metrics["replanning_latency_seconds_max"] <= float(thresholds["replanning_latency_seconds_max"]),
            "metric.anomaly_macro_f1": metrics["anomaly_macro_f1"] >= float(thresholds["anomaly_macro_f1_min"]),
            "metric.inference_frequency": metrics["inference_frequency_hz_min"] >= float(thresholds["inference_frequency_hz_min"]),
            "metric.real_time_factor": metrics["real_time_factor_min"] >= float(thresholds["real_time_factor_min"]),
            "metric.fault_coverage": bool(fault_episodes),
            "metric.fault_detection_rate": metrics["fault_detection_rate"] >= float(thresholds["fault_detection_rate_min"]),
            "metric.fault_response": metrics["fault_response_seconds_max"] is not None and metrics["fault_response_seconds_max"] <= float(thresholds["fault_response_seconds_max"]),
            "metric.fault_recovery_rate": metrics["fault_recovery_rate"] >= float(thresholds["fault_recovery_rate_min"]),
            "metric.continuous_run": metrics["continuous_run_seconds"] >= float(thresholds["continuous_run_seconds_min"]),
            "metric.unhandled_exceptions": metrics["unhandled_exceptions"] <= int(thresholds["unhandled_exceptions_max"]),
        }
    )
    failed = sorted(name for name, value in checks.items() if not value)
    return {
        "schema_version": 1,
        "experiment_id": "P01-E17",
        "tier": tier_id,
        "status": "passed" if not failed else "failed",
        "metrics": metrics,
        "checks": checks,
        "failed_checks": failed,
    }


def assemble_campaign(
    plan_document: Mapping[str, Any],
    episode_documents: Sequence[Mapping[str, Any]],
    continuous_document: Mapping[str, Any],
) -> Dict[str, Any]:
    """Join raw collector outputs only when they exactly match a frozen plan."""

    if int(plan_document.get("schema_version", 0)) != 1:
        raise ValueError("campaign plan schema_version must be 1")
    tier = str(plan_document.get("tier", ""))
    planned = plan_document.get("episodes")
    if tier not in {"M0", "M1"} or not isinstance(planned, list):
        raise ValueError("campaign plan is malformed")
    identity_fields = ("scene", "condition", "profile", "seed", "episode")

    def identity(item: Mapping[str, Any]) -> Tuple[Any, ...]:
        return tuple(item.get(name) for name in identity_fields)

    planned_identities = [identity(_mapping(item, "planned episode")) for item in planned]
    actual_identities = [identity(_mapping(item, "episode result")) for item in episode_documents]
    if len(set(planned_identities)) != len(planned_identities):
        raise ValueError("campaign plan contains duplicate identities")
    if len(set(actual_identities)) != len(actual_identities):
        raise ValueError("episode results contain duplicate identities")
    missing = sorted(set(planned_identities) - set(actual_identities))
    unexpected = sorted(set(actual_identities) - set(planned_identities))
    if missing or unexpected:
        raise ValueError(
            "episode results do not exactly match the frozen plan "
            "(missing={}, unexpected={})".format(len(missing), len(unexpected))
        )
    if continuous_document.get("status") != "completed":
        raise ValueError("continuous-run evidence is not completed")
    duration = float(continuous_document.get("duration_seconds", 0.0))
    exceptions = int(continuous_document.get("unhandled_exceptions", -1))
    if not math.isfinite(duration) or duration < 0.0 or exceptions < 0:
        raise ValueError("continuous-run evidence has invalid metrics")
    by_identity = {identity(item): dict(item) for item in episode_documents}
    return {
        "schema_version": 1,
        "project": "P01",
        "tier": tier,
        "continuous_run_seconds": duration,
        "unhandled_exceptions": exceptions,
        "episodes": [by_identity[item] for item in planned_identities],
    }


def _write_new(path: Path, payload: Any) -> None:
    if path.exists():
        raise FileExistsError("refusing to overwrite output: " + str(path))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    root = repository_root()
    parser = argparse.ArgumentParser(description="Plan or audit the unified P01 four-scene benchmark")
    parser.add_argument("--scenes", type=Path, default=root / "configs/runtime/scenes.yaml")
    parser.add_argument("--protocol", type=Path, default=root / "configs/runtime/benchmark.yaml")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list-scenes")
    plan = commands.add_parser("plan")
    plan.add_argument("--tier", choices=("M0", "M1"), default="M0")
    plan.add_argument("--output", type=Path)
    audit = commands.add_parser("audit")
    audit.add_argument("--results", required=True, type=Path)
    audit.add_argument("--output", required=True, type=Path)
    assemble = commands.add_parser("assemble")
    assemble.add_argument("--plan", required=True, type=Path)
    assemble.add_argument("--episodes-root", required=True, type=Path)
    assemble.add_argument("--continuous", required=True, type=Path)
    assemble.add_argument("--output", required=True, type=Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    arguments = build_parser().parse_args(argv)
    try:
        catalog = load_scene_catalog(arguments.scenes)
        protocol = load_benchmark_protocol(arguments.protocol)
        if arguments.command == "list-scenes":
            for scene_id in REQUIRED_SCENES:
                scene = catalog["scenes"][scene_id]
                print("{:<22} {}".format(scene_id, scene["title"]))
            return 0
        if arguments.command == "plan":
            payload = {
                "schema_version": 1,
                "project": "P01",
                "tier": arguments.tier,
                "episodes": build_episode_plan(catalog, protocol, arguments.tier),
            }
            if arguments.output:
                _write_new(arguments.output, payload)
            else:
                print(json.dumps(payload, indent=2, sort_keys=True))
            return 0
        if arguments.command == "assemble":
            plan_document = json.loads(arguments.plan.read_text(encoding="utf-8"))
            episode_paths = sorted(arguments.episodes_root.glob("**/result.json"))
            episode_documents = [
                json.loads(path.read_text(encoding="utf-8")) for path in episode_paths
            ]
            continuous_document = json.loads(
                arguments.continuous.read_text(encoding="utf-8")
            )
            campaign = assemble_campaign(
                plan_document, episode_documents, continuous_document
            )
            _write_new(arguments.output, campaign)
            print(json.dumps({"status": "assembled", "episodes": len(episode_documents)}))
            return 0
        campaign = json.loads(arguments.results.read_text(encoding="utf-8"))
        report = audit_campaign(catalog, protocol, campaign)
        _write_new(arguments.output, report)
        print(json.dumps({"status": report["status"], "failed_checks": report["failed_checks"]}))
        return 0 if report["status"] == "passed" else 1
    except (FileExistsError, FileNotFoundError, KeyError, OSError, TypeError, ValueError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
