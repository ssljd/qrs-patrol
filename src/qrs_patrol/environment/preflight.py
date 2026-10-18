"""P01 E01 environment preflight and evidence collection."""

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
from typing import Any, Dict, List, Optional, Sequence


EXPECTED_LEGGED_GYM_COMMIT = "8fa29acc6fd1910c3d9659eef6310bdd301cde0a"
EXPECTED_RSL_RL_COMMIT = "2ad79cf0caa85b91721abfe358105f869a784121"
EXPECTED_RSL_RL_TAG = "v1.0.2"
EXPECTED_TASK = "anymal_c_flat"


def _command(
    args: Sequence[str], cwd: Optional[Path] = None, timeout: int = 60
) -> Dict[str, Any]:
    try:
        result = subprocess.run(
            list(args),
            cwd=str(cwd) if cwd is not None else None,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {
            "command": list(args),
            "returncode": None,
            "stdout": "",
            "stderr": f"{type(exc).__name__}: {exc}",
        }
    return {
        "command": list(args),
        "returncode": result.returncode,
        "stdout": result.stdout,
        "stderr": result.stderr,
    }


def collect_git_state(repository: Path, revision: str = "HEAD") -> Dict[str, Any]:
    """Return a bounded Git identity and worktree record."""

    repository = repository.resolve()
    head = _command(("git", "-C", str(repository), "rev-parse", "HEAD"))
    expected = _command(
        ("git", "-C", str(repository), "rev-parse", "--verify", f"{revision}^{{commit}}")
    )
    branch = _command(
        ("git", "-C", str(repository), "symbolic-ref", "--quiet", "--short", "HEAD")
    )
    status = _command(("git", "-C", str(repository), "status", "--short"))
    remote = _command(("git", "-C", str(repository), "remote", "get-url", "origin"))
    if head["returncode"] != 0 or expected["returncode"] != 0 or status["returncode"] != 0:
        raise ValueError(f"cannot inspect Git repository: {repository}")
    status_lines = [line for line in status["stdout"].splitlines() if line]
    return {
        "path": str(repository),
        "commit": head["stdout"].strip(),
        "expected_revision": revision,
        "expected_commit": expected["stdout"].strip(),
        "matches_expected": head["stdout"].strip() == expected["stdout"].strip(),
        "branch": branch["stdout"].strip() if branch["returncode"] == 0 else "detached",
        "dirty": bool(status_lines),
        "status": status_lines,
        "remote": remote["stdout"].strip() if remote["returncode"] == 0 else "none",
    }


def _inside(path_text: str, root: Path) -> bool:
    try:
        Path(path_text).resolve().relative_to(root.resolve())
    except ValueError:
        return False
    return True


def _json_line(output: str) -> Dict[str, Any]:
    for line in reversed(output.splitlines()):
        if line.lstrip().startswith("{"):
            return json.loads(line)
    raise ValueError("command output does not contain a JSON object")


def _check(
    checks: List[Dict[str, Any]], check_id: str, passed: bool, detail: str
) -> None:
    checks.append({"id": check_id, "passed": bool(passed), "detail": detail})


def _render_markdown(report: Dict[str, Any]) -> str:
    lines = [
        "# P01 E01 environment preflight",
        "",
        f"- Status: `{report['status']}`",
        f"- Recorded at UTC: `{report['recorded_at_utc']}`",
        f"- Robot/task: `ANYmal C / {report['task']}`",
        "- Isaac Gym: `Preview 4` (user-confirmed QRS target)",
        f"- Execution status: `{report['execution_status']}`",
        f"- Paper metrics status: `{report['paper_metrics_status']}`",
        "",
        "## Checks",
        "",
        "| Check | Result | Detail |",
        "|---|---|---|",
    ]
    for item in report["checks"]:
        result = "PASS" if item["passed"] else "FAIL"
        detail = str(item["detail"]).replace("|", "\\|").replace("\n", " ")
        lines.append(f"| `{item['id']}` | {result} | {detail} |")
    lines.extend(
        [
            "",
            "## Known deviations and warnings",
            "",
        ]
    )
    for warning in report["warnings"]:
        lines.append(f"- {warning}")
    lines.extend(
        [
            "",
            "## Claim boundary",
            "",
            "This E01 run verifies the environment and entry points only. It does not",
            "claim a five-iteration smoke, a converged policy, or reproduced paper metrics.",
            "",
        ]
    )
    return "\n".join(lines)


def run_preflight(
    *,
    output: Path,
    project_root: Path,
    isaac_gym_root: Path,
    legged_gym_root: Path,
    rsl_rl_root: Path,
    recovery_root: Optional[Path] = None,
    task: str = EXPECTED_TASK,
    minimum_free_disk_gib: int = 20,
) -> Dict[str, Any]:
    """Run P01 E01 checks, write evidence, and return the full report."""

    output = output.resolve()
    if output.exists():
        raise FileExistsError(f"evidence directory already exists: {output}")
    for label, path in (
        ("project", project_root),
        ("Isaac Gym", isaac_gym_root),
        ("legged_gym", legged_gym_root),
        ("rsl_rl", rsl_rl_root),
    ):
        if not path.is_dir():
            raise ValueError(f"{label} directory does not exist: {path}")

    output.mkdir(parents=True)
    checks: List[Dict[str, Any]] = []
    warnings = [
        "Pinned legged_gym documentation requests Preview 3; QRS intentionally uses the user-confirmed and locally validated Preview 4 package.",
    ]

    os_release: Dict[str, str] = {}
    with Path("/etc/os-release").open(encoding="utf-8") as stream:
        for raw_line in stream:
            if "=" in raw_line:
                key, value = raw_line.rstrip().split("=", 1)
                os_release[key] = value.strip('"')
    _check(
        checks,
        "ubuntu_20_04",
        os_release.get("ID") == "ubuntu" and os_release.get("VERSION_ID") == "20.04",
        os_release.get("PRETTY_NAME", "unknown"),
    )
    python_version = f"{sys.version_info.major}.{sys.version_info.minor}"
    _check(checks, "python_3_8", python_version == "3.8", platform.python_version())

    release_notes = isaac_gym_root / "docs" / "_sources" / "release-notes.rst.txt"
    preview4_evidence = release_notes.is_file() and "1.0.preview4" in release_notes.read_text(
        encoding="utf-8"
    )
    binding = isaac_gym_root / "python" / "isaacgym" / "_bindings" / "linux-x86_64" / "gym_38.so"
    _check(
        checks,
        "isaac_gym_preview4_evidence",
        preview4_evidence and binding.is_file(),
        f"release_notes={release_notes}; binding={binding}",
    )

    import_script = (
        "import json; import isaacgym; import torch; import rsl_rl; import legged_gym; "
        "print(json.dumps({'isaacgym': isaacgym.__file__, 'torch': torch.__version__, "
        "'cuda_runtime': torch.version.cuda, 'cuda_available': torch.cuda.is_available(), "
        "'gpu': torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'none', "
        "'rsl_rl': rsl_rl.__file__, 'legged_gym': legged_gym.__file__}))"
    )
    import_result = _command((sys.executable, "-c", import_script), cwd=project_root)
    import_info: Dict[str, Any] = {}
    if import_result["returncode"] == 0:
        try:
            import_info = _json_line(import_result["stdout"])
        except (ValueError, json.JSONDecodeError):
            import_info = {}
    import_ok = bool(import_info)
    _check(checks, "legacy_import", import_ok, import_result["stderr"].strip() or "imports completed")
    if import_ok:
        _check(checks, "torch_version", import_info["torch"] == "1.10.0+cu113", import_info["torch"])
        _check(checks, "torch_cuda_runtime", import_info["cuda_runtime"] == "11.3", str(import_info["cuda_runtime"]))
        _check(checks, "cuda_available", import_info["cuda_available"] is True, import_info["gpu"])
        _check(checks, "isaac_import_path", _inside(import_info["isaacgym"], isaac_gym_root), import_info["isaacgym"])
        _check(checks, "rsl_rl_import_path", _inside(import_info["rsl_rl"], rsl_rl_root), import_info["rsl_rl"])
        _check(checks, "legged_gym_import_path", _inside(import_info["legged_gym"], legged_gym_root), import_info["legged_gym"])

    gpu_result = _command(
        (
            "nvidia-smi",
            "--query-gpu=index,name,memory.total,memory.free,driver_version",
            "--format=csv,noheader,nounits",
        )
    )
    gpu_ok = gpu_result["returncode"] == 0 and "RTX 3070" in gpu_result["stdout"]
    _check(checks, "rtx_3070", gpu_ok, gpu_result["stdout"].strip() or gpu_result["stderr"].strip())

    disk = shutil.disk_usage(project_root)
    free_disk_gib = disk.free / (1024 ** 3)
    _check(
        checks,
        "free_disk",
        free_disk_gib >= minimum_free_disk_gib,
        f"{free_disk_gib:.2f} GiB free; minimum {minimum_free_disk_gib} GiB",
    )

    project_git = collect_git_state(project_root)
    legged_git = collect_git_state(legged_gym_root, EXPECTED_LEGGED_GYM_COMMIT)
    rsl_git = collect_git_state(rsl_rl_root, EXPECTED_RSL_RL_TAG)
    git_state = {"project": project_git, "legged_gym": legged_git, "rsl_rl": rsl_git}
    _check(checks, "project_git_clean", not project_git["dirty"], project_git["commit"])
    _check(
        checks,
        "legged_gym_pin",
        legged_git["matches_expected"] and not legged_git["dirty"],
        legged_git["commit"],
    )
    _check(checks, "rsl_rl_pin", rsl_git["matches_expected"], rsl_git["commit"])
    if rsl_git["dirty"]:
        warnings.append("rsl_rl v1.0.2 has a local compatibility patch; its status and full diff are preserved in this evidence directory.")

    registry = legged_gym_root / "legged_gym" / "envs" / "__init__.py"
    registry_lines = [
        line.strip()
        for line in registry.read_text(encoding="utf-8").splitlines()
        if "task_registry.register" in line
    ]
    task_pattern = re.compile(rf'task_registry\.register\(\s*["\']{re.escape(task)}["\']')
    task_registered = any(task_pattern.search(line) for line in registry_lines)
    _check(checks, "task_registered", task_registered, task)

    train_script = legged_gym_root / "legged_gym" / "scripts" / "train.py"
    train_help = _command((sys.executable, str(train_script), "--help"), cwd=legged_gym_root)
    _check(
        checks,
        "train_help",
        train_help["returncode"] == 0 and "--task" in train_help["stdout"],
        f"returncode={train_help['returncode']}",
    )

    pip_freeze = _command((sys.executable, "-m", "pip", "freeze"), cwd=project_root)
    _check(checks, "pip_freeze", pip_freeze["returncode"] == 0, f"returncode={pip_freeze['returncode']}")

    highest_passing_environment_count = 0
    if recovery_root is not None:
        official_marker = recovery_root / "official.pass"
        debug_marker = recovery_root / "debug-64.pass"
        recovery_ok = official_marker.is_file() and debug_marker.is_file()
        highest_passing_environment_count = 64 if recovery_ok else 0
        _check(
            checks,
            "prior_official_and_debug_evidence",
            recovery_ok,
            str(recovery_root.resolve()),
        )

    status = "passed" if all(item["passed"] for item in checks) else "failed"
    report: Dict[str, Any] = {
        "schema_version": 1,
        "experiment_id": "P01-E01",
        "recorded_at_utc": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
        "status": status,
        "execution_status": "succeeded" if status == "passed" else "failed",
        "paper_metrics_status": "not-evaluated",
        "task": task,
        "highest_passing_environment_count": highest_passing_environment_count,
        "checks": checks,
        "warnings": warnings,
        "imports": import_info,
        "git": git_state,
        "system": {
            "os": os_release.get("PRETTY_NAME", "unknown"),
            "python": platform.python_version(),
            "python_executable": sys.executable,
            "conda_environment": os.environ.get("CONDA_DEFAULT_ENV", "none"),
            "free_disk_gib": round(free_disk_gib, 2),
            "gpu_inventory": gpu_result["stdout"].strip(),
        },
    }

    (output / "environment.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    (output / "environment.md").write_text(_render_markdown(report), encoding="utf-8")
    (output / "hardware.txt").write_text(
        f"platform={platform.platform()}\npython={platform.python_version()}\n"
        f"cpu_count={os.cpu_count()}\nfree_disk_gib={free_disk_gib:.2f}\n"
        f"gpu_inventory:\n{gpu_result['stdout']}{gpu_result['stderr']}",
        encoding="utf-8",
    )
    (output / "pip-freeze.txt").write_text(
        pip_freeze["stdout"] + pip_freeze["stderr"], encoding="utf-8"
    )
    (output / "git-state.txt").write_text(
        json.dumps(git_state, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    (output / "task-registry.txt").write_text("\n".join(registry_lines) + "\n", encoding="utf-8")
    (output / "train-help.txt").write_text(
        train_help["stdout"] + train_help["stderr"], encoding="utf-8"
    )
    rsl_patch = _command(("git", "-C", str(rsl_rl_root), "diff", "--binary"))
    (output / "rsl-rl-local.patch").write_text(rsl_patch["stdout"], encoding="utf-8")
    return report
