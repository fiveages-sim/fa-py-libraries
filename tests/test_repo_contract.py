"""Executable contract for the repository-level docs.

These checks replace prose that used to be duplicated in ``README.md`` /
``AGENTS.md``: command lists, submodule inventory, environment values, and the
instruction-file budget. Run from the repo root:

    .venv/bin/python -m pytest tests -q
"""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8", errors="replace")


# ---------------------------------------------------------------------------
# Single source of truth: run.sh usage()
# ---------------------------------------------------------------------------

_SECTION_WORDS = {
    "Python", "配置", "临时", "本地", "可视化", "VR", "机器人", "其他",
    "用法", "不带参数时", "同一", "Re", "ROS", "PYTHON",
}


def _run_sh_subcommands() -> set[str]:
    text = _read("run.sh")
    match = re.search(r"usage\(\)\s*\{(.*?)\n\}", text, flags=re.S)
    assert match, "run.sh must keep a usage() function"
    commands: set[str] = set()
    for line in match.group(1).splitlines():
        line = line.strip()
        if not line.startswith('echo "  '):
            continue
        payload = line[len('echo "  '):].strip().rstrip('"').strip()
        token = payload.split()[0]
        if re.fullmatch(r"[a-z][a-z0-9-]*", token) and token not in _SECTION_WORDS:
            commands.add(token)
    return commands


def test_run_sh_help_is_the_only_command_documentation():
    """README documents commands only by pointing at `./run.sh --help`."""
    readme = _read("README.md")
    assert "./run.sh --help" in readme or "run.sh --help" in readme, (
        "README.md must point at `./run.sh --help` instead of duplicating the "
        "command list"
    )
    assert "| 分类 | 命令 | 说明 |" not in readme, (
        "Duplicated run.sh command table found in README.md; the usage() function "
        "and this contract are the source of truth"
    )


def test_run_sh_usage_lists_core_entry_points():
    commands = _run_sh_subcommands()
    expected = {
        "viser",
        "vr",
        "vr-hand",
        "vr-xrt",
        "vr-video",
        "vr-panorama",
        "record",
        "playback",
        "versions",
    }
    missing = expected - commands
    assert not missing, f"run.sh usage() lost documented entry points: {sorted(missing)}"


# ---------------------------------------------------------------------------
# Submodule inventory
# ---------------------------------------------------------------------------


def _gitmodules_paths() -> dict[str, str]:
    text = _read(".gitmodules")
    return dict(re.findall(r'\[submodule "([^"]+)"\]\s*\n\s*path = (.+?)\s*$', text, re.M))


def test_every_submodule_is_a_checkout():
    paths = _gitmodules_paths()
    assert paths, ".gitmodules must list the workspace submodules"
    for name, path in paths.items():
        assert (ROOT / path).is_dir(), f"submodule {name!r} missing at {path!r}"


def test_readme_lists_every_submodule():
    readme = _read("README.md")
    for name in _gitmodules_paths():
        assert f"`{name}`" in readme or f"`{name}/`" in readme, (
            f"README.md does not mention submodule {name!r}"
        )


# ---------------------------------------------------------------------------
# Environment configuration
# ---------------------------------------------------------------------------


def test_backend_setting_is_one_of_the_supported_backends():
    data = tomllib.loads(_read(".fa-env.toml"))
    backend = data.get("backend")
    assert backend in {"conda", "uv"}, f"unsupported backend {backend!r}"
    if backend == "uv":
        assert data.get("uv", {}).get("venv")
    else:
        assert data.get("conda", {}).get("name")


def test_env_loader_exposes_the_same_backend_names():
    loader = _read("scripts/fa-env.sh")
    assert 'FA_ENV_DEFAULT_BACKEND="conda"' in loader
    assert 'FA_ENV_DEFAULT_UV_VENV=".venv"' in loader


# ---------------------------------------------------------------------------
# Agent instruction budget
# ---------------------------------------------------------------------------

MAX_AGENTS_MD_BYTES = 4096


def test_agents_md_stays_small_and_defers_to_automation():
    path = ROOT / "AGENTS.md"
    assert path.is_file(), "AGENTS.md is the only agent instruction file"
    raw = path.read_bytes()
    assert len(raw) <= MAX_AGENTS_MD_BYTES, (
        f"AGENTS.md is {len(raw)} bytes; keep the instruction budget at "
        f"{MAX_AGENTS_MD_BYTES} bytes and move conventions into tests/linters"
    )
    text = raw.decode("utf-8")
    assert "./run.sh --help" in text
    assert ".venv/bin/python" in text
    for forbidden in ("| 分类 |", "## run.sh 命令"):
        assert forbidden not in text


# ---------------------------------------------------------------------------
# Agent process artifacts must stay out of git
# ---------------------------------------------------------------------------

AGENT_ARTIFACT_PATTERNS = (
    "docs/agents/eval-data/",
    ".audit_runs/",
    ".dsh_audit/",
    ".tmp_profile/",
    ".tmp_verify/",
    ".agent_runs/",
    ".pytest_cache/",
)


def test_agent_process_artifacts_are_gitignored():
    ignore = _read(".gitignore")
    missing = [pattern for pattern in AGENT_ARTIFACT_PATTERNS if pattern not in ignore]
    assert not missing, (
        "Agent-run artifacts and caches must be gitignored instead of committed: "
        f"missing patterns {missing}"
    )
