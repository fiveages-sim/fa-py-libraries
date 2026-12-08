# AGENTS.md — fa-py-libraries

Repository purpose: one workspace that wires four ROS 2 Python submodules
(`ros2_robot_interface`, `ros2-viser`, `vr_pose_publisher`, `xr_hand_retarget`)
and starts them through `init.sh` / `run.sh`.

Automation covers most conventions. Before inventing a rule, look for it in:
`tests/test_repo_contract.py`, `ros2_robot_interface/tests/test_docs_contract.py`,
`ros2-viser/tests/test_docs_contract.py`. If a rule is not there, put it there
instead of writing prose.

## Environment (facts, not preferences)

- ROS: Jazzy. Shells that touch ROS need
  `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`.
- Python: this repo's uv venv, `.venv/bin/python` (Python 3.12, editable installs
  of all submodules). Do not create a second venv.
- Tests: `.venv/bin/python -P -m pytest <package>/tests -q` (run from the repo
  root; `-P` prevents the root `ros2_robot_interface/` dir from shadowing the
  editable install, and avoids `ros2-viser/launch.py` shadowing ROS `launch`).
- Entry points: `./run.sh --help` is the source of truth; do not document commands
  anywhere else (`tests/test_repo_contract.py` checks this).
- Machine specifics (conda name, ROS workspace path) come from `.fa-env.toml`;
  never hardcode them into docs or code.

## Boundaries

- Submodule code lives in git submodules: commit there, update the root pointer
  separately. Root `README.md` is for humans; `docs/` keeps thrown-away analysis.
- `dist/`, `.venv/`, `xr_bags/`, `joint_records/`, `configs/local.yaml` are local
  artifacts — never edit or commit them.
- Agent process artifacts (eval runs/logs, `.audit_runs/`, `.dsh_audit/`, temp
  dirs, `.pytest_cache/`) are gitignored by contract; never commit them.
- Never print, copy, or commit API keys or `.dsh` credentials. Use environment
  variables or the credentials store.

## When ROS behaves oddly

- Stale topics/nodes from a dead simulation are normal: check publishers with
  `ros2 topic info`/`ros2 node list` before trusting a topic.
- The current ROS graph is shared by all processes on this host; do not launch a
  second `ros2_control`/sim stack "to test" without a distinct `ROS_DOMAIN_ID`.
