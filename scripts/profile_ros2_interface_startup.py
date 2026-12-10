#!/usr/bin/env python3
"""Profile the startup cost of ros2_robot_interface / ros2-viser.

This is a measurement tool, not part of the runtime. It times the phases of
``ROS2RobotInterface.connect()`` and the discovery helpers so regressions (or
fixes) in startup latency can be checked against a baseline.

Usage (source ROS first, then use the repo venv):

    source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
    .venv/bin/python scripts/profile_ros2_interface_startup.py connect --variant viser
    .venv/bin/python scripts/profile_ros2_interface_startup.py connect --variant viser --repeat 3
    .venv/bin/python scripts/profile_ros2_interface_startup.py discovery
    .venv/bin/python scripts/profile_ros2_interface_startup.py graph --param-node /ocs2_wbc_controller

``--variant`` mirrors the two real callers:

* ``viser``:  ros2-viser's ``_create_ros2_interface`` config (nav disabled,
             explicit robot_description/joint_states topics).
* ``fasim``:  fasim-motrix's ``Ros2ControlBackend.connect`` config
             (nav disabled, auto-detect everything else).
* ``default``: ``ROS2RobotInterfaceConfig()`` defaults (nav auto-detect enabled).

Run ``connect`` from a directory other than the repo root: the repo root contains
a directory named ``ros2_robot_interface`` which shadows the editable install.
"""

from __future__ import annotations

import argparse
import functools
import json
import os
import sys
import time

T_PROCESS = time.perf_counter()


def _resolve_variant_config(variant: str):
    from ros2_robot_interface import ROS2RobotInterfaceConfig

    if variant == "viser":
        return ROS2RobotInterfaceConfig(
            joint_states_topic="/joint_states",
            node_name="profile_connect_viser",
            namespace="",
            gripper_enabled=True,
            joint_state_timeout=3.0,
            topic_prefix="",
            robot_description_topic="/robot_description",
            nav_enabled=False,
        )
    if variant == "fasim":
        return ROS2RobotInterfaceConfig(
            node_name="profile_connect_fasim",
            namespace="",
            topic_prefix="",
            gripper_enabled=True,
            joint_state_timeout=3.0,
            nav_enabled=False,
        )
    return ROS2RobotInterfaceConfig(node_name="profile_connect_default")


def cmd_connect(args) -> int:
    import rclpy
    import rclpy.node as rclpy_node
    from ros2_robot_interface import ROS2RobotInterface
    from ros2_robot_interface.interface import connection as conn_mod
    from ros2_robot_interface.interface import joint_categories as jc_mod
    from ros2_robot_interface.interface import navigation as nav_mod
    from ros2_robot_interface.utils import discovery as disc_mod

    timings: list[tuple[str, float, dict]] = []

    def rec(name: str, dt: float, **extra) -> None:
        timings.append((name, dt, extra))

    def timed_method(cls, name: str, label: str | None = None) -> None:
        orig = getattr(cls, name)

        @functools.wraps(orig)
        def wrapper(*a, **k):
            t = time.perf_counter()
            try:
                return orig(*a, **k)
            finally:
                rec(label or name, time.perf_counter() - t)

        setattr(cls, name, wrapper)

    counts = {"nodes": 0}
    _orig_node_init = rclpy_node.Node.__init__

    @functools.wraps(_orig_node_init)
    def _node_init(self, *a, **k):
        counts["nodes"] += 1
        return _orig_node_init(self, *a, **k)

    rclpy_node.Node.__init__ = _node_init

    _orig_topics = conn_mod._discover_topics
    _orig_actions = conn_mod._discover_actions
    _orig_params = jc_mod._list_node_parameters

    @functools.wraps(_orig_topics)
    def _topics(*a, **k):
        t = time.perf_counter()
        try:
            return _orig_topics(*a, **k)
        finally:
            rec("discover_topics (temp node)", time.perf_counter() - t)

    @functools.wraps(_orig_actions)
    def _actions(*a, **k):
        t = time.perf_counter()
        try:
            return _orig_actions(*a, **k)
        finally:
            rec("discover_actions (temp node)", time.perf_counter() - t)

    @functools.wraps(_orig_params)
    def _params(full_node_name, **k):
        t = time.perf_counter()
        try:
            return _orig_params(full_node_name, **k)
        finally:
            rec("controller params", time.perf_counter() - t, node=full_node_name)

    conn_mod._discover_topics = _topics
    conn_mod._discover_actions = _actions
    jc_mod._list_node_parameters = _params

    from ros2_robot_interface.interface import joint_categories as jc_mod

    for _m in (
        "_discover_and_configure",
        "_create_interface_node",
        "_subscribe_core",
        "_create_body_head_io",
        "_create_action_clients",
        "_subscribe_wbc_and_force",
        "_create_handlers",
        "_create_joint_publishers",
        "_start_executor",
        "_resolve_core_topics",
    ):
        timed_method(conn_mod.ConnectionMixin, _m)
    timed_method(jc_mod.JointCategoryMixin, "_load_joint_category_config")
    timed_method(nav_mod.NavigationMixin, "_try_init_nav2")

    config = _resolve_variant_config(args.variant)
    iface = ROS2RobotInterface(config)

    t_connect = time.perf_counter()
    try:
        iface.connect()
        error = None
    except Exception as exc:  # keep partial timings for empty/partial graphs
        error = f"{type(exc).__name__}: {exc}"
    total = time.perf_counter() - t_connect

    topology = {
        "topics": len(iface.robot_node.get_topic_names_and_types()) if iface.robot_node else 0,
        "actions": len(disc_mod.get_action_names_and_types(iface.robot_node))
        if iface.robot_node
        else 0,
        "nodes": len(iface.robot_node.get_node_names_and_namespaces())
        if iface.robot_node
        else 0,
        "is_wbc": bool(getattr(iface, "is_wbc", False)),
        "robot_description": bool(iface.has_robot_description()),
        "joint_states": iface.get_joint_state() is not None,
    }
    try:
        iface.disconnect()
    except Exception:
        pass

    top_level = {
        "_discover_and_configure",
        "_load_joint_category_config",
        "_create_interface_node",
        "_subscribe_core",
        "_create_body_head_io",
        "_create_action_clients",
        "_subscribe_wbc_and_force",
        "_create_handlers",
        "_create_joint_publishers",
        "_start_executor",
        "_try_init_nav2",
        "_resolve_core_topics",
    }
    nested = {
        "discover_topics (temp node)",
        "discover_actions (temp node)",
        "controller params",
    }
    print(f"\nconnect() variant={args.variant}  total={total:.3f}s  error={error}")
    print(f"graph: {topology}")
    print(f"{'phase':<42s} {'sec':>8s}")
    accounted = 0.0
    for name, dt, extra in timings:
        if dt < 0.004:
            continue
        if name in top_level:
            accounted += dt
            indent = ""
        elif name in nested:
            indent = "  ↳ "
        else:
            indent = "  ? "
        suffix = f"  ({extra['node']})" if extra.get("node") else ""
        print(f"{indent}{name:<40s} {dt:>8.3f}{suffix}")
    print(f"{'DDS participants created':<42s} {counts['nodes']:>8d}")
    print(f"{'residual (fixed sleep/logging/etc.)':<42s} {max(0.0, total - accounted):>8.3f}")
    return 0 if error is None else 1


class timed:
    def __init__(self, sink: dict, key: str):
        self.sink = sink
        self.key = key

    def __enter__(self):
        self.t = time.perf_counter()
        return self

    def __exit__(self, *exc):
        self.sink[self.key] = round(time.perf_counter() - self.t, 4)


def _measure_node_cost(sink: dict, count: int = 3) -> None:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    rows = []
    for i in range(count):
        t = time.perf_counter()
        node = Node(f"profile_cost_{i}")
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        create = time.perf_counter() - t
        ex.spin_once(timeout_sec=0.02)
        t = time.perf_counter()
        ex.shutdown()
        node.destroy_node()
        rows.append({"create_s": round(create, 4), "destroy_s": round(time.perf_counter() - t, 4)})
    sink["dds_node_cost"] = rows


def _measure_snapshot(sink: dict) -> None:
    """Time the bounded snapshot policy connect() uses (50 ms settle, not count stability)."""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    node = Node("profile_snapshot")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    t0 = time.perf_counter()
    first = None
    topic_count = 0
    settle_s = 0.05
    while time.perf_counter() - t0 < settle_s + 0.05:  # small slack for node startup
        ex.spin_once(timeout_sec=0.005)
        names = node.get_topic_names_and_types()
        topic_count = len(names)
        if topic_count and first is None:
            first = time.perf_counter() - t0
        if time.perf_counter() - t0 >= settle_s:
            break
    sink["graph_first_nonempty_s"] = round(first or -1, 4)
    sink["graph_snapshot_after_settle_s"] = round(time.perf_counter() - t0, 4)
    sink["graph_topics"] = topic_count
    t = time.perf_counter()
    actions = disc_get_actions(node)
    sink["action_snapshot_s"] = round(time.perf_counter() - t, 4)
    sink["action_count"] = len(actions)
    ex.shutdown()
    node.destroy_node()


def disc_get_actions(node):
    from rclpy.action import get_action_names_and_types

    return get_action_names_and_types(node)


def cmd_discovery(args) -> int:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from ros2_robot_interface.utils import discovery as disc
    from ros2_robot_interface.utils.rclpy_context import ensure_rclpy_context

    ensure_rclpy_context()
    out: dict = {}
    _measure_node_cost(out)

    # one-shot latched URDF arrival (what a subscription really needs to wait)
    node = disc._create_temp_node("profile_latched")[0]
    from rclpy.executors import SingleThreadedExecutor

    ex = SingleThreadedExecutor()
    ex.add_node(node)
    box = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(String, "/robot_description", lambda m: box.setdefault("v", m), qos)
    node.create_subscription(JointState, "/joint_states", lambda m: box.setdefault("j", m), 10)
    t0 = time.perf_counter()
    while "j" not in box and time.perf_counter() - t0 < 2.0:
        ex.spin_once(timeout_sec=0.005)
    out["first_joint_state_s"] = round(time.perf_counter() - t0, 4)
    out["joint_state_received"] = "j" in box
    ex.shutdown()
    node.destroy_node()

    _measure_snapshot(out)

    with timed(out, "discover_topics_s"):
        out["discover_topics"] = len(disc.discover_topics())
    with timed(out, "discover_actions_s"):
        out["discover_actions"] = len(disc.discover_actions())
    with timed(out, "discover_robot_description_topics_s"):
        out["robot_description_topics"] = disc.discover_robot_description_topics()

    param_node = args.param_node
    if param_node:
        from rclpy.executors import SingleThreadedExecutor
        from rcl_interfaces.srv import ListParameters
        from rclpy.node import Node

        # library path: temp node + fixed sleeps + teardown
        with timed(out, "library_list_node_parameters_s"):
            out["param_count"] = len(disc.list_node_parameters(param_node))

        # persistent node path: service call only (what connect() could do)
        client_node = Node("profile_param_client")
        cex = SingleThreadedExecutor()
        cex.add_node(client_node)
        import threading

        threading.Thread(target=cex.spin, daemon=True).start()
        cl = client_node.create_client(ListParameters, f"{param_node}/list_parameters")
        t = time.perf_counter()
        ok = cl.wait_for_service(timeout_sec=0.3)
        out["param_wait_for_service_s"] = round(time.perf_counter() - t, 4)
        if ok:
            fut = cl.call_async(ListParameters.Request())
            t = time.perf_counter()
            while not fut.done() and time.perf_counter() - t < 0.5:
                time.sleep(0.001)
            out["param_list_call_s"] = round(time.perf_counter() - t, 4)
        cex.shutdown()
        client_node.destroy_node()

    print(json.dumps(out, indent=2, ensure_ascii=False))
    return 0


def cmd_viser(args) -> int:
    """Phase timing of ros2_vis.ROS2ViserVisualizer.start() (headless, no browser)."""
    import functools

    t_imports = time.perf_counter()
    import viser
    import ros2_viser.visualizer as viz_mod
    from ros2_viser import ROS2ViserConfig, ROS2ViserVisualizer
    from ros2_robot_interface import ROS2RobotInterface

    imports_s = time.perf_counter() - t_imports

    timings: list[tuple[str, float]] = []

    def rec(name: str, dt: float) -> None:
        timings.append((name, dt))

    def timed_method(cls, name: str, label: str | None = None) -> None:
        orig = getattr(cls, name)

        @functools.wraps(orig)
        def wrapper(*a, **k):
            t = time.perf_counter()
            try:
                return orig(*a, **k)
            finally:
                rec(label or name, time.perf_counter() - t)

        setattr(cls, name, wrapper)

    for _m in (
        "_scan_robot_description_topics",
        "_prune_root_robot_sessions",
        "_ensure_viser_server",
        "_switch_robot",
        "_create_session",
        "_wait_for_robot_description",
        "_load_urdf_model",
        "_create_urdf_scene",
    ):
        timed_method(viz_mod.ROS2ViserVisualizer, _m)
    timed_method(ROS2RobotInterface, "connect", "interface.connect")

    _real_server = viser.ViserServer

    def _server_on_port(*a, **k):
        k.setdefault("port", args.port)
        return _real_server(*a, **k)

    viz_mod.viser.ViserServer = _server_on_port

    config = ROS2ViserConfig(
        robot_description_topic=args.robot_description_topic,
        joint_states_topic="/joint_states",
        root_node_name="/robot",
        robot_description_timeout=args.robot_timeout,
    )
    visualizer = ROS2ViserVisualizer(config)
    t0 = time.perf_counter()
    error = None
    try:
        visualizer.start()
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
    total = time.perf_counter() - t0

    robot_ready = None
    if getattr(visualizer, "_selected_robot_topic", None):
        deadline = time.perf_counter() + 90.0
        while time.perf_counter() < deadline:
            if not getattr(visualizer, "_switching_robot", False):
                if visualizer._robot_sessions:
                    robot_ready = time.perf_counter() - t0
                break
            time.sleep(0.02)

    try:
        visualizer.stop()
    except Exception:
        pass

    robot_note = f"{robot_ready:.3f}s" if robot_ready is not None else "n/a"
    print(
        f"\nviser start() total={total:.3f}s  imports={imports_s:.3f}s  "
        f"robot_ready(after start)={robot_note}  error={error}"
    )
    for name, dt in timings:
        if dt >= 0.004:
            print(f"{name:<42s} {dt:>8.3f}")
    return 0 if error is None else 1


def cmd_all(args) -> int:
    rc = cmd_discovery(args)
    rc2 = 0
    for i in range(args.repeat):
        print(f"\n--- connect run {i + 1}/{args.repeat} ---")
        rc2 |= cmd_connect(args)
    return rc or rc2


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_connect = sub.add_parser("connect", help="phase timing of ROS2RobotInterface.connect()")
    p_connect.add_argument("--variant", default="viser", choices=["viser", "fasim", "default"])
    p_connect.add_argument("--repeat", type=int, default=1)
    p_connect.set_defaults(func=cmd_connect)

    p_disc = sub.add_parser("discovery", help="microbenchmarks for discovery helpers / DDS node cost")
    p_disc.add_argument("--param-node", default="", help="e.g. /ocs2_wbc_controller")
    p_disc.set_defaults(func=cmd_discovery)

    p_viser = sub.add_parser("viser", help="phase timing of ros2-viser start()")
    p_viser.add_argument("--port", type=int, default=8097, help="Viser server port (keep 8080 free)")
    p_viser.add_argument("--robot-description-topic", default="/robot_description")
    p_viser.add_argument("--robot-timeout", type=float, default=8.0)
    p_viser.set_defaults(func=cmd_viser)

    p_all = sub.add_parser("all", help="discovery + connect")
    p_all.add_argument("--variant", default="viser", choices=["viser", "fasim", "default"])
    p_all.add_argument("--repeat", type=int, default=1)
    p_all.add_argument("--param-node", default="")
    p_all.set_defaults(func=cmd_all)

    args = parser.parse_args()
    try:
        rc = args.func(args)
    except KeyboardInterrupt:
        rc = 130
    return rc


if __name__ == "__main__":
    if os.path.abspath(os.getcwd()) == os.path.dirname(os.path.dirname(os.path.abspath(__file__))):
        print(
            "Run this script from a directory other than the repo root, e.g.\n"
            "  cd /tmp && .venv/bin/python <repo>/scripts/profile_ros2_interface_startup.py connect",
            file=sys.stderr,
        )
        sys.exit(2)
    sys.exit(main())
