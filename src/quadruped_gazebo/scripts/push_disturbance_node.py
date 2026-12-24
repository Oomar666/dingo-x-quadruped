#!/usr/bin/env python3
"""Repeatable link-wrench disturbance injector for Dingo-X Gazebo Fortress tests.

Publishes ``ignition.msgs.EntityWrench`` to Gazebo Fortress 6.18's
``ApplyLinkWrench`` system plugin (``/world/<world>/wrench/persistent`` +
``/world/<world>/wrench/clear`` for exact-duration impulses, or
``/world/<world>/wrench`` for instantaneous single-step pulses).

Automatically resolves the live numeric ``base_link`` entity ID from
``/world/<world>/scene/info`` (falling back to entity name/type if unavailable)
and staggers the ``persistent`` and ``clear`` ``ign topic`` invocations by
``duration_s`` to cancel Ignition Transport's ~1.1 s CLI discovery latency.

Supports both:
  1. Standalone CLI one-shot impulse mode (for benchmark scripts & terminal tests)
  2. ROS 2 node mode (``--ros-node``) exposing ``/quadruped/apply_push``
     (``std_srvs/srv/Trigger``) with simulation-clock-accurate pulse timing.

Examples:
  # Default repeatable lateral roll push (~8-10 deg peak roll when stab OFF)
  ros2 run quadruped_gazebo push_disturbance_node.py --world flat

  # Explicit 3D force/torque pulse on ramp world
  ros2 run quadruped_gazebo push_disturbance_node.py \
      --world ramp --fx -10.0 --fy 0.0 --fz 0.0 --tx 4.9 --duration 0.15

  # ROS 2 service server mode (sim-time synchronized)
  ros2 run quadruped_gazebo push_disturbance_node.py --ros-node \
      --world flat --preset lateral_roll --torque 4.9 --duration 0.15 \
      --ros-args -p use_sim_time:=true
"""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
import time
from typing import Dict, Optional, Tuple


PRESETS: Dict[str, Tuple[float, float, float, float, float, float]] = {
    # name: (fx_dir, fy_dir, fz_dir, tx_dir, ty_dir, tz_dir) unit multipliers
    # Note: on flat.sdf (500 Hz DART, dt=0.002 s), a single-step instantaneous
    # roll torque of 190 N*m (= 0.38 N*m*s angular impulse) on base_link produces
    # a clean, +/-0.02 deg repeatable ~7-8 deg peak roll deflection without flipping
    # or ZMQ persistent/clear timing jitter.
    "lateral_roll": (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
    "lateral_roll_neg": (0.0, 0.0, 0.0, -1.0, 0.0, 0.0),
    "lateral_force": (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    "longitudinal_pitch": (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "longitudinal_pitch_fwd": (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "vertical_push": (0.0, 0.0, -1.0, 0.0, 0.0, 0.0),
    "roll_torque": (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
    "pitch_torque": (0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
}


def parse_link_entity_id(
    scene_info_text: str,
    model_name: str = "dingo_x",
    link_name: str = "base_link",
) -> Optional[int]:
    """Parse ``ignition.msgs.Scene`` protobuf text for a link's numeric entity ID."""
    in_model = False
    model_depth = 0
    in_link = False
    link_depth = 0
    cur_model_name: Optional[str] = None
    cur_link_name: Optional[str] = None
    cur_link_id: Optional[int] = None
    depth = 0

    for raw_line in scene_info_text.splitlines():
        line = raw_line.strip()
        opens = line.count("{")
        closes = line.count("}")

        if not in_model and line.startswith("model {"):
            in_model = True
            model_depth = depth + 1
            cur_model_name = None
        elif in_model and not in_link and line.startswith("link {") and depth == model_depth:
            in_link = True
            link_depth = depth + 1
            cur_link_name = None
            cur_link_id = None

        if in_model and not in_link and depth == model_depth:
            m = re.match(r'^name:\s*"([^"]+)"', line)
            if m:
                cur_model_name = m.group(1)
        elif in_link and depth == link_depth:
            m = re.match(r'^name:\s*"([^"]+)"', line)
            if m:
                cur_link_name = m.group(1)
            m = re.match(r"^id:\s*(\d+)", line)
            if m:
                cur_link_id = int(m.group(1))

        depth += opens - closes

        if in_link and depth < link_depth:
            if (
                cur_model_name == model_name
                and cur_link_name == link_name
                and cur_link_id is not None
            ):
                return cur_link_id
            in_link = False
        if in_model and depth < model_depth:
            in_model = False

    return None


def resolve_live_link_entity_id(
    world: str,
    model_name: str = "dingo_x",
    link_name: str = "base_link",
    timeout_ms: int = 2000,
) -> Optional[int]:
    """Query ``/world/<world>/scene/info`` via ``ign service`` for ``model::link`` ID."""
    if shutil.which("ign") is None:
        return None
    cmd = [
        "ign",
        "service",
        "-s",
        f"/world/{world}/scene/info",
        "--reqtype",
        "ignition.msgs.Empty",
        "--reptype",
        "ignition.msgs.Scene",
        "--timeout",
        str(timeout_ms),
        "--req",
        "",
    ]
    try:
        res = subprocess.run(
            cmd,
            check=False,
            capture_output=True,
            text=True,
            timeout=max(3.0, timeout_ms / 1000.0 + 2.0),
        )
    except subprocess.TimeoutExpired:
        return None

    if res.returncode != 0 or not res.stdout:
        return None
    return parse_link_entity_id(res.stdout, model_name=model_name, link_name=link_name)


def format_entity_fields(
    entity_name: str,
    entity_type: str,
    entity_id: Optional[int] = None,
) -> str:
    """Build inner protobuf text fields for ``ignition.msgs.Entity``."""
    if entity_id is not None:
        return f"id: {entity_id}, type: {entity_type}"
    return f'name: "{entity_name}", type: {entity_type}'


def format_entity_wrench_msg(
    entity_name: str,
    entity_type: str,
    fx: float,
    fy: float,
    fz: float,
    tx: float,
    ty: float,
    tz: float,
    entity_id: Optional[int] = None,
) -> str:
    """Build protobuf text payload for ``ignition.msgs.EntityWrench``."""
    ent = format_entity_fields(entity_name, entity_type, entity_id=entity_id)
    return (
        f"entity: {{{ent}}} "
        f"wrench: {{"
        f"force: {{x: {fx:.6f}, y: {fy:.6f}, z: {fz:.6f}}}, "
        f"torque: {{x: {tx:.6f}, y: {ty:.6f}, z: {tz:.6f}}}"
        f"}}"
    )


def format_entity_msg(
    entity_name: str,
    entity_type: str,
    entity_id: Optional[int] = None,
) -> str:
    """Build protobuf text payload for ``ignition.msgs.Entity`` (wrench clear)."""
    return format_entity_fields(entity_name, entity_type, entity_id=entity_id)


def publish_ign_topic(
    topic: str,
    msg_type: str,
    payload: str,
    dry_run: bool = False,
    timeout_s: float = 5.0,
) -> bool:
    """Publish a single message via ``ign topic -t ... -m ... -p ...``."""
    cmd = ["ign", "topic", "-t", topic, "-m", msg_type, "-p", payload]
    if dry_run:
        print(f"[DRY-RUN] {' '.join(cmd)}")
        return True

    if shutil.which("ign") is None:
        print("[ERROR] 'ign' CLI not found on PATH.", file=sys.stderr)
        return False

    try:
        res = subprocess.run(
            cmd,
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired:
        print(f"[ERROR] Timed out publishing to {topic}", file=sys.stderr)
        return False

    if res.returncode != 0:
        print(
            f"[ERROR] ign topic failed (rc={res.returncode}): {res.stderr.strip()}",
            file=sys.stderr,
        )
        return False
    return True


def apply_wrench_impulse(
    world: str,
    entity_name: str,
    entity_type: str,
    fx: float,
    fy: float,
    fz: float,
    tx: float,
    ty: float,
    tz: float,
    duration_s: float,
    mode: str = "persistent",
    dry_run: bool = False,
    sleep_fn=None,
    entity_id: Optional[int] = None,
    model_name: str = "dingo_x",
    link_name: str = "base_link",
) -> bool:
    """Apply a repeatable force/torque impulse to an Ignition Gazebo Fortress link.

    When ``entity_id`` is not supplied (and not ``dry_run``), automatically queries
    ``/world/<world>/scene/info`` to resolve the live numeric entity ID of
    ``<model_name>::<link_name>`` with ``type: LINK`` (required for reliable
    resolution in Gazebo Fortress 6.18 ``ApplyLinkWrench``). Falls back gracefully
    to ``entity_name`` / ``entity_type`` if the scene query fails.

    In ``persistent`` mode (default), launches ``/world/<world>/wrench/persistent``
    and staggers ``/world/<world>/wrench/clear`` by ``duration_s`` so Ignition
    Transport's ~1.1 s CLI discovery latency cancels out, followed by a guaranteed
    synchronous ``clear`` in a ``finally`` block so the wrench never stays latched.

    In ``instantaneous`` mode, publishes directly to ``/world/<world>/wrench``.
    """
    wait = sleep_fn if sleep_fn is not None else time.sleep

    resolved_id = entity_id
    effective_type = entity_type
    if resolved_id is None and not dry_run:
        resolved_id = resolve_live_link_entity_id(
            world=world, model_name=model_name, link_name=link_name
        )
        if resolved_id is not None:
            effective_type = "LINK"

    wrench_payload = format_entity_wrench_msg(
        entity_name, effective_type, fx, fy, fz, tx, ty, tz, entity_id=resolved_id
    )

    if mode == "instantaneous":
        topic = f"/world/{world}/wrench"
        return publish_ign_topic(
            topic, "ignition.msgs.EntityWrench", wrench_payload, dry_run=dry_run
        )

    persistent_topic = f"/world/{world}/wrench/persistent"
    clear_topic = f"/world/{world}/wrench/clear"
    clear_payload = format_entity_msg(entity_name, effective_type, entity_id=resolved_id)

    if dry_run:
        ok_start = publish_ign_topic(
            persistent_topic,
            "ignition.msgs.EntityWrench",
            wrench_payload,
            dry_run=True,
        )
        if duration_s > 0.0:
            wait(duration_s)
        ok_clear = publish_ign_topic(
            clear_topic,
            "ignition.msgs.Entity",
            clear_payload,
            dry_run=True,
        )
        return ok_start and ok_clear

    if shutil.which("ign") is None:
        print("[ERROR] 'ign' CLI not found on PATH.", file=sys.stderr)
        return False

    start_cmd = [
        "ign", "topic", "-t", persistent_topic,
        "-m", "ignition.msgs.EntityWrench", "-p", wrench_payload,
    ]
    clear_cmd = [
        "ign", "topic", "-t", clear_topic,
        "-m", "ignition.msgs.Entity", "-p", clear_payload,
    ]

    p_start = subprocess.Popen(
        start_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    p_clear: Optional[subprocess.Popen] = None
    ok_start = False
    ok_clear = False
    try:
        if duration_s > 0.0:
            wait(duration_s)
        p_clear = subprocess.Popen(
            clear_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        try:
            _, err_start = p_start.communicate(timeout=5.0)
            ok_start = p_start.returncode == 0
            if not ok_start:
                print(
                    f"[ERROR] ign topic persistent failed (rc={p_start.returncode}): {err_start.strip()}",
                    file=sys.stderr,
                )
        except subprocess.TimeoutExpired:
            p_start.kill()
            p_start.communicate()
            print(f"[ERROR] Timed out publishing to {persistent_topic}", file=sys.stderr)

        try:
            _, err_clear = p_clear.communicate(timeout=5.0)
            ok_clear = p_clear.returncode == 0
            if not ok_clear:
                print(
                    f"[ERROR] ign topic clear failed (rc={p_clear.returncode}): {err_clear.strip()}",
                    file=sys.stderr,
                )
        except subprocess.TimeoutExpired:
            p_clear.kill()
            p_clear.communicate()
            print(f"[ERROR] Timed out publishing to {clear_topic}", file=sys.stderr)
    finally:
        # Safety belt: ensure wrench is never left latched if p_clear finished early
        # or if an exception interrupted the staggered sequence.
        if p_start.poll() is None:
            p_start.kill()
            p_start.communicate()
        if p_clear is not None and p_clear.poll() is None:
            p_clear.kill()
            p_clear.communicate()
        ok_safety_clear = publish_ign_topic(
            clear_topic,
            "ignition.msgs.Entity",
            clear_payload,
            dry_run=False,
        )
        ok_clear = ok_clear or ok_safety_clear

    return ok_start and ok_clear


def resolve_wrench(args: argparse.Namespace) -> Tuple[float, float, float, float, float, float]:
    """Compute final (fx, fy, fz, tx, ty, tz) from preset + explicit overrides."""
    if args.preset is not None:
        dfx, dfy, dfz, dtx, dty, dtz = PRESETS[args.preset]
        fx = dfx * args.force
        fy = dfy * args.force
        fz = dfz * args.force
        tx = dtx * args.torque
        ty = dty * args.torque
        tz = dtz * args.torque
    else:
        fx, fy, fz = 0.0, 0.0, 0.0
        tx, ty, tz = 0.0, 0.0, 0.0

    if args.fx is not None:
        fx = args.fx
    if args.fy is not None:
        fy = args.fy
    if args.fz is not None:
        fz = args.fz
    if args.tx is not None:
        tx = args.tx
    if args.ty is not None:
        ty = args.ty
    if args.tz is not None:
        tz = args.tz

    if (
        args.preset is None
        and all(v is None for v in (args.fx, args.fy, args.fz, args.tx, args.ty, args.tz))
    ):
        # Default repeatable disturbance: 4.9 N*m lateral roll impulse (+X torque)
        tx = args.torque

    return fx, fy, fz, tx, ty, tz


def run_ros_node(
    args: argparse.Namespace,
    wrench: Tuple[float, float, float, float, float, float],
    ros_args: Optional[list] = None,
) -> int:
    """Run as a ROS 2 node exposing ``/quadruped/apply_push`` (sim-clock aware)."""
    import rclpy
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    fx, fy, fz, tx, ty, tz = wrench

    rclpy.init(args=ros_args)
    node = Node("push_disturbance_node")

    def sim_sleep(duration_s: float) -> None:
        if duration_s <= 0.0:
            return
        start = node.get_clock().now()
        target_ns = int(duration_s * 1e9)
        while rclpy.ok():
            elapsed_ns = (node.get_clock().now() - start).nanoseconds
            if elapsed_ns >= target_ns:
                break
            time.sleep(0.002)

    def handle_push(_req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        node.get_logger().info(
            f"Applying {args.mode} push to {args.model}::{args.link} in world '{args.world}': "
            f"F=({fx:.2f}, {fy:.2f}, {fz:.2f}) N, T=({tx:.2f}, {ty:.2f}, {tz:.2f}) N*m "
            f"for {args.duration:.3f} s"
        )
        ok = apply_wrench_impulse(
            world=args.world,
            entity_name=args.entity,
            entity_type=args.entity_type,
            fx=fx,
            fy=fy,
            fz=fz,
            tx=tx,
            ty=ty,
            tz=tz,
            duration_s=args.duration,
            mode=args.mode,
            dry_run=args.dry_run,
            sleep_fn=sim_sleep,
            entity_id=args.entity_id,
            model_name=args.model,
            link_name=args.link,
        )
        resp.success = ok
        resp.message = (
            f"Applied F=({fx:.2f},{fy:.2f},{fz:.2f}) N, "
            f"T=({tx:.2f},{ty:.2f},{tz:.2f}) N*m for {args.duration:.3f} s"
            if ok
            else "Failed to publish EntityWrench via ign topic"
        )
        return resp

    service_cb_group = MutuallyExclusiveCallbackGroup()
    node.create_service(
        Trigger,
        "/quadruped/apply_push",
        handle_push,
        callback_group=service_cb_group,
    )
    node.get_logger().info(
        f"push_disturbance_node ready on /quadruped/apply_push "
        f"(world='{args.world}', target='{args.model}::{args.link}', duration={args.duration:.3f}s)"
    )

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def parse_args(argv: Optional[list] = None) -> Tuple[argparse.Namespace, list]:
    parser = argparse.ArgumentParser(
        description="Apply repeatable Gazebo Fortress EntityWrench push impulses to Dingo-X."
    )
    parser.add_argument(
        "--world",
        default="flat",
        help="Gazebo SDF world name (flat, ramp, uneven, obstacles, friction, cross_slope).",
    )
    parser.add_argument(
        "--model",
        default="dingo_x",
        help="Target Gazebo model name for /world/<world>/scene/info lookup (default: dingo_x).",
    )
    parser.add_argument(
        "--link",
        default="base_link",
        help="Target link name under --model for /world/<world>/scene/info lookup (default: base_link).",
    )
    parser.add_argument(
        "--entity-id",
        type=int,
        default=None,
        help="Optional explicit Ignition numeric entity ID (skips scene/info lookup).",
    )
    parser.add_argument(
        "--entity",
        default="base_link",
        help="Fallback Ignition entity name if live ID lookup is unavailable (default: base_link).",
    )
    parser.add_argument(
        "--entity-type",
        default="LINK",
        choices=["LINK", "MODEL"],
        help="Ignition Entity.Type enum (default: LINK).",
    )
    parser.add_argument(
        "--preset",
        choices=sorted(PRESETS.keys()),
        default=None,
        help="Named disturbance direction preset.",
    )
    parser.add_argument(
        "--force",
        type=float,
        default=12.0,
        help="Force magnitude in Newtons for force presets (default: 12.0).",
    )
    parser.add_argument(
        "--torque",
        type=float,
        default=190.0,
        help=(
            "Torque magnitude in N*m for lateral_roll/roll_torque/pitch_torque presets "
            "(default: 190.0 -> 0.38 N*m*s single-step impulse at 500 Hz)."
        ),
    )
    parser.add_argument("--fx", type=float, default=None, help="Explicit force X (N).")
    parser.add_argument("--fy", type=float, default=None, help="Explicit force Y (N).")
    parser.add_argument("--fz", type=float, default=None, help="Explicit force Z (N).")
    parser.add_argument("--tx", type=float, default=None, help="Explicit torque X (N*m).")
    parser.add_argument("--ty", type=float, default=None, help="Explicit torque Y (N*m).")
    parser.add_argument("--tz", type=float, default=None, help="Explicit torque Z (N*m).")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.15,
        help="Impulse duration in seconds for persistent mode (default: 0.15).",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=0.0,
        help="Optional pre-impulse delay in seconds in CLI mode (default: 0.0).",
    )
    parser.add_argument(
        "--mode",
        choices=["persistent", "instantaneous"],
        default="instantaneous",
        help=(
            "'instantaneous' (default) sends a deterministic single-step impulse to "
            "/world/<w>/wrench (zero ZMQ clear-timing jitter); 'persistent' uses "
            "/world/<w>/wrench/persistent + staggered /wrench/clear for --duration pulses."
        ),
    )
    parser.add_argument(
        "--ros-node",
        action="store_true",
        help="Run as a ROS 2 service server on /quadruped/apply_push.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print exact ign topic commands without executing them.",
    )
    return parser.parse_known_args(argv)


def main(argv: Optional[list] = None) -> int:
    args, unknown = parse_args(argv)
    wrench = resolve_wrench(args)

    if args.ros_node:
        return run_ros_node(args, wrench, ros_args=unknown)

    fx, fy, fz, tx, ty, tz = wrench
    if args.delay > 0.0:
        time.sleep(args.delay)

    resolved_id = args.entity_id
    if resolved_id is None and not args.dry_run:
        resolved_id = resolve_live_link_entity_id(
            world=args.world, model_name=args.model, link_name=args.link
        )

    target_desc = (
        f"{args.model}::{args.link} (id={resolved_id})"
        if resolved_id is not None
        else f"{args.entity} ({args.entity_type})"
    )
    print(
        f"[push_disturbance] world={args.world} target={target_desc} mode={args.mode} "
        f"F=({fx:.2f}, {fy:.2f}, {fz:.2f}) N T=({tx:.2f}, {ty:.2f}, {tz:.2f}) N*m "
        f"duration={args.duration:.3f} s"
    )
    ok = apply_wrench_impulse(
        world=args.world,
        entity_name=args.entity,
        entity_type=args.entity_type,
        fx=fx,
        fy=fy,
        fz=fz,
        tx=tx,
        ty=ty,
        tz=tz,
        duration_s=args.duration,
        mode=args.mode,
        dry_run=args.dry_run,
        entity_id=resolved_id,
        model_name=args.model,
        link_name=args.link,
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
