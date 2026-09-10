#!/usr/bin/env python3
"""Regulate over the C++ Agilebot realtime path.

Edit the uppercase knobs below, then:

    python3 example/python/regulate_realtime.py

1. Optionally run MORA RRT-Connect, then walk its joint-space via chain.
2. Offline preview (same RealtimeLoop + RecordingTransport as dry-run).
3. If DUMP_CSV, write every 1 ms sample that sendSegment accepted
   (`DUMP.csv`), offline or online. A failed ACK still dumps the prefix
   that already left the host.
4. Downsample the finished command to VIZ_DT (default 100 ms) and open scene_viz.
5. If CONTROLLER_IP is set, send on the C++ cabinet path: POINTS × 1 ms
   samples per TCP packet under one seq, ACK-driven, TCP-only.

Python only configures. Encode, sockets, ACK, and the send loop stay in C++.
Empty CONTROLLER_IP stops after the preview / viz. To check that the dump
matches a second independent solve of this recipe, run the script twice with
the same knobs and diff the dumps; the cabinet-side ACK behaviour is covered
by `tests/python/test_regulate_realtime_mock.py`.

Bring the cabinet up in three steps, keeping a capture of each: HOLD_S > 0
with no goal, then a small DELTA_DEG move with CBF = False, then CBF = True.
TRACE prints one line per packet so ACK latency and the packet work budget are
visible while it runs.

For deep straight penetration, enable USE_RRT so the slow layer picks a
homotopy before the SCM fast layer tracks each via.
"""

from __future__ import annotations

import fcntl
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import microi_mpc as mim

# --- edit these ---
CONTROLLER_IP = ""  # e.g. "10.27.1.254"; empty => preview + viz only
VIZ = True  # dump traces and open scene_viz before sending
USE_RRT = False  # False keeps the original direct Regulate start-to-goal path
HOLD_S = 0.0  # >0 streams the start pose that many seconds
DELTA_DEG = 2.0  # j1 offset when GOAL is None
SPEED = 0.3  # scale vel/acc/jerk, in (0, 1]
CBF = True
SGR = True  # False tracks the raw setGoal() (short-horizon overshoot form)
SAFE = 0.02  # RRT margin, CBF air gap, and scene_viz threshold [m]
EXCLUDE = mim.default_excluded_devices()
USE_FEEDBACK = False
USE_RPC = True  # compat only; the cabinet path is TCP-only
TRACE = True  # one line per TrajectorySegment while sending
STARTUP_HOLD_PACKETS = 1  # 1 × 16 ms = 16 ms queued before the first live QP
LIMIT_MARGIN = 1.05  # 1 ms finite-difference gate vs the joint box (RealtimeLoop default)
MAX_S = 40.0
DUMP = str(Path(__file__).resolve().parent / "output" / "microi_mpc_regulate")
DUMP_CSV = True  # write output/microi


START = [2.43518, 1.5961, -0.94365, 0.693947, -1.15733, -0.56964]


GOAL = [
    1.63518,
    0.929613,
    -1.59365,
    2.84395,
    1.64267,
    -1.56964,
]

SAMPLE_DT = (
    mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS
)  # 1 _stream_regulate.csv (USA_L5)
VIZ_DT = 0.1  # scene_viz samples the finished 1 ms command at this period [s]
VIZ_BIN = ""  # empty => look next to the build tree
# --- end knobs ---

SAMPLE_DT = mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS  # 1 ms wire sample
POINTS = 32  # 16 × 1 ms; 32 bought >1 mm of CBF slack on this deep-penetration move
PLAN_DT = SAMPLE_DT * POINTS  # 16 ms Regulate / QP step
DT = SAMPLE_DT  # recorded / viz command is the 1 ms cubic fill
AXES = mim.constants.NUM_ARM_AXES


def _arr(xs) -> np.ndarray:
    return np.asarray(xs, dtype=float)[:AXES]


def scale_limits(limit, speed: float):
    limit.velocity_max = _arr(limit.velocity_max) * speed
    limit.acceleration_max = _arr(limit.acceleration_max) * speed
    limit.jerk_max = _arr(limit.jerk_max) * speed
    return limit


def _print_joints(label: str, q) -> None:
    q = _arr(q)
    deg = [mim.rad2deg(v) for v in q]
    print(
        f"{label} rad {np.array2string(q, precision=5)}  deg {np.array2string(np.asarray(deg), precision=3)}"
    )


def resolve_scene() -> str:
    scene = mim.resolve_scene_dir()
    if not scene:
        raise SystemExit("edit config/scene.local.json")
    return scene


def plan_rrt(start, goal) -> np.ndarray:
    cfg = mim.RrtPlannerConfig()
    cfg.safe_distance_m = SAFE
    cfg.number_of_multithreading = 0
    cfg.max_time_s = 0.1
    cfg.seed_mode = mim.RrtSeedMode.Fixed
    cfg.random_seed = 202

    planner = mim.RrtPlanner()
    planner.configure(cfg)
    planner.load_scene(resolve_scene(), exclude=EXCLUDE)
    planner.set_goal(goal)
    plan = planner.plan(start)
    vias = np.asarray(plan.waypoints_rad, dtype=float)
    print(
        f"rrt   {len(vias)} vias  path {plan.path_length_rad:.3f} rad  "
        f"solve {plan.solve_time_ms:.1f} ms  "
        f"min_d {plan.min_clearance_m * 1000.0:.2f} mm  "
        f"direct {int(plan.direct_connect)}"
    )
    return vias


def make_stream(start, goal) -> mim.MicroiMPC:
    stream = mim.MicroiMPC()
    stream.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.collision.witness_hysteresis_m = 0.000
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = 20  # × 16 ms = 256 ms lookahead
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_acceleration = 0.0
    cfg.mpc.weight_velocity = 0.0
    cfg.mpc.weight_jerk = 0.5
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.cbf.slack_weight_quadratic = 1e6
    cfg.cbf.slack_weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.005
    cfg.cbf.brake_delay_s = 0.0
    cfg.mpc.polish = False
    cfg.cbf.constrained_step_stride = 4
    cfg.sgr.enabled = SGR

    cfg.cbf.enabled = CBF
    cfg.collision.safe_distance_m = SAFE
    preferred = (
        1.53518,
        2.22961,
        -2.29365,
        0.693947,
        -0.107332,
        -1.56964,
    )
    # Cost: leave the SGR setpoint alone; add a bounded tangent PSD term.
    # gain is beta vs weight_tracking; tangent_step_rad caps ||d_perp||.
    cfg.nullspace_cost.enabled = True
    cfg.nullspace_cost.gain = 50.0
    cfg.nullspace_cost.tangent_step_rad = 1e-2
    cfg.nullspace_cost.yield_band_rad = 0.1
    cfg.nullspace_cost.preferred_position_rad = preferred
    stream.configure(cfg)
    if CBF:
        scene = resolve_scene()
        info = stream.load_scene(scene, exclude=EXCLUDE)
        print(
            f"scene  dir={info.scene_dir}\n"
            f"       cell={info.cell_id}  arm={info.arm_device_id}\n"
            f"       static={info.static_device_ids}  tools={info.flange_tool_ids}\n"
            f"       excluded {len(info.excluded_pieces)} pieces"
        )
    stream.reset(start)
    stream.set_goal(goal)
    return stream


def make_stepper(stream, vias):
    current = [1]
    errors = []

    def on_segment(diag):
        i = current[0]
        if i >= len(vias) or i <= 0:
            return
        last = _arr(diag.last_rad)
        first = _arr(diag.first_rad)
        if np.max(np.abs(last - vias[i])) > 0.05:
            return
        if np.max(np.abs(last - first)) > 0.03:
            return
        if i + 1 >= len(vias):
            current[0] = len(vias)
            return
        try:
            stream.set_goal(vias[i + 1])
        except Exception as exc:  # noqa: BLE001
            errors.append(exc)
            return
        if TRACE:
            print(
                f"via {i:2d} settled at t={diag.last_time_s:7.3f}s  "
                f"-> via {i + 1:2d}",
                flush=True,
            )
        current[0] = i + 1

    return on_segment, current, errors


def trace_segment(d, current, n_vias) -> None:
    print(
        f"seq={d.seq:<4d} n={d.points:2d} last={int(d.last_fragment)} "
        f"t=[{d.first_time_s:.3f}, {d.last_time_s:.3f}]s  "
        f"solve={d.solve_ms:.2f} plan={d.plan_ms:.2f} gate={d.gate_ms:.2f} "
        f"ack={d.ack_ms:.2f} work={d.work_ms:.2f} ms  "
        f"via={current[0]:2d}/{n_vias - 1:<2d}  "
        f"limit={d.max_limit_ratio:.3f} h={d.min_barrier_h:.4f} "
        f"slack={d.max_slack * 1000.0:.3f} mm  "
        f"j1 {d.first_rad[0]:.5f} -> {d.last_rad[0]:.5f}",
        flush=True,
    )


def loop_cfg(
    max_s: float,
    check_settle: bool,
    *,
    sleep: bool,
    use_feedback: bool,
    on_segment,
):
    loop = mim.RealtimeLoopConfig()
    loop.sleep = sleep
    loop.use_feedback = use_feedback
    loop.check_settle = check_settle
    loop.max_duration_s = max_s
    loop.points_per_segment = POINTS
    loop.sample_period_s = SAMPLE_DT
    loop.period_s = PLAN_DT
    loop.startup_hold_segments = STARTUP_HOLD_PACKETS
    loop.limit_margin = LIMIT_MARGIN
    # Collision is the QP CBF at the knots. Probing every 1 ms fill sample
    # is diagnostic only and blew the cabinet play window (gate 14–35 ms).
    loop.cbf_check_stride = 0
    loop.on_segment = on_segment
    return loop


def recorded_states(bus) -> dict:
    """Wire samples as a mir_plan_states() dict for write_trajectory_csv()."""
    position = np.asarray(bus.sent_positions(), dtype=float)
    velocity = np.asarray(bus.sent_velocities(), dtype=float)
    acceleration = np.asarray(bus.sent_accelerations(), dtype=float)
    times = np.asarray(bus.sent_times(), dtype=float)
    if position.ndim != 2 or len(position) == 0:
        empty = np.zeros((0, AXES), dtype=float)
        return {
            "time_s": np.asarray([], dtype=float),
            "position": empty,
            "velocity": empty,
            "acceleration": empty,
            "jerk": empty,
        }
    if times.size != len(position):
        times = np.arange(len(position), dtype=float) * SAMPLE_DT
    jerk = np.zeros_like(acceleration)
    if len(acceleration) > 1:
        dt = np.diff(times)
        dt[dt <= 0.0] = SAMPLE_DT
        jerk[:-1] = np.diff(acceleration, axis=0) / dt[:, None]
    return {
        "time_s": times,
        "position": position,
        "velocity": velocity,
        "acceleration": acceleration,
        "jerk": jerk,
    }


def write_dump_csv(prefix: str, states) -> str:
    path = prefix + ".csv"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    mim.write_trajectory_csv(path, states)
    n = len(np.asarray(states["time_s"]))
    last_t = float(states["time_s"][-1]) if n else 0.0
    print(f"wrote {path}  {n} rows  {last_t:.3f} s", flush=True)
    return path


def dump_sent(source, *, note: str = "") -> int:
    """Write DUMP.csv from a RealtimeLoop (or RecordingTransport) if DUMP_CSV."""
    if not DUMP_CSV:
        return 0
    states = recorded_states(source)
    n = len(np.asarray(states["time_s"]))
    if n == 0:
        print("dump  0 samples (nothing accepted by sendSegment yet)", flush=True)
        return 0
    write_dump_csv(DUMP, states)
    if note:
        print(f"dump  {note}", flush=True)
    return n


def preview(start, vias, max_s: float, check_settle: bool):
    stream = make_stream(start, vias[1])
    # Same OSQP / collision prime as send_online: reset() does not clear the
    # solver warm start, so a cold preview would not match the cabinet pass.
    warmup_stream(stream, start, vias[1])
    on_segment, _, errors = make_stepper(stream, vias)
    bus = mim.RecordingTransport()
    runner = mim.RealtimeLoop()
    error = None
    result = None
    try:
        result = runner.run(
            stream,
            bus,
            loop_cfg(
                max_s,
                check_settle,
                sleep=False,
                use_feedback=False,
                on_segment=on_segment,
            ),
        )
    except Exception as exc:
        error = exc
        print(f"preview failed: {exc}", file=sys.stderr)
    dump_sent(runner, note="partial preview" if error is not None else "")
    if error is not None:
        raise error
    if errors:
        raise errors[0]
    return result, recorded_states(runner)


def find_scene_viz(explicit: str) -> Path | None:
    if explicit:
        path = Path(explicit)
        return path if path.is_file() else None
    env = os.environ.get("MICROI_MPC_SCENE_VIZ")
    if env and Path(env).is_file():
        return Path(env)
    here = Path(__file__).resolve()
    for path in (
        here.parents[2] / "build" / "example" / "microi_mpc_scene_viz",
        Path.cwd() / "build" / "example" / "microi_mpc_scene_viz",
    ):
        if path.is_file():
            return path
    return None


def downsample_for_viz(commands, period_s: float):
    q = np.asarray(commands, dtype=float)
    if q.ndim != 2 or len(q) == 0:
        return q, np.asarray([], dtype=float)
    if len(q) == 1 or period_s <= 0.0:
        return q, np.arange(len(q), dtype=float) * DT
    stride = max(1, int(round(period_s / DT)))
    idx = list(range(0, len(q), stride))
    if idx[-1] != len(q) - 1:
        idx.append(len(q) - 1)
    return q[idx], np.asarray(idx, dtype=float) * DT


def dump_traces(prefix: str, line, vias, viz_commands) -> list[str]:
    Path(prefix).parent.mkdir(parents=True, exist_ok=True)
    written = []
    for suffix, data in (
        ("_line.csv", line),
        ("_vias.csv", vias),
        ("_cmd.csv", viz_commands),
    ):
        if data is None or len(np.asarray(data)) == 0:
            continue
        path = prefix + suffix
        np.savetxt(path, np.asarray(data, dtype=float), delimiter=",")
        written.append(path)
    print("wrote " + "  ".join(written), flush=True)
    return written


def write_joint_plot(prefix: str, start, goal, commands) -> Path | None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skip joint plot", file=sys.stderr)
        return None

    q = np.asarray(commands, dtype=float)
    t = np.arange(len(q)) * DT
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.2), sharex=True)
    fig.suptitle(
        f"Regulate preview  {POINTS}×{SAMPLE_DT * 1000:.0f} ms/packet, "
        f"viz knots every {VIZ_DT * 1000:.0f} ms",
        fontsize=12,
    )
    start = _arr(start)
    goal = _arr(goal)
    for ax, j, name in zip(axes, (0, 1, 2), ("j0", "j1", "j2")):
        ax.axhline(
            start[j],
            ls="--",
            lw=0.8,
            color="#6b7280",
            label="start" if j == 0 else None,
        )
        ax.axhline(
            goal[j], ls=":", lw=0.8, color="#2563eb", label="goal" if j == 0 else None
        )
        ax.plot(
            t, q[:, j], lw=1.0, color="#b45309", label="1 ms cmd" if j == 0 else None
        )
        viz, t_viz = downsample_for_viz(q, VIZ_DT)
        ax.plot(
            t_viz,
            viz[:, j],
            ls="none",
            marker="o",
            ms=3.2,
            color="#6b7280",
            label=f"viz {VIZ_DT * 1000:.0f} ms" if j == 0 else None,
        )
        ax.set_ylabel(f"{name} [rad]")
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel("time [s]")
    fig.legend(loc="upper right")
    fig.tight_layout()
    out = Path(prefix + "_joints.png")
    fig.savefig(out, dpi=120)
    plt.close(fig)
    print(f"wrote {out}", flush=True)
    return out


def launch_scene_viz(prefix: str) -> int:
    scene = mim.resolve_scene_dir()
    if not scene:
        print(
            "edit config/scene.local.json, or set " "config/scene.local.json",
            file=sys.stderr,
        )
        return 1
    binary = find_scene_viz(VIZ_BIN)
    if binary is None:
        print(
            "scene_viz not found. Build with -DMICROI_MPC_BUILD_VIZ=ON.",
            file=sys.stderr,
        )
        return 1
    cmd = [str(binary), scene]
    # MIR start-to-goal first, planned vias second, SCM command third.
    for suffix in ("_line.csv", "_vias.csv", "_cmd.csv"):
        path = prefix + suffix
        if Path(path).is_file():
            cmd.extend(["--path", path])
    if "--path" not in cmd:
        print(f"no viz traces under {prefix}_*.csv", file=sys.stderr)
        return 1
    cmd.extend(["--no-decimate", "--safe", str(SAFE)])
    if EXCLUDE:
        cmd.extend(["--exclude", ",".join(EXCLUDE)])
    print(
        f"opening scene_viz: MIR line, planned vias, then SCM command "
        f"(command at {VIZ_DT * 1000:.0f} ms). Collision uses SAFE={SAFE * 1000:.0f} mm "
        "(h<0 is a hit). Up / Down switch path, Left / Right step, close the "
        "window to send (or to finish if CONTROLLER_IP is empty)."
    )

    print("  " + " ".join(cmd))
    return subprocess.call(cmd)


def resolve_motion(client):
    start = _arr(mim.constants.DEFAULT_C12A_PARK)
    if START is not None:
        start = _arr(START)
        if client is not None and USE_RPC:
            servo = _arr(client.get_joints_feedback_rad())
            _print_joints("servo", servo)
            if np.max(np.abs(start - servo)) > 0.05:
                raise SystemExit("refusing START: more than 50 mrad from servo")
    elif CONTROLLER_IP:
        if client is None or not USE_RPC:
            raise SystemExit(
                "online send needs START (or USE_RPC=True for getJointsFeedBack)"
            )
        start = _arr(client.get_joints_feedback_rad())
        _print_joints("servo", start)

    if HOLD_S > 0.0:
        return start, start.copy(), False, HOLD_S
    if GOAL is not None:
        return start, _arr(GOAL), True, MAX_S
    goal = start.copy()
    goal[0] += mim.deg2rad(DELTA_DEG)
    return start, goal, True, MAX_S


def open_client():
    cfg = mim.AgilebotClientConfig()
    cfg.controller_ip = CONTROLLER_IP
    cfg.use_rpc = USE_RPC
    # Several play windows: a healthy cabinet may hold the ACK until the
    # queue frees a slot, so anything near one window false-fails.
    cfg.ack_timeout_s = 0.15
    client = mim.AgilebotRealtimeClient(cfg)
    client.connect()
    if USE_RPC:
        # FIFO counts segments, not samples, and the file player runs on the
        # default. Leave it alone unless a capture says otherwise.
        print(
            f"connected  rpc :{cfg.rpc_port}  (TCP :{cfg.tcp_port} at enter)  "
            f"local={client.local_ip()}"
        )
    else:
        print(f"ready  TCP :{cfg.tcp_port} opens at enter  local={client.local_ip()}")
    return client


def warmup_stream(stream, start, goal, steps: int = 8) -> None:
    """Prime OSQP / collision so the first packet's computeStep is warm."""
    print(f"warmup  {steps} computeStep + reset", flush=True)
    for _ in range(steps):
        stream.compute_step()
    stream.reset(start)
    stream.set_goal(goal)
    stream.compute_step()
    stream.reset(start)
    stream.set_goal(goal)


def send_online(client, start, vias, max_s: float, check_settle: bool) -> int:
    lock_path = f"/tmp/microi_mpc_{CONTROLLER_IP.replace('.', '_')}.lock"
    with open(lock_path, "w", encoding="ascii") as sender_lock:
        try:
            fcntl.flock(sender_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print(
                f"another sender holds {lock_path}; refusing a second cabinet connection",
                file=sys.stderr,
            )
            return 1

        stream = make_stream(start, vias[1])
        warmup_stream(stream, start, vias[1])
        stepper, current, errors = make_stepper(stream, vias)

        def on_segment(diag):
            stepper(diag)
            if TRACE:
                trace_segment(diag, current, len(vias))

        loop = loop_cfg(
            max_s,
            check_settle,
            sleep=True,
            use_feedback=USE_FEEDBACK,
            on_segment=on_segment,
        )
        loop.before_send = client.enter_trajectory_control
        runner = mim.RealtimeLoop()
        result = None
        error = None
        try:
            if USE_FEEDBACK:
                try:
                    client.subscribe_joint_stream()
                except RuntimeError as exc:
                    print(f"udp :5605: {exc} (continuing without feedback)")
            tag = "rpc+tcp" if USE_RPC else "tcp-only"
            print(
                f"loop  plan={loop.period_s}s  {POINTS}×{SAMPLE_DT * 1000:.0f} ms  "
                f"{len(vias)} vias  startup={STARTUP_HOLD_PACKETS} hold packets  "
                f"speed={SPEED}  {tag}",
                flush=True,
            )
            result = runner.run(stream, client, loop)
        except Exception as exc:
            error = exc
            print(f"loop failed: {exc}", file=sys.stderr)
        finally:
            if error is None and result is not None and result.settled:
                print("drain  3 s after last packet, then exit", flush=True)
                time.sleep(3.0)
            try:
                client.unsubscribe_joint_stream()
            except Exception:
                pass
            try:
                client.exit_trajectory_control()
            except Exception:
                pass
            dump_sent(
                runner,
                note=(
                    "partial send (error; prefix already on the wire)"
                    if error is not None
                    else "send"
                ),
            )

    if error is not None or result is None:
        if errors:
            print(f"via hand-over failed: {errors[0]}", file=sys.stderr)
        return 1
    _print_joints("final command", result.final_command_rad)
    print(
        f"steps={result.steps} overruns={result.overruns} "
        f"settled={int(result.settled)} vias={len(vias)} {result.message}"
    )
    print(
        f"worst  limit ratio={result.max_limit_ratio:.3f}  "
        f"work={result.max_work_ms:.2f} ms of {PLAN_DT * 1000:.0f} ms  "
        f"ack={result.max_ack_ms:.2f} ms  h={result.min_barrier_h:.4f} m  "
        f"d={result.min_clearance_m:.4f} m  slack={result.max_slack * 1000.0:.3f} mm"
    )
    extra = [
        f"unconverged={result.unconverged_steps}",
        f"stalled={result.stalled_segments}",
        f"opposing={int(result.saw_opposing)}",
    ]
    if result.closest_pair:
        extra.append(f"closest={result.closest_pair}")
    if not math.isnan(result.servo_delay_s):
        extra.append(
            f"servo_delay={result.servo_delay_s * 1000.0:.1f} ms "
            "(set CbfConfig.brake_delay_s to this)"
        )
    print("diag   " + "  ".join(extra))
    return 130 if result.cancelled else 0


def main() -> int:
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except Exception:
        pass
    if SPEED <= 0.0 or SPEED > 1.0:
        print("SPEED must be in (0, 1]", file=sys.stderr)
        return 2

    client = None
    try:
        if CONTROLLER_IP:
            client = open_client()
        else:
            print("no CONTROLLER_IP: preview + viz only")

        start, goal, check_settle, max_s = resolve_motion(client)
        _print_joints("start command", start)
        _print_joints("goal", goal)
        if USE_RRT and check_settle and not np.allclose(start, goal):
            vias = plan_rrt(start, goal)
        else:
            vias = np.asarray([start, goal], dtype=float)

        if VIZ:
            preview_result, states = preview(start, vias, max_s, check_settle)
            commands = np.asarray(states["position"], dtype=float)
            if commands.size == 0:
                print("preview produced no commands", file=sys.stderr)
                return 1
            _print_joints("preview final", commands[-1])
            print(
                f"preview  steps={preview_result.steps} "
                f"settled={int(preview_result.settled)} {preview_result.message} "
                f"points={len(commands)}  "
                f"slack={preview_result.max_slack * 1000.0:.3f} mm"
            )
            slack_hold = CBF and preview_result.max_slack > mim.constants.BARRIER_HOLD_M
            if slack_hold:
                print(
                    "preview bought more than 1 mm of CBF slack; "
                    "dump and viz still run, online send is refused",
                    file=sys.stderr,
                )
            line = np.asarray(
                mim.mir_plan(
                    [start.tolist(), goal.tolist()],
                    dt=DT,
                    speed_scale=SPEED,
                    hold_seconds=0.3,
                ),
                dtype=float,
            )
            line_viz, _ = downsample_for_viz(line, VIZ_DT)
            viz_commands, _ = downsample_for_viz(commands, VIZ_DT)
            err_mrad = float(np.max(np.abs(commands[-1] - goal))) * 1000.0
            print(
                f"mir   {len(line_viz)} knots at {VIZ_DT * 1000:.0f} ms  "
                f"(from {len(line)} × {DT * 1000:.0f} ms start→goal)",
                flush=True,
            )
            print(
                f"viz   Regulate {len(viz_commands)} knots  "
                f"end error {err_mrad:.1f} mrad  {preview_result.message}",
                flush=True,
            )
            if DUMP_CSV:
                print(
                    "csv is the 1 ms command just recorded (preview; send will "
                    "overwrite it with the wire prefix). "
                    "_cmd.csv is 100 ms viz, not the 1 ms wire. "
                    "_line.csv is MIR start-to-goal; _vias.csv is the planned chain.",
                    flush=True,
                )
            dump_traces(DUMP, line_viz, vias, viz_commands)
            write_joint_plot(DUMP, start, goal, commands)
            viz_rc = launch_scene_viz(DUMP)
            if viz_rc != 0:
                print("scene_viz failed; not sending", file=sys.stderr)
                return viz_rc
            print("scene_viz closed")

        if client is None:
            if not VIZ:
                result, states = preview(start, vias, max_s, check_settle)
                commands = np.asarray(states["position"], dtype=float)
                _print_joints("final command", result.final_command_rad)
                print(
                    f"dry-run  steps={result.steps} "
                    f"settled={int(result.settled)} {result.message} "
                    f"sent {len(commands)} points"
                )
                return 130 if result.cancelled else 0
            return 0

        if VIZ and CBF and preview_result.max_slack > mim.constants.BARRIER_HOLD_M:
            print(
                "preview bought more than 1 mm of CBF slack; not sending",
                file=sys.stderr,
            )
            return 1

        print(f"sending  {POINTS} points/packet, {SAMPLE_DT * 1000:.0f} ms sample")
        return send_online(client, start, vias, max_s, check_settle)
    except SystemExit:
        raise
    except Exception as exc:
        print(f"{exc}", file=sys.stderr)
        return 1
    finally:
        if client is not None:
            try:
                client.disconnect()
            except Exception:
                pass


if __name__ == "__main__":
    sys.exit(main())
