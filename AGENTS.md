# MicroiMPC Agent Guide

This file is the first project guide for AI coding agents working in this repository.
Read it before changing code, tests, examples, docs, or build configuration.

## Project Identity

MicroiMPC (`microi_mpc`) is a C++17 **joint-space** motion control library for
robot target tracking and local collision avoidance, including
**hand-eye coordination**, visual guidance and point-to-point motion.
The core uses the loaded model's degrees of freedom and joint limits.
**JBT (Agilebot GBT) C12A** is the robot used by the repository's examples
and validation scenes; it does not define the library's product scope.
Goals are joint targets. A Cartesian pose is converted to a joint goal with MORA IK
(`ComputeIK` / `ComputeIKWithTolerance` /
`ComputeIKWithOrientationConstraint`) and then `setGoal` — it does not
enter the QP as a Cartesian cost. Obstacles are convex bodies owned by MORA. Today's path loads a static
CNC cell into `PlanEnvironment`. The product path is: MORA turns a
camera point cloud into hulls and a scene snapshot; this library only
reads that snapshot and builds CBF rows. Do not implement convex
decomposition or a second scene graph here.

Example default joint limits come from the C12A URDF. The currently
implemented cabinet transport is Agilebot realtime trajectory
(`docs/protocol_agilebot_realtime.md`, `proto/agilebot/`). Describe these as
concrete integration choices; do not imply unimplemented robot adapters or
controller protocols have been validated.

- Product name: **MicroiMPC**
- CMake / namespace / library output: `microi_mpc`
- Main public C++ class: `microi_mpc::MicroiMPC`
- Python module: `microi_mpc` via pybind11
- Product doc: `docs/product.md`

Engineering style (layout, naming, docs) follows **MicroiRuckig (MIR)**.

## Current Phase

Target-driven runtime: `updateTarget(q,v,a)` publishes the latest target.
`ReferenceStrategy::{kRegulate,kMir,kExternalWindow}` selects generation;
MIR runs synchronously before the QP on each control cycle, from one latest
target snapshot and the committed command. Its N+1 analytic samples align
with the MPC horizon; generation is included in the segment work budget.
Offline `computeStep()` generates, filters and commits; cabinet
`RealtimeLoop` warms up then calls `prepareStep()` and commits only
after send success. The sender no longer overrides QP output with MIR landing.
`PositionMpc` is now `mpc::MPCSolver` (`mpc/mpc_solver.h`). See
`docs/psf.md`; this supersedes older landing/caller-side MIR notes below.

Implemented: estimator, safety, OSQP window jerk MPC, `computeStep()`,
tracking-layer CBF, offline `WorkspacePlanner` (line or refuse),
`AgilebotRealtimeClient` + `RealtimeLoop` (16×1 ms / packet, 16 ms QP,
cubic fill, gates, watchdog). 0.2.0 added the offline slow layer:
`planner::RrtPlanner` (MORA RRT-Connect on a Scene clone → joint waypoint
chain) and `planner::walkViaChain` (feeds the chain to the fast layer one
via at a time via `setGoal` + `computeStep`). 0.3.0 adds moving-reference
execution (`Track`): `reference::NominalState` / `NominalWindow` +
`ReferenceValidator` + latest-only `NominalReferenceMailbox`,
`NominalSource` / `MirNominalSource` (slow-thread MIR windows from the last
command state) / `MirRealtimeSource` (MicroiRuckig realtime signal tracking
for a moving target), and the reference strategy pair
`ReferencePolicy::{Regulate, PSF}`. The runtime is a stateless predictive
safety filter: `computeStep()` filters the reference through the CBF rows and
box limits and reports pure diagnostics (`reference_policy`, `active_cbf`,
`nominal_error_rad`, `backup` is gone). There is no execution state machine
and no per-window brake veto; when there is no reference (or it is stale) the
runtime holds the current command.
`Regulate` (SGR) behavior is unchanged. 0.4.0 adds `MirRealtimeSource`
(slow-thread MIR realtime signal tracking for a moving target), the
Clarabel QP backend (all four solvers always built; `QpBackend` selects at
runtime, PIQP is the product default), vendored PIQP (v0.6.4, proximal IPM
with native bounds, `QpBackend::kPiqp`), experimental SCP CBF re-linearization (`CbfConfig::scp_iterations`,
default 1), and dual-arm tracking demos (`dual_arm_logistics.py`,
`ball_track_demo.py`). 0.5.0 charges exogenous normal speed — a dynamic
obstacle's world twist, or a per-instance partner arm's analytic joint
velocity — into the brake margin and the safety/decay bounds. Unified
12-axis contacts already include both arms and are not counted again.
The runtime has no planner thread and no IK entry, and the
walk is caller-side orchestration, not part of the fast layer. Scene
geometry is loaded once; up to four pre-registered, fixed-shape dynamic
obstacles may update world pose and twist through the latest-only mailbox.
Dynamic topology replacement, point-cloud ingest, online convex decomposition and
nominal path-progress management are not built. Activation radius and
velocity expiry stay caller-side.

Reading map: `docs/README.md`.

Native HPIPM path (2026-10): `QpBackend::kHpipm` plus
`CbfConfig::prediction.enabled` selects per-knot geometric queries and hard
clearance constraints, including every segment's interior samples. It replaces
legacy Safety/Decay/slack/stopping-envelope selection for that path. Trust-region
updates and true geometry validation precede prepare/commit; query truncation,
known external motion and deadline expiry reject the cycle. Static snapshots and
identity command/model coordinates only; this is not a continuous collision or
recursive feasibility certificate. Library default remains PIQP; realtime.py
defaults to HPIPM. See `docs/prediction_geometry.md`.

The independent sphere/B-spline experiment explicitly selects
`PredictionGeometryValidation::kProvider`: it replaces online environment
distance queries and validates candidates against that declared approximate
model. MORA retains scene ownership and FK/Jacobians; the experiment defaults
to SHUA sphere self collision, with the original MORA self backend available
as a comparison. Original geometry checks run only as offline audits. Unknown field domains reject,
without MORA fallback. Product defaults remain unchanged. See
`docs/environment_bspline.md` §10 for the model assumptions and performance scope.
The experiment now supports a persistent 1–8 worker geometry pool (default 8)
with independent MORA scenes/caches and one shared read-only field. Each sampled
pose reselects up to three nearest environment sphere clearances per link
Jacobian on every outer iteration. SHUA supplies one complete sphere-pair
minimum for each of the 12 enabled link pairs, including the base. Default QP
capacity is 18 environment + 12 self-collision rows. Final candidate checks
use complete global minima, without constructing per-group Jacobian rows.
Intermediate candidates are linearized again if another QP needs their rows.
All-sphere environment and all-group self coverage remains mandatory; closest
sphere witnesses can change at each pose. See the same document §18 (superseding §11/17).
The runtime experiment's default field correction is now 0.1 mm, explicitly
recorded as `field_shift_m` in its request/report. The sealed asset's 2.001 mm
global-distance audit is historical and unchanged; the smaller runtime
correction uses a positive-clearance threshold interpretation (§12).
The current independent experiment binds the 606-sphere asset (539 moving, 67
fixed) through `assets/environment_fields/c12a_per_link_30mm/`; counts and reference point
indices follow the model inventory. The original field and its audit retain
their identities. The current experiment uses an expanded finite query domain
sampled from the same static geometry, with original overlap controls preserved
exactly. Outside-domain queries still reject; see §16 for separate audits.
The example and independent comparison now share the 30 mm environment clearance
from `realtime.py::SAFE`; self clearance stays 1 mm and field shift 0.1 mm.
See §16 and `tools/bind_environment_bspline.py`. Link3 has an 8 mm outward budget,
link5 4 mm, and the other links 10 mm, each with numerical full-volume coverage.
The current asset overwrites the uniform-10-mm model; superseded bindings and
reports are removed instead of retained as copies. Each worker now owns one
serial SHUA context: a local, hash-checked extension updates the seven body
trees once, then returns 12 independent pair reductions with separate seeds.
The external reference checkout stays unchanged. A separate 0.01 mm numerical
allowance applies to the FP32 SHUA witness selection, with double-valued distance
and Jacobian evaluation, within the declared +/-2 m center domain. This is an
audited engineering allowance, not an interval certificate.
The independent driver enables `PredictionGeometryConfig::early_accept` and
`compact_qp`. Both default off in the library. Early acceptance still requires
the existing merit, analytic box and complete candidate checks; it does not
claim nonlinear convergence. Compaction retains every nonredundant hard row,
recreates HPIPM views inside maximum-size preallocated arenas, and by default resets
contact-dependent duals while preserving the primal warm start. Original
`realtime.py` defaults remain unchanged. See §18 for the staged measurements.
The prediction path classifies QP failures before retrying. The independent
experiment opts into at most one cold hard-constraint feasibility restoration;
library default is off. A fixed affine infeasible box is never retried by merely
shrinking it. Rejected environment candidates return sphere identities per
logical sample; subsequent linearizations retain those identities within the
three-row link budget and fail explicitly on overflow. Offline prediction capture
and `--continuation-audit` inspect the unexecuted tail and MIR same-position rest
trajectories at 1 ms, outside cycle timing. They add no terminal constraint,
runtime brake veto, cabinet-stop equivalence or recursive-feasibility claim.
See `docs/prediction_geometry.md` §11.
Native HPIPM now selects Riccati from the actual assembled diagonal stage
Hessians (auto=-1, classical=0, square-root=1 requires positive definite costs).
`MpcConfig::hpipm_condensed_horizon` optionally uses native partial condensing,
retaining the original horizon and every hard row; maximum arenas are preallocated.
`hpipm_dual_warm_start` optionally matches multipliers by logical sample/contact
identity and nearby normals; it defaults off. The independent `--fused-queries`
option combines nearest-three/minimum values and omits validation gradients using
a local hash-checked extension of the read-only reference kernel. Forty closed
loops passed original-geometry 1 ms sampling. Observed original-goal means are
9.163/18.741 ms at N=16/32 (2.64%/0.94% below this run's classical/unfused baseline).
Partial condensing and dual initialization had no net benefit and stay disabled;
N=32 half condensing required hard restoration and changed the closed-loop trace.
These samples do not establish a 16 ms bound or resolve the earlier stop witnesses.
See `docs/environment_bspline.md` §20 and `docs/prediction_geometry.md` §12.
The independent provider now opts into `CollisionQuery::enableKinematicsReuse`:
per-pose link frames, shared world-origin Jacobians, fixed object/link lookup,
and bounded exact-pose self-row caching. The MORA comparison backend's convex
geometry and response rules remain unchanged; the library workspace defaults
off and is bare-single-arm only.
MORA's pose-vector overload treats populated vectors as precomputed transforms:
clear vector contents before each new pose. See §15 for regression and timing;
observed end-to-end gains are small and do not establish a 16 ms bound.

The next independent acceleration experiment adds bounded native-QP capture and
exact-state replay, a separately pinned modern HPIPM/BLASFEO prefix, optional
level 3 initialization, positive diagonal state scaling, and affine-row screening
over outward dynamics-reachable intervals. All three new MpcConfig switches
default off. Level 3 requires a compatible library and identity-matched duals;
an infeasible primal seed uses standard initialization. The B-spline experiment
can reuse already loaded nearest/required support coefficients within a single
query and reuses the pool's result buffer. It does not yet use cross-pose distance
certificates. These experiments retain the original hard constraints, physical
horizon and complete candidate checks. See `docs/prediction_geometry.md` §13 and
`docs/environment_bspline.md` §21; experimental options require measured adoption
rather than assuming that combining them is faster or more reliable.

The independent N=32 experiment additionally implements opt-in native HPIPM
constraint generation and feasible-seed optimality screening. Full affine rows
remain in the workspace; every solution is scanned before acceptance, violations
are added, and bounded refinement can fall back to the full hard problem.
Restoration bypasses both reductions. The environment kernel can strengthen fresh
coarse bounds with cross-pose bounds from globally audited coefficient differences;
returned distances, selected witnesses and gradients remain fresh evaluations.
This is an engineering floating-point allowance, not an interval certificate.
Self collision still performs complete SHUA reductions. A dynamic small-chunk
geometry schedule uses the same eight independent workers and ordered publication;
per-worker wake/work/finish diagnostics are available. Defaults remain off/static
and the original realtime.py comparison is unchanged. See
`docs/prediction_geometry.md` §14 and `docs/environment_bspline.md` §22.

The independent geometry experiment additionally supports seeded nearest-three
selection (partial sort, then bound-filtered candidate sorting), an opt-in FP64
AVX2 support transpose, per-cycle pool/critical-worker CPU and wall diagnostics,
and optional affinity for its own query threads. All new options default off;
the original realtime.py and hard geometry coverage are unchanged. In 138 closed
loops, commands matched the corresponding baseline point for point and original
geometry 1 ms audits passed. The moving-workload candidate is seeded selection
plus vector supports, without affinity: ten original-goal N=32 repetitions measured
10.592 -> 10.166 ms mean (4.02%), P99 15.200 ms, but 2/1100 cycles exceeded 16 ms
and the observed maximum increased to 23.364 ms. The miss rate did not decrease;
no worst-case bound was established. CPU frequency snapshots differ from the previous
round; compare paired runs only. See `docs/environment_bspline.md` §23.

The next maximum-latency round adds an opt-in completion-driven dynamic query
executor, per-thread fault/context-switch counters, and native-QP reference-assisted
initial row selection (`MpcConfig::hpipm_reference_row_hint`, default off, requires
constraint generation). The executor returns only after every task and admitted
callback finishes; late idle workers may skip epochs. Reference knots, or the next
knot position for interior-row hints, only add original hard rows to the initial
working set. Full affine scans, analytic gates, complete candidate geometry and
full restoration remain unchanged. Wide initial sets, full rows and 6/7/8 workers
did not establish a consistent maximum-time gain. In all second-stage original-goal
N=32 samples (2310 per configuration), the 1 mm hint/completion combination reduced
refinements 168 -> 0 and P99 15.107 -> 14.244 ms, but mean increased 10.037 -> 10.637 ms
and maximum was 26.173 -> 26.184 ms; over-16-ms counts were 10 -> 2. Do not report the
smaller 19.667 ms maximum from the long subsequence as the whole-round maximum.
All 213 closed loops/21720 cycles passed the original-geometry 1 ms audit. Defaults
and `realtime.py` stay unchanged; no 16 ms bound or recursive-feasibility claim.
ThreadSanitizer could not start in this host environment; ASan/UBSan executor checks
passed with leak scanning disabled under ptrace. See `docs/environment_bspline.md`
§24 and `docs/prediction_geometry.md` §15. Rebuild the product and independent driver
together after `MpcConfig` changes; frozen old prefixes must not use new headers.

The 2026-11-03 independent round adds opt-in caller participation (seven background
lanes plus the caller at parallelism eight), fixed nearest-three scratch storage,
repeat-only admission to the existing exact-pose SHUA row cache, and per-pose
space-Jacobian prefix sharing. Prefix sharing still calls MORA once per pose at
the world origin; each rigid serial link keeps its joint prefix and zeros later
columns. It is private to the identity-frame bare-C12A experiment, not a generic
flexible/closed-chain model shortcut. 500 SDK/finite-difference pose checks passed.
Native `hpipm_lqr_row_hint` optionally selects additional original rows using the
input-clipped unconstrained quadratic minimizer, with full-row scans and candidate
checks unchanged. All new options default off; cache/caller changes had no common
maximum-time gain. Final same-build original-goal N=32 pooling (2640 cycles per
baseline/combination) measured baseline mean/P99/max 10.238/15.338/17.512 ms versus
prefix+quadratic hint 10.685/14.481/15.551 ms; over-16-ms counts 4 -> 0. All selected
N=32 cases (36 closed loops/3114 cycles) stayed below 16 ms in these observations.
Ordinary working-mode flags matched the profile variant exactly. Matrix N=32
short/near-hold maxima were 10.493/1.786 ms for the combination. Only prefix sharing
still hit 16.075 ms, so do not report that group as fully below 16 ms. These are
finite offline computeStep observations, not a WCET or cabinet send-path bound.
That round uses the matching `n32-lqr/product-install` ABI. See
`docs/environment_bspline.md` §25, `docs/prediction_geometry.md` §16, and
`docs/max_latency_strategy_research.md`. The native build records compiled adapter
hashes in `build_inputs.json`; do not mislabel later working-tree edits as compiled
source. Product/default realtime.py behavior remains unchanged.

The subsequent 15 ms experiment adds `MpcConfig::hpipm_mu0` (0 keeps the
backend default) and `hpipm_split_step` (-1 keeps the mode), with residual
tolerances, hard rows and complete candidate checks unchanged. Current sources
require the matching `n32-sub15/product-install` ABI; earlier prefixes stay frozen.
LTO plus host tuning had no consistent benefit and was not adopted. Smaller row
selection margins did not meet the target; mu0=0.01 alone later reached 19.716 ms.
The selected explicit configuration is mu0=0.1 plus split_step=1, retaining the
previous prefix/LQR hints, 5 mm initial-row margin and eight workers. Same-build
original-goal N=32 pooling (2640 cycles each) measured baseline mean/P99/max
10.499/14.320/26.982 ms versus 9.709/12.732/14.535 ms, with >=15 ms counts 11 -> 0.
All selected N=32 workloads (36 closed loops/3114 cycles) stayed below 15 ms;
N=16 included gives 45 loops/3672 cycles. All 144 new-build closed loops/12006
cycles passed original-geometry 1 ms sampling. 284 C++ and 125 Python tests passed;
five summary tests prevent equality/alias/configuration mistakes. Pooling aliases
require exactly matching effective configurations and a reference per workload
and horizon. Defaults and realtime.py remain unchanged. These are finite offline
observations, not a WCET or cabinet path bound. See `docs/environment_bspline.md`
§26, `docs/prediction_geometry.md` §17 and `docs/max_latency_strategy_research.md` §8.

## Read These First

| Doc | Path |
| --- | --- |
| Reading map | `docs/README.md` |
| Product (hand-eye, joint goals, dynamic obstacles) | `docs/product.md` |
| Method survey (why window MPC + CBF; §7 frontier map) | `docs/survey.md` |
| Intro lecture (whole system in one pass) | `docs/lecture.md` |
| SGR / SCM algorithm (stoppable-goal regulation) | `docs/regulate.md` |
| PSF (moving target, prepare/commit, MIR boundary) | `docs/psf.md` |
| QP solvers (OSQP / Clarabel / PIQP / HPIPM) | `docs/qp_solver_backends.md`, `docs/prediction_geometry.md` |
| What runs now / what is next | `docs/roadmap.md` |
| Measured numbers behind the choices | `docs/experiments.md` |
| Perception contract (this lib reads snapshots) | `docs/product.md` §3.3 |
| MORA environment / IK gaps | `docs/mora_todo.md` |
| Threads (roles, mailboxes, OSQP / MORA) | `docs/threads.md` |
| CBF | `docs/collision_avoidance_cbf.md` |
| API / build | `docs/technical.md` |
| Agilebot RT protocol | `docs/protocol_agilebot_realtime.md` |

## Hard Rules

1. **Units**
   Library SI: joints in **rad** (and rad/sⁿ), Cartesian in **m**.
2. **Robot model**
    The default example arm is **JBT C12A** (`jbt_c12a_limits`, `kC12aAxes`). There is no
   library-wide default axis count: the active count is always
   `JointLimit::dof` from the loaded model (`kMaxAxes` is only storage
   capacity, `kAgilebotAxes` is the wire protocol frame). Command joint space
   equals URDF joint space. With MORA loaded, use `SpecialRobot` conversion from
   the URDF.
   Default cell id is `constants::kDefaultC12aCellId`
   (`machine_2042522135246671872`). The scene loads from the in-tree
   `assets/machine_<id>/` by default (committed `config/scene.json` ships
   `"assets_root": "../assets"`, resolved relative to the repo). Machine-specific
   paths go in `config/scene.local.json` (gitignored; copy
   `config/scene.local.json.example` on a new host only to override the
   default). File locations are set in code / config only — there are no
   environment-variable overrides. Static obstacle geometry loads from
   each device URDF's declared `<convex>` pieces (like
   universalplanningandcollision) — never by globbing `collision/` and never
   the single `_cvx` hull. The arm uses the same pieces
   (`CollisionModelType::kMixGroup`), not one `<convex_hull>` per link. The C12A 机台 `2042523149043503104`
   (`constants::kC12aMachineTableDeviceId`) ships 32 pieces but declares 2;
   the other 30 wrap the arm base, which is why it used to need a default
   exclusion. Loaded by declaration it is clean, so exclude nothing by
   default. Do **not**
   use `machine_2054447109330964480` (JAKA Zu 12) as a stand-in.
3. **Protocol**
   Target transport is Agilebot realtime trajectory. Implement the client in-tree
   (C++); do not depend on the Python SDK on the RT path. The controller consumes
   the stream's velocity / acceleration for control only and does **not** validate
  limits: the QP knot bounds (with the chord and solver-allowance margins) and
  the 1 ms analytic-state gate are this library's
   own self-imposed checks, and the committed next window starts from the analytic
   cubic end state, never from a backward difference of sent positions.
4. **Core is C++ only**
   Transport, MPC, safety, and the RT loop are C++17. Python bindings are
   optional and must not run the RT loop.
5. **Command vs servo**
   Limits and continuity apply to **command** positions. Never start streaming
   from servo feedback alone. IK seeds use the last command, not servo.
6. **Goals are joint-space**
   Do not add a Cartesian tracking cost to the QP. Convert a Cartesian
   target with MORA IK, then `setGoal`. IK failure stays put and reports;
   do not silently pick a distant configuration.
7. **Obstacles are MORA convex bodies**
   Point clouds become hulls **inside MORA**, then this library reads a
   snapshot. Do not implement decomp, point-cloud ingest, or a second
   scene graph here. Do not feed OcTree / ESDF into the fast-layer QP.
8. **Reference feasibility preserves analytic state**
  The QP decision is jerk, and the QP knot bounds (chord margin plus the
  solver allowance on the acceleration rows) and the 1 ms send gate check the
  resulting analytic q / v / a / j state. The runtime commits that analytic
  endpoint as-is; it never repairs a single component. A synthesized approach goes
   through `reference::mirPlan` (`MIR::plan`) or `reference::MirNominalSource`,
  never a hand-rolled curve or derivatives reconstructed from position. An
  external sampled `NominalWindow` still has its state sequence consistency
  validated before acceptance. SGR (the `Regulate` mode) has no timed
   reference: each window is a rest-reachable setpoint. PSF accepts a timed
   state reference (`NominalState` / `NominalWindow`, validated by
   `ReferenceValidator`); the nominal is a performance input, never a safety
   argument. The runtime is a stateless filter: safety is the CBF rows and the
   box limits, there is no per-window brake veto. A raised `max_slack` means the
   QP is relaxing a soft CBF constraint — report it and stop or retarget.
9. **Send and commit the accepted QP cubic**
   Each playback window (points × 1 ms) applies the QP's first constant jerk
   from the committed analytic q/v/a. The solver projects jerk into its box
   before acceptance; the sender evaluates that same cubic without changing
   its endpoint. Regulate converges through the QP, with no separate MIR landing.
   MIR regenerates N+1 reference states each cycle. External sampled windows
   include an initial anchor at sample 0, track sample 1 at the first future
   knot, and advance one sample per successful commit. For external windows,
   insufficient remaining horizon is a normal ending:
   the runtime lands on the window's endpoint and keeps tracking it until the
   command converges; a stale reference (only when `stale_after_s > 0`)
   switches to a rest-reachable hold on the current command. Leaving the
   nominal under an active CBF row is reported through `active_cbf` (the
   filter working); the deviation (`nominal_error_rad`) is a diagnostic, never
   a fallback trigger. The next window starts from the last sample actually
   sent (`StateEstimator::setCommandState`). Wire velocity / acceleration are
   the cubic's analytic values, never a backward
   difference of positions. GBT supports only fixed 1 ms trajectory samples.
   The CBF guarantee lives on the QP knots; a clearance dip between two clear
   knots is diagnostics (`min_barrier_h`), not a fault
   (`stop_on_sample_penetration`, default off). On any failure roll the state
   back and send a 二类停止.
10. **Naming**

- Files: `snake_case`
- Types: `PascalCase`
- Constants: `microi_mpc::constants::k...`
- Options: `MICROI_MPC_BUILD_*`
- Includes: `include/microi_mpc/...`

 1. **Local gradients have no global vision (known premise, not a hypothesis)**
    The fast layer (SGR / CBF / any nullspace mechanism) is local by
    construction: it cannot see around obstacles or plan a detour. This is
    a design premise, not something experiments need to (re)verify — do not
    design experiments whose conclusion is "local avoidance cannot achieve
    global reach". Global arrival only exists where it was deliberately
    designed in (the slow layer: RRT chain, future planner thread). A
    local mechanism can be evaluated for its local behaviour (smoothness,
    slack, budget, tangential slide), never as a replacement for replanning.

 1. **Branch protection**
   Never commit or push changes directly to `main`. Before committing or
   pushing any code, documentation, test, example, or build change, create a
   dedicated feature/fix branch from the current `main` and use that branch.
   Do not merge the branch back into `main` unless the user explicitly asks.

## Architecture Map

Implemented modules under `include/microi_mpc/` and `src/`:

- `robot_model/`: `RobotModelAdapter` (MORA `SpecialRobot`), `jbt_c12a_limits`
- `estimation/`: `StateEstimator` (`q_command` history + `q_servo`;
  `setCommandState` writes back a batch segment's real end state),
  `DelayEstimate` (send-path delay tracking used by `RealtimeLoop`)
- `reference/`: `ReferenceBuffer`, `mirPlan` / `mirPlanStates`,
  `regulateSetpoint` / `restReachableInterval` (jerk-aware); moving
  reference: `NominalState` / `NominalWindow`, `ReferenceValidator`,
  `NominalReferenceMailbox`, `NominalSource` / `MirNominalSource`,
  `MirRealtimeSource` (MIR realtime signal tracking: observed target q/v/a +
  last command state in, sampled window out), `trajectory_csv`
  (offline CSV playback used by examples/tools)
- `mpc/`: `MPCSolver` + `OsqpSolver` / `ClarabelSolver` / `PiqpSolver` / `HpipmSolver`
  (decision = per-window constant jerk; `ReferenceMode::{Regulate, PSF}`
  selects rest terminal vs nominal-state tracking; `QpBackend` selects the
  solver, PIQP is the product default and Clarabel is the high-accuracy
  IPM alternative). Dimensions follow `JointLimit::dof`: 6 for one arm, 12 for the
  unified dual-arm model (`loadDualArmModel`)
- `safety/`: `SafetyLimiter` (the one-step boxes are the exact constant-jerk
  plant interval `v T + a T²/2 ± j T³/6`); a standalone utility for callers /
  tests, not on the runtime commit path (the QP margins do that job)
- `runtime/`: `MicroiMPC` (`configure` / `computeStep`) and `RealtimeLoop`
  (send path: fill / gates / ACK); `Regulate` (SGR) + `PSF` with the
  `NominalReferenceMailbox`; the runtime is stateless — no execution state
  machine, no per-window brake veto (the former `StoppableBackup` was removed).
  No planner thread. CBF query is
  inside `computeStep()` when `CbfConfig::enabled` (SGR + CBF = SCM).
  Cabinet path: 16 points × 1 ms, one seq, ACK-driven; QP window = that
  packet.
- `collision/` + `cbf/`: `SceneLoader`, `CollisionQuery`,
  `DynamicObstacleMailbox` (fixed-shape pose updates), `CbfConstraintBuilder`;
  always built. Unified mode: `SceneLoaderOptions::drive_all_arms` keeps one
  `MicroiMPC` driving every arm, and an arm-arm CBF row carries both arms'
  Jacobian blocks (columns 0-5 / 6-11). Multi-arm scenes: `SceneLoaderOptions::controlled_arm_index`
  picks the arm an instance drives, the other `robot_arm` entries stay in the
  same `PlanEnvironment` deactivated (MORA `kOtherRobot` = real environment
  geometry for the CBF), and `CollisionQuery::setExternalRobotJoints()` (via
  `MicroiMPC::setExternalRobotJoints()`) refreshes their pose once per
  window. Demo: `assets/dual_demo` + `example/python/dual_arm.py` (P2P; `--mode 6d` per-arm, `--mode 12d` unified).
- `planner/`: offline `WorkspacePlanner` (line or refuse); offline slow
  layer `RrtPlanner` (MORA RRT-Connect on a Scene clone → joint waypoint
  chain) + `walkViaChain` (caller-side walk, one `setGoal` per via).
  Not the product planner thread yet.
- `transport/`: `AgilebotRealtimeClient` (TCP :5604 / UDP :5605; NNG :5600
  only if `use_rpc`), `RecordingTransport` (offline capture); proto2 codec
  (no libprotobuf)
- `src/bindings.cpp`: pybind11 module `microi_mpc`

Not yet implemented: MORA IK entry on `MicroiMPC`, dynamic scene
replace, point-cloud convex ingest, the planner thread / via mailbox
(the offline RRT chain exists; the runtime walk is caller-side),
nominal path-progress management / online path updates, homotopy /
replan, delay compensation.
Python must not run the 1 ms wire loop.

## External References

| Project | Role |
| --- | --- |
| cpp_mora (<https://gitlab.svfactory.com/isc/se/cpp_mora>) | Required: kinematics (FK / IK), `SpecialRobot`, collision |
| MicroiRuckig / MIR (<https://gitlab.svfactory.com/isc/se/MicroiRuckig>) | Reference generator only: one-shot terminal landing, offline time parameterization, benchmark baselines, Track windows (`MirNominalSource` for a fixed goal) and `MirRealtimeSource` (moving target signal), both generated on the slow thread from the last command state. Waypoint positions stay frozen; the RRT multi-point pipeline may optimize interior waypoint velocity / acceleration for continuous pass-through. Never inside the per-window QP: MIR does not read obstacles, does not decide CBF satisfaction, and never modifies `CommandState`. |
| Agilebot C12A URDF | Joint limits (`roboturdfs/Agilebot_GBT_C12A`) |

## Editing Guidance

- When behavior changes, update `docs/roadmap.md` (or `docs/experiments.md`
  for numbers) and the algorithm doc that owns the topic. Keep
  `docs/product.md` as the product north star and `docs/README.md` as the
  reading map.
- Changelog follows git tags. A tag (`v0.4.0` and so on) means that version
  is released and its `CHANGELOG.md` section is frozen. If the current
  version in `include/microi_mpc/version.h` has no matching tag, every
  change belongs in that version's section. Do not open an "unreleased"
  heading, and do not bump the version only to hold new notes.
- Do not add Cartesian QP costs, a second-rate planner thread, or homotopy
  tricks (raised shoulder, hand vias, multi-seed ∇h) as the live design.
  Track's timed nominal is part of the 0.3.0 design and is not one of these:
  it enters through `NominalSource`, never as a raw curve.
- When touching Python bindings, keep stub generation working
  (`scripts/generate_stubs_with_docs.py`) and refresh Python tests.
- Keep public naming aligned with MIR conventions.
- Define `EIGEN_MPL2_ONLY` when Eigen is introduced.
- QP path: MIR generates the nominal synchronously before the QP, never
  inside the solver. Keep logging minimal and solver workspace preallocated.
  `RealtimeLoopConfig::segment_wall_budget_s` includes MIR generation,
  reference validation, CBF/QP and fill; external windows may have a slow producer.

## Documentation and Comment Writing

These requirements apply to READMEs, product and algorithm documentation,
research notes, API documentation, source comments and example explanations.

- **Lead with product purpose.** Describe MicroiMPC as a joint-space motion
  control library for target tracking and local collision avoidance. Explain
  inputs, outputs and the division between control and global planning before
  listing implementation details. C12A is an example and validation platform;
  Agilebot is the currently implemented controller integration. Do not define
  the library as C12A-specific or claim universal hardware support.
- **Use precise, readable language.** Academic rigor comes from definitions,
  assumptions, derivations and evidence. Avoid unexplained internal shorthand,
  slang, metaphors and inflated wording. For example, replace “买屏障 / buying
  the barrier” with “放宽软 CBF 约束 / relaxing a soft CBF constraint”, “打满”
  with “达到迭代上限”, “出盒” with “违反上下界”, and “配方 / recipe” or “旋钮”
  with “配置 / configuration” or “参数”. State which quantity changed and why.
- **Define terms when introduced.** Give a short explanation and the expanded
  name of an acronym at first use in a standalone document. Explain terms such
  as nominal reference, slack, constraint row, prediction knot and linearization
  anchor; use consistent Chinese terms in Chinese prose. Preserve public API
  names, symbols and units so readers can map the explanation to code. A glossary
  may supplement the text but should not replace a necessary local explanation.
- **Separate evidence levels.** Clearly distinguish current implementation,
  design goals, engineering approximations, experimental observations and
  proved results. State a theorem's assumptions and an experiment's model,
  configuration and measurement scope. Do not turn a result from one scene into
  a general guarantee, or describe planned threads and interfaces as implemented.
- **State safety and numerical claims accurately.** Positive slack is a soft
  constraint's relaxation, not necessarily geometric penetration or proof of
  hard infeasibility. Acceptance of linearized knot constraints does not prove
  continuous-time collision freedom or recursive feasibility. Finite penalties
  do not generally guarantee zero slack; P99 timing is not a worst-case bound.
  Use “guaranteed”, “exact”, “unique”, “equivalent” and similar terms only with
  their supporting conditions and evidence.
- **Explain rather than dramatize.** Prefer short connected sentences and
  concrete quantities to stacks of abstract nouns or claims such as “唯一解法”,
  “绝不违规” and “理论完备”. Comments should explain the actual formula,
  invariant, assumption or implementation decision, with historical measurements
  identified as such. Keep equations and empirical data intact unless correcting
  a documented error with evidence.
- **Review consistency.** Check wording against the current code, product
  boundaries and owning algorithm document. Keep hardware-specific defaults in
  example, configuration or protocol descriptions. Check Markdown and links;
  respect the frozen changelog sections described above.

## Build

OSQP comes from the system / vcpkg prefix (`find_package(osqp)`). Clarabel is
vendored under `thirdparty/Clarabel.cpp` (see `thirdparty/README.md`) and is a
required part of the build (rustc >= 1.70); its crate sources are committed,
so the cargo step needs no network. PIQP is vendored under `thirdparty/piqp`
(v0.6.4, header-only + template instantiation, no Rust) and is likewise always
built.

HPIPM / BLASFEO are required external dependencies. Configure
`MICROI_MPC_HPIPM_ROOT` to their installation prefix; this host also discovers
`build-deps/ocs2-test/install`. The product links the native C libraries, not OCS2.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

Python module:

```bash
pip install -e .
python -m pytest tests/python -q
```
