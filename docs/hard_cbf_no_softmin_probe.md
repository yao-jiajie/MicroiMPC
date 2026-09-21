# Hard-CBF probe without soft-min (2026-09-21)

**Important correction from the solver-status audit below:** first thrown
exception is not first constraint violation. The 200-iteration path accepts
unconverged iterates. Earlier failure-window tables must not be interpreted
as durations of hard-feasible execution.

Command: `python3 tools/probe_more_cbf_rows.py`.

This offline probe disables soft-min (`soft_min_temperature_m = 0`), plans
MIR once from rest, and solves a Track QP every 16 ms. It uses a 16-step
horizon, hard CBF, brake margin enabled, constrained-step stride 4, and
10 mm safety clearance. Backup verification is disabled and the deviation
budget is 10 rad; these are diagnostic settings, not production validation.
The runtime jerk filter remains disabled by default.

## Observed first solver failures

Packet indices are zero-based. All nine references were accepted.

| Activation distance | Rows / per group: 12 / 2 | 24 / 4 | 48 / 8 |
| --- | ---: | ---: | ---: |
| 150 mm | 23 | 23 | 23 |
| 500 mm | 19 | 61 | 62 |
| 800 mm | 19 | 19 | 19 |

The 150 mm runs reported `primal infeasible`; the other runs reported
`primal infeasible inaccurate`. None reached convergence. A later first
failure is not evidence of safety or proof that a missing pair was restored.
These measurements do not identify the failing constraint or establish
physical unavoidability. Pair identity, actual QP residuals and numerical
conditioning still need investigation. Increasing range or quotas did not
monotonically improve these runs.

## MIR versus QP

This script calls `plan_to_goal` before the loop, not every packet.
`tools/test_every_window_replan.py` is a separate per-window-replan probe.
`example/python/track_realtime.py` instead resubmits a fresh
`MirRealtimeSource` window from the command state every packet (PSF).

Track minimizes nominal position, velocity, acceleration and jerk errors.
An exactly representable, feasible nominal starting at the actual state
can minimize these errors to zero, subject to solver accuracy. This is not
a general identity between MIR samples and QP output: MIR jerk switches can
occur within a 16 ms interval, whereas the QP uses one constant jerk per
interval. Initial-state deviations, other constraints and runtime limiting
can also change the applied command. An absent/nonbinding CBF alone does
not imply exact equality.

Earlier explanations converting joint displacement in radians directly to
millimetres, claiming a proven missed collision pair from failure timing,
or claiming an inevitable collision from OSQP status are unsupported and
must not be used as conclusions from this probe.

## Decay / brake-margin ablation

Run `python3 tools/probe_hard_cbf_ablation.py`. Activation is fixed at
500 mm, soft-min remains off, and MIR is still planned once.

| Rows / per group | Brake margin | gamma | First failed packet |
| --- | --- | ---: | ---: |
| 12 / 2 | on | 0.05 | 19 |
| 12 / 2 | on | 1 | 61 |
| 12 / 2 | off | 0.05 | 20 |
| 12 / 2 | off | 1 | 61 |
| 24 / 4 | on | 0.05 | 61 |
| 24 / 4 | on | 1 | 103 (see repeat caveat) |
| 24 / 4 | off | 0.05 | 20 |
| 24 / 4 | off | 1 | 91 |

Repeat caveat: the 24/4, brake-on, gamma=1 run previously reached the
250-window cap without convergence when only baseline failures were audited.
With an independent collision query before each solve it failed at 103.
The cause of this sensitivity is not established; do not treat this recipe
as a reliable solution. The other seven first-failure indices agreed.

Setting gamma=1 is not a literal removal of the decay row. With the default
q0 anchor it reduces to first-step nonnegative effective clearance and is
implied by the first safety row with its nonnegative extra margin.

### Frozen-state necessary-condition certificate

At baseline 12/2 packet 19, the mirrored query finds an environment row
with `link_index=3`, geometric clearance h=192.413310 mm and closing speed
0.782208 m/s. Brake margin reduces h to 142.887576 mm.

Maximizing `g dot (v*T + a*T^2/2 + j*T^3/6)` over just the jerk and endpoint
acceleration boxes gives **-12.368098 mm**. Omitting position, velocity and
other CBF constraints makes this an optimistic upper bound, not a complete
QP feasibility test. The gamma=0.05 decay row requires at least
**-7.144379 mm** with brake margin. It therefore misses by **5.223719 mm**:
even this optimistic one-row problem cannot satisfy the decay inequality.
Without brake margin the same frozen row still misses by **2.747432 mm**.
With gamma=1 this row's decay obstruction disappears; its first-step safety
row also has ample margin. This does not prove full-horizon feasibility or
collision-free braking.

The auditor queries every pre-solve command state to mirror witness
hysteresis, skips inactive / zero-gradient rows and computes the same brake
formula as the builder using actual joint limits. It is still an independent
query, not an export of the failed solver's A/l/u or a stable pair-ID trace.
Thus the certificate is exact for the reconstructed row; identifying the
actual failing QP rows and why earlier windows admitted this state remains
follow-up work. The measurements support a decay-feasibility obstruction,
not the earlier claim of an unavoidable geometric collision.

## History and solver acceptance audit

Run `python3 tools/trace_hard_cbf_history.py`. The probe mirrors geometry
before each solve, evaluates the applied command against those linear rows,
and reports solver status, iterations and primal residual.

For 12/2, gamma=0.05, brake on, the approaching link-3 environment row is
already represented at packet 0 (h=301.929 mm). The nearest link-3 row evolves
smoothly through packets 13--15; exact pair identity is not exposed in this
probe, so this is not a stable-ID witness certificate.

| Packet | Effective h (mm) | Best possible decay residual (mm) | Applied decay residual (mm) | OSQP status |
| --- | ---: | ---: | ---: | --- |
| 13 | 235.494 | +2.629 | +2.560 | solved |
| 14 | 220.766 | +0.951 | +0.885 | solved |
| 15 | 204.782 | -0.745 | -0.805 | max iterations (200) |
| 16 | 187.826 | -2.408 | -2.447 | max iterations (200) |
| 17 | 170.754 | -3.867 | -3.875 | max iterations (200) |
| 18 | 155.255 | -4.848 | -4.848 | max iterations (200) |

Primal residuals for packets 15--18 are 0.0804699, 0.244708, 0.387493,
0.484734. Multiplying by the 0.01 m barrier scale matches the measured
millimetre-scale violations. This independently connects the row audit to
the solver diagnostics.

`src/mpc/osqp_solver.cpp` explicitly accepts `OSQP_MAX_ITER_REACHED`;
`PositionMpc::compute` marks returned iterates successful and clips jerk to
its box without a subsequent hard-CBF feasibility check. The direct
`computeStep()` probe then commits these commands. Thus hard slack bounds
in the optimization problem did not imply hard-feasible executed commands.
This experiment does not test the separate RealtimeLoop watchdog policy.

Increasing max_solver_iterations to 10000 makes **both 12/2 and 24/4 fail
at packet 15**, instead of 19 and 61. Both default-budget runs already
return an unconverged iterate at packet 15. Raising row count did not buy
the previously claimed extra hard-feasible motion. The gamma=1, brake-on,
24/4 high-budget control fails at packet 38, not a successful repair.

Two mechanisms are now supported: (1) the implemented first-step-only
decay constraint admits a step whose successor cannot satisfy the next
decay condition (no recursive feasibility condition is present); (2) capped
solver iterates are accepted despite material hard-row violations, delaying
the reported failure and making failure timing depend on numerical behavior.
The first mechanism does not establish that no collision-free motion exists.
The second must be addressed before comparing hard-safety performance.

## Exact-matrix independent feasibility audit and acceptance correction

Temporary C++ instrumentation exported the actual A/l/u immediately before
OSQP and measured `max(l-Ax, Ax-u, 0)` on returned solutions. Instrumentation
was removed afterwards (no dump/logging on the production QP path).
`tools/audit_dumped_qp.py` reads the captured `/tmp/opencode/qp_*.txt` files
and solves a zero-objective LP using SciPy/HiGHS, independently of OSQP and
the nominal tracking cost. Dumps are temporary local evidence, not committed
fixtures; the reader alone does not regenerate them.

| Packet | All rows | Without decay | Without predicted safety | Joint boxes only |
| --- | --- | --- | --- | --- |
| 0 | feasible | feasible | feasible | feasible |
| 14 | feasible | feasible | feasible | feasible |
| 15 | infeasible | feasible | infeasible | feasible |
| 19 | infeasible | feasible | infeasible | feasible |

Feasible LP witnesses had maximum numerical violations below 7e-16 in
scaled units. The actual QP's worst violated rows at packets 15--18 were
decay rows, with scaled violations matching OSQP's reported primal residual.
This confirms the obstruction in the real matrix, not only mirrored geometry.

An acceptance correction now zeros slack in the projected plan and checks
every safety and decay row after jerk clipping. Residuals above 10 um fail
the solve. It does not make infeasible problems feasible and is not a check
of the later optional runtime jerk filter. That filter was off in every
probe here. A one-iteration infeasible-hard-row regression was added;
the full C++ suite passed (9.09 s).

Re-running all nine distance/quota cases with this check: 150 mm fails at
23 for all quotas; 500 and 800 mm fail at 15 for all quotas. No case converged.

High-budget (10000 iterations), 500 mm, 24/4 follow-up:

| Horizon | gamma | Brake | Limit speed scale | First rejection | Reason |
| --- | ---: | --- | ---: | ---: | --- |
| 16 | .05 | on | 1 | 15 | OSQP infeasible |
| 32 | .05 | on | 1 | 9 | projected CBF residual |
| 16 | 1 | on | 1 | 18 | projected CBF residual |
| 32 | 1 | on | 1 | 9 | projected CBF residual |
| 16 | 1 | off | 1 | 22 | projected CBF residual |
| 32 | 1 | off | 1 | 6 | projected CBF residual |
| 16 | .05 | on | .5 | 22 | OSQP infeasible |
| 16 | .05 | on | .25 | 54 | OSQP infeasible |

These are distinct stop reasons: projected residual rejection does not
prove mathematical infeasibility. Longer horizons / relaxed decay did not
produce an accepted complete trajectory. Further work is needed on numerical
accuracy after projection and a recursively feasible barrier formulation;
no tested parameter recipe is claimed as a complete solution.

## Full-horizon decay experiment

`tools/probe_full_horizon_decay.py` compares the new default-off
`CbfConfig::decay_full_horizon` against first-step decay. Both safety and
decay families are enabled; 500 mm, 24/4, horizon 16, gamma .05, no soft-min,
fixed one-shot MIR, runtime jerk filter and backup verification off.

The full mode enforces every k=1..N with the q0 anchor:
`g*(dq[k]-(1-gamma)*dq[k-1]) >= -gamma*h`.
Its jerk coefficient for interval t is
`T^3*(basis(k,t)-(1-gamma)*basis(k-1,t))`, with the previous basis zero
when t=k-1. Future brake charges are not recomputed: h is the current
builder output. Safety SCP anchors do not replace the full-decay anchor.

| Full decay | Brake | Iteration budget | First failure | Max accepted compute_step time (ms) |
| --- | --- | ---: | ---: | ---: |
| off | off | 200 | 16 | 7.727 |
| off | off | 10000 | 16 | 5.117 |
| off | on | 200 | 15 | 5.868 |
| off | on | 10000 | 15 | 4.986 |
| on | off | 200 | 7 | 13.869 |
| on | off | 10000 | 23 | 174.604 |
| on | on | 200 | 7 | 13.841 |
| on | on | 10000 | 29 | 408.831 |

Failure indices agreed across two runs. Times are Python wall-clock
measurements of accepted compute_step calls, not worst-case RT guarantees;
rejected-window time is excluded. All 200-budget failures were projected
CBF residual rejections; all 10000-budget failures reported primal
infeasible. Full/off/high accepted solves converged (up to 3850 iterations
in the timed run); full/on/high accepted one capped solve that passed the
CBF residual gate. None converged to the goal. Delayed failure is not a
collision-safety certificate: this probe has no continuous geometry check.

This tests and rejects the proposition that adding adjacent-knot decay alone
is sufficient for this case. Re-linearization, new-pair selection, frozen
brake charge, terminal continuation and numerical scaling remain separate
issues; this experiment does not identify which causes the later failures.
Full C++ tests passed (9.10 s), Python CBF tests 9/9, stub generation passed.
