/*
 * microi_mpc - Python Bindings
 * Copyright (c) 2026 Micro-I
 *
 * pybind11 bindings for configuration and offline experiments.
 * The RT loop remains in C++.
 */

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/mpc/mpc_config.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/planner/rrt_planner.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/mir_realtime_source.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/nominal_source.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/reference/trajectory_csv.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/runtime/realtime_loop.h"
#include "microi_mpc/safety/safety_limiter.h"
#include "microi_mpc/transport/agilebot_client.h"
#include "microi_mpc/transport/agilebot_codec.h"
#include "microi_mpc/transport/recording_transport.h"
#include "microi_mpc/types.h"
#include "microi_mpc/version.h"

namespace py = pybind11;
using namespace pybind11::literals;

namespace
{

    /// Python-visible error: RuntimeError subclass that carries the ErrorCode,
    /// so callers can branch on the machine-readable code instead of parsing
    /// the message string. The text stays "CodeName: message".
    struct MpcError : std::runtime_error
    {
        MpcError(microi_mpc::ErrorCode code, std::string text) : std::runtime_error(text), code(code) {}
        microi_mpc::ErrorCode code = microi_mpc::ErrorCode::kUnknownError;
    };

    /// The registered Python type, cached at module init (register_exception
    /// does not set up a py::type_of handle, so fetch the module attribute).
    /// Deliberately leaked: it lives as long as the process, and a static
    /// py::object would destruct after the interpreter is already gone.
    PyObject* g_error_class_ptr = nullptr;

    [[noreturn]] void throwResultError(microi_mpc::ErrorCode code, const std::string& message)
    {
        // Bindings may be inside call_guard<gil_scoped_release> (compute_step,
        // realtime run, ...), so grab the GIL before touching Python objects.
        const py::gil_scoped_acquire acquire;
        const std::string text =
            std::string(microi_mpc::errorCodeToString(code)) + (message.empty() ? "" : (": " + message));
        // Raise the registered Python type directly and attach the code, so
        // callers can branch on `err.code` instead of parsing the message.
        const py::handle cls(g_error_class_ptr);
        py::object instance = cls(text);
        instance.attr("code") = static_cast<std::int32_t>(code);
        PyErr_SetObject(cls.ptr(), instance.ptr());
        throw py::error_already_set();
    }

    void checkResult(const microi_mpc::Result<void>& result)
    {
        if (!result.ok())
        {
            throwResultError(result.code, result.message);
        }
    }

    template <typename T>
    T unwrapResult(microi_mpc::Result<T> result)
    {
        if (!result.ok())
        {
            throwResultError(result.code, result.message);
        }
        return std::move(result.value);
    }

    microi_mpc::JointPosition toJointPosition(const py::object& obj)
    {
        const auto seq = py::reinterpret_borrow<py::sequence>(obj);
        if (seq.size() < 1 || seq.size() > static_cast<py::ssize_t>(microi_mpc::constants::kMaxAxes))
        {
            throw std::invalid_argument("joint vector requires 1.." + std::to_string(microi_mpc::constants::kMaxAxes) +
                                        " elements");
        }
        microi_mpc::JointPosition out{};
        const size_t n = static_cast<size_t>(seq.size());
        for (size_t i = 0; i < n; ++i)
        {
            out[i] = py::cast<double>(seq[static_cast<py::ssize_t>(i)]);
        }
        return out;
    }

    py::list fromJointPosition(const microi_mpc::JointPosition& joints)
    {
        py::list out;
        // The whole fixed-size vector: 6 axes for one arm, 12 for a unified
        // dual-arm model. Unused padding is zero.
        for (size_t i = 0; i < microi_mpc::constants::kMaxAxes; ++i)
        {
            out.append(joints[i]);
        }
        return out;
    }

    /// Shared MirPlanOptions assembly for mir_plan / mir_plan_states /
    /// mir_plan_csv, so their keyword defaults cannot drift apart.
    microi_mpc::reference::MirPlanOptions makeMirPlanOptions(
        double dt, double speed_scale, double hold_seconds, const py::object& start_velocity,
        const py::object& start_acceleration, const py::object& goal_velocity, const py::object& goal_acceleration,
        std::size_t max_frames, double minimum_duration_s, bool optimize_intermediate_states)
    {
        microi_mpc::reference::MirPlanOptions options;
        options.dt = dt;
        options.speed_scale = speed_scale;
        options.hold_seconds = hold_seconds;
        options.max_frames = max_frames;
        options.minimum_duration_s = minimum_duration_s;
        options.optimize_intermediate_states = optimize_intermediate_states;
        if (!start_velocity.is_none())
        {
            options.start_velocity = toJointPosition(start_velocity);
        }
        if (!start_acceleration.is_none())
        {
            options.start_acceleration = toJointPosition(start_acceleration);
        }
        if (!goal_velocity.is_none())
        {
            options.goal_velocity = toJointPosition(goal_velocity);
        }
        if (!goal_acceleration.is_none())
        {
            options.goal_acceleration = toJointPosition(goal_acceleration);
        }
        return options;
    }

    microi_mpc::collision::SceneLoaderOptions makeSceneLoaderOptions(
        const std::vector<std::string>& exclude, bool load_flange_tools,
        const std::vector<std::string>& dynamic_device_ids = {}, std::size_t controlled_arm_index = 0,
        bool drive_all_arms = false)
    {
        microi_mpc::collision::SceneLoaderOptions options;
        options.excluded_static_pieces = exclude;
        options.load_flange_tools = load_flange_tools;
        options.dynamic_device_ids = dynamic_device_ids;
        options.controlled_arm_index = controlled_arm_index;
        options.drive_all_arms = drive_all_arms;
        return options;
    }

    std::vector<microi_mpc::JointPosition> toReferenceTrajectory(const py::object& obj)
    {
        if (py::isinstance<py::array>(obj))
        {
            auto arr = py::array_t<double, py::array::c_style | py::array::forcecast>::ensure(obj);
            if (!arr)
            {
                throw std::invalid_argument("reference array must be convertible to float64");
            }
            if (arr.ndim() != 2 || arr.shape(1) < 1 ||
                arr.shape(1) > static_cast<py::ssize_t>(microi_mpc::constants::kMaxAxes))
            {
                throw std::invalid_argument("reference numpy array must have shape (N, 1.." +
                                            std::to_string(microi_mpc::constants::kMaxAxes) + ")");
            }
            std::vector<microi_mpc::JointPosition> traj;
            traj.reserve(static_cast<size_t>(arr.shape(0)));
            auto buf = arr.unchecked<2>();
            for (py::ssize_t r = 0; r < arr.shape(0); ++r)
            {
                microi_mpc::JointPosition q{};
                for (py::ssize_t c = 0; c < arr.shape(1); ++c)
                {
                    q[static_cast<size_t>(c)] = buf(r, c);
                }
                traj.push_back(q);
            }
            return traj;
        }

        const auto seq = py::reinterpret_borrow<py::sequence>(obj);
        std::vector<microi_mpc::JointPosition> traj;
        traj.reserve(static_cast<size_t>(seq.size()));
        for (auto row : seq)
        {
            traj.push_back(toJointPosition(py::reinterpret_borrow<py::object>(row)));
        }
        return traj;
    }

    py::array_t<double> toNumpy(const std::vector<microi_mpc::JointPosition>& traj, std::size_t dof)
    {
        const auto axes = static_cast<py::ssize_t>(dof);
        py::array_t<double> out({static_cast<py::ssize_t>(traj.size()), axes});
        auto buf = out.mutable_unchecked<2>();
        for (size_t i = 0; i < traj.size(); ++i)
        {
            for (py::ssize_t j = 0; j < axes; ++j)
            {
                buf(static_cast<py::ssize_t>(i), j) = traj[i][static_cast<size_t>(j)];
            }
        }
        return out;
    }

    /// 4x4 nested list -> mora::SE3 (row-major).
    mora::SE3 toMatrix4d(const std::vector<std::vector<double>>& rows)
    {
        mora::SE3 tf = mora::SE3::Identity();
        if (rows.size() != 4)
        {
            throw py::value_error("pose must be a 4x4 nested list");
        }
        for (int r = 0; r < 4; ++r)
        {
            if (rows[static_cast<size_t>(r)].size() != 4)
            {
                throw py::value_error("pose must be a 4x4 nested list");
            }
            for (int c = 0; c < 4; ++c)
            {
                tf(r, c) = rows[static_cast<size_t>(r)][static_cast<size_t>(c)];
            }
        }
        return tf;
    }

}  // namespace

PYBIND11_MODULE(microi_mpc, m)
{
    m.doc() =
        "MicroiMPC: C++ position-level MPC for JBT C12A (SI: rad/m). "
        "Python bindings are for configuration and offline experiments; "
        "the RT loop remains in C++.";
    m.attr("__version__") = MICROI_MPC_VERSION;

    // Registered against RuntimeError, so existing `pytest.raises(RuntimeError)`
    // keeps working while new code can branch on `err.code`. `str(err)` is
    // "CodeName: message"; `err.code` is the machine-readable int (see
    // error_code_to_string).
    py::register_exception<MpcError>(m, "Error", PyExc_RuntimeError);
    g_error_class_ptr = m.attr("Error").ptr();
    Py_INCREF(g_error_class_ptr);
    m.attr("Error").attr("__doc__") =
        "All microi_mpc failures raise this (subclass of RuntimeError). "
        "str(err) is \"CodeName: message\"; err.code is the machine-readable "
        "int (see error_code_to_string).";

    py::module_ constants = m.def_submodule("constants", "Control defaults");
    constants.attr("DEFAULT_CONTROL_PERIOD_SECONDS") = microi_mpc::constants::kDefaultControlPeriodSeconds;
    constants.attr("MAX_AXES") = microi_mpc::constants::kMaxAxes;
    constants.attr("AGILEBOT_AXES") = microi_mpc::constants::kAgilebotAxes;
    constants.attr("DEFAULT_MPC_HORIZON") = microi_mpc::constants::kDefaultMpcHorizon;
    constants.attr("DEFAULT_C12A_CELL_ID") = microi_mpc::constants::kDefaultC12aCellId;
    constants.attr("C12A_MACHINE_TABLE_DEVICE_ID") = microi_mpc::constants::kC12aMachineTableDeviceId;
    constants.attr("DEFAULT_C12A_PARK") =
        std::vector<double>(microi_mpc::robot_model::kDefaultC12aPark,
                            microi_mpc::robot_model::kDefaultC12aPark + microi_mpc::robot_model::kC12aAxes);
    constants.attr("DEFAULT_C12A_LOAD_GOAL") =
        std::vector<double>(microi_mpc::robot_model::kDefaultC12aLoadGoal,
                            microi_mpc::robot_model::kDefaultC12aLoadGoal + microi_mpc::robot_model::kC12aAxes);
    constants.attr("GOAL_SETTLE_RAD") = microi_mpc::constants::kGoalSettleRad;
    constants.attr("BARRIER_HOLD_M") = microi_mpc::constants::kBarrierHoldM;
    constants.attr("SELF_COLLISION_SAFE_DISTANCE_M") = microi_mpc::constants::kSelfCollisionSafeDistanceM;
    constants.attr("AGILEBOT_RPC_PORT") = microi_mpc::constants::kAgilebotRpcPort;
    constants.attr("AGILEBOT_TRAJECTORY_PORT") = microi_mpc::constants::kAgilebotTrajectoryPort;
    constants.attr("AGILEBOT_FEEDBACK_PORT") = microi_mpc::constants::kAgilebotFeedbackPort;
    constants.attr("DEFAULT_AGILEBOT_FIFO_SIZE") = microi_mpc::constants::kDefaultAgilebotFifoSize;
    constants.attr("AGILEBOT_POINTS_PER_SEGMENT") = microi_mpc::constants::kAgilebotPointsPerSegment;
    constants.attr("AGILEBOT_SAMPLE_PERIOD_SECONDS") = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    constants.attr("AGILEBOT_SEGMENT_PERIOD_SECONDS") = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;

    py::enum_<microi_mpc::ErrorCode>(m, "ErrorCode")
        .value("OK", microi_mpc::ErrorCode::kOk)
        .value("INVALID_ARGUMENT", microi_mpc::ErrorCode::kInvalidArgument)
        .value("NOT_CONNECTED", microi_mpc::ErrorCode::kNotConnected)
        .value("TIMEOUT", microi_mpc::ErrorCode::kTimeout)
        .value("COMMUNICATION_ERROR", microi_mpc::ErrorCode::kCommunicationError)
        .value("PROTOCOL_ERROR", microi_mpc::ErrorCode::kProtocolError)
        .value("SESSION_NOT_READY", microi_mpc::ErrorCode::kSessionNotReady)
        .value("SOLVER_FAILED", microi_mpc::ErrorCode::kSolverFailed)
        .value("INFEASIBLE", microi_mpc::ErrorCode::kInfeasible)
        .value("LIMIT_VIOLATION", microi_mpc::ErrorCode::kLimitViolation)
        .value("MODEL_ERROR", microi_mpc::ErrorCode::kModelError)
        .value("UNKNOWN_ERROR", microi_mpc::ErrorCode::kUnknownError);

    py::enum_<microi_mpc::mpc::ReferenceMode>(m, "ReferenceMode")
        .value("REGULATE", microi_mpc::mpc::ReferenceMode::kRegulate,
               "Rest setpoint: the window is a static target, terminal cost forces rest.")
        .value("PSF", microi_mpc::mpc::ReferenceMode::kPSF,
               "Predictive Safety Filter (PSF): timed nominal state sequence with q/v/a/j tracking.");

    py::enum_<microi_mpc::ReferencePolicy>(m, "ReferencePolicy")
        .value("REGULATE", microi_mpc::ReferencePolicy::kRegulate, "Rest setpoint (SGR): static goal, rest terminal.")
        .value("PSF", microi_mpc::ReferencePolicy::kPSF,
               "Predictive Safety Filter (PSF): timed nominal state sequence.");
    py::enum_<microi_mpc::mpc::QpBackend>(m, "QpBackend")
        .value("OSQP", microi_mpc::mpc::QpBackend::kOsqp, "Warm-started OSQP ADMM.")
        .value("CLARABEL", microi_mpc::mpc::QpBackend::kClarabel, "One-shot Clarabel interior-point backend.")
        .value("PIQP", microi_mpc::mpc::QpBackend::kPiqp,
               "Default: PIQP proximal interior-point backend with native range rows.")
        .value("HPIPM", microi_mpc::mpc::QpBackend::kHpipm,
               "Native state/input OCP-QP with hard nodal geometric constraints.");

    m.def(
        "error_code_to_string",
        [](std::int32_t code) { return microi_mpc::errorCodeToString(static_cast<microi_mpc::ErrorCode>(code)); },
        py::arg("code"), "Human-readable ErrorCode name for an `Error.code` value.");
    m.def("deg2rad", &microi_mpc::deg2rad, py::arg("degrees"));
    m.def("rad2deg", &microi_mpc::rad2deg, py::arg("radians"));
    m.def(
        "has_clarabel", []() -> bool { return true; },
        "True when this build includes the Clarabel backend (always built).");

    py::class_<microi_mpc::mpc::MpcConfig>(m, "MpcConfig")
        .def(py::init<>())
        .def_readwrite("horizon", &microi_mpc::mpc::MpcConfig::horizon)
        .def_readwrite("dt", &microi_mpc::mpc::MpcConfig::dt)
        .def_readwrite("qp_backend", &microi_mpc::mpc::MpcConfig::qp_backend,
                       "QP solver backend (PIQP default; CLARABEL, OSQP and native HPIPM selectable).")
        .def_readwrite("hpipm_riccati_algorithm", &microi_mpc::mpc::MpcConfig::hpipm_riccati_algorithm,
                       "Native HPIPM: -1 selects from actual Hessians, 0 classical, 1 requires positive definite costs.")
        .def_readwrite("hpipm_condensed_horizon", &microi_mpc::mpc::MpcConfig::hpipm_condensed_horizon,
                       "Native HPIPM partial-condensing horizon; 0 retains the full chain and all constraints.")
        .def_readwrite("hpipm_mu0", &microi_mpc::mpc::MpcConfig::hpipm_mu0,
                       "Initial complementarity product; zero preserves the backend default and all tolerances.")
        .def_readwrite("hpipm_speed_mode", &microi_mpc::mpc::MpcConfig::hpipm_speed_mode)
        .def_readwrite("hpipm_scp_hot_start", &microi_mpc::mpc::MpcConfig::hpipm_scp_hot_start)
        .def_readwrite("hpipm_scp_hot_start_max_violation", &microi_mpc::mpc::MpcConfig::hpipm_scp_hot_start_max_violation)
        .def_readwrite("hpipm_primal_polish_iterations", &microi_mpc::mpc::MpcConfig::hpipm_primal_polish_iterations)
        .def_readwrite("hpipm_column_repair_scan", &microi_mpc::mpc::MpcConfig::hpipm_column_repair_scan)
        .def_readwrite("hpipm_capped_hessian_repair", &microi_mpc::mpc::MpcConfig::hpipm_capped_hessian_repair)
        .def_readwrite("hpipm_riccati_metric", &microi_mpc::mpc::MpcConfig::hpipm_riccati_metric)
        .def_readwrite("hpipm_seed_repair_iterations", &microi_mpc::mpc::MpcConfig::hpipm_seed_repair_iterations)
        .def_readwrite("hpipm_primal_check_after", &microi_mpc::mpc::MpcConfig::hpipm_primal_check_after)
        .def_readwrite("hpipm_primal_check_interval", &microi_mpc::mpc::MpcConfig::hpipm_primal_check_interval)
        .def_readwrite("hpipm_geometry_backoff_m", &microi_mpc::mpc::MpcConfig::hpipm_geometry_backoff_m)
        .def_readwrite("hpipm_acceleration_cost_shift", &microi_mpc::mpc::MpcConfig::hpipm_acceleration_cost_shift)
        .def_readwrite("hpipm_inset_tolerance_fraction", &microi_mpc::mpc::MpcConfig::hpipm_inset_tolerance_fraction)
        .def_readwrite("hpipm_split_step", &microi_mpc::mpc::MpcConfig::hpipm_split_step,
                       "-1 preserves the mode; 0 couples and 1 separates primal/dual step lengths.")
        .def_readwrite("hpipm_dual_warm_start", &microi_mpc::mpc::MpcConfig::hpipm_dual_warm_start,
                       "Experimental inequality multiplier reuse by sample/contact identity; default false.")
        .def_readwrite("weight_tracking", &microi_mpc::mpc::MpcConfig::weight_tracking)
        .def_readwrite("hpipm_hot_start", &microi_mpc::mpc::MpcConfig::hpipm_hot_start,
                       "Level 3 initialization; requires modern HPIPM and identity-matched dual reuse.")
        .def_readwrite("hpipm_state_scaling", &microi_mpc::mpc::MpcConfig::hpipm_state_scaling,
                       "Equivalent positive diagonal state-coordinate scaling; default false.")
        .def_readwrite("hpipm_reachable_screening", &microi_mpc::mpc::MpcConfig::hpipm_reachable_screening,
                       "Remove affine rows proved redundant over outward reachable intervals; default false.")
        .def_readwrite("hpipm_constraint_generation", &microi_mpc::mpc::MpcConfig::hpipm_constraint_generation,
                       "Opt-in compact hard QP working set with full-row scans and violation addition.")
        .def_readwrite("hpipm_reference_row_hint", &microi_mpc::mpc::MpcConfig::hpipm_reference_row_hint,
                       "Also retain rows threatened at existing reference knots; requires constraint generation.")
        .def_readwrite("hpipm_lqr_row_hint", &microi_mpc::mpc::MpcConfig::hpipm_lqr_row_hint,
                       "Retain rows threatened by input-clipped quadratic minimizer; selection hint only, default false.")
        .def_readwrite("hpipm_constraint_margin_m", &microi_mpc::mpc::MpcConfig::hpipm_constraint_margin_m,
                       "Initial affine working-set threshold [m]; does not change safety clearance.")
        .def_readwrite("hpipm_constraint_max_refinements", &microi_mpc::mpc::MpcConfig::hpipm_constraint_max_refinements,
                       "Violation-addition passes before a full hard solve (0..4).")
        .def_readwrite("hpipm_optimality_screening", &microi_mpc::mpc::MpcConfig::hpipm_optimality_screening,
                       "Opt-in feasible-seed optimality ellipsoid screening with full-row verification.")
        .def_readwrite("weight_velocity", &microi_mpc::mpc::MpcConfig::weight_velocity)
        .def_readwrite("weight_acceleration", &microi_mpc::mpc::MpcConfig::weight_acceleration)
        .def_readwrite("weight_jerk", &microi_mpc::mpc::MpcConfig::weight_jerk)
        .def_readwrite("weight_terminal_velocity", &microi_mpc::mpc::MpcConfig::weight_terminal_velocity)
        .def_readwrite("weight_terminal_acceleration", &microi_mpc::mpc::MpcConfig::weight_terminal_acceleration)
        .def_readwrite("terminal_weight_factor", &microi_mpc::mpc::MpcConfig::terminal_weight_factor)
        .def_readwrite("reference_mode", &microi_mpc::mpc::MpcConfig::reference_mode,
                       "REGULATE (default) or PSF. Derived by configure() from "
                       "MicroiMPCConfig.reference_strategy; kept for direct "
                       "MPCSolver use.")
        .def_readwrite("weight_track_velocity", &microi_mpc::mpc::MpcConfig::weight_track_velocity,
                       "Track-mode deviation weight on (v - v_ref) * T.")
        .def_readwrite("weight_track_acceleration", &microi_mpc::mpc::MpcConfig::weight_track_acceleration,
                       "Track-mode deviation weight on (a - a_ref) * T^2.")
        .def_readwrite("weight_track_jerk", &microi_mpc::mpc::MpcConfig::weight_track_jerk,
                       "Track-mode deviation weight on (j - j_ref) * T^3.")
        .def_readwrite("max_solver_iterations", &microi_mpc::mpc::MpcConfig::max_solver_iterations)
        .def_readwrite("clarabel_time_limit_s", &microi_mpc::mpc::MpcConfig::clarabel_time_limit_s,
                       "Clarabel wall-clock limit per solve [s]; 0 disables.")
        .def_readwrite("polish", &microi_mpc::mpc::MpcConfig::polish)
        .def_readwrite("solver_eps_abs", &microi_mpc::mpc::MpcConfig::solver_eps_abs)
        .def_readwrite("solver_eps_rel", &microi_mpc::mpc::MpcConfig::solver_eps_rel)
        .def_readwrite("solver_warm_start", &microi_mpc::mpc::MpcConfig::solver_warm_start)
        .def_readwrite("solver_scaling", &microi_mpc::mpc::MpcConfig::solver_scaling)
        .def_readwrite("solver_rho", &microi_mpc::mpc::MpcConfig::solver_rho)
        .def_readwrite("solver_adaptive_rho", &microi_mpc::mpc::MpcConfig::solver_adaptive_rho);

    py::enum_<microi_mpc::cbf::KnotSelection>(m, "KnotSelection")
        .value("NONE", microi_mpc::cbf::KnotSelection::kNone)
        .value("FIRST", microi_mpc::cbf::KnotSelection::kFirst)
        .value("AFTER_FIRST", microi_mpc::cbf::KnotSelection::kAfterFirst)
        .value("ALL", microi_mpc::cbf::KnotSelection::kAll);

    py::class_<microi_mpc::cbf::RowSlackConfig>(m, "RowSlackConfig")
        .def(py::init<>())
        .def_readwrite("weight_quadratic", &microi_mpc::cbf::RowSlackConfig::weight_quadratic)
        .def_readwrite("weight_linear", &microi_mpc::cbf::RowSlackConfig::weight_linear);

    py::class_<microi_mpc::cbf::RowMarginConfig>(m, "RowMarginConfig")
        .def(py::init<>())
        .def_readwrite("brake_margin_knots", &microi_mpc::cbf::RowMarginConfig::brake_margin_knots,
                       "Knots using braking distance computed from the current window's command state.");

    py::class_<microi_mpc::cbf::SafetyMarginConfig, microi_mpc::cbf::RowMarginConfig>(m, "SafetyMarginConfig")
        .def(py::init<>())
        .def_readwrite("epsilon_m", &microi_mpc::cbf::SafetyMarginConfig::epsilon_m)
        .def_readwrite("growth_per_step_m", &microi_mpc::cbf::SafetyMarginConfig::growth_per_step_m);

    py::class_<microi_mpc::cbf::SafetyRowsConfig>(m, "SafetyRowsConfig")
        .def(py::init<>())
        .def_readwrite("knots", &microi_mpc::cbf::SafetyRowsConfig::knots)
        .def_readwrite("hard_knots", &microi_mpc::cbf::SafetyRowsConfig::hard_knots)
        .def_readwrite("stoppable_knots", &microi_mpc::cbf::SafetyRowsConfig::stoppable_knots)
        .def_readwrite("margin", &microi_mpc::cbf::SafetyRowsConfig::margin);

    py::class_<microi_mpc::cbf::DecayRowsConfig>(m, "DecayRowsConfig")
        .def(py::init<>())
        .def_readwrite("knots", &microi_mpc::cbf::DecayRowsConfig::knots)
        .def_readwrite("hard_knots", &microi_mpc::cbf::DecayRowsConfig::hard_knots)
        .def_readwrite("gamma", &microi_mpc::cbf::DecayRowsConfig::gamma)
        .def_readwrite("margin", &microi_mpc::cbf::DecayRowsConfig::margin);

    py::class_<microi_mpc::cbf::PredictionGeometryConfig>(m, "PredictionGeometryConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &microi_mpc::cbf::PredictionGeometryConfig::enabled)
        .def_readwrite("max_iterations", &microi_mpc::cbf::PredictionGeometryConfig::max_iterations)
        .def_readwrite("trust_region_rad", &microi_mpc::cbf::PredictionGeometryConfig::trust_region_rad)
        .def_readwrite("minimum_trust_region_rad", &microi_mpc::cbf::PredictionGeometryConfig::minimum_trust_region_rad)
        .def_readwrite("step_tolerance_rad", &microi_mpc::cbf::PredictionGeometryConfig::step_tolerance_rad)
        .def_readwrite("tolerance_m", &microi_mpc::cbf::PredictionGeometryConfig::tolerance_m)
        .def_readwrite("environment_clearance_reduction_m",
                       &microi_mpc::cbf::PredictionGeometryConfig::environment_clearance_reduction_m,
                       "Environment clearance decrease at the horizon end [m]; first interval and self clearance stay fixed.")
        .def_readwrite("environment_clearance_full_steps",
                       &microi_mpc::cbf::PredictionGeometryConfig::environment_clearance_full_steps,
                       "Leading control intervals retaining the full environment clearance; at least one.")
        .def_readwrite("wall_budget_s", &microi_mpc::cbf::PredictionGeometryConfig::wall_budget_s)
        .def_readwrite("segment_samples", &microi_mpc::cbf::PredictionGeometryConfig::segment_samples)
        .def_readwrite("correction_projection_iterations", &microi_mpc::cbf::PredictionGeometryConfig::correction_projection_iterations)
        .def_readwrite("nonlinear_restoration_steps", &microi_mpc::cbf::PredictionGeometryConfig::nonlinear_restoration_steps)
        .def_readwrite("restoration_cost_increase_fraction", &microi_mpc::cbf::PredictionGeometryConfig::restoration_cost_increase_fraction)
        .def_readwrite("early_accept", &microi_mpc::cbf::PredictionGeometryConfig::early_accept,
                       "Accept the first merit-approved and geometry-valid candidate; does not imply nonlinear convergence.")
        .def_readwrite("reuse_feasible_seed", &microi_mpc::cbf::PredictionGeometryConfig::reuse_feasible_seed,
                       "Opt-in one-QP policy retaining a fully revalidated initial prediction after rejection.")
        .def_readwrite("terminal_rest", &microi_mpc::cbf::PredictionGeometryConfig::terminal_rest,
                       "Experimental hard terminal velocity/acceleration zero constraints; horizon >= 3 required.")
        .def_readwrite("accept_primal_feasible_qp", &microi_mpc::cbf::PredictionGeometryConfig::accept_primal_feasible_qp,
                       "Accept an iteration-limited QP primal only after unchanged primal/output checks; convergence remains false.")
        .def_readwrite("seed_tail_steps", &microi_mpc::cbf::PredictionGeometryConfig::seed_tail_steps,
                       "Opt-in bounded short-QP seed-tail repair; complete composed geometry is revalidated.")
        .def_readwrite("feasibility_recovery", &microi_mpc::cbf::PredictionGeometryConfig::feasibility_recovery)
        .def_readwrite("restoration_trust_region_rad", &microi_mpc::cbf::PredictionGeometryConfig::restoration_trust_region_rad)
        .def_readwrite("compact_qp", &microi_mpc::cbf::PredictionGeometryConfig::compact_qp,
                       "Compact native HPIPM row dimensions after redundancy checks, retaining all necessary hard rows.");

    py::class_<microi_mpc::cbf::CbfConfig>(m, "CbfConfig")
        .def(py::init<>())
        .def_readwrite("safety", &microi_mpc::cbf::CbfConfig::safety)
        .def_readwrite("decay", &microi_mpc::cbf::CbfConfig::decay)
        .def_readwrite("slack", &microi_mpc::cbf::CbfConfig::slack,
                       "Penalty for one shared slack per contact; hard rows do not use it.")
        .def_readwrite("enabled", &microi_mpc::cbf::CbfConfig::enabled)
        .def_readwrite("prediction", &microi_mpc::cbf::CbfConfig::prediction,
                       "HPIPM hard geometric prediction policy; legacy row-family settings do not apply.")
        .def_readwrite("max_rows", &microi_mpc::cbf::CbfConfig::max_rows)
        .def_readwrite("constrained_steps", &microi_mpc::cbf::CbfConfig::constrained_steps)
        .def_readwrite("constrained_step_stride", &microi_mpc::cbf::CbfConfig::constrained_step_stride)
        .def_readwrite("scp_iterations", &microi_mpc::cbf::CbfConfig::scp_iterations,
                       "SCP re-linearization passes per window (1 = one q0 anchor; >1 re-queries "
                       "geometry at the predicted constrained knots).")
        .def_readwrite("scp_stride", &microi_mpc::cbf::CbfConfig::scp_stride,
                       "Re-anchor every N-th constrained step; the last step is always included.")
        .def_readwrite("enable_external_motion", &microi_mpc::cbf::CbfConfig::enable_external_motion,
                       "Include external obstacle/partner-arm motion in CBF margins and prediction rows.")
        .def_readwrite("soft_min_temperature_m", &microi_mpc::cbf::CbfConfig::soft_min_temperature_m)
        .def_readwrite("barrier_length_scale_m", &microi_mpc::cbf::CbfConfig::barrier_length_scale_m);

    py::class_<microi_mpc::mpc::NullspaceCostConfig>(m, "NullspaceCostConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &microi_mpc::mpc::NullspaceCostConfig::enabled)
        .def_readwrite("gain", &microi_mpc::mpc::NullspaceCostConfig::gain)
        .def_readwrite("tangent_step_rad", &microi_mpc::mpc::NullspaceCostConfig::tangent_step_rad)
        .def_readwrite("yield_band_rad", &microi_mpc::mpc::NullspaceCostConfig::yield_band_rad)
        .def_property(
            "preferred_position_rad",
            [](const microi_mpc::mpc::NullspaceCostConfig& self)
            { return fromJointPosition(self.preferred_position_rad); },
            [](microi_mpc::mpc::NullspaceCostConfig& self, const py::object& value)
            { self.preferred_position_rad = toJointPosition(value); });

    py::class_<microi_mpc::collision::CollisionQuery::Config>(m, "CollisionQueryConfig")
        .def(py::init<>())
        .def_readwrite("activation_distance_m", &microi_mpc::collision::CollisionQuery::Config::activation_distance_m)
        .def_readwrite("max_rows", &microi_mpc::collision::CollisionQuery::Config::max_rows)
        .def_readwrite("max_rows_per_group", &microi_mpc::collision::CollisionQuery::Config::max_rows_per_group)
        .def_readwrite("include_self_collision", &microi_mpc::collision::CollisionQuery::Config::include_self_collision)
        .def_readwrite("self_activation_distance_m",
                       &microi_mpc::collision::CollisionQuery::Config::self_activation_distance_m)
        .def_readwrite("safe_distance_m", &microi_mpc::collision::CollisionQuery::Config::safe_distance_m,
                       "Environment air gap [m]. The barrier is h = distance - "
                       "this value. Self-collision always deducts 1 mm.")
        .def("deducted_safe_distance_m", &microi_mpc::collision::CollisionQuery::Config::deductedSafeDistanceM,
             py::arg("is_self_collision"), "Air gap subtracted from signed distance for this pair [m].")
        .def_readwrite("witness_hysteresis_m", &microi_mpc::collision::CollisionQuery::Config::witness_hysteresis_m)
        .def_readwrite("min_gradient_norm", &microi_mpc::collision::CollisionQuery::Config::min_gradient_norm);

    py::class_<microi_mpc::SgrConfig>(m, "SgrConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &microi_mpc::SgrConfig::enabled,
                       "Rest-reachable setpoint. Default on. Off tracks the raw setGoal().");

    py::class_<microi_mpc::TrackConfig>(m, "TrackConfig")
        .def(py::init<>())
        .def_readwrite("stale_after_s", &microi_mpc::TrackConfig::stale_after_s,
                       "Reference age [s] above which PSF holds. "
                       "0 disables the stale stop.");

    py::enum_<microi_mpc::reference::ReferenceStrategy>(m, "ReferenceStrategy")
        .value("REGULATE", microi_mpc::reference::ReferenceStrategy::kRegulate)
        .value("MIR", microi_mpc::reference::ReferenceStrategy::kMir)
        .value("EXTERNAL_WINDOW", microi_mpc::reference::ReferenceStrategy::kExternalWindow);
    py::enum_<microi_mpc::reference::MirTrackingMode>(m, "MirTrackingMode")
        .value("DIRECT", microi_mpc::reference::MirTrackingMode::kDirect)
        .value("PREDICTIVE_FAST", microi_mpc::reference::MirTrackingMode::kPredictiveFast)
        .value("PREDICTIVE_OPTIMIZED", microi_mpc::reference::MirTrackingMode::kPredictiveOptimized)
        .value("PREDICTIVE", microi_mpc::reference::MirTrackingMode::kPredictive);
    py::class_<microi_mpc::reference::MirTrackingConfig>(m, "MirTrackingConfig")
        .def(py::init<>())
        .def_readwrite("mode", &microi_mpc::reference::MirTrackingConfig::mode)
        .def_readwrite("speed_scale", &microi_mpc::reference::MirTrackingConfig::speed_scale)
        .def_readwrite("look_ahead_time", &microi_mpc::reference::MirTrackingConfig::look_ahead_time,
                       "Desired MIR prediction horizon [s]. Default 0.1; independent of control period.")
        .def_readwrite("adaptive_horizon", &microi_mpc::reference::MirTrackingConfig::adaptive_horizon,
                       "Adapt preview to kinematic reachability. Default true; DIRECT disables it.")
        .def_readwrite("max_iterations", &microi_mpc::reference::MirTrackingConfig::max_iterations,
                       "Maximum P2P candidates in Optimized mode. Default 8.");

    py::class_<microi_mpc::MicroiMPCConfig>(m, "MicroiMPCConfig")
        .def(py::init<>())
        .def_readwrite("reference_strategy", &microi_mpc::MicroiMPCConfig::reference_strategy,
                       "Sole runtime strategy selector (REGULATE, MIR, EXTERNAL_WINDOW); "
                       "configure() derives mpc.reference_mode and the mailbox from it.")
        .def_readwrite("mir", &microi_mpc::MicroiMPCConfig::mir)
        .def_readwrite("control_period", &microi_mpc::MicroiMPCConfig::control_period)
        .def_readwrite("sgr", &microi_mpc::MicroiMPCConfig::sgr)
        .def_readwrite("track", &microi_mpc::MicroiMPCConfig::track)
        .def_readwrite("mpc", &microi_mpc::MicroiMPCConfig::mpc)
        .def_readwrite("cbf", &microi_mpc::MicroiMPCConfig::cbf)
        .def_readwrite("nullspace_cost", &microi_mpc::MicroiMPCConfig::nullspace_cost)
        .def_readwrite("collision", &microi_mpc::MicroiMPCConfig::collision);

    py::class_<microi_mpc::robot_model::JointLimit>(m, "JointLimit")
        .def(py::init<>())
        .def_readwrite("dof", &microi_mpc::robot_model::JointLimit::dof,
                       "Active axes: 6 for one arm, 12 for a unified dual-arm model.")
        .def_property(
            "position_min",
            [](const microi_mpc::robot_model::JointLimit& self) { return fromJointPosition(self.position_min); },
            [](microi_mpc::robot_model::JointLimit& self, const py::object& value)
            { self.position_min = toJointPosition(value); })
        .def_property(
            "position_max",
            [](const microi_mpc::robot_model::JointLimit& self) { return fromJointPosition(self.position_max); },
            [](microi_mpc::robot_model::JointLimit& self, const py::object& value)
            { self.position_max = toJointPosition(value); })
        .def_property(
            "velocity_max",
            [](const microi_mpc::robot_model::JointLimit& self) { return fromJointPosition(self.velocity_max); },
            [](microi_mpc::robot_model::JointLimit& self, const py::object& value)
            { self.velocity_max = toJointPosition(value); })
        .def_property(
            "acceleration_max",
            [](const microi_mpc::robot_model::JointLimit& self) { return fromJointPosition(self.acceleration_max); },
            [](microi_mpc::robot_model::JointLimit& self, const py::object& value)
            { self.acceleration_max = toJointPosition(value); })
        .def_property(
            "jerk_max",
            [](const microi_mpc::robot_model::JointLimit& self) { return fromJointPosition(self.jerk_max); },
            [](microi_mpc::robot_model::JointLimit& self, const py::object& value)
            { self.jerk_max = toJointPosition(value); });

    m.def("get_jbt_c12a_default_limits", &microi_mpc::robot_model::getJbtC12aDefaultLimits);

    py::class_<microi_mpc::estimation::StateEstimator>(m, "StateEstimator")
        .def(py::init<double>(),
             py::arg("control_period_seconds") = microi_mpc::constants::kDefaultControlPeriodSeconds)
        .def(
            "reset",
            [](microi_mpc::estimation::StateEstimator& self, const py::object& joints)
            { self.reset(toJointPosition(joints)); },
            py::arg("initial_command_rad"))
        .def(
            "push_command",
            [](microi_mpc::estimation::StateEstimator& self, const py::object& joints)
            { self.pushCommand(toJointPosition(joints)); },
            py::arg("command_rad"))
        .def(
            "push_servo_observation",
            [](microi_mpc::estimation::StateEstimator& self, const py::object& joints, uint32_t time_stamp_ms)
            { self.pushServoObservation(toJointPosition(joints), time_stamp_ms); },
            py::arg("servo_rad"), py::arg("time_stamp_ms") = 0)
        .def("command_position", [](const microi_mpc::estimation::StateEstimator& self)
             { return fromJointPosition(self.commandPosition()); })
        .def("servo_position",
             [](const microi_mpc::estimation::StateEstimator& self) { return fromJointPosition(self.servoPosition()); })
        .def("command_velocity", [](const microi_mpc::estimation::StateEstimator& self)
             { return fromJointPosition(self.commandVelocity()); })
        .def("command_acceleration", [](const microi_mpc::estimation::StateEstimator& self)
             { return fromJointPosition(self.commandAcceleration()); })
        .def(
            "set_command_state",
            [](microi_mpc::estimation::StateEstimator& self, const py::object& q, const py::object& v,
               const py::object& a)
            { self.setCommandState(toJointPosition(q), toJointPosition(v), toJointPosition(a)); },
            py::arg("position"), py::arg("velocity"), py::arg("acceleration"),
            "Overwrite the command history so the derivative getters return "
            "exactly this state. Use when a batch send played a micro "
            "trajectory the estimator never saw sample by sample.")
        .def("has_history", &microi_mpc::estimation::StateEstimator::hasHistory)
        .def("control_period", &microi_mpc::estimation::StateEstimator::controlPeriod);

    py::class_<microi_mpc::RuntimeStatus>(m, "RuntimeStatus")
        .def_readonly("reference_policy", &microi_mpc::RuntimeStatus::reference_policy)
        .def_readonly("reference_age_s", &microi_mpc::RuntimeStatus::reference_age_s)
        .def_readonly("reference_deviation_rad", &microi_mpc::RuntimeStatus::reference_deviation_rad)
        .def_readonly("max_slack", &microi_mpc::RuntimeStatus::max_slack)
        .def_readonly("reference_sequence", &microi_mpc::RuntimeStatus::reference_sequence);

    py::class_<microi_mpc::ControlStepResult>(m, "ControlStepResult")
        .def_property_readonly("nominal_position", [](const microi_mpc::ControlStepResult& self)
                               { return fromJointPosition(self.nominal_position); })
        .def_property_readonly("nominal_velocity", [](const microi_mpc::ControlStepResult& self)
                               { return fromJointPosition(self.nominal_velocity); })
        .def_property_readonly("nominal_acceleration", [](const microi_mpc::ControlStepResult& self)
                               { return fromJointPosition(self.nominal_acceleration); })
        .def_property_readonly("nominal_jerk", [](const microi_mpc::ControlStepResult& self)
                               { return fromJointPosition(self.nominal_jerk); })
        .def_readonly("target_sequence", &microi_mpc::ControlStepResult::target_sequence)
        .def_readonly("command_sequence", &microi_mpc::ControlStepResult::command_sequence)
        .def_readonly("seed_command_sequence", &microi_mpc::ControlStepResult::seed_command_sequence)
        .def_property_readonly("command_rad", [](const microi_mpc::ControlStepResult& self)
                               { return fromJointPosition(self.command_rad); })
        .def_property_readonly(
            "jerk", [](const microi_mpc::ControlStepResult& self) { return fromJointPosition(self.jerk); },
            "Constant jerk of the window the command ends; the 1 ms "
            "fill is the cubic it defines.")
        .def_readonly("solver_success", &microi_mpc::ControlStepResult::solver_success)
        .def_readonly("solve_time_ms", &microi_mpc::ControlStepResult::solve_time_ms)
        .def_readonly("geometry_iterations", &microi_mpc::ControlStepResult::geometry_iterations)
        .def_readonly("nonlinear_restorations", &microi_mpc::ControlStepResult::nonlinear_restorations)
        .def_readonly("nonlinear_recovery_active", &microi_mpc::ControlStepResult::nonlinear_recovery_active)
        .def_readonly("recovery_accepted_without_descent", &microi_mpc::ControlStepResult::recovery_accepted_without_descent)
        .def_readonly("feasibility_restorations", &microi_mpc::ControlStepResult::feasibility_restorations)
        .def_readonly("seed_tail_restorations", &microi_mpc::ControlStepResult::seed_tail_restorations)
        .def_readonly("working_set_updates", &microi_mpc::ControlStepResult::working_set_updates)
        .def_readonly("geometry_queries", &microi_mpc::ControlStepResult::geometry_queries)
        .def_readonly("geometry_converged", &microi_mpc::ControlStepResult::geometry_converged)
        .def_readonly("min_geometry_h", &microi_mpc::ControlStepResult::min_geometry_h)
        .def_readonly("max_slack", &microi_mpc::ControlStepResult::max_slack)
        .def_readonly("min_predicted_h", &microi_mpc::ControlStepResult::min_predicted_h)
        .def_readonly("min_barrier_h", &microi_mpc::ControlStepResult::min_barrier_h)
        .def_readonly("active_cbf_rows", &microi_mpc::ControlStepResult::active_cbf_rows)
        .def_readonly("active_cbf", &microi_mpc::ControlStepResult::active_cbf,
                      "True if any CBF barrier row was active during the solve.")
        .def_readonly("solver_iterations", &microi_mpc::ControlStepResult::solver_iterations)
        .def_readonly("solver_converged", &microi_mpc::ControlStepResult::solver_converged)
        .def_readonly("inset_bound_violation", &microi_mpc::ControlStepResult::inset_bound_violation)
        .def_readonly("projected_geometry_correction", &microi_mpc::ControlStepResult::projected_geometry_correction)
        .def_readonly("reused_feasible_seed", &microi_mpc::ControlStepResult::reused_feasible_seed,
                      "True when the fully revalidated initial prediction was reused instead of the rejected QP proposal.")
        .def_readonly("solver_status", &microi_mpc::ControlStepResult::solver_status,
                      "OSQP status_val: separates 'out of iterations' from "
                      "'constraint set is empty'.")
        .def_readonly("solver_primal_residual", &microi_mpc::ControlStepResult::solver_primal_residual)
        .def_readonly("max_w_tilde", &microi_mpc::ControlStepResult::max_w_tilde)
        .def_readonly("max_w0_tilde", &microi_mpc::ControlStepResult::max_w0_tilde)
        .def_readonly("n_w_outside", &microi_mpc::ControlStepResult::n_w_outside)
        .def_readonly("opposing_rows", &microi_mpc::ControlStepResult::opposing_rows,
                      "Two active barrier rows push against each other (stall signal).")
        .def_readonly("tangent_cost_norm_rad", &microi_mpc::ControlStepResult::tangent_cost_norm_rad)
        .def_readonly("reference_policy", &microi_mpc::ControlStepResult::reference_policy,
                      "Reference strategy after this step.")
        .def_readonly("nominal_error_rad", &microi_mpc::ControlStepResult::nominal_error_rad,
                      "|command - reference| at the committed endpoint [rad]; 0 in Regulate.")
        .def_readonly("reference_sequence", &microi_mpc::ControlStepResult::reference_sequence)
        .def_readonly("reference_age_s", &microi_mpc::ControlStepResult::reference_age_s)
        .def_readonly("mir_prediction_time_s", &microi_mpc::ControlStepResult::mir_prediction_time_s)
        .def_readonly("mir_diagnostics_valid", &microi_mpc::ControlStepResult::mir_diagnostics_valid)
        .def_readonly("mir_segment_duration_s", &microi_mpc::ControlStepResult::mir_segment_duration_s);

    py::class_<microi_mpc::BarrierClearance>(m, "BarrierClearance",
                                             "Barrier and true clearance from one geometry query.")
        .def_readonly("h", &microi_mpc::BarrierClearance::h, "Signed distance minus the deducted air gap [m].")
        .def_readonly("signed_distance_m", &microi_mpc::BarrierClearance::signed_distance_m,
                      "True signed geometric distance [m]; negative means penetration.")
        .def_readonly("closest_pair", &microi_mpc::BarrierClearance::closest_pair,
                      "\"moving|other\" identity of the closest pair.");

    py::enum_<microi_mpc::reference::ReferenceRejectReason>(m, "ReferenceRejectReason")
        .value("NONE", microi_mpc::reference::ReferenceRejectReason::None)
        .value("EMPTY", microi_mpc::reference::ReferenceRejectReason::Empty)
        .value("NON_POSITIVE_DT", microi_mpc::reference::ReferenceRejectReason::NonPositiveDt)
        .value("NON_FINITE_STATE", microi_mpc::reference::ReferenceRejectReason::NonFiniteState)
        .value("SEQUENCE_REGRESSION", microi_mpc::reference::ReferenceRejectReason::SequenceRegression)
        .value("SOURCE_TIME_REGRESSION", microi_mpc::reference::ReferenceRejectReason::SourceTimeRegression)
        .value("TIME_INCONSISTENT", microi_mpc::reference::ReferenceRejectReason::TimeInconsistent)
        .value("POSITION_OUTSIDE_BOX", microi_mpc::reference::ReferenceRejectReason::PositionOutsideBox)
        .value("VELOCITY_OUTSIDE_BOX", microi_mpc::reference::ReferenceRejectReason::VelocityOutsideBox)
        .value("ACCELERATION_OUTSIDE_BOX", microi_mpc::reference::ReferenceRejectReason::AccelerationOutsideBox)
        .value("JERK_OUTSIDE_BOX", microi_mpc::reference::ReferenceRejectReason::JerkOutsideBox)
        .value("DERIVATIVE_INCONSISTENT", microi_mpc::reference::ReferenceRejectReason::DerivativeInconsistent)
        .value("TRACK_DISABLED", microi_mpc::reference::ReferenceRejectReason::TrackDisabled);

    py::class_<microi_mpc::reference::NominalState>(m, "NominalState")
        .def(py::init<>())
        .def_property(
            "position",
            [](const microi_mpc::reference::NominalState& self) { return fromJointPosition(self.position); },
            [](microi_mpc::reference::NominalState& self, const py::object& value)
            { self.position = toJointPosition(value); })
        .def_property(
            "velocity",
            [](const microi_mpc::reference::NominalState& self) { return fromJointPosition(self.velocity); },
            [](microi_mpc::reference::NominalState& self, const py::object& value)
            { self.velocity = toJointPosition(value); })
        .def_property(
            "acceleration",
            [](const microi_mpc::reference::NominalState& self) { return fromJointPosition(self.acceleration); },
            [](microi_mpc::reference::NominalState& self, const py::object& value)
            { self.acceleration = toJointPosition(value); })
        .def_property(
            "jerk", [](const microi_mpc::reference::NominalState& self) { return fromJointPosition(self.jerk); },
            [](microi_mpc::reference::NominalState& self, const py::object& value)
            { self.jerk = toJointPosition(value); })
        .def_readwrite("time_s", &microi_mpc::reference::NominalState::time_s);

    py::class_<microi_mpc::reference::NominalWindow>(m, "NominalWindow")
        .def(py::init<>())
        .def_readwrite("samples", &microi_mpc::reference::NominalWindow::samples)
        .def_readwrite("dt", &microi_mpc::reference::NominalWindow::dt)
        .def_readwrite("sequence", &microi_mpc::reference::NominalWindow::sequence)
        .def_readwrite("source_time_s", &microi_mpc::reference::NominalWindow::source_time_s,
                       "Producer monotonic clock [s]; 0 lets the mailbox stamp it.")
        .def("__len__", [](const microi_mpc::reference::NominalWindow& self) { return self.size(); });

    py::class_<microi_mpc::reference::NominalReferenceDiagnostics>(m, "NominalReferenceDiagnostics")
        .def_readonly("submitted", &microi_mpc::reference::NominalReferenceDiagnostics::submitted)
        .def_readonly("accepted", &microi_mpc::reference::NominalReferenceDiagnostics::accepted)
        .def_readonly("dropped", &microi_mpc::reference::NominalReferenceDiagnostics::dropped)
        .def_readonly("applied", &microi_mpc::reference::NominalReferenceDiagnostics::applied)
        .def_readonly("rejected_by_reason", &microi_mpc::reference::NominalReferenceDiagnostics::rejected_by_reason)
        .def_readonly("last_accepted_sequence",
                      &microi_mpc::reference::NominalReferenceDiagnostics::last_accepted_sequence)
        .def_readonly("last_source_time_s", &microi_mpc::reference::NominalReferenceDiagnostics::last_source_time_s)
        .def("rejected", &microi_mpc::reference::NominalReferenceDiagnostics::rejected);

    py::class_<microi_mpc::reference::NominalSource>(m, "NominalSource",
                                                     "Producer of moving reference windows (slow thread).")
        .def(
            "plan_to_goal",
            [](microi_mpc::reference::NominalSource& self, const py::object& position, const py::object& velocity,
               const py::object& acceleration, const py::object& goal, std::uint64_t sequence)
            {
                return unwrapResult(self.planToGoal(toJointPosition(position), toJointPosition(velocity),
                                                    toJointPosition(acceleration), toJointPosition(goal), sequence));
            },
            py::arg("position"), py::arg("velocity"), py::arg("acceleration"), py::arg("goal"),
            py::arg("sequence") = 0);

    py::class_<microi_mpc::reference::MirNominalSource::Config>(m, "MirNominalSourceConfig")
        .def(py::init<>())
        .def_readwrite("dt", &microi_mpc::reference::MirNominalSource::Config::dt,
                       "Sampling period [s]; normally the control period.")
        .def_readwrite("speed_scale", &microi_mpc::reference::MirNominalSource::Config::speed_scale,
                       "MIR time dilation in (0, 1].")
        .def_readwrite("hold_seconds", &microi_mpc::reference::MirNominalSource::Config::hold_seconds,
                       "Dwell at the goal [s], so the window carries a rest tail.");

    py::class_<microi_mpc::reference::MirNominalSource, microi_mpc::reference::NominalSource>(m, "MirNominalSource")
        .def(py::init<microi_mpc::robot_model::JointLimit>(), py::arg("limit"))
        .def(py::init<microi_mpc::robot_model::JointLimit, microi_mpc::reference::MirNominalSource::Config>(),
             py::arg("limit"), py::arg("config"))
        .def(
            "plan_to_goal",
            [](microi_mpc::reference::MirNominalSource& self, const py::object& position, const py::object& velocity,
               const py::object& acceleration, const py::object& goal, std::uint64_t sequence)
            {
                return unwrapResult(self.planToGoal(toJointPosition(position), toJointPosition(velocity),
                                                    toJointPosition(acceleration), toJointPosition(goal), sequence));
            },
            py::arg("position"), py::arg("velocity"), py::arg("acceleration"), py::arg("goal"), py::arg("sequence") = 0,
            "Plan a MIR window from the command state to a goal.");

    py::class_<microi_mpc::reference::MirRealtimeSource::Config>(m, "MirRealtimeSourceConfig")
        .def(py::init<>())
        .def_readwrite("dt", &microi_mpc::reference::MirRealtimeSource::Config::dt,
                       "Sampling period [s]; normally the control period.")
        .def_readwrite("speed_scale", &microi_mpc::reference::MirRealtimeSource::Config::speed_scale,
                       "MIR time dilation in (0, 1].")
        .def_readwrite("horizon", &microi_mpc::reference::MirRealtimeSource::Config::horizon,
                       "Positive prediction steps N; returns N+1 analytic states at t=0,...,N*dt.")
        .def_readwrite("mode", &microi_mpc::reference::MirRealtimeSource::Config::mode,
                       "MIR tracking strategy. Default PREDICTIVE_OPTIMIZED.")
        .def_readwrite("look_ahead_time", &microi_mpc::reference::MirRealtimeSource::Config::look_ahead_time,
                       "Desired MIR prediction horizon [s]. Default 0.1; independent of dt.")
        .def_readwrite("adaptive_horizon", &microi_mpc::reference::MirRealtimeSource::Config::adaptive_horizon,
                       "Adapt preview to kinematic reachability. Default true; DIRECT disables it.")
        .def_readwrite("max_iterations", &microi_mpc::reference::MirRealtimeSource::Config::max_iterations,
                       "Maximum P2P candidates in Optimized mode. Default 8.");

    py::class_<microi_mpc::reference::MirRealtimeSource>(m, "MirRealtimeSource",
                                                         "MicroiRuckig signal tracking sampled over a fixed horizon.")
        .def(py::init<microi_mpc::robot_model::JointLimit>(), py::arg("limit"))
        .def(py::init<microi_mpc::robot_model::JointLimit, microi_mpc::reference::MirRealtimeSource::Config>(),
             py::arg("limit"), py::arg("config"))
        .def(
            "track_to",
            [](microi_mpc::reference::MirRealtimeSource& self, const py::object& target_position,
               const py::object& target_velocity, const py::object& target_acceleration, const py::object& position,
               const py::object& velocity, const py::object& acceleration, std::uint64_t sequence)
            {
                return unwrapResult(self.trackTo(toJointPosition(target_position), toJointPosition(target_velocity),
                                                 toJointPosition(target_acceleration), toJointPosition(position),
                                                 toJointPosition(velocity), toJointPosition(acceleration), sequence));
            },
            py::arg("target_position"), py::arg("target_velocity"), py::arg("target_acceleration"), py::arg("position"),
            py::arg("velocity"), py::arg("acceleration"), py::arg("sequence") = 0,
            "One tracking cycle: observed target (q, v, a) plus the follower's "
            "last command state, returns the next MIR window.")
        .def("reset", &microi_mpc::reference::MirRealtimeSource::reset, "Drop MIR's realtime warm-start state.")
        .def(
            "diagnostics",
            [](const microi_mpc::reference::MirRealtimeSource& self)
            {
                const auto& d = self.diagnostics();
                py::dict out;
                out["valid"] = d.valid;
                out["control_time_step_s"] = d.control_time_step_s;
                out["prediction_time_s"] = d.prediction_time_s;
                out["segment_duration_s"] = d.segment_duration_s;
                out["predicted_position"] = d.predicted_position;
                return out;
            },
            "Last MIR cycle: actual prediction time, P2P duration and predicted position; invalid after "
            "reset/failure.");

    py::class_<microi_mpc::MicroiMPC>(m, "MicroiMPC")
        .def(py::init<>())
        .def(
            "load_robot_model",
            [](microi_mpc::MicroiMPC& self, const std::string& urdf) { checkResult(self.loadRobotModel(urdf)); },
            py::arg("urdf_file"))
        .def(
            "load_dual_arm_model",
            [](microi_mpc::MicroiMPC& self, const std::string& urdf_a, const std::string& urdf_b)
            { checkResult(self.loadDualArmModel(urdf_a, urdf_b)); },
            py::arg("urdf_file_a"), py::arg("urdf_file_b"),
            "Load one unified 12-axis model: command axes 0-5 are arm A, 6-11 "
            "arm B. Pair it with load_scene(..., drive_all_arms=True).")
        .def(
            "configure",
            [](microi_mpc::MicroiMPC& self, const microi_mpc::MicroiMPCConfig& cfg)
            { checkResult(self.configure(cfg)); },
            py::arg("config"))
        .def(
            "reset", [](microi_mpc::MicroiMPC& self, const py::object& joints) { self.reset(toJointPosition(joints)); },
            py::arg("initial_command_rad"))
        .def(
            "set_goal",
            [](microi_mpc::MicroiMPC& self, const py::object& joints)
            { checkResult(self.setGoal(toJointPosition(joints))); },
            py::arg("goal_rad"),
            "Name a joint goal [rad].\n\n"
            "Raises if the goal is unusable, leaving the previous setpoint "
            "in place.")
        .def(
            "update_target",
            [](microi_mpc::MicroiMPC& self, const py::object& q, const py::object& v, const py::object& a,
               std::uint64_t sequence, double observation_time_s)
            {
                microi_mpc::reference::TargetUpdate target;
                target.position = toJointPosition(q);
                if (!v.is_none()) target.velocity = toJointPosition(v);
                if (!a.is_none()) target.acceleration = toJointPosition(a);
                target.sequence = sequence;
                target.observation_time_s = observation_time_s;
                checkResult(self.updateTarget(target));
            },
            py::arg("position"), py::arg("velocity") = py::none(), py::arg("acceleration") = py::none(),
            py::arg("sequence") = 0, py::arg("observation_time_s") = 0.0,
            "Publish the latest joint target. Reference generation is owned by C++.")
        .def(
            "submit_track_reference",
            [](microi_mpc::MicroiMPC& self, microi_mpc::reference::NominalWindow window)
            { return static_cast<int>(self.submitTrackReference(std::move(window))); },
            py::arg("window"),
            "Slow thread: offer one moving reference window (TrackConfig). "
            "Returns the ReferenceRejectReason as an int (0 = accepted); the "
            "newest window wins, older pending windows are dropped and counted.")
        .def("track_reference_diagnostics", &microi_mpc::MicroiMPC::trackReferenceDiagnostics,
             "Mailbox counters for the moving reference.")
        .def("reference_policy", &microi_mpc::MicroiMPC::referencePolicy,
             "Reference strategy currently being executed.")
        .def("runtime_status", &microi_mpc::MicroiMPC::runtimeStatus,
             "Combined status: reference policy plus the last committed window's diagnostics.")
        .def(
            "load_scene",
            [](microi_mpc::MicroiMPC& self, const std::string& scene_dir, const std::vector<std::string>& exclude,
               bool load_flange_tools, const std::vector<std::string>& dynamic_device_ids,
               std::size_t controlled_arm_index, bool drive_all_arms)
            {
                const auto options = makeSceneLoaderOptions(exclude, load_flange_tools, dynamic_device_ids,
                                                            controlled_arm_index, drive_all_arms);
                checkResult(self.loadScene(scene_dir, options));
                return *self.scene();
            },
            py::arg("scene_dir"), py::arg("exclude") = std::vector<std::string>{}, py::arg("load_flange_tools") = true,
            py::arg("dynamic_device_ids") = std::vector<std::string>{}, py::arg("controlled_arm_index") = 0,
            py::arg("drive_all_arms") = false,
            "Load a CNC scene for tracking-layer CBF. Returns SceneInfo "
            "(paths, cell / arm / device ids). Required when CbfConfig.enabled "
            "is true. dynamic_device_ids marks devices whose world pose moves "
            "at runtime (pose mailbox). For a multi-arm scene, "
            "controlled_arm_index selects the arm this instance drives; the "
            "other arms stay in the environment as collision geometry (refresh "
            "them with set_external_robot_joints(..., velocity_rad_s)). drive_all_arms keeps every "
            "arm active and drives them from one 12-axis command vector.")
        .def(
            "submit_dynamic_obstacle_frame",
            [](microi_mpc::MicroiMPC& self, const std::uint64_t sequence, const py::list& poses)
            {
                microi_mpc::collision::DynamicObstacleFrame frame;
                frame.sequence = sequence;
                frame.source_time = std::chrono::steady_clock::now();
                frame.size = static_cast<std::size_t>(poses.size());
                if (frame.size > microi_mpc::collision::kMaxDynamicObstacles)
                {
                    return static_cast<int>(microi_mpc::collision::DynamicFrameRejectReason::SizeExceedsLimit);
                }
                for (std::size_t i = 0; i < frame.size; ++i)
                {
                    const auto item = poses[static_cast<py::ssize_t>(i)].cast<py::tuple>();
                    if (item.size() != 4)
                        throw py::value_error("pose entry must be (id, transform, world_v, world_omega)");
                    frame.poses[i].device_id = item[0].cast<std::string>();
                    frame.poses[i].tf_world_obstacle = toMatrix4d(item[1].cast<std::vector<std::vector<double>>>());
                    const auto v = item[2].cast<std::array<double, 3>>();
                    const auto w = item[3].cast<std::array<double, 3>>();
                    for (size_t axis = 0; axis < 3; ++axis)
                    {
                        frame.poses[i].linear_velocity_world[axis] = v[axis];
                        frame.poses[i].angular_velocity_world[axis] = w[axis];
                    }
                    frame.poses[i].has_twist = true;
                }
                return static_cast<int>(self.submitDynamicObstacleFrame(frame));
            },
            py::arg("sequence"), py::arg("poses"),
            "Offer one dynamic-obstacle frame: sequence number and a list of "
            "(device_id, 4x4 world pose) tuples covering every registered "
            "dynamic device exactly once. Returns the rejection reason (0 = "
            "accepted).")
        .def(
            "add_dynamic_box",
            [](microi_mpc::MicroiMPC& self, const std::string& id, const std::vector<double>& side,
               const std::vector<double>& position)
            {
                if (side.size() != 3 || position.size() != 3)
                {
                    throw py::value_error("side and position must be 3-vectors");
                }
                mora::SE3 tf = mora::SE3::Identity();
                tf(0, 3) = position[0];
                tf(1, 3) = position[1];
                tf(2, 3) = position[2];
                checkResult(self.addDynamicBox(id, Eigen::Vector3d(side[0], side[1], side[2]), tf));
            },
            py::arg("id"), py::arg("side"), py::arg("position"),
            "Register a synthetic dynamic box: id, full side lengths "
            "[m] and initial world position [m]. Moves with "
            "submit_dynamic_obstacle_frame like any dynamic device.")
        .def(
            "add_dynamic_sphere",
            [](microi_mpc::MicroiMPC& self, const std::string& id, double radius, const std::vector<double>& position)
            {
                if (position.size() != 3)
                {
                    throw py::value_error("position must be a 3-vector");
                }
                mora::SE3 tf = mora::SE3::Identity();
                tf(0, 3) = position[0];
                tf(1, 3) = position[1];
                tf(2, 3) = position[2];
                checkResult(self.addDynamicSphere(id, radius, tf));
            },
            py::arg("id"), py::arg("radius"), py::arg("position"),
            "Register a synthetic dynamic sphere: id, radius [m] and "
            "initial world position [m].")
        .def(
            "dynamic_obstacle_diagnostics",
            [](const microi_mpc::MicroiMPC& self)
            {
                const auto d = self.dynamicObstacleDiagnostics();
                py::dict out;
                out["submitted"] = d.submitted;
                out["accepted"] = d.accepted;
                out["dropped"] = d.dropped;
                out["applied"] = d.applied;
                out["rejected"] = d.rejected();
                out["last_applied_sequence"] = d.last_applied_sequence;
                out["last_frame_age_s"] = d.last_frame_age_s;
                return out;
            },
            "Mailbox counters: submitted / accepted / dropped / applied, "
            "rejects per reason, last applied sequence and frame age.")
        .def("has_scene", &microi_mpc::MicroiMPC::hasScene)
        .def(
            "scene",
            [](const microi_mpc::MicroiMPC& self) -> py::object
            {
                const auto* scene = self.scene();
                if (scene == nullptr)
                {
                    return py::none();
                }
                return py::cast(*scene);
            },
            "Loaded SceneInfo, or None.")
        .def("scene_dir", &microi_mpc::MicroiMPC::sceneDir, "Last load_scene() directory, or empty.")
        .def(
            "push_servo_observation",
            [](microi_mpc::MicroiMPC& self, const py::object& joints, uint32_t time_stamp_ms)
            { self.pushServoObservation(toJointPosition(joints), time_stamp_ms); },
            py::arg("servo_rad"), py::arg("time_stamp_ms") = 0)
        .def(
            "compute_step", [](microi_mpc::MicroiMPC& self) { return unwrapResult(self.computeStep()); },
            py::call_guard<py::gil_scoped_release>())
        .def("prepare_step", [](microi_mpc::MicroiMPC& self, double wall_budget_s)
             { return unwrapResult(self.prepareStepWithBudget(wall_budget_s)); },
             py::arg("wall_budget_s") = 0.0, py::call_guard<py::gil_scoped_release>(),
             "Prepare and validate without committing. Optional prediction deadline in seconds.")
        .def("capture_first_rejected_qp", &microi_mpc::MicroiMPC::captureFirstRejectedQp, py::arg("enabled"),
             "Offline diagnostics: keep the first QP candidate rejected by acceptance.")
        .def(
            "has_rejected_qp", [](const microi_mpc::MicroiMPC& self) { return self.firstRejectedQp() != nullptr; },
            "True when a rejected QP snapshot is held.")
        .def(
            "replay_rejected_qp",
            [](const microi_mpc::MicroiMPC& self, const std::string& backend, int max_iterations, double tolerance)
            {
                const auto b = backend == "clarabel" ? microi_mpc::mpc::QpBackend::kClarabel
                               : backend == "piqp"   ? microi_mpc::mpc::QpBackend::kPiqp
                               : backend == "hpipm"  ? microi_mpc::mpc::QpBackend::kHpipm
                                                     : microi_mpc::mpc::QpBackend::kOsqp;
                const auto m = self.replayRejectedQp(b, max_iterations, tolerance);
                py::dict out;
                out["ran"] = m.ran;
                out["status"] = m.status;
                out["iterations"] = m.iterations;
                out["solve_time_ms"] = m.solve_time_ms;
                out["kinematic_violation"] = m.kinematic_violation;
                out["kinematic_quantity"] = std::string(m.kinematic_quantity);
                out["kinematic_row"] = m.kinematic_row;
                out["barrier_violation"] = m.barrier_violation;
                out["max_slack"] = m.max_slack;
                return out;
            },
            py::arg("backend") = "osqp", py::arg("max_iterations") = 0, py::arg("tolerance") = 0.0,
            "Cold re-solve of the captured rejected QP with osqp, clarabel or piqp; "
            "max_iterations=0 uses the snapshot cap, tolerance<=0 its eps_abs.")
        .def(
            "barrier_at",
            [](microi_mpc::MicroiMPC& self, const py::object& q)
            {
                const auto joints = toJointPosition(q);
                microi_mpc::Result<double> h;
                {
                    py::gil_scoped_release release;
                    h = self.barrierAt(joints);
                }
                return unwrapResult(h);
            },
            py::arg("command_rad"),
            "Smallest raw barrier (distance minus air gap) at a command "
            "position [m]; inf when the CBF is off. The QP only constrains "
            "the coarse guide target, so use this to check the samples that go on "
            "the wire under it.")
        .def(
            "clearance_at",
            [](microi_mpc::MicroiMPC& self, const py::object& q)
            {
                const auto joints = toJointPosition(q);
                microi_mpc::Result<microi_mpc::BarrierClearance> clearance;
                {
                    py::gil_scoped_release release;
                    clearance = self.barrierClearanceAt(joints);
                }
                return unwrapResult(clearance).signed_distance_m;
            },
            py::arg("command_rad"),
            "Smallest true signed geometric distance [m]. Negative means "
            "actual penetration; unlike barrier_at(), this does not deduct "
            "the configured environment/self safety gap.")
        .def(
            "barrier_clearance_at",
            [](microi_mpc::MicroiMPC& self, const py::object& q)
            {
                const auto joints = toJointPosition(q);
                microi_mpc::Result<microi_mpc::BarrierClearance> clearance;
                {
                    py::gil_scoped_release release;
                    clearance = self.barrierClearanceAt(joints);
                }
                return unwrapResult(clearance);
            },
            py::arg("command_rad"),
            "Barrier and true signed clearance plus the closest pair identity "
            "from one geometry query.")
        .def(
            "set_external_robot_joints",
            [](microi_mpc::MicroiMPC& self, std::size_t arm_index, const py::object& q, const py::object& v)
            {
                const auto joints = toJointPosition(q);
                const auto velocity = v.is_none() ? microi_mpc::JointPosition{} : toJointPosition(v);
                {
                    py::gil_scoped_release release;
                    checkResult(self.setExternalRobotJoints(arm_index, joints, velocity));
                }
            },
            py::arg("arm_index"), py::arg("command_rad"), py::arg("velocity_rad_s"),
            "Move a non-controlled arm of a multi-robot scene to a command "
            "position [rad] (arm_index indexes load_scene()'s robot_arm "
            "entries). Call once per window from the other arm's command state "
            "before compute_step() so the CBF sees its real pose.")
        .def("is_configured", &microi_mpc::MicroiMPC::isConfigured)
        .def("cbf_enabled", &microi_mpc::MicroiMPC::cbfEnabled)
        .def(
            "set_joint_limit",
            [](microi_mpc::MicroiMPC& self, const microi_mpc::robot_model::JointLimit& limit)
            { self.model().setJointLimit(limit); },
            py::arg("limit"),
            "Override command-space limits. Call before configure() so the QP "
            "and limiter pick up the new box.")
        .def(
            "joint_limit", [](microi_mpc::MicroiMPC& self) { return self.model().jointLimit(); },
            "Current command-space limits.")
        .def(
            "reference_rad",
            [](microi_mpc::MicroiMPC& self)
            {
                const auto& buf = self.reference();
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(buf.size());
                for (size_t i = 0; i < buf.size(); ++i)
                {
                    microi_mpc::JointPosition q{};
                    if (buf.get(i, q))
                    {
                        out.push_back(q);
                    }
                }
                return toNumpy(out, self.model().jointLimit().dof);
            },
            "Current reference trajectory [rad], shape (N, dof).")
        .def("has_goal", &microi_mpc::MicroiMPC::hasGoal)
        .def("goal", [](const microi_mpc::MicroiMPC& self) { return fromJointPosition(self.goal()); })
        .def("command_position",
             [](microi_mpc::MicroiMPC& self) { return fromJointPosition(self.estimator().commandPosition()); })
        .def(
            "command_velocity",
            [](microi_mpc::MicroiMPC& self) { return fromJointPosition(self.estimator().commandVelocity()); },
            "Command velocity [rad/s]. After a batch send this is the state "
            "of the last sample that actually went on the wire.")
        .def(
            "command_acceleration",
            [](microi_mpc::MicroiMPC& self) { return fromJointPosition(self.estimator().commandAcceleration()); },
            "Command acceleration [rad/s^2]; see command_velocity().")
        .def("servo_position",
             [](microi_mpc::MicroiMPC& self) { return fromJointPosition(self.estimator().servoPosition()); });

    // --- Offline CBF experiments -------------------------------------------
    //
    // Enough of the tracking layer to drive the closed loop from Python, which
    // is what example/python/direct_p2p_cbf.py does. The loop itself is still
    // one C++ call per stage; nothing here is meant for the RT thread.

    py::class_<microi_mpc::reference::ReferenceBuffer>(m, "ReferenceBuffer")
        .def(py::init<>())
        .def(
            "set_reference",
            [](microi_mpc::reference::ReferenceBuffer& self, const py::object& ref)
            { self.setReference(toReferenceTrajectory(ref)); },
            py::arg("reference_rad"),
            "Set the reference trajectory in radians.\n\n"
            "Accepts list[list[float]] or a numpy array of shape (N, >=6).")
        .def("__len__", &microi_mpc::reference::ReferenceBuffer::size)
        .def("empty", &microi_mpc::reference::ReferenceBuffer::empty);

    py::class_<microi_mpc::safety::SafetyLimiter>(m, "SafetyLimiter")
        .def(py::init<microi_mpc::robot_model::JointLimit, double>(), py::arg("limit"),
             py::arg("control_period_seconds") = microi_mpc::constants::kDefaultControlPeriodSeconds)
        .def(
            "clamp_command",
            [](const microi_mpc::safety::SafetyLimiter& self, const microi_mpc::estimation::StateEstimator& estimator,
               const py::object& desired)
            { return fromJointPosition(self.clampCommand(estimator, toJointPosition(desired))); },
            py::arg("estimator"), py::arg("desired_rad"),
            "Project a candidate command onto the position / velocity / "
            "acceleration / jerk limits. This is the final authority on the "
            "command, and it is what actually polices jerk -- the MPC's own "
            "limit rows are only satisfied to the solver tolerance.");

    py::class_<microi_mpc::cbf::CbfRow>(m, "CbfRow")
        .def(py::init<>())
        .def_readwrite("external_h_dot_m_s", &microi_mpc::cbf::CbfRow::external_h_dot_m_s)
        .def_readwrite("h", &microi_mpc::cbf::CbfRow::h,
                       "Barrier value [m]. From CollisionQuery this is "
                       "distance minus the pair air gap; after "
                       "CbfConstraintBuilder it is the brake-aware margin.")
        .def_readwrite("is_self_collision", &microi_mpc::cbf::CbfRow::is_self_collision)
        .def_property(
            "grad",
            [](const microi_mpc::cbf::CbfRow& self)
            {
                py::list out;
                for (size_t i = 0; i < microi_mpc::constants::kMaxAxes; ++i)
                {
                    out.append(self.grad[i]);
                }
                return out;
            },
            [](microi_mpc::cbf::CbfRow& self, const py::object& value)
            {
                const auto seq = py::reinterpret_borrow<py::sequence>(value);
                const size_t n = std::min(static_cast<size_t>(seq.size()), microi_mpc::constants::kMaxAxes);
                for (size_t i = 0; i < n; ++i)
                {
                    self.grad[i] = py::cast<double>(seq[static_cast<py::ssize_t>(i)]);
                }
            },
            "d h / d q [m/rad].")
        .def_readwrite("link_index", &microi_mpc::cbf::CbfRow::link_index)
        .def_readwrite("active", &microi_mpc::cbf::CbfRow::active)
        .def("__repr__",
             [](const microi_mpc::cbf::CbfRow& self)
             {
                 return "<CbfRow h=" + std::to_string(self.h) + " link=" + std::to_string(self.link_index) +
                        (self.active ? " active>" : " parked>");
             });

    py::class_<microi_mpc::cbf::CbfConstraintBuilder>(m, "CbfConstraintBuilder")
        .def(py::init<>())
        .def(py::init<microi_mpc::cbf::CbfConfig, microi_mpc::robot_model::JointLimit>(), py::arg("config"),
             py::arg("limit"))
        .def(
            "finalize",
            [](const microi_mpc::cbf::CbfConstraintBuilder& self,
               const microi_mpc::estimation::StateEstimator& estimator, std::vector<microi_mpc::cbf::CbfRow> rows)
            {
                const int kept = unwrapResult(self.finalize(estimator, rows));
                rows.resize(static_cast<size_t>(kept));
                return rows;
            },
            py::arg("estimator"), py::arg("rows"),
            "Charge the braking distance against h, drop rows the joints "
            "cannot steer, and keep the closest max_rows. Returns the kept "
            "rows; feed exactly these to MPCSolver.compute().");

    py::class_<microi_mpc::mpc::MpcOutput>(m, "MpcOutput")
        .def_readonly("inset_bound_violation", &microi_mpc::mpc::MpcOutput::inset_bound_violation)
        .def_readonly("projected_geometry_correction", &microi_mpc::mpc::MpcOutput::projected_geometry_correction)
        .def_readonly("nonlinear_restorations", &microi_mpc::mpc::MpcOutput::nonlinear_restorations)
        .def_readonly("nonlinear_recovery_active", &microi_mpc::mpc::MpcOutput::nonlinear_recovery_active)
        .def_readonly("recovery_accepted_without_descent", &microi_mpc::mpc::MpcOutput::recovery_accepted_without_descent)
        .def_property_readonly(
            "next_command", [](const microi_mpc::mpc::MpcOutput& self) { return fromJointPosition(self.next_command); })
        .def_property_readonly("next_jerk",
                               [](const microi_mpc::mpc::MpcOutput& self) { return fromJointPosition(self.next_jerk); })
        .def_readonly("solver_success", &microi_mpc::mpc::MpcOutput::solver_success)
        .def_readonly("solve_time_ms", &microi_mpc::mpc::MpcOutput::solve_time_ms)
        .def_readonly("max_box_violation", &microi_mpc::mpc::MpcOutput::max_box_violation,
                      "Native rollout's normalized violation of inset knot/input boxes; legacy backends report zero.")
        .def_readonly("max_slack", &microi_mpc::mpc::MpcOutput::max_slack,
                      "Largest CBF slack [m]. Anything above zero means a "
                      "barrier had to be violated to stay inside the kinematic "
                      "limits: log it, and consider slowing down.")
        .def_readonly("min_predicted_h", &microi_mpc::mpc::MpcOutput::min_predicted_h)
        .def_readonly("active_cbf_rows", &microi_mpc::mpc::MpcOutput::active_cbf_rows)
        .def_readonly("solver_iterations", &microi_mpc::mpc::MpcOutput::solver_iterations)
        .def_readonly("solver_converged", &microi_mpc::mpc::MpcOutput::solver_converged,
                      "False when the iteration cap was hit. Such a solve "
                      "satisfies the CBF rows only approximately, so treat a "
                      "rising count as an alarm rather than as noise.")
        .def_readonly("solver_status", &microi_mpc::mpc::MpcOutput::solver_status)
        .def_readonly("solver_primal_residual", &microi_mpc::mpc::MpcOutput::solver_primal_residual)
        .def_readonly("max_w_tilde", &microi_mpc::mpc::MpcOutput::max_w_tilde)
        .def_readonly("max_w0_tilde", &microi_mpc::mpc::MpcOutput::max_w0_tilde)
        .def_readonly("n_w_outside", &microi_mpc::mpc::MpcOutput::n_w_outside);

    py::class_<microi_mpc::mpc::MPCSolver>(m, "MPCSolver")
        .def(py::init<microi_mpc::mpc::MpcConfig, microi_mpc::robot_model::JointLimit, microi_mpc::cbf::CbfConfig>(),
             py::arg("config"), py::arg("limit"), py::arg("cbf") = microi_mpc::cbf::CbfConfig{},
             "CBF rows are reserved here, at CbfConfig::max_rows, because the "
             "QP sparsity cannot change afterwards.")
        .def(
            "compute",
            [](microi_mpc::mpc::MPCSolver& self, const microi_mpc::estimation::StateEstimator& estimator,
               const microi_mpc::reference::ReferenceBuffer& reference, size_t reference_start_index,
               const std::vector<microi_mpc::cbf::CbfRow>& rows)
            { return unwrapResult(self.compute(estimator, reference, reference_start_index, rows)); },
            py::arg("estimator"), py::arg("reference"), py::arg("reference_start_index"),
            py::arg("cbf_rows") = std::vector<microi_mpc::cbf::CbfRow>{}, py::call_guard<py::gil_scoped_release>(),
            "Rows must already have been through CbfConstraintBuilder.finalize().")
        .def("constrained_steps", &microi_mpc::mpc::MPCSolver::constrainedSteps);

    py::class_<microi_mpc::collision::SceneDevice>(m, "SceneDevice")
        .def_readonly("id", &microi_mpc::collision::SceneDevice::id)
        .def_readonly("category", &microi_mpc::collision::SceneDevice::category)
        .def_readonly("role", &microi_mpc::collision::SceneDevice::role);

    py::class_<microi_mpc::collision::SceneManifest>(m, "SceneManifest",
                                                     "config.json view: paths and device ids, no meshes.")
        .def_readonly("scene_dir", &microi_mpc::collision::SceneManifest::scene_dir)
        .def_readonly("config_path", &microi_mpc::collision::SceneManifest::config_path)
        .def_readonly("cell_id", &microi_mpc::collision::SceneManifest::cell_id)
        .def_readonly("arm_device_id", &microi_mpc::collision::SceneManifest::arm_device_id)
        .def_readonly("arm_device_ids", &microi_mpc::collision::SceneManifest::arm_device_ids)
        .def_readonly("arm_urdf", &microi_mpc::collision::SceneManifest::arm_urdf)
        .def_readonly("devices", &microi_mpc::collision::SceneManifest::devices);

    py::class_<microi_mpc::collision::Scene>(m, "SceneInfo",
                                             "Summary of a loaded scene. The MORA objects behind "
                                             "it stay owned by the CollisionQuery.")
        .def_readonly("scene_dir", &microi_mpc::collision::Scene::scene_dir)
        .def_readonly("config_path", &microi_mpc::collision::Scene::config_path)
        .def_readonly("cell_id", &microi_mpc::collision::Scene::cell_id)
        .def_readonly("arm_device_id", &microi_mpc::collision::Scene::arm_device_id)
        .def_readonly("arm_device_ids", &microi_mpc::collision::Scene::arm_device_ids)
        .def_readonly("controlled_arm_index", &microi_mpc::collision::Scene::controlled_arm_index)
        .def_readonly("static_device_ids", &microi_mpc::collision::Scene::static_device_ids)
        .def_readonly("flange_tool_ids", &microi_mpc::collision::Scene::flange_tool_ids)
        .def_readonly("num_static_pieces", &microi_mpc::collision::Scene::num_static_pieces)
        .def_readonly("num_static_devices", &microi_mpc::collision::Scene::num_static_devices)
        .def_readonly("excluded_pieces", &microi_mpc::collision::Scene::excluded_pieces)
        .def_property_readonly("num_flange_tools",
                               [](const microi_mpc::collision::Scene& self) { return self.flange_tools.size(); });

    m.def(
        "inspect_scene",
        [](const std::string& scene_dir)
        { return unwrapResult(microi_mpc::collision::SceneLoader::inspect(scene_dir)); },
        py::arg("scene_dir"),
        "Read <scene_dir>/config.json: cell id, arm id, device roles. "
        "Does not load meshes.");
    m.def("scene_dir_for_cell", &microi_mpc::collision::SceneLoader::sceneDirForCell, py::arg("assets_root"),
          py::arg("cell_id") = microi_mpc::constants::kDefaultC12aCellId,
          "Join assets_root / cell_id (default C12A cell).");
    py::class_<microi_mpc::collision::SceneSiteConfig>(m, "SceneSiteConfig",
                                                       "Site scene paths. The repo's own assets/ is the "
                                                       "default; edit config/scene.local.json to override.")
        .def_readonly("path", &microi_mpc::collision::SceneSiteConfig::path)
        .def_readonly("assets_root", &microi_mpc::collision::SceneSiteConfig::assets_root)
        .def_readonly("cell_id", &microi_mpc::collision::SceneSiteConfig::cell_id)
        .def_readonly("excluded_devices", &microi_mpc::collision::SceneSiteConfig::excluded_devices);

    m.def("load_site_config", &microi_mpc::collision::SceneLoader::loadSiteConfig,
          "Read the nearest config/scene.json walking up from the current "
          "directory, overlaid by config/scene.local.json.");
    m.def("default_excluded_devices", &microi_mpc::collision::SceneLoader::defaultExcludedDevices,
          "Exclude list from the site file. Empty by default: the C12A mount "
          "loads with its URDF-declared pieces, like planning does.");
    m.def(
        "resolve_scene_dir",
        [](const std::string& scene_dir, const std::string& assets_root, const std::string& cell_id)
        { return microi_mpc::collision::SceneLoader::resolveSceneDir(scene_dir, assets_root, cell_id); },
        py::arg("scene_dir") = "", py::arg("assets_root") = "", py::arg("cell_id") = "",
        "Resolve a cell directory. scene_dir wins, else assets_root/cell_id. "
        "Empty if nothing was set.");

    py::class_<microi_mpc::collision::CollisionQuery>(m, "CollisionQuery")
        .def(py::init<>())
        .def(
            "load_scene",
            [](microi_mpc::collision::CollisionQuery& self, const std::string& scene_dir,
               const microi_mpc::collision::CollisionQuery::Config& config, const std::vector<std::string>& exclude,
               bool load_flange_tools, unsigned robot_instance_id)
            {
                const auto options = makeSceneLoaderOptions(exclude, load_flange_tools);
                auto scene =
                    unwrapResult(microi_mpc::collision::SceneLoader::load(scene_dir, robot_instance_id, options));
                // Copy the counts out before the scene is handed over.
                microi_mpc::collision::Scene summary;
                summary.scene_dir = scene.scene_dir;
                summary.config_path = scene.config_path;
                summary.cell_id = scene.cell_id;
                summary.arm_device_id = scene.arm_device_id;
                summary.arm_device_ids = scene.arm_device_ids;
                summary.controlled_arm_index = scene.controlled_arm_index;
                summary.static_device_ids = scene.static_device_ids;
                summary.flange_tool_ids = scene.flange_tool_ids;
                summary.num_static_pieces = scene.num_static_pieces;
                summary.num_static_devices = scene.num_static_devices;
                summary.excluded_pieces = scene.excluded_pieces;
                summary.flange_tools = scene.flange_tools;
                checkResult(self.initialize(std::move(scene), config));
                return summary;
            },
            py::arg("scene_dir"), py::arg("config") = microi_mpc::collision::CollisionQuery::Config{},
            py::arg("exclude") = std::vector<std::string>{}, py::arg("load_flange_tools") = true,
            py::arg("robot_instance_id") = 0u,
            "Parse <scene_dir>/config.json and initialize the query in one "
            "call. An entry in `exclude` names a piece or a whole device; "
            "loading fails if it matches nothing, so a typo cannot silently "
            "keep an obstacle.")
        .def(
            "query_cbf_rows",
            [](microi_mpc::collision::CollisionQuery& self, const py::object& q)
            {
                const auto joints = toJointPosition(q);
                std::vector<microi_mpc::cbf::CbfRow> rows;
                {
                    py::gil_scoped_release release;
                    unwrapResult(self.queryCbfRows(joints, rows));
                }
                return rows;
            },
            py::arg("q_model_rad"),
            "Distances and joint-space gradients at q. Not RT-safe: MORA "
            "allocates.")
        .def(
            "set_joint_position",
            [](microi_mpc::collision::CollisionQuery& self, const py::object& q)
            { checkResult(self.setJointPosition(toJointPosition(q))); },
            py::arg("q_model_rad"), "Move the robot without querying distances.")
        .def("reset_hysteresis", &microi_mpc::collision::CollisionQuery::resetHysteresis,
             "Drop the witness stickiness. Call this when jumping to an "
             "unrelated pose, e.g. between runs.")
        .def("initialized", &microi_mpc::collision::CollisionQuery::initialized)
        .def_property_readonly("config", &microi_mpc::collision::CollisionQuery::config)
        .def_property_readonly("scene", &microi_mpc::collision::CollisionQuery::scene,
                               "SceneInfo for the loaded cell.");

    py::class_<microi_mpc::planner::WorkspacePlannerConfig>(m, "WorkspacePlannerConfig")
        .def(py::init<>())
        .def_readwrite("dt", &microi_mpc::planner::WorkspacePlannerConfig::dt)
        .def_readwrite("min_clearance_m", &microi_mpc::planner::WorkspacePlannerConfig::min_clearance_m)
        .def_readwrite("pose_clearance_m", &microi_mpc::planner::WorkspacePlannerConfig::pose_clearance_m)
        .def_readwrite("activation_distance_m", &microi_mpc::planner::WorkspacePlannerConfig::activation_distance_m)
        .def_readwrite("speed_scale_min", &microi_mpc::planner::WorkspacePlannerConfig::speed_scale_min)
        .def_readwrite("speed_scale_max", &microi_mpc::planner::WorkspacePlannerConfig::speed_scale_max)
        .def_readwrite("speed_clearance_ref_m", &microi_mpc::planner::WorkspacePlannerConfig::speed_clearance_ref_m)
        .def_readwrite("hold_seconds", &microi_mpc::planner::WorkspacePlannerConfig::hold_seconds)
        .def_readwrite("sample_stride", &microi_mpc::planner::WorkspacePlannerConfig::sample_stride);

    py::class_<microi_mpc::planner::WorkspacePlan>(m, "WorkspacePlan")
        .def_property_readonly("reference_rad", [](const microi_mpc::planner::WorkspacePlan& self)
                               { return toNumpy(self.reference_rad, self.dof); })
        .def_property_readonly("waypoints_rad", [](const microi_mpc::planner::WorkspacePlan& self)
                               { return toNumpy(self.waypoints_rad, self.dof); })
        .def_readonly("min_clearance_m", &microi_mpc::planner::WorkspacePlan::min_clearance_m)
        .def_readonly("speed_scale", &microi_mpc::planner::WorkspacePlan::speed_scale)
        .def_readonly("candidate_index", &microi_mpc::planner::WorkspacePlan::candidate_index);

    py::class_<microi_mpc::planner::WorkspacePlanner>(m, "WorkspacePlanner")
        .def(py::init<>())
        .def(
            "configure",
            [](microi_mpc::planner::WorkspacePlanner& self, const microi_mpc::planner::WorkspacePlannerConfig& cfg)
            { checkResult(self.configure(cfg)); },
            py::arg("config"))
        .def(
            "load_scene",
            [](microi_mpc::planner::WorkspacePlanner& self, const std::string& scene_dir,
               const std::vector<std::string>& exclude, bool load_flange_tools)
            { checkResult(self.loadScene(scene_dir, makeSceneLoaderOptions(exclude, load_flange_tools))); },
            py::arg("scene_dir"), py::arg("exclude") = std::vector<std::string>{}, py::arg("load_flange_tools") = true,
            "Load a cell. Exclude stays empty unless geometry is structurally "
            "in contact with the arm.")
        .def("has_scene", &microi_mpc::planner::WorkspacePlanner::hasScene)
        .def(
            "set_goal",
            [](microi_mpc::planner::WorkspacePlanner& self, const py::object& joints)
            { checkResult(self.setGoal(toJointPosition(joints))); },
            py::arg("goal_rad"))
        .def("has_goal", &microi_mpc::planner::WorkspacePlanner::hasGoal)
        .def("goal",
             [](microi_mpc::planner::WorkspacePlanner& self)
             {
                 const auto& q = self.goal();
                 const auto dof = self.model().jointLimit().dof;
                 return std::vector<double>(q.begin(), q.begin() + static_cast<std::ptrdiff_t>(dof));
             })
        .def(
            "clearance",
            [](microi_mpc::planner::WorkspacePlanner& self, const py::object& joints)
            { return unwrapResult(self.clearance(toJointPosition(joints))); },
            py::arg("q_rad"), "Signed distance at q [m].")
        .def(
            "plan",
            [](microi_mpc::planner::WorkspacePlanner& self, const py::object& joints)
            { return unwrapResult(self.plan(toJointPosition(joints))); },
            py::arg("start_rad"),
            "Plan from a collision-free start to the named goal. Raises if no "
            "seed stays non-penetrating.");

    py::enum_<microi_mpc::planner::RrtSimplifyLevel>(m, "RrtSimplifyLevel")
        .value("None", microi_mpc::planner::RrtSimplifyLevel::kNone)
        .value("Normal", microi_mpc::planner::RrtSimplifyLevel::kNormal)
        .value("Strong", microi_mpc::planner::RrtSimplifyLevel::kStrong)
        .value("Super", microi_mpc::planner::RrtSimplifyLevel::kSuper);

    py::enum_<microi_mpc::planner::RrtSeedMode>(m, "RrtSeedMode")
        .value("New", microi_mpc::planner::RrtSeedMode::kNew)
        .value("Fixed", microi_mpc::planner::RrtSeedMode::kFixed);

    py::enum_<microi_mpc::planner::RrtCheckOrder>(m, "RrtCheckOrder")
        .value("Head", microi_mpc::planner::RrtCheckOrder::kHead)
        .value("Middle", microi_mpc::planner::RrtCheckOrder::kMiddle)
        .value("Tail", microi_mpc::planner::RrtCheckOrder::kTail)
        .value("HeadAsymptotic", microi_mpc::planner::RrtCheckOrder::kHeadAsymptotic)
        .value("TailAsymptotic", microi_mpc::planner::RrtCheckOrder::kTailAsymptotic);

    py::enum_<microi_mpc::planner::RrtMoveType>(m, "RrtMoveType")
        .value("LinearJoint", microi_mpc::planner::RrtMoveType::kLinearJoint)
        .value("RuckigJoint", microi_mpc::planner::RrtMoveType::kRuckigJoint)
        .value("LinearCartesian", microi_mpc::planner::RrtMoveType::kLinearCartesian);

    py::enum_<microi_mpc::planner::RrtLoggerLevel>(m, "RrtLoggerLevel")
        .value("Brief", microi_mpc::planner::RrtLoggerLevel::kBrief)
        .value("Verbose", microi_mpc::planner::RrtLoggerLevel::kVerbose);

    py::class_<microi_mpc::planner::RrtPlannerConfig>(m, "RrtPlannerConfig")
        .def(py::init<>())
        .def_readwrite("expand_step_size_rad", &microi_mpc::planner::RrtPlannerConfig::expand_step_size_rad)
        .def_readwrite("goal_threshold_rad", &microi_mpc::planner::RrtPlannerConfig::goal_threshold_rad)
        .def_readwrite("goal_bias", &microi_mpc::planner::RrtPlannerConfig::goal_bias)
        .def_readwrite("max_time_s", &microi_mpc::planner::RrtPlannerConfig::max_time_s)
        .def_readwrite("max_iteration", &microi_mpc::planner::RrtPlannerConfig::max_iteration)
        .def_readwrite("safe_distance_m", &microi_mpc::planner::RrtPlannerConfig::safe_distance_m)
        .def_readwrite("pose_clearance_m", &microi_mpc::planner::RrtPlannerConfig::pose_clearance_m)
        .def_readwrite("discrete_check_resolution_rad",
                       &microi_mpc::planner::RrtPlannerConfig::discrete_check_resolution_rad)
        .def_readwrite("discrete_check_resolution_m",
                       &microi_mpc::planner::RrtPlannerConfig::discrete_check_resolution_m)
        .def_readwrite("discrete_check_time_s", &microi_mpc::planner::RrtPlannerConfig::discrete_check_time_s)
        .def_readwrite("joint_step_size_limit", &microi_mpc::planner::RrtPlannerConfig::joint_step_size_limit)
        .def_readwrite("check_order", &microi_mpc::planner::RrtPlannerConfig::check_order)
        .def_readwrite("move_type", &microi_mpc::planner::RrtPlannerConfig::move_type)
        .def_readwrite("post_check_trajectory", &microi_mpc::planner::RrtPlannerConfig::post_check_trajectory)
        .def_readwrite("batch_size", &microi_mpc::planner::RrtPlannerConfig::batch_size)
        .def_readwrite("joint_weight", &microi_mpc::planner::RrtPlannerConfig::joint_weight)
        .def_readwrite("lazy_validation", &microi_mpc::planner::RrtPlannerConfig::lazy_validation)
        .def_readwrite("connect_progress_angle", &microi_mpc::planner::RrtPlannerConfig::connect_progress_angle)
        .def_readwrite("reward_local_sampling_probability",
                       &microi_mpc::planner::RrtPlannerConfig::reward_local_sampling_probability)
        .def_readwrite("gaussian_sampling_radius_rate",
                       &microi_mpc::planner::RrtPlannerConfig::gaussian_sampling_radius_rate)
        .def_readwrite("maximum_allowable_node_cost",
                       &microi_mpc::planner::RrtPlannerConfig::maximum_allowable_node_cost)
        .def_readwrite("number_of_multithreading", &microi_mpc::planner::RrtPlannerConfig::number_of_multithreading)
        .def_readwrite("try_one_shot", &microi_mpc::planner::RrtPlannerConfig::try_one_shot)
        .def_readwrite("sample_in_informed_set", &microi_mpc::planner::RrtPlannerConfig::sample_in_informed_set)
        .def_readwrite("simplify_level", &microi_mpc::planner::RrtPlannerConfig::simplify_level)
        .def_readwrite("seed_mode", &microi_mpc::planner::RrtPlannerConfig::seed_mode)
        .def_readwrite("random_seed", &microi_mpc::planner::RrtPlannerConfig::random_seed)
        .def_readwrite("sanity_check_option", &microi_mpc::planner::RrtPlannerConfig::sanity_check_option)
        .def_readwrite("sanity_check_problem", &microi_mpc::planner::RrtPlannerConfig::sanity_check_problem)
        .def_readwrite("sanity_check_start", &microi_mpc::planner::RrtPlannerConfig::sanity_check_start)
        .def_readwrite("sanity_check_goal", &microi_mpc::planner::RrtPlannerConfig::sanity_check_goal)
        .def_readwrite("dump_detail_info", &microi_mpc::planner::RrtPlannerConfig::dump_detail_info)
        .def_readwrite("serialize_dump", &microi_mpc::planner::RrtPlannerConfig::serialize_dump)
        .def_readwrite("serialization_on_failure", &microi_mpc::planner::RrtPlannerConfig::serialization_on_failure)
        .def_readwrite("logger_level", &microi_mpc::planner::RrtPlannerConfig::logger_level)
        .def_readwrite("activation_distance_m", &microi_mpc::planner::RrtPlannerConfig::activation_distance_m)
        .def_readwrite("sample_stride", &microi_mpc::planner::RrtPlannerConfig::sample_stride);

    py::class_<microi_mpc::planner::RrtPlan>(m, "RrtPlan")
        .def_property_readonly("waypoints_rad", [](const microi_mpc::planner::RrtPlan& self)
                               { return toNumpy(self.waypoints_rad, self.dof); })
        .def_readonly("min_clearance_m", &microi_mpc::planner::RrtPlan::min_clearance_m)
        .def_readonly("path_length_rad", &microi_mpc::planner::RrtPlan::path_length_rad)
        .def_readonly("solve_time_ms", &microi_mpc::planner::RrtPlan::solve_time_ms)
        .def_readonly("direct_connect", &microi_mpc::planner::RrtPlan::direct_connect)
        .def_readonly("sampled_nodes", &microi_mpc::planner::RrtPlan::sampled_nodes);

    py::class_<microi_mpc::planner::RrtPlanner>(m, "RrtPlanner")
        .def(py::init<>())
        .def(
            "configure",
            [](microi_mpc::planner::RrtPlanner& self, const microi_mpc::planner::RrtPlannerConfig& cfg)
            { checkResult(self.configure(cfg)); },
            py::arg("config"))
        .def(
            "load_scene",
            [](microi_mpc::planner::RrtPlanner& self, const std::string& scene_dir,
               const std::vector<std::string>& exclude, bool load_flange_tools)
            { checkResult(self.loadScene(scene_dir, makeSceneLoaderOptions(exclude, load_flange_tools))); },
            py::arg("scene_dir"), py::arg("exclude") = std::vector<std::string>{}, py::arg("load_flange_tools") = true,
            "Load a cell. Exclude stays empty unless geometry is structurally "
            "in contact with the arm.")
        .def("has_scene", &microi_mpc::planner::RrtPlanner::hasScene)
        .def(
            "set_goal",
            [](microi_mpc::planner::RrtPlanner& self, const py::object& joints)
            { checkResult(self.setGoal(toJointPosition(joints))); },
            py::arg("goal_rad"))
        .def("has_goal", &microi_mpc::planner::RrtPlanner::hasGoal)
        .def("goal",
             [](microi_mpc::planner::RrtPlanner& self)
             {
                 const auto& q = self.goal();
                 const auto dof = self.model().jointLimit().dof;
                 return std::vector<double>(q.begin(), q.begin() + static_cast<std::ptrdiff_t>(dof));
             })
        .def(
            "clearance",
            [](microi_mpc::planner::RrtPlanner& self, const py::object& joints)
            { return unwrapResult(self.clearance(toJointPosition(joints))); },
            py::arg("q_rad"), "Signed distance at q [m].")
        .def(
            "plan",
            [](microi_mpc::planner::RrtPlanner& self, const py::object& joints)
            { return unwrapResult(self.plan(toJointPosition(joints))); },
            py::arg("start_rad"),
            "RRT-Connect from a collision-free start to the named goal; "
            "returns the simplified waypoint chain. Raises on failure.");

    py::class_<microi_mpc::reference::RestReachInterval>(m, "RestReachInterval")
        .def_readonly("lo", &microi_mpc::reference::RestReachInterval::lo)
        .def_readonly("hi", &microi_mpc::reference::RestReachInterval::hi)
        .def_readonly("can_stop", &microi_mpc::reference::RestReachInterval::can_stop);

    m.def("rest_reachable_interval", &microi_mpc::reference::restReachableInterval, py::arg("v"), py::arg("v_max"),
          py::arg("a_max"), py::arg("j_max"), py::arg("horizon_s"),
          "Signed rest displacements a jerk-limited axis can reach in horizon_s.");

    m.def(
        "encode_trajectory_segment",
        [](const py::object& position, std::uint32_t seq, bool last_fragment, bool wire_degrees)
        {
            microi_mpc::transport::RealtimeCommand cmd;
            cmd.position = toJointPosition(position);
            cmd.seq = seq;
            cmd.last_fragment = last_fragment;
            const auto unit = wire_degrees ? microi_mpc::transport::JointWireUnit::Degrees
                                           : microi_mpc::transport::JointWireUnit::Radians;
            return py::bytes(microi_mpc::transport::encodeTrajectorySegment(cmd, unit));
        },
        py::arg("position"), py::arg("seq") = 0, py::arg("last_fragment") = false, py::arg("wire_degrees") = false,
        "Encode one TrajectoryPoint as a TrajectorySegment protobuf payload. "
        "Does not run the RT loop.");

    m.def(
        "encode_stop_segment", []() { return py::bytes(microi_mpc::transport::encodeStopSegment()); },
        "二类停止 TrajectorySegment payload (empty point list).");

    m.def(
        "frame_tcp",
        [](const py::bytes& payload, bool stop_prefix)
        { return py::bytes(microi_mpc::transport::frameTcp(std::string(payload), stop_prefix)); },
        py::arg("payload"), py::arg("stop_prefix") = false, "TCP:5604 length prefix + payload.");

    m.def(
        "parse_ack",
        [](const std::string& text)
        {
            const auto ack = microi_mpc::transport::parseAck(text);
            return py::make_tuple(ack.ok, ack.is_stop, ack.seq);
        },
        py::arg("text"), "Parse ACK{seq} / ACK. Returns (ok, is_stop, seq).");

    m.def(
        "unframe_tcp",
        [](const py::bytes& frame)
        {
            const auto parsed = unwrapResult(microi_mpc::transport::unframeTcp(std::string(frame)));
            return py::make_tuple(py::bytes(parsed.payload), parsed.stop_prefix);
        },
        py::arg("frame"), "Split a TCP:5604 frame into (payload, stop_prefix).");

    m.def(
        "decode_trajectory_segment",
        [](const py::bytes& payload, bool wire_degrees)
        {
            const auto unit = wire_degrees ? microi_mpc::transport::JointWireUnit::Degrees
                                           : microi_mpc::transport::JointWireUnit::Radians;
            const auto seg = unwrapResult(microi_mpc::transport::decodeTrajectorySegment(std::string(payload), unit));
            py::list points;
            for (const auto& cmd : seg.points)
            {
                points.append(py::dict(
                    "position"_a = fromJointPosition(cmd.position), "velocity"_a = fromJointPosition(cmd.velocity),
                    "acceleration"_a = fromJointPosition(cmd.acceleration), "seq"_a = cmd.seq,
                    "last_fragment"_a = cmd.last_fragment, "time_from_start_s"_a = cmd.time_from_start_s));
            }
            return py::dict("seq"_a = seg.seq, "last_fragment"_a = seg.last_fragment,
                            "total_points"_a = seg.total_points, "points"_a = points);
        },
        py::arg("payload"), py::arg("wire_degrees") = false,
        "Decode one TrajectorySegment protobuf payload (no TCP prefix).");

    m.def(
        "encode_feedback",
        [](const py::object& position, const py::object& velocity, double time_s)
        {
            microi_mpc::transport::JointFeedback fb;
            if(!std::isfinite(time_s)||time_s<0)throw py::value_error("feedback time must be finite and nonnegative");
            fb.time_stamp=microi_mpc::transport::secondsToTrajTime(time_s);
            fb.position = toJointPosition(position);
            if (!velocity.is_none())
            {
                fb.velocity = toJointPosition(velocity);
                fb.has_velocity = true;
            }
            return py::bytes(microi_mpc::transport::encodeFeedback(fb, microi_mpc::transport::JointWireUnit::Radians));
        },
        py::arg("position"), py::arg("velocity") = py::none(), py::arg("time_s") = 0.0,
        "Encode one UDP :5605 FeedbackJointState payload (radians).");

    m.def("rpc_method_from_path", &microi_mpc::transport::rpcMethodFromPath, py::arg("path"),
          "SDK table key: drop the first character, replace '/' with '_'.");

    py::enum_<microi_mpc::transport::JointWireUnit>(m, "JointWireUnit")
        .value("Degrees", microi_mpc::transport::JointWireUnit::Degrees)
        .value("Radians", microi_mpc::transport::JointWireUnit::Radians);

    py::class_<microi_mpc::transport::RealtimeTransport>(m, "RealtimeTransport");

    py::class_<microi_mpc::transport::RecordingTransport, microi_mpc::transport::RealtimeTransport>(
        m, "RecordingTransport")
        .def(py::init<>())
        .def_readwrite("fail_ack_at", &microi_mpc::transport::RecordingTransport::fail_ack_at)
        .def_readwrite("fail_send", &microi_mpc::transport::RecordingTransport::fail_send)
        .def_readonly("stops", &microi_mpc::transport::RecordingTransport::stops)
        .def(
            "sent_positions",
            [](const microi_mpc::transport::RecordingTransport& self)
            {
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(self.sent.size());
                for (const auto& cmd : self.sent)
                {
                    out.push_back(cmd.position);
                }
                return toNumpy(out, microi_mpc::constants::kAgilebotAxes);
            },
            "Recorded command positions [rad], shape (N, 6).")
        .def(
            "sent_velocities",
            [](const microi_mpc::transport::RecordingTransport& self)
            {
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(self.sent.size());
                for (const auto& cmd : self.sent)
                {
                    out.push_back(cmd.velocity);
                }
                return toNumpy(out, microi_mpc::constants::kAgilebotAxes);
            },
            "Recorded command velocities [rad/s], shape (N, 6).")
        .def(
            "sent_accelerations",
            [](const microi_mpc::transport::RecordingTransport& self)
            {
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(self.sent.size());
                for (const auto& cmd : self.sent)
                {
                    out.push_back(cmd.acceleration);
                }
                return toNumpy(out, microi_mpc::constants::kAgilebotAxes);
            },
            "Recorded command accelerations [rad/s^2], shape (N, 6).")
        .def(
            "sent_seqs",
            [](const microi_mpc::transport::RecordingTransport& self)
            {
                std::vector<std::uint32_t> out;
                out.reserve(self.sent.size());
                for (const auto& cmd : self.sent)
                {
                    out.push_back(cmd.seq);
                }
                return out;
            },
            "Recorded TrajectorySegment seq values.")
        .def(
            "sent_times",
            [](const microi_mpc::transport::RecordingTransport& self)
            {
                std::vector<double> out;
                out.reserve(self.sent.size());
                for (const auto& cmd : self.sent)
                {
                    out.push_back(cmd.time_from_start_s);
                }
                return out;
            },
            "Recorded time_from_start [s] on the global wire sample axis.")
        .def(
            "last_fragments",
            [](const microi_mpc::transport::RecordingTransport& self)
            {
                std::vector<bool> out;
                out.reserve(self.sent.size());
                for (const auto& cmd : self.sent)
                {
                    out.push_back(cmd.last_fragment);
                }
                return out;
            },
            "Recorded last_fragment flag per sample.")
        .def_readonly("segment_sizes", &microi_mpc::transport::RecordingTransport::segment_sizes,
                      "Point count of each accepted segment: 16 points in one "
                      "segment is not the same wire traffic as 16 segments of "
                      "one point.")
        .def_readonly("acks", &microi_mpc::transport::RecordingTransport::acks,
                      "Every seq wait_ack() was asked about. The last fragment "
                      "must not appear here.");

    py::class_<microi_mpc::transport::AgilebotClientConfig>(m, "AgilebotClientConfig")
        .def(py::init<>())
        .def_readwrite("controller_ip", &microi_mpc::transport::AgilebotClientConfig::controller_ip)
        .def_readwrite("rpc_port", &microi_mpc::transport::AgilebotClientConfig::rpc_port)
        .def_readwrite("tcp_port", &microi_mpc::transport::AgilebotClientConfig::tcp_port)
        .def_readwrite("udp_port", &microi_mpc::transport::AgilebotClientConfig::udp_port)
        .def_readwrite("rpc_timeout_s", &microi_mpc::transport::AgilebotClientConfig::rpc_timeout_s)
        .def_readwrite("ack_timeout_s", &microi_mpc::transport::AgilebotClientConfig::ack_timeout_s)
        .def_readwrite("fifo_size", &microi_mpc::transport::AgilebotClientConfig::fifo_size,
                       "Controller FIFO depth reported by setFifoSize(); writing "
                       "the field alone does not reach the controller.")
        .def_readwrite("use_rpc", &microi_mpc::transport::AgilebotClientConfig::use_rpc,
                       "Dial NNG :5600 for enter / FIFO / getJoints. Off: TCP "
                       ":5604 and UDP :5605 only, like the cabinet file player.");

    py::class_<microi_mpc::transport::AgilebotRealtimeClient, microi_mpc::transport::RealtimeTransport>(
        m, "AgilebotRealtimeClient")
        .def(py::init<microi_mpc::transport::AgilebotClientConfig>(), py::arg("config"))
        .def(
            "connect", [](microi_mpc::transport::AgilebotRealtimeClient& self) { checkResult(self.connect()); },
            py::call_guard<py::gil_scoped_release>(),
            "TCP :5604. If use_rpc, also dial NNG :5600 and fetch the RPC table.")
        .def(
            "disconnect", [](microi_mpc::transport::AgilebotRealtimeClient& self) { checkResult(self.disconnect()); },
            py::call_guard<py::gil_scoped_release>())
        .def(
            "set_fifo_size",
            [](microi_mpc::transport::AgilebotRealtimeClient& self, int n) { checkResult(self.setFifoSize(n)); },
            py::arg("fifo_size"), py::call_guard<py::gil_scoped_release>(),
            "Needs use_rpc. Default TCP-only path has no FIFO RPC.")
        .def(
            "enter_trajectory_control",
            [](microi_mpc::transport::AgilebotRealtimeClient& self) { checkResult(self.enterTrajectoryControl()); },
            py::call_guard<py::gil_scoped_release>())
        .def(
            "exit_trajectory_control",
            [](microi_mpc::transport::AgilebotRealtimeClient& self) { checkResult(self.exitTrajectoryControl()); },
            py::call_guard<py::gil_scoped_release>())
        .def(
            "subscribe_joint_stream",
            [](microi_mpc::transport::AgilebotRealtimeClient& self) { checkResult(self.subscribeJointStream()); },
            py::call_guard<py::gil_scoped_release>())
        .def(
            "unsubscribe_joint_stream",
            [](microi_mpc::transport::AgilebotRealtimeClient& self) { checkResult(self.unsubscribeJointStream()); },
            py::call_guard<py::gil_scoped_release>())
        .def(
            "get_joints_feedback_rad",
            [](microi_mpc::transport::AgilebotRealtimeClient& self)
            {
                microi_mpc::JointPosition q;
                {
                    py::gil_scoped_release release;
                    q = unwrapResult(self.getJointsFeedbackRad());
                }
                return fromJointPosition(q);
            },
            "Servo joints [rad]. :5600 getJointsFeedBack is degrees; this converts. "
            "Needs use_rpc. Default TCP-only path has no getJoints.")
        .def("connected", &microi_mpc::transport::AgilebotRealtimeClient::connected)
        .def("in_trajectory", &microi_mpc::transport::AgilebotRealtimeClient::inTrajectory)
        .def("local_ip", &microi_mpc::transport::AgilebotRealtimeClient::localIp);

    py::class_<microi_mpc::SegmentDiagnostics>(m, "SegmentDiagnostics")
        .def_readonly("nonlinear_restorations", &microi_mpc::SegmentDiagnostics::nonlinear_restorations)
        .def_readonly("nonlinear_recovery_active", &microi_mpc::SegmentDiagnostics::nonlinear_recovery_active)
        .def_readonly("recovery_accepted_without_descent", &microi_mpc::SegmentDiagnostics::recovery_accepted_without_descent)
        .def_readonly("seq", &microi_mpc::SegmentDiagnostics::seq)
        .def_readonly("points", &microi_mpc::SegmentDiagnostics::points)
        .def_readonly("last_fragment", &microi_mpc::SegmentDiagnostics::last_fragment)
        .def_readonly("first_time_s", &microi_mpc::SegmentDiagnostics::first_time_s)
        .def_readonly("last_time_s", &microi_mpc::SegmentDiagnostics::last_time_s)
        .def_readonly("plan_ms", &microi_mpc::SegmentDiagnostics::plan_ms)
        .def_readonly("solve_ms", &microi_mpc::SegmentDiagnostics::solve_ms)
        .def_readonly("gate_ms", &microi_mpc::SegmentDiagnostics::gate_ms)
        .def_readonly("send_ms", &microi_mpc::SegmentDiagnostics::send_ms)
        .def_readonly("callback_ms", &microi_mpc::SegmentDiagnostics::callback_ms)
        .def_readonly("cycle_ms", &microi_mpc::SegmentDiagnostics::cycle_ms)
        .def_readonly("goal_settled", &microi_mpc::SegmentDiagnostics::goal_settled)
        .def_readonly("ack_ms", &microi_mpc::SegmentDiagnostics::ack_ms)
        .def_readonly("work_ms", &microi_mpc::SegmentDiagnostics::work_ms)
        .def_readonly("nominal_work_budget_ms", &microi_mpc::SegmentDiagnostics::nominal_work_budget_ms)
        .def_readonly("effective_work_budget_ms", &microi_mpc::SegmentDiagnostics::effective_work_budget_ms)
        .def_readonly("confirmed_queue_headroom_ms", &microi_mpc::SegmentDiagnostics::confirmed_queue_headroom_ms)
        .def_readonly("queue_headroom_before_send_ms", &microi_mpc::SegmentDiagnostics::queue_headroom_before_send_ms)
        .def_readonly("max_limit_ratio", &microi_mpc::SegmentDiagnostics::max_limit_ratio)
        .def_readonly("min_barrier_h", &microi_mpc::SegmentDiagnostics::min_barrier_h)
        .def_readonly("min_clearance_m", &microi_mpc::SegmentDiagnostics::min_clearance_m)
        .def_readonly("closest_pair", &microi_mpc::SegmentDiagnostics::closest_pair)
        .def_readonly("max_slack", &microi_mpc::SegmentDiagnostics::max_slack)
        .def_readonly("opposing_rows", &microi_mpc::SegmentDiagnostics::opposing_rows)
        .def_readonly("stalled", &microi_mpc::SegmentDiagnostics::stalled)
        .def_readonly("solver_converged", &microi_mpc::SegmentDiagnostics::solver_converged)
        .def_readonly("reference_policy", &microi_mpc::SegmentDiagnostics::reference_policy)
        .def_readonly("active_cbf", &microi_mpc::SegmentDiagnostics::active_cbf)
        .def_property_readonly(
            "first_rad", [](const microi_mpc::SegmentDiagnostics& self) { return fromJointPosition(self.first_rad); })
        .def_property_readonly(
            "last_rad", [](const microi_mpc::SegmentDiagnostics& self) { return fromJointPosition(self.last_rad); });

    py::class_<microi_mpc::RealtimeLoopConfig>(m, "RealtimeLoopConfig")
        .def(py::init<>())
        .def_readwrite("period_s", &microi_mpc::RealtimeLoopConfig::period_s)
        .def_readwrite("points_per_segment", &microi_mpc::RealtimeLoopConfig::points_per_segment)
        .def_readwrite("sample_period_s", &microi_mpc::RealtimeLoopConfig::sample_period_s)
        .def_readwrite("settle_rad", &microi_mpc::RealtimeLoopConfig::settle_rad)
        .def_readwrite("settle_velocity_rad_s", &microi_mpc::RealtimeLoopConfig::settle_velocity_rad_s)
        .def_readwrite("settle_acceleration_rad_s2", &microi_mpc::RealtimeLoopConfig::settle_acceleration_rad_s2)
        .def_readwrite("settle_cycles", &microi_mpc::RealtimeLoopConfig::settle_cycles)
        .def_readwrite("check_settle", &microi_mpc::RealtimeLoopConfig::check_settle)
        .def_readwrite("max_duration_s", &microi_mpc::RealtimeLoopConfig::max_duration_s)
        .def_readwrite("max_consecutive_overruns", &microi_mpc::RealtimeLoopConfig::max_consecutive_overruns)
        .def_readwrite("handshake_hold", &microi_mpc::RealtimeLoopConfig::handshake_hold)
        .def_readwrite("startup_hold_segments", &microi_mpc::RealtimeLoopConfig::startup_hold_segments)
        .def_readwrite("use_feedback", &microi_mpc::RealtimeLoopConfig::use_feedback)
        .def_readwrite("sleep", &microi_mpc::RealtimeLoopConfig::sleep)
        .def_readwrite("verify_micro_trajectory", &microi_mpc::RealtimeLoopConfig::verify_micro_trajectory)
        .def_readwrite("cbf_check_stride", &microi_mpc::RealtimeLoopConfig::cbf_check_stride)
        .def_readwrite("stop_on_sample_penetration", &microi_mpc::RealtimeLoopConfig::stop_on_sample_penetration)
        .def_readwrite("max_consecutive_unconverged", &microi_mpc::RealtimeLoopConfig::max_consecutive_unconverged,
                       "0 = count only; positive N fault-stops after N+1 consecutive "
                       "non-converged QP windows.")
        .def_readwrite("segment_wall_budget_s", &microi_mpc::RealtimeLoopConfig::segment_wall_budget_s)
        .def_readwrite("queued_work_cap_s", &microi_mpc::RealtimeLoopConfig::queued_work_cap_s)
        .def_readwrite("drain_after_last", &microi_mpc::RealtimeLoopConfig::drain_after_last)
        .def_property("is_final_goal",
            [](const microi_mpc::RealtimeLoopConfig& self) { return static_cast<bool>(self.is_final_goal); },
            [](microi_mpc::RealtimeLoopConfig& self, const py::object& callback)
            {
                if (callback.is_none()) { self.is_final_goal = nullptr; return; }
                auto fn = py::cast<py::function>(callback);
                self.is_final_goal = [fn]() { py::gil_scoped_acquire gil; return fn().cast<bool>(); };
            })
        .def_property(
            "before_send",
            [](const microi_mpc::RealtimeLoopConfig& self) { return static_cast<bool>(self.before_send); },
            [](microi_mpc::RealtimeLoopConfig& self, const py::object& callback)
            {
                if (callback.is_none())
                {
                    self.before_send = nullptr;
                    return;
                }
                auto fn = py::cast<py::function>(callback);
                self.before_send = [fn]()
                {
                    py::gil_scoped_acquire gil;
                    fn();
                };
            },
            "Callback immediately before the first transport write, or None.")
        .def_property(
            "on_segment", [](const microi_mpc::RealtimeLoopConfig& self) { return static_cast<bool>(self.on_segment); },
            [](microi_mpc::RealtimeLoopConfig& self, const py::object& callback)
            {
                if (callback.is_none())
                {
                    self.on_segment = nullptr;
                    return;
                }
                auto fn = py::cast<py::function>(callback);
                self.on_segment = [fn](const microi_mpc::SegmentDiagnostics& diag)
                {
                    py::gil_scoped_acquire gil;
                    fn(diag);
                };
            },
            "Per-segment trace callback, or None. Called off the wire sample's path "
            "(once per packet), so it may log or plot.");

    py::class_<microi_mpc::RealtimeLoopResult>(m, "RealtimeLoopResult")
        .def_readonly("steps", &microi_mpc::RealtimeLoopResult::steps)
        .def_readonly("overruns", &microi_mpc::RealtimeLoopResult::overruns)
        .def_readonly("settled", &microi_mpc::RealtimeLoopResult::settled)
        .def_readonly("cancelled", &microi_mpc::RealtimeLoopResult::cancelled)
        .def_property_readonly("final_command_rad", [](const microi_mpc::RealtimeLoopResult& self)
                               { return fromJointPosition(self.final_command_rad); })
        .def_readonly("message", &microi_mpc::RealtimeLoopResult::message)
        .def_readonly("max_limit_ratio", &microi_mpc::RealtimeLoopResult::max_limit_ratio)
        .def_readonly("max_work_ms", &microi_mpc::RealtimeLoopResult::max_work_ms)
        .def_readonly("max_cycle_ms", &microi_mpc::RealtimeLoopResult::max_cycle_ms)
        .def_readonly("max_callback_ms", &microi_mpc::RealtimeLoopResult::max_callback_ms)
        .def_readonly("max_ack_ms", &microi_mpc::RealtimeLoopResult::max_ack_ms)
        .def_readonly("min_barrier_h", &microi_mpc::RealtimeLoopResult::min_barrier_h)
        .def_readonly("max_slack", &microi_mpc::RealtimeLoopResult::max_slack)
        .def_readonly("min_clearance_m", &microi_mpc::RealtimeLoopResult::min_clearance_m,
                      "Smallest true signed distance seen on a sent sample [m].")
        .def_readonly("closest_pair", &microi_mpc::RealtimeLoopResult::closest_pair,
                      "\"moving|other\" identity of the closest pair over the run.")
        .def_readonly("unconverged_steps", &microi_mpc::RealtimeLoopResult::unconverged_steps,
                      "Windows whose QP did not reach OSQP_SOLVED.")
        .def_readonly("stalled_segments", &microi_mpc::RealtimeLoopResult::stalled_segments,
                      "Windows that moved the command < 1e-4 rad while far from the goal.")
        .def_readonly("saw_opposing", &microi_mpc::RealtimeLoopResult::saw_opposing,
                      "At least one window saw opposing active barrier rows.")
        .def_readonly("servo_delay_s", &microi_mpc::RealtimeLoopResult::servo_delay_s,
                      "Command→servo delay from cross-correlation [s]; NaN without feedback data. "
                      "Diagnostic only; CBF delay margin has been removed.");

    py::class_<microi_mpc::RealtimeLoop>(m, "RealtimeLoop")
        .def(py::init<>())
        .def_property_readonly("diagnostics", [](const microi_mpc::RealtimeLoop& self) { return self.diagnostics(); })
        .def_property_readonly("failed_attempt", [](const microi_mpc::RealtimeLoop& self) { return self.failedAttempt(); },
                               "Unpublished failed attempt, including stop handling; None after a completed run.")
        .def("request_stop", &microi_mpc::RealtimeLoop::requestStop)
        .def("clear_stop", &microi_mpc::RealtimeLoop::clearStop)
        .def(
            "run",
            [](microi_mpc::RealtimeLoop& self, microi_mpc::MicroiMPC& stream,
               microi_mpc::transport::RealtimeTransport& transport, const microi_mpc::RealtimeLoopConfig& config)
            { return unwrapResult(self.run(stream, transport, config)); },
            py::arg("stream"), py::arg("transport"), py::arg("config") = microi_mpc::RealtimeLoopConfig{},
            py::call_guard<py::gil_scoped_release>(),
            "C++ send loop. Default is one point per packet at period_s "
            "(tests / dry-run). Set points_per_segment=16 for the cabinet path "
            "(16 ms QP + cubic fill at the 1 ms wire sample under one seq, "
            "ACK-driven). The QP output is a guide target; the state carried into the "
            "next window is the last sample actually sent. Batch segments are "
            "gated on analytic wire states and, with the CBF on, "
            "per-sample clearance. Python only calls this; it does not encode "
            "or talk sockets.")
        .def(
            "sent_positions",
            [](const microi_mpc::RealtimeLoop& self)
            {
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(self.sent().size());
                for (const auto& cmd : self.sent())
                {
                    out.push_back(cmd.position);
                }
                return toNumpy(out, microi_mpc::constants::kAgilebotAxes);
            },
            "1 ms command positions accepted by sendSegment in the last run [rad]. "
            "Kept after a failed ACK.")
        .def(
            "sent_velocities",
            [](const microi_mpc::RealtimeLoop& self)
            {
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(self.sent().size());
                for (const auto& cmd : self.sent())
                {
                    out.push_back(cmd.velocity);
                }
                return toNumpy(out, microi_mpc::constants::kAgilebotAxes);
            },
            "1 ms command velocities from the last run [rad/s].")
        .def(
            "sent_accelerations",
            [](const microi_mpc::RealtimeLoop& self)
            {
                std::vector<microi_mpc::JointPosition> out;
                out.reserve(self.sent().size());
                for (const auto& cmd : self.sent())
                {
                    out.push_back(cmd.acceleration);
                }
                return toNumpy(out, microi_mpc::constants::kAgilebotAxes);
            },
            "1 ms command accelerations from the last run [rad/s^2].")
        .def(
            "sent_times",
            [](const microi_mpc::RealtimeLoop& self)
            {
                std::vector<double> out;
                out.reserve(self.sent().size());
                for (const auto& cmd : self.sent())
                {
                    out.push_back(cmd.time_from_start_s);
                }
                return out;
            },
            "time_from_start [s] of each recorded wire sample.");

    m.def(
        "regulate_setpoint",
        [](const py::object& q, const py::object& v, const py::object& goal, const py::object& limit_obj,
           double horizon_s)
        {
            const auto limit = limit_obj.is_none() ? microi_mpc::robot_model::getJbtC12aDefaultLimits()
                                                   : py::cast<microi_mpc::robot_model::JointLimit>(limit_obj);
            return fromJointPosition(microi_mpc::reference::regulateSetpoint(toJointPosition(q), toJointPosition(v),
                                                                             toJointPosition(goal), limit, horizon_s));
        },
        py::arg("q"), py::arg("v"), py::arg("goal"), py::arg("limit") = py::none(),
        py::arg("horizon_s") =
            microi_mpc::constants::kDefaultControlPeriodSeconds * microi_mpc::constants::kDefaultMpcHorizon,
        "Project a Regulate goal onto the rest-reachable set of (q, v).");

    m.def(
        "mir_plan",
        [](const py::object& waypoints, const py::object& limit_obj, double dt, double speed_scale, double hold_seconds,
           const py::object& start_velocity, const py::object& start_acceleration, const py::object& goal_velocity,
           const py::object& goal_acceleration, std::size_t max_frames, double minimum_duration_s,
           bool optimize_intermediate_states)
        {
            const auto limit = limit_obj.is_none() ? microi_mpc::robot_model::getJbtC12aDefaultLimits()
                                                   : py::cast<microi_mpc::robot_model::JointLimit>(limit_obj);
            const auto options =
                makeMirPlanOptions(dt, speed_scale, hold_seconds, start_velocity, start_acceleration, goal_velocity,
                                   goal_acceleration, max_frames, minimum_duration_s, optimize_intermediate_states);

            return toNumpy(
                unwrapResult(microi_mpc::reference::mirPlan(toReferenceTrajectory(waypoints), limit, options)),
                limit.dof);
        },
        py::arg("waypoints"), py::arg("limit") = py::none(),
        py::arg("dt") = microi_mpc::constants::kDefaultControlPeriodSeconds,
        py::arg("speed_scale") = microi_mpc::constants::kDefaultReferenceSpeedScale, py::arg("hold_seconds") = 0.5,
        py::arg("start_velocity") = py::none(), py::arg("start_acceleration") = py::none(),
        py::arg("goal_velocity") = py::none(), py::arg("goal_acceleration") = py::none(), py::arg("max_frames") = 0,
        py::arg("minimum_duration_s") = 0.0, py::arg("optimize_intermediate_states") = false,
        "Sample a MicroiRuckig::plan trajectory at dt, as an (N, 6) array in "
        "radians, with `hold_seconds` of dwell on the last waypoint so a "
        "tracking loop settles on it.\n\n"
        "Positions and endpoint states stay fixed. Intermediate waypoints are "
        "at rest unless `optimize_intermediate_states=True`, which asks MIR "
        "to optimize their pass-through velocity and acceleration. `start_velocity` / "
        "`start_acceleration` default to rest; `goal_velocity` / `goal_acceleration` "
        "set the terminal state (must be zero when `hold_seconds` > 0). `max_frames` keeps only the "
        "first N samples (0 = the whole profile). `speed_scale` dilates time "
        "uniformly. `minimum_duration_s` stretches a two-waypoint hop to fill "
        "at least that long without widening the boxes.");

    m.def(
        "mir_plan_states",
        [](const py::object& waypoints, const py::object& limit_obj, double dt, double speed_scale, double hold_seconds,
           const py::object& start_velocity, const py::object& start_acceleration, const py::object& goal_velocity,
           const py::object& goal_acceleration, std::size_t max_frames, double minimum_duration_s,
           bool optimize_intermediate_states)
        {
            const auto limit = limit_obj.is_none() ? microi_mpc::robot_model::getJbtC12aDefaultLimits()
                                                   : py::cast<microi_mpc::robot_model::JointLimit>(limit_obj);
            const auto options =
                makeMirPlanOptions(dt, speed_scale, hold_seconds, start_velocity, start_acceleration, goal_velocity,
                                   goal_acceleration, max_frames, minimum_duration_s, optimize_intermediate_states);

            const auto frames =
                unwrapResult(microi_mpc::reference::mirPlanStates(toReferenceTrajectory(waypoints), limit, options));
            std::vector<double> times;
            std::vector<microi_mpc::JointPosition> position;
            std::vector<microi_mpc::JointPosition> velocity;
            std::vector<microi_mpc::JointPosition> acceleration;
            std::vector<microi_mpc::JointPosition> jerk;
            times.reserve(frames.size());
            position.reserve(frames.size());
            velocity.reserve(frames.size());
            acceleration.reserve(frames.size());
            jerk.reserve(frames.size());
            for (const auto& frame : frames)
            {
                times.push_back(frame.time_s);
                position.push_back(frame.position);
                velocity.push_back(frame.velocity);
                acceleration.push_back(frame.acceleration);
                jerk.push_back(frame.jerk);
            }
            py::dict out;
            out["time_s"] = py::array_t<double>(static_cast<py::ssize_t>(times.size()), times.data());
            out["position"] = toNumpy(position, limit.dof);
            out["velocity"] = toNumpy(velocity, limit.dof);
            out["acceleration"] = toNumpy(acceleration, limit.dof);
            out["jerk"] = toNumpy(jerk, limit.dof);
            return out;
        },
        py::arg("waypoints"), py::arg("limit") = py::none(),
        py::arg("dt") = microi_mpc::constants::kDefaultControlPeriodSeconds,
        py::arg("speed_scale") = microi_mpc::constants::kDefaultReferenceSpeedScale, py::arg("hold_seconds") = 0.5,
        py::arg("start_velocity") = py::none(), py::arg("start_acceleration") = py::none(),
        py::arg("goal_velocity") = py::none(), py::arg("goal_acceleration") = py::none(), py::arg("max_frames") = 0,
        py::arg("minimum_duration_s") = 0.0, py::arg("optimize_intermediate_states") = false,
        "Same plan as mir_plan(), returning MIR's own state per frame as a "
        "dict of time_s, position, velocity, acceleration "
        "and jerk.\n\n"
        "The wire carries velocity and acceleration next to every position; "
        "re-differentiating positions to fill them loses the boundary state "
        "the next window has to start from. Frame 0 is the start state, and "
        "`goal_velocity` / `goal_acceleration` set the terminal state.");

    m.attr("TRAJECTORY_CSV_HEADER") = microi_mpc::reference::kTrajectoryCsvHeader;

    m.def(
        "write_trajectory_csv",
        [](const std::string& path, const py::dict& states)
        {
            const auto times = py::array_t<double>::ensure(states["time_s"]);
            const auto position = py::array_t<double>::ensure(states["position"]);
            const auto velocity = py::array_t<double>::ensure(states["velocity"]);
            const auto acceleration = py::array_t<double>::ensure(states["acceleration"]);
            const auto jerk = py::array_t<double>::ensure(states["jerk"]);
            if (!times || times.ndim() != 1)
            {
                throw std::invalid_argument("write_trajectory_csv: time_s must be a 1-d array");
            }
            const auto n = times.shape(0);
            const auto check = [n](const py::array_t<double>& a, const char* name)
            {
                if (!a || a.ndim() != 2 || a.shape(0) != n || a.shape(1) < 1 ||
                    a.shape(1) > static_cast<py::ssize_t>(microi_mpc::constants::kMaxAxes))
                {
                    throw std::invalid_argument(std::string("write_trajectory_csv: ") + name +
                                                " must be shape (N, 1.." +
                                                std::to_string(microi_mpc::constants::kMaxAxes) + ")");
                }
            };
            check(position, "position");
            check(velocity, "velocity");
            check(acceleration, "acceleration");
            check(jerk, "jerk");

            std::vector<microi_mpc::reference::MirFrame> frames(static_cast<size_t>(n));
            const auto t = times.unchecked<1>();
            const auto q = position.unchecked<2>();
            const auto v = velocity.unchecked<2>();
            const auto a = acceleration.unchecked<2>();
            const auto jrk = jerk.unchecked<2>();
            for (py::ssize_t i = 0; i < n; ++i)
            {
                frames[static_cast<size_t>(i)].time_s = t(i);
                for (py::ssize_t ax = 0; ax < q.shape(1); ++ax)
                {
                    frames[static_cast<size_t>(i)].position[static_cast<size_t>(ax)] = q(i, ax);
                    frames[static_cast<size_t>(i)].velocity[static_cast<size_t>(ax)] = v(i, ax);
                    frames[static_cast<size_t>(i)].acceleration[static_cast<size_t>(ax)] = a(i, ax);
                    frames[static_cast<size_t>(i)].jerk[static_cast<size_t>(ax)] = jrk(i, ax);
                }
            }
            checkResult(microi_mpc::reference::writeTrajectoryCsv(path, frames, static_cast<std::size_t>(q.shape(1))));
        },
        py::arg("path"), py::arg("states"),
        "Write a USA_L5-style CSV (time_s, joint1..6 pos/vel/acc/jerk) from a "
        "mir_plan_states() dict. Units stay radians.");

    m.def(
        "mir_plan_csv",
        [](const std::string& path, const py::object& waypoints, const py::object& limit_obj, double dt,
           double speed_scale, double hold_seconds, const py::object& start_velocity,
           const py::object& start_acceleration, const py::object& goal_velocity, const py::object& goal_acceleration,
           std::size_t max_frames, double minimum_duration_s, bool optimize_intermediate_states)
        {
            const auto limit = limit_obj.is_none() ? microi_mpc::robot_model::getJbtC12aDefaultLimits()
                                                   : py::cast<microi_mpc::robot_model::JointLimit>(limit_obj);
            const auto options =
                makeMirPlanOptions(dt, speed_scale, hold_seconds, start_velocity, start_acceleration, goal_velocity,
                                   goal_acceleration, max_frames, minimum_duration_s, optimize_intermediate_states);
            checkResult(microi_mpc::reference::mirPlanCsv(path, toReferenceTrajectory(waypoints), limit, options));
        },
        py::arg("path"), py::arg("waypoints"), py::arg("limit") = py::none(),
        py::arg("dt") = microi_mpc::constants::kAgilebotSamplePeriodSeconds,
        py::arg("speed_scale") = microi_mpc::constants::kDefaultReferenceSpeedScale, py::arg("hold_seconds") = 0.0,
        py::arg("start_velocity") = py::none(), py::arg("start_acceleration") = py::none(),
        py::arg("goal_velocity") = py::none(), py::arg("goal_acceleration") = py::none(), py::arg("max_frames") = 0,
        py::arg("minimum_duration_s") = 0.0, py::arg("optimize_intermediate_states") = false,
        "Plan with mir_plan_states() and write a USA_L5-style 1 ms CSV "
        "(archive/USA_L5_1_1ms.csv). dt defaults to the cabinet sample. "
        "hold_seconds defaults to 0 so the file ends on the last waypoint.");
}
