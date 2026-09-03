// Independent ER7p controller for robot-link obstacle-avoidance research.
//
// The QP safety constraint uses the bidirectional smooth half-space
// logic-tree CBF as its single CBF implementation.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/Sparse>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <ros/ros.h>
#include <scs/scs.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64MultiArray.h>
#include <visualization_msgs/MarkerArray.h>

#include "rokae_demo/link_collision_body.hpp"
#include "rokae_demo/obstacle_info.h"
#include "rokae_demo/link_avoidance_halfspace_cbf.hpp"
#include "rokae_demo/smooth_preview_reference.hpp"

namespace
{

  constexpr int kCartesianTaskDim = 3;
  constexpr int kRobotPoseDim = 6;
  constexpr double kLinkAvoidanceObstacleZTranslation = -0.15;

  std::vector<rokae_demo::ObstacleInfo>
  makeLinkAvoidanceObstacleInfos()
  {
    std::vector<rokae_demo::ObstacleInfo> obstacles =
        rokae_demo::makeDefaultObstacleInfos();
    for (rokae_demo::ObstacleInfo &obstacle : obstacles)
    {
      obstacle.center.z() += kLinkAvoidanceObstacleZTranslation;
    }
    return obstacles;
  }

  std::string joinNames(const std::vector<std::string> &names)
  {
    std::ostringstream oss;
    for (std::size_t i = 0; i < names.size(); ++i)
    {
      if (i > 0)
      {
        oss << ", ";
      }
      oss << names[i];
    }
    return oss.str();
  }

  std::vector<double> readVectorParam(const ros::NodeHandle &nh,
                                      const std::string &name,
                                      const std::vector<double> &default_value)
  {
    std::vector<double> value;
    if (!nh.getParam(name, value))
    {
      return default_value;
    }
    return value;
  }

  Eigen::VectorXd toEigen(const std::vector<double> &value)
  {
    Eigen::VectorXd result(value.size());
    for (std::size_t i = 0; i < value.size(); ++i)
    {
      result(static_cast<int>(i)) = value[i];
    }
    return result;
  }

  Eigen::MatrixXd verticalConcat(const std::vector<Eigen::MatrixXd> &matrices)
  {
    if (matrices.empty())
    {
      return Eigen::MatrixXd();
    }

    const int cols = matrices.front().cols();
    int rows = 0;
    for (const Eigen::MatrixXd &matrix : matrices)
    {
      if (matrix.cols() != cols)
      {
        throw std::invalid_argument("Vertical concatenation column mismatch.");
      }
      rows += matrix.rows();
    }

    Eigen::MatrixXd result(rows, cols);
    int row_offset = 0;
    for (const Eigen::MatrixXd &matrix : matrices)
    {
      result.block(row_offset, 0, matrix.rows(), cols) = matrix;
      row_offset += matrix.rows();
    }
    return result;
  }

  double clamp01(double value)
  {
    return std::max(0.0, std::min(1.0, value));
  }

  double smoothStep(double value)
  {
    value = clamp01(value);
    return value * value * (3.0 - 2.0 * value);
  }

  void appendDenseAsCscUpperTriangle(const Eigen::MatrixXd &mat,
                                     std::vector<scs_int> &row_indices,
                                     std::vector<scs_int> &col_pointers,
                                     std::vector<scs_float> &values)
  {
    if (mat.rows() != mat.cols())
    {
      throw std::invalid_argument("QP Hessian must be square.");
    }

    col_pointers.clear();
    row_indices.clear();
    values.clear();
    col_pointers.push_back(0);

    for (int col = 0; col < mat.cols(); ++col)
    {
      for (int row = 0; row <= col; ++row)
      {
        const double entry = mat(row, col);
        if (std::abs(entry) > 1e-12)
        {
          row_indices.push_back(static_cast<scs_int>(row));
          values.push_back(static_cast<scs_float>(entry));
        }
      }
      col_pointers.push_back(static_cast<scs_int>(row_indices.size()));
    }
  }

  void appendSparseAsCsc(const Eigen::SparseMatrix<double> &mat,
                         std::vector<scs_int> &row_indices,
                         std::vector<scs_int> &col_pointers,
                         std::vector<scs_float> &values)
  {
    col_pointers.clear();
    row_indices.clear();
    values.clear();
    col_pointers.push_back(0);

    for (int col = 0; col < mat.outerSize(); ++col)
    {
      for (Eigen::SparseMatrix<double>::InnerIterator it(mat, col); it; ++it)
      {
        row_indices.push_back(static_cast<scs_int>(it.row()));
        values.push_back(static_cast<scs_float>(it.value()));
      }
      col_pointers.push_back(static_cast<scs_int>(row_indices.size()));
    }
  }

  class ScsQpSolver
  {
  public:
    bool solve(const Eigen::MatrixXd &hessian,
               const Eigen::VectorXd &gradient,
               const Eigen::MatrixXd &equality_a,
               const Eigen::VectorXd &equality_b,
               const Eigen::MatrixXd &inequality_a,
               const Eigen::VectorXd &inequality_b,
               Eigen::VectorXd &solution) const
    {
      const int n = static_cast<int>(gradient.size());
      const int m_eq = static_cast<int>(equality_b.size());
      const int m_ineq = static_cast<int>(inequality_b.size());
      const int m = m_eq + m_ineq;

      if (hessian.rows() != n || hessian.cols() != n)
      {
        throw std::invalid_argument("QP Hessian and gradient dimensions do not match.");
      }
      if (equality_a.rows() != m_eq || equality_a.cols() != n)
      {
        throw std::invalid_argument("QP equality dimensions do not match.");
      }
      if (inequality_a.rows() != m_ineq || inequality_a.cols() != n)
      {
        throw std::invalid_argument("QP inequality dimensions do not match.");
      }

      std::vector<scs_int> p_i, p_p;
      std::vector<scs_float> p_x;
      appendDenseAsCscUpperTriangle(hessian, p_i, p_p, p_x);

      Eigen::MatrixXd constraint_a(m, n);
      Eigen::VectorXd constraint_b(m);
      if (m_eq > 0)
      {
        constraint_a.topRows(m_eq) = equality_a;
        constraint_b.head(m_eq) = equality_b;
      }
      if (m_ineq > 0)
      {
        constraint_a.bottomRows(m_ineq) = inequality_a;
        constraint_b.tail(m_ineq) = inequality_b;
      }

      Eigen::SparseMatrix<double> sparse_a = constraint_a.sparseView();
      sparse_a.makeCompressed();
      std::vector<scs_int> a_i, a_p;
      std::vector<scs_float> a_x;
      appendSparseAsCsc(sparse_a, a_i, a_p, a_x);

      std::vector<scs_float> c(n);
      for (int i = 0; i < n; ++i)
      {
        c[i] = static_cast<scs_float>(gradient(i));
      }

      std::vector<scs_float> b(m);
      for (int i = 0; i < m; ++i)
      {
        b[i] = static_cast<scs_float>(constraint_b(i));
      }

      ScsMatrix a_matrix;
      std::memset(&a_matrix, 0, sizeof(ScsMatrix));
      a_matrix.m = static_cast<scs_int>(m);
      a_matrix.n = static_cast<scs_int>(n);
      a_matrix.p = a_p.data();
      a_matrix.i = a_i.data();
      a_matrix.x = a_x.data();

      ScsMatrix p_matrix;
      std::memset(&p_matrix, 0, sizeof(ScsMatrix));
      p_matrix.m = static_cast<scs_int>(n);
      p_matrix.n = static_cast<scs_int>(n);
      p_matrix.p = p_p.data();
      p_matrix.i = p_i.data();
      p_matrix.x = p_x.data();

      ScsData data;
      std::memset(&data, 0, sizeof(ScsData));
      data.n = static_cast<scs_int>(n);
      data.m = static_cast<scs_int>(m);
      data.P = &p_matrix;
      data.A = &a_matrix;
      data.b = b.data();
      data.c = c.data();

      ScsCone cone;
      std::memset(&cone, 0, sizeof(ScsCone));
      cone.z = static_cast<scs_int>(m_eq);
      cone.l = static_cast<scs_int>(m_ineq);

      ScsSettings settings;
      scs_set_default_settings(&settings);
      settings.verbose = 0;

      std::vector<scs_float> x(n), y(m), s(m);
      ScsSolution scs_solution;
      std::memset(&scs_solution, 0, sizeof(ScsSolution));
      scs_solution.x = x.data();
      scs_solution.y = y.data();
      scs_solution.s = s.data();

      ScsInfo info;
      std::memset(&info, 0, sizeof(ScsInfo));

      const scs_int exitflag = scs(&data, &cone, &settings, &scs_solution, &info);
      if (exitflag != SCS_SOLVED && exitflag != SCS_SOLVED_INACCURATE)
      {
        return false;
      }

      solution.resize(n);
      for (int i = 0; i < n; ++i)
      {
        solution(i) = static_cast<double>(scs_solution.x[i]);
      }
      return true;
    }
  };

  struct ClfQpConfig
  {
    double clf_alpha = 100.0;
    double clf_decay_limit = 0.8;
    double clf_weight_xyz = 100.0;
    double cbf_beta = 1.0;
    double cbf_margin = 0.001;
    double cir_b_max = 0.08;
    double cir_safe_distance = 0.025;
    double cir_critical_distance = 0.015;
    double cir_goal_off_distance = 0.025;
    double cir_goal_on_distance = 0.06;
    double cir_conflict_offset = 0.1;
    double cir_conflict_width = 0.5;
    double cir_alpha_t_normal = 0.12;
    double cir_b_eff_alpha = 0.08;
    double cir_strength_rate_limit = 0.10;
    double cir_activation_on = 0.005;
    double cir_activation_off = 0.001;
    double cir_deactivation_hold = 0.10;
    double cir_theta_min = 0.2618;
    double cir_theta_max = 1.5708;
    double cir_gamma_theta = 4;
    int cir_sign_lock_period = 150;
    double cir_sign_unlock_angle = 1.3090;
    double cir_w_goal_T = 0.50;
    double cir_w_smooth_T = 0.25;
    double cir_w_bias_T = 0.25;
    double rho = 10.0;
    double max_abs_velocity = 1.5;
    double velocity_command_compensation = 2.0;
    double joint_center_gain = 0.5;
    double joint_center_velocity_limit = 0.1;
    double orientation_gain = 10.0;
    double orientation_velocity_limit = 0.05;
    double lambda1 = 0.1;
    double lambda2 = 0.5;
  };

  struct ClfQpDiagnostics
  {
    double clf_value = 0.0;
    double slack = 0.0;
    double position_error_norm = 0.0;
    double orientation_error_norm = 0.0;
    double cbf_value = 0.0;
    double tip_cbf_value = 0.0;
    double link7_cbf_value = 0.0;
    double connector_cbf_value = 0.0;
    double cir_strength = 0.0;
    bool solved = false;
  };

  struct CbfData
  {
    double h = 0.0;
    double dhdt = 0.0;
    Eigen::Matrix<double, 1, kRobotPoseDim> dhdx =
        Eigen::Matrix<double, 1, kRobotPoseDim>::Zero();
  };

  struct JointCbfConstraint
  {
    std::string body_name;
    double h = 0.0;
    double dhdt = 0.0;
    Eigen::RowVectorXd dhdq;
  };

  struct CirData
  {
    Eigen::RowVector3d direction = Eigen::RowVector3d::Zero();
    double strength = 0.0;
    double target_strength = 0.0;
    bool active = false;
  };

  struct TreeCbfEvaluation
  {
    CbfData combined;
    double raw_combined_value = 0.0;
    double forward_value = 0.0;
    double reverse_value = 0.0;
    double forward_weight = 0.0;
    double reverse_weight = 0.0;
    double tree_error_upper = 0.0;
    std::size_t agent_sample_count = 0;
  };

  struct SmoothPoseValue
  {
    double value = 0.0;
    double partial_time = 0.0;
    Eigen::Matrix<double, 1, kRobotPoseDim> gradient =
        Eigen::Matrix<double, 1, kRobotPoseDim>::Zero();
  };

  SmoothPoseValue smoothMinPoseValues(
      const std::vector<SmoothPoseValue> &values,
      double kappa,
      std::vector<double> *output_weights = nullptr)
  {
    if (values.empty())
    {
      throw std::invalid_argument("smoothMinPoseValues requires values.");
    }
    if (!std::isfinite(kappa) || kappa <= 0.0)
    {
      throw std::invalid_argument("smooth-min kappa must be finite and positive.");
    }

    double anchor = std::numeric_limits<double>::infinity();
    for (const SmoothPoseValue &item : values)
    {
      anchor = std::min(anchor, item.value);
    }

    double sum = 0.0;
    std::vector<double> weights(values.size(), 0.0);
    for (std::size_t i = 0; i < values.size(); ++i)
    {
      weights[i] = std::exp(-kappa * (values[i].value - anchor));
      sum += weights[i];
    }

    SmoothPoseValue result;
    result.value = anchor - std::log(sum) / kappa;
    for (std::size_t i = 0; i < values.size(); ++i)
    {
      weights[i] /= sum;
      result.gradient += weights[i] * values[i].gradient;
      result.partial_time += weights[i] * values[i].partial_time;
    }
    if (output_weights)
    {
      *output_weights = weights;
    }
    return result;
  }

  SmoothPoseValue evaluateAgentPointAgainstObstacleTree(
      rokae_demo::halfspace::SmoothHalfspaceCbf &tree,
      const rokae_demo::ConvexCollisionBody &agent,
      const Eigen::Vector3d &local_sample,
      double tree_kappa,
      double safe_distance,
      double *error_upper)
  {
    const Eigen::Vector3d rotated_sample = agent.rotation * local_sample;
    const Eigen::Vector3d world_sample = agent.center + rotated_sample;
    const rokae_demo::halfspace::SmoothTreeResult tree_result =
        tree.evaluate(world_sample, tree_kappa);

    SmoothPoseValue result;
    const double delta =
        std::max(0.0, tree_result.smooth_error_upper) + safe_distance;
    result.value = tree_result.smooth_value - delta;

    Eigen::Matrix<double, 3, kRobotPoseDim> point_pose_jacobian =
        Eigen::Matrix<double, 3, kRobotPoseDim>::Zero();
    point_pose_jacobian.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    point_pose_jacobian.block<3, 3>(0, 3) =
        -rokae_demo::skew(rotated_sample);
    result.gradient = tree_result.gradient.transpose() * point_pose_jacobian;
    if (error_upper)
    {
      *error_upper = tree_result.smooth_error_upper;
    }
    return result;
  }

  SmoothPoseValue evaluateObstaclePointAgainstAgent(
      const rokae_demo::ConvexCollisionBody &agent,
      const Eigen::Vector3d &obstacle_point,
      const Eigen::Vector3d &obstacle_velocity,
      double tree_kappa,
      double safe_distance)
  {
    const int face_count = agent.world_normals.cols();
    std::vector<double> face_values(static_cast<std::size_t>(face_count), 0.0);
    std::vector<Eigen::Matrix<double, 1, kRobotPoseDim>> face_gradients(
        static_cast<std::size_t>(face_count),
        Eigen::Matrix<double, 1, kRobotPoseDim>::Zero());
    std::vector<double> face_time_derivatives(
        static_cast<std::size_t>(face_count), 0.0);

    double anchor = -std::numeric_limits<double>::infinity();
    for (int face = 0; face < face_count; ++face)
    {
      const Eigen::Vector3d normal = agent.world_normals.col(face);
      const Eigen::Vector3d face_point =
          agent.world_face_vertices.col(face);
      const double psi = normal.dot(obstacle_point - face_point);
      face_values[static_cast<std::size_t>(face)] = psi;
      anchor = std::max(anchor, psi);

      const Eigen::Matrix<double, 3, kRobotPoseDim> normal_jacobian =
          agent.normal_pose_jacobians.block<3, kRobotPoseDim>(3 * face, 0);
      const Eigen::Matrix<double, 3, kRobotPoseDim> face_point_jacobian =
          agent.face_vertex_pose_jacobians.block<3, kRobotPoseDim>(3 * face, 0);
      face_gradients[static_cast<std::size_t>(face)] =
          (obstacle_point - face_point).transpose() * normal_jacobian -
          normal.transpose() * face_point_jacobian;
      face_time_derivatives[static_cast<std::size_t>(face)] =
          normal.dot(obstacle_velocity);
    }

    double exponential_sum = 0.0;
    std::vector<double> weights(static_cast<std::size_t>(face_count), 0.0);
    for (int face = 0; face < face_count; ++face)
    {
      weights[static_cast<std::size_t>(face)] =
          std::exp(tree_kappa *
                   (face_values[static_cast<std::size_t>(face)] - anchor));
      exponential_sum += weights[static_cast<std::size_t>(face)];
    }

    SmoothPoseValue result;
    const double smooth_max =
        anchor + std::log(exponential_sum) / tree_kappa;
    const double smooth_max_error =
        std::log(static_cast<double>(face_count)) / tree_kappa;
    result.value = smooth_max - smooth_max_error - safe_distance;
    for (int face = 0; face < face_count; ++face)
    {
      const double weight =
          weights[static_cast<std::size_t>(face)] / exponential_sum;
      result.gradient +=
          weight * face_gradients[static_cast<std::size_t>(face)];
      result.partial_time +=
          weight * face_time_derivatives[static_cast<std::size_t>(face)];
    }
    return result;
  }

  TreeCbfEvaluation computeHalfspaceTreeCbfData(
      rokae_demo::halfspace::SmoothHalfspaceCbf &obstacle_tree,
      const std::vector<rokae_demo::ObstacleInfo> &obstacles,
      const rokae_demo::ConvexCollisionBody &agent,
      const std::vector<Eigen::Vector3d> &local_agent_samples,
      double tree_kappa,
      double sample_kappa,
      double bidirectional_kappa,
      double safe_distance,
      double edge_sample_bias,
      double calibration_offset)
  {
    if (!obstacle_tree.loaded())
    {
      throw std::invalid_argument("Half-space obstacle tree is not loaded.");
    }
    if (obstacles.empty() || local_agent_samples.empty())
    {
      throw std::invalid_argument(
          "Tree CBF requires obstacles and agent boundary samples.");
    }

    std::vector<SmoothPoseValue> forward_samples;
    forward_samples.reserve(local_agent_samples.size());
    double tree_error_upper = 0.0;
    for (const Eigen::Vector3d &local_sample : local_agent_samples)
    {
      double sample_error_upper = 0.0;
      forward_samples.push_back(evaluateAgentPointAgainstObstacleTree(
          obstacle_tree, agent, local_sample, tree_kappa, safe_distance,
          &sample_error_upper));
      tree_error_upper = std::max(tree_error_upper, sample_error_upper);
    }
    SmoothPoseValue forward =
        smoothMinPoseValues(forward_samples, sample_kappa);
    forward.value -= edge_sample_bias;

    std::vector<SmoothPoseValue> reverse_samples;
    std::size_t obstacle_vertex_count = 0;
    for (const rokae_demo::ObstacleInfo &obstacle : obstacles)
    {
      obstacle_vertex_count +=
          static_cast<std::size_t>(obstacle.world_vertices.cols());
    }
    reverse_samples.reserve(obstacle_vertex_count);
    for (const rokae_demo::ObstacleInfo &obstacle : obstacles)
    {
      for (int vertex = 0; vertex < obstacle.world_vertices.cols(); ++vertex)
      {
        reverse_samples.push_back(evaluateObstaclePointAgainstAgent(
            agent, obstacle.world_vertices.col(vertex),
            obstacle.world_vertex_velocities.col(vertex),
            tree_kappa, safe_distance));
      }
    }
    const SmoothPoseValue reverse =
        smoothMinPoseValues(reverse_samples, sample_kappa);

    std::vector<SmoothPoseValue> directions;
    directions.push_back(forward);
    directions.push_back(reverse);
    std::vector<double> direction_weights;
    const SmoothPoseValue combined =
        smoothMinPoseValues(directions, bidirectional_kappa,
                            &direction_weights);

    TreeCbfEvaluation evaluation;
    evaluation.raw_combined_value = combined.value;
    evaluation.combined.h = combined.value + calibration_offset;
    evaluation.combined.dhdx = combined.gradient;
    evaluation.combined.dhdt = combined.partial_time;
    evaluation.forward_value = forward.value;
    evaluation.reverse_value = reverse.value;
    evaluation.forward_weight = direction_weights.at(0);
    evaluation.reverse_weight = direction_weights.at(1);
    evaluation.tree_error_upper = tree_error_upper;
    evaluation.agent_sample_count = local_agent_samples.size();
    return evaluation;
  }

  class ClfQpController
  {
  public:
    explicit ClfQpController(const ClfQpConfig &config) : config_(config) {}

    Eigen::VectorXd computeCommand(const Eigen::VectorXd &q,
                                   const Eigen::VectorXd &q_home,
                                   const Eigen::VectorXd &dq_previous,
                                   const Eigen::Vector3d &position_error,
                                   const Eigen::Vector3d &desired_position_velocity,
                                   const std::vector<JointCbfConstraint> &
                                       cbf_constraints,
                                   const Eigen::MatrixXd &position_jacobian,
                                   const Eigen::MatrixXd &orientation_jacobian,
                                   const Eigen::Vector2d &orientation_error,
                                   const CirData &cir_data,
                                   ClfQpDiagnostics &diagnostics) const
    {
      const int dof = static_cast<int>(q.size());
      const int n_var = dof + 1;
      const int slack_index = dof;

      if (q_home.size() != dof || dq_previous.size() != dof ||
          position_jacobian.rows() != kCartesianTaskDim ||
          position_jacobian.cols() != dof ||
          orientation_jacobian.rows() != kCartesianTaskDim ||
          orientation_jacobian.cols() != dof)
      {
        throw std::invalid_argument("CLF-QP input dimensions are inconsistent.");
      }
      for (const JointCbfConstraint &constraint : cbf_constraints)
      {
        if (constraint.dhdq.size() != dof ||
            !constraint.dhdq.allFinite() ||
            !std::isfinite(constraint.h) ||
            !std::isfinite(constraint.dhdt))
        {
          throw std::invalid_argument(
              "Joint-space CBF constraint is invalid.");
        }
      }

      const Eigen::Matrix3d weight =
          config_.clf_weight_xyz * Eigen::Matrix3d::Identity();
      const double clf_value =
          0.5 * position_error.transpose() * weight * position_error;
      const Eigen::RowVector3d d_v_dx = -position_error.transpose() * weight;
      const double d_v_dt = position_error.transpose() * weight * desired_position_velocity;

      Eigen::VectorXd dq_reference = config_.joint_center_gain * (q_home - q);
      for (int i = 0; i < dof; ++i)
      {
        dq_reference(i) = std::max(-config_.joint_center_velocity_limit,
                                   std::min(config_.joint_center_velocity_limit, dq_reference(i)));
      }

      Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(n_var, n_var);
      hessian.topLeftCorner(dof, dof) =
          (1.0 + config_.lambda1 + config_.lambda2) * Eigen::MatrixXd::Identity(dof, dof);
      hessian(slack_index, slack_index) = 2.0 * config_.rho;

      Eigen::VectorXd gradient = Eigen::VectorXd::Zero(n_var);
      gradient.head(dof) = -dq_reference - config_.lambda2 * dq_previous;

      // Rows: CLF, one row per collision body, CIR, velocity bounds,
      // and sigma >= 0.
      const int cbf_count =
          static_cast<int>(cbf_constraints.size());
      const int cir_row = 1 + cbf_count;
      const int velocity_row = cir_row + 1;
      const int sigma_row = velocity_row + 2 * dof;
      const int inequality_count = sigma_row + 1;
      Eigen::MatrixXd inequality_a =
          Eigen::MatrixXd::Zero(inequality_count, n_var);
      Eigen::VectorXd inequality_b =
          Eigen::VectorXd::Zero(inequality_count);

      inequality_a.block(0, 0, 1, dof) = d_v_dx * position_jacobian;
      inequality_a(0, slack_index) = -1.0;
      inequality_b(0) =
          -d_v_dt - std::min(config_.clf_decay_limit, config_.clf_alpha * clf_value);

      for (int index = 0; index < cbf_count; ++index)
      {
        const JointCbfConstraint &constraint =
            cbf_constraints[static_cast<std::size_t>(index)];
        inequality_a.block(1 + index, 0, 1, dof) =
            -constraint.dhdq;
        inequality_b(1 + index) =
            constraint.dhdt +
            config_.cbf_beta * constraint.h -
            config_.cbf_margin;
      }

      if (cir_data.active)
      {
        inequality_a.block(cir_row, 0, 1, dof) =
            -cir_data.direction * position_jacobian;
        inequality_b(cir_row) = -cir_data.strength;
      }
      else
      {
        // A zero-strength CIR row is not harmless: retaining its direction
        // would still impose T_cir * v >= 0 and can block motion back toward
        // the goal.  Make the row exactly 0 <= 0 while CIR is inactive.
        inequality_a.row(cir_row).setZero();
        inequality_b(cir_row) = 0.0;
      }

      for (int i = 0; i < dof; ++i)
      {
        inequality_a(velocity_row + i, i) = 1.0;
        inequality_b(velocity_row + i) = config_.max_abs_velocity;

        inequality_a(velocity_row + dof + i, i) = -1.0;
        inequality_b(velocity_row + dof + i) = config_.max_abs_velocity;
      }

      inequality_a(sigma_row, slack_index) = -1.0;
      inequality_b(sigma_row) = 0.0;

      Eigen::MatrixXd equality_a = Eigen::MatrixXd::Zero(2, n_var);
      Eigen::VectorXd equality_b = Eigen::VectorXd::Zero(2);
      equality_a.block(0, 0, 2, dof) = orientation_jacobian.topRows(2);
      equality_b = config_.orientation_gain * orientation_error;
      for (int i = 0; i < equality_b.size(); ++i)
      {
        equality_b(i) = std::max(-config_.orientation_velocity_limit,
                                 std::min(config_.orientation_velocity_limit, equality_b(i)));
      }

      Eigen::VectorXd solution;
      diagnostics.clf_value = clf_value;
      diagnostics.position_error_norm = position_error.norm();
      diagnostics.orientation_error_norm = orientation_error.norm();
      diagnostics.cbf_value =
          cbf_constraints.empty()
              ? 1000.0
              : cbf_constraints.front().h;
      for (const JointCbfConstraint &constraint : cbf_constraints)
      {
        diagnostics.cbf_value =
            std::min(diagnostics.cbf_value, constraint.h);
      }
      diagnostics.cir_strength = cir_data.strength;
      diagnostics.solved =
          solver_.solve(hessian, gradient, equality_a, equality_b, inequality_a, inequality_b, solution);

      if (!diagnostics.solved || solution.size() != n_var)
      {
        diagnostics.slack = std::numeric_limits<double>::quiet_NaN();
        return Eigen::VectorXd::Zero(dof);
      }

      diagnostics.slack = solution(slack_index);
      return solution.head(dof);
    }

  private:
    ClfQpConfig config_;
    ScsQpSolver solver_;
  };

  class ER7pClfQpNode
  {
  public:
    ER7pClfQpNode(ros::NodeHandle &nh, ros::NodeHandle &pnh)
        : nh_(nh), pnh_(pnh), controller_config_(loadControllerConfig(pnh)), controller_(controller_config_)
    {
      pnh_.param<std::string>("joint_state_topic", joint_state_topic_, "/joint_states");
      pnh_.param<std::string>("controller_command_topic", command_topic_,
                              "/joint_group_velocity_controller/command");
      pnh_.param<std::string>("target_topic", target_topic_, std::string("/er7p_clf_target"));
      pnh_.param<std::string>("planning_group", planning_group_, std::string("rokae_arm"));
      pnh_.param<std::string>("robot_description", robot_description_, std::string("robot_description"));
      pnh_.param<std::string>("tip_link", tip_link_, std::string());
      pnh_.param<std::string>(
          "link7_collision_link", link7_collision_link_,
          std::string("xMatePro7_link7"));
      pnh_.param<double>("publish_rate", publish_rate_, 100.0);
      pnh_.param<double>("joint_state_timeout", joint_state_timeout_, 0.1);
      pnh_.param<double>("goal_tolerance", goal_tolerance_, 0.002);
      pnh_.param<double>("desired_speed_limit", desired_speed_limit_, 0.12);
      pnh_.param<double>("desired_speed_gain", desired_speed_gain_, 3.0);
      pnh_.param<double>("preview_distance_max", preview_distance_max_, 0.08);
      pnh_.param<double>("preview_distance_min", preview_distance_min_, 0.015);
      pnh_.param<double>(
          "preview_reference_natural_frequency",
          preview_reference_natural_frequency_, 4.0);
      pnh_.param<double>(
          "preview_reference_damping_ratio",
          preview_reference_damping_ratio_, 1.0);
      pnh_.param<double>(
          "preview_reference_acceleration_limit",
          preview_reference_acceleration_limit_, 0.15);
      pnh_.param<bool>("enable_position_init", enable_position_init_, true);
      pnh_.param<bool>("enable_safety_constraints", enable_safety_constraints_, false);
      pnh_.param<std::string>("halfspace_cbf_tree_path",
                              halfspace_cbf_tree_path_, std::string());
      pnh_.param<double>("halfspace_cbf_tree_kappa",
                         halfspace_cbf_tree_kappa_, 200.0);
      pnh_.param<double>("halfspace_cbf_sample_kappa",
                         halfspace_cbf_sample_kappa_, 200.0);
      pnh_.param<double>("halfspace_cbf_bidirectional_kappa",
                         halfspace_cbf_bidirectional_kappa_, 200.0);
      pnh_.param<double>("halfspace_cbf_safe_distance",
                         halfspace_cbf_safe_distance_, 0.001);
      pnh_.param<double>("halfspace_cbf_edge_sample_spacing",
                         halfspace_cbf_edge_sample_spacing_, 0.01);
      pnh_.param<double>("halfspace_cbf_edge_sample_bias",
                         halfspace_cbf_edge_sample_bias_, 0.0051);
      pnh_.param<double>("halfspace_cbf_calibration_offset",
                         halfspace_cbf_calibration_offset_, 0.016063286);
      pnh_.param<bool>("link7_cbf_enabled",
                       link7_cbf_enabled_, true);
      pnh_.param<bool>("link7_cbf_enforce",
                       link7_cbf_enforce_, false);
      pnh_.param<double>("link7_cbf_tree_kappa",
                         link7_cbf_tree_kappa_, 200.0);
      pnh_.param<double>("link7_cbf_sample_kappa",
                         link7_cbf_sample_kappa_, 200.0);
      pnh_.param<double>("link7_cbf_bidirectional_kappa",
                         link7_cbf_bidirectional_kappa_, 200.0);
      pnh_.param<double>("link7_prism_half_length",
                         link7_prism_half_length_, 0.068468724);
      pnh_.param<double>("link7_prism_yaw",
                         link7_prism_yaw_, 0.0);
      pnh_.param<double>("link7_cbf_edge_sample_spacing",
                         link7_cbf_edge_sample_spacing_, 0.01);
      pnh_.param<double>("link7_cbf_edge_sample_bias",
                         link7_cbf_edge_sample_bias_, 0.0051);
      pnh_.param<double>("link7_cbf_calibration_offset",
                         link7_cbf_calibration_offset_, 0.014346937);
      pnh_.param<bool>("connector_cbf_enabled",
                       connector_cbf_enabled_, true);
      pnh_.param<bool>("connector_cbf_enforce",
                       connector_cbf_enforce_, false);
      pnh_.param<double>("connector_cbf_calibration_offset",
                         connector_cbf_calibration_offset_,
                         0.014881105);
      pnh_.param<bool>("visualize_collision_bodies",
                       visualize_collision_bodies_, true);
      pnh_.param<std::string>(
          "collision_marker_topic", collision_marker_topic_,
          std::string("/er7p_link_collision_bodies"));
      pnh_.param<double>("collision_marker_rate",
                         collision_marker_rate_, 10.0);
      pnh_.param<double>("init_joint_tolerance", init_joint_tolerance_, 0.01);
      pnh_.param<double>("init_hold_time", init_hold_time_, 0.5);
      pnh_.param<double>("init_velocity_gain", init_velocity_gain_, 1.2);
      pnh_.param<double>("init_max_abs_velocity", init_max_abs_velocity_, 0.6);
      pnh_.param<double>("init_joint_deadband", init_joint_deadband_, 0.004);
      pnh_.param<double>("init_velocity_filter_cutoff", init_velocity_filter_cutoff_, 20.0);
      pnh_.param<std::string>(
          "pose_log_path", pose_log_path_,
          std::string("/home/yjj/er7p_link_avoidance_pose_log.txt"));
      pnh_.param<std::string>("paper_log_path", paper_log_path_,
                              std::string("/home/yjj/rokae_ros_ws/"
                                          "paper_link_avoidance_cbf.txt"));
      if (!std::isfinite(joint_state_timeout_) || joint_state_timeout_ <= 0.0)
      {
        throw std::invalid_argument("joint_state_timeout must be finite and positive.");
      }
      if (!std::isfinite(preview_reference_natural_frequency_) ||
          preview_reference_natural_frequency_ <= 0.0 ||
          !std::isfinite(preview_reference_damping_ratio_) ||
          preview_reference_damping_ratio_ < 0.0 ||
          !std::isfinite(preview_reference_acceleration_limit_) ||
          preview_reference_acceleration_limit_ <= 0.0 ||
          !std::isfinite(
              controller_config_.cir_strength_rate_limit) ||
          controller_config_.cir_strength_rate_limit <= 0.0 ||
          !std::isfinite(controller_config_.cir_activation_on) ||
          !std::isfinite(controller_config_.cir_activation_off) ||
          !std::isfinite(controller_config_.cir_deactivation_hold) ||
          controller_config_.cir_activation_off < 0.0 ||
          controller_config_.cir_activation_on <=
              controller_config_.cir_activation_off ||
          controller_config_.cir_activation_on >
              controller_config_.cir_b_max ||
          controller_config_.cir_deactivation_hold < 0.0 ||
          !std::isfinite(
              controller_config_.velocity_command_compensation) ||
          controller_config_.velocity_command_compensation <
              1.0)
      {
        throw std::invalid_argument(
            "Smooth preview-reference, CIR activation/rate-limit "
            "parameters, or velocity command compensation, "
            "are invalid.");
      }
      if (!std::isfinite(halfspace_cbf_calibration_offset_))
      {
        throw std::invalid_argument(
            "halfspace_cbf_calibration_offset must be finite.");
      }

      const std::vector<double> default_init_joint_position = {
          -0.5235987755982988, -0.7853981633974483, 0.0, -2.356194490192345,
          0.0, 1.5707963267948966, 0.7853981633974483};
      init_joint_position_ =
          toEigen(readVectorParam(pnh_, "init_joint_position", default_init_joint_position));

      const std::vector<double> default_target_offset = {0.1, 0.25, 0.0};
      target_offset_ = toEigen(readVectorParam(pnh_, "target_offset", default_target_offset));

      const std::vector<double> tip_body_offset = readVectorParam(
          pnh_, "tip_body_offset", {0.0, 0.0, 0.15});
      if (tip_body_offset.size() != 3)
      {
        throw std::invalid_argument(
            "tip_body_offset must contain exactly three values.");
      }
      tip_body_offset_local_ =
          Eigen::Vector3d(tip_body_offset[0], tip_body_offset[1],
                          tip_body_offset[2]);

      const std::vector<double> link7_center = readVectorParam(
          pnh_, "link7_prism_center",
          {0.0, 0.026536826, -0.063468724});
      if (link7_center.size() != 3)
      {
        throw std::invalid_argument(
            "link7_prism_center must contain exactly three values.");
      }
      link7_prism_center_local_ =
          Eigen::Vector3d(link7_center[0], link7_center[1],
                          link7_center[2]);
      link7_prism_side_offsets_ = readVectorParam(
          pnh_, "link7_prism_side_offsets",
          {0.050030534, 0.065716822, 0.077736830, 0.065713116,
           0.050017891, 0.068798231, 0.077736830, 0.068793990});
      if (link7_prism_side_offsets_.size() != 8)
      {
        throw std::invalid_argument(
            "link7_prism_side_offsets must contain exactly eight values.");
      }
      const std::vector<double> connector_center = readVectorParam(
          pnh_, "connector_box_center", {0.0, 0.0, 0.0625});
      const std::vector<double> connector_half_extents = readVectorParam(
          pnh_, "connector_box_half_extents",
          {0.025, 0.025, 0.0575});
      if (connector_center.size() != 3 ||
          connector_half_extents.size() != 3)
      {
        throw std::invalid_argument(
            "connector_box_center and connector_box_half_extents "
            "must each contain exactly three values.");
      }
      connector_box_center_local_ =
          Eigen::Vector3d(
              connector_center[0], connector_center[1],
              connector_center[2]);
      connector_box_half_extents_ =
          Eigen::Vector3d(
              connector_half_extents[0], connector_half_extents[1],
              connector_half_extents[2]);

      const std::vector<double> target_position_param =
          readVectorParam(pnh_, "target_position", std::vector<double>());
      if (target_position_param.size() == kCartesianTaskDim)
      {
        target_position_ = toEigen(target_position_param);
        target_initialized_ = true;
      }

      external_desired_position_velocity_.setZero();

      loadRobotModel();
      initializeObstacleInfo();

      command_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(command_topic_, 1);
      if (visualize_collision_bodies_)
      {
        collision_marker_pub_ =
            nh_.advertise<visualization_msgs::MarkerArray>(
                collision_marker_topic_, 1, true);
      }
      joint_state_sub_ = nh_.subscribe(joint_state_topic_, 1, &ER7pClfQpNode::jointStateCallback, this);
      target_sub_ = nh_.subscribe(target_topic_, 1, &ER7pClfQpNode::targetCallback, this);

      ROS_INFO_STREAM("CLF-QP velocity controller ready. Group: " << planning_group_
                                                                  << ", tip: " << tip_link_
                                                                  << ", joints: [" << joinNames(joint_names_) << "]"
                                                                  << ", fixed command compensation="
                                                                  << controller_config_.velocity_command_compensation
                                                                  << "x.");
    }

    void spin()
    {
      ros::Rate rate(publish_rate_);
      while (ros::ok())
      {
        ros::spinOnce();
        update();
        rate.sleep();
      }
      publishZeroCommand();
      if (pose_log_file_.is_open())
      {
        pose_log_file_.close();
        ROS_INFO("Pose log closed.");
      }
      if (paper_log_file_.is_open())
      {
        paper_log_file_.close();
        ROS_INFO("Paper log closed.");
      }
    }

  private:
    enum class Stage
    {
      kWaitingForState,
      kPositionInit,
      kClfTracking
    };

    static ClfQpConfig loadControllerConfig(const ros::NodeHandle &pnh)
    {
      ClfQpConfig config;
      pnh.param<double>("clf_alpha", config.clf_alpha, config.clf_alpha);
      pnh.param<double>("clf_decay_limit", config.clf_decay_limit, config.clf_decay_limit);
      pnh.param<double>("clf_weight_xyz", config.clf_weight_xyz, config.clf_weight_xyz);
      pnh.param<double>("cbf_beta", config.cbf_beta, config.cbf_beta);
      pnh.param<double>("cbf_margin", config.cbf_margin, config.cbf_margin);
      pnh.param<double>("cir_b_max", config.cir_b_max, config.cir_b_max);
      pnh.param<double>("cir_safe_distance", config.cir_safe_distance, config.cir_safe_distance);
      pnh.param<double>("cir_critical_distance", config.cir_critical_distance,
                        config.cir_critical_distance);
      pnh.param<double>("cir_goal_off_distance", config.cir_goal_off_distance,
                        config.cir_goal_off_distance);
      pnh.param<double>("cir_goal_on_distance", config.cir_goal_on_distance,
                        config.cir_goal_on_distance);
      pnh.param<double>("cir_conflict_offset", config.cir_conflict_offset,
                        config.cir_conflict_offset);
      pnh.param<double>("cir_conflict_width", config.cir_conflict_width,
                        config.cir_conflict_width);
      pnh.param<double>("cir_alpha_t_normal", config.cir_alpha_t_normal,
                        config.cir_alpha_t_normal);
      pnh.param<double>("cir_b_eff_alpha", config.cir_b_eff_alpha, config.cir_b_eff_alpha);
      pnh.param<double>(
          "cir_strength_rate_limit",
          config.cir_strength_rate_limit,
          config.cir_strength_rate_limit);
      pnh.param<double>(
          "cir_activation_on",
          config.cir_activation_on,
          config.cir_activation_on);
      pnh.param<double>(
          "cir_activation_off",
          config.cir_activation_off,
          config.cir_activation_off);
      pnh.param<double>(
          "cir_deactivation_hold",
          config.cir_deactivation_hold,
          config.cir_deactivation_hold);
      pnh.param<double>("cir_theta_min", config.cir_theta_min, config.cir_theta_min);
      pnh.param<double>("cir_theta_max", config.cir_theta_max, config.cir_theta_max);
      pnh.param<double>("cir_gamma_theta", config.cir_gamma_theta, config.cir_gamma_theta);
      pnh.param<int>("cir_sign_lock_period", config.cir_sign_lock_period,
                     config.cir_sign_lock_period);
      pnh.param<double>("cir_sign_unlock_angle", config.cir_sign_unlock_angle,
                        config.cir_sign_unlock_angle);
      pnh.param<double>("cir_w_goal_T", config.cir_w_goal_T, config.cir_w_goal_T);
      pnh.param<double>("cir_w_smooth_T", config.cir_w_smooth_T, config.cir_w_smooth_T);
      pnh.param<double>("cir_w_bias_T", config.cir_w_bias_T, config.cir_w_bias_T);
      pnh.param<double>("rho", config.rho, config.rho);
      pnh.param<double>("max_abs_velocity", config.max_abs_velocity, config.max_abs_velocity);
      pnh.param<double>(
          "velocity_command_compensation",
          config.velocity_command_compensation,
          config.velocity_command_compensation);
      pnh.param<double>("joint_center_gain", config.joint_center_gain, config.joint_center_gain);
      pnh.param<double>("joint_center_velocity_limit", config.joint_center_velocity_limit,
                        config.joint_center_velocity_limit);
      pnh.param<double>("orientation_gain", config.orientation_gain, config.orientation_gain);
      pnh.param<double>("orientation_velocity_limit", config.orientation_velocity_limit,
                        config.orientation_velocity_limit);
      pnh.param<double>("lambda1", config.lambda1, config.lambda1);
      pnh.param<double>("lambda2", config.lambda2, config.lambda2);
      return config;
    }

    void loadRobotModel()
    {
      robot_model_loader::RobotModelLoader loader(robot_description_);
      robot_model_ = loader.getModel();
      if (!robot_model_)
      {
        throw std::runtime_error("Failed to load robot model from parameter '" +
                                 robot_description_ + "'.");
      }

      joint_model_group_ = robot_model_->getJointModelGroup(planning_group_);
      if (!joint_model_group_)
      {
        throw std::runtime_error("MoveIt group '" + planning_group_ + "' was not found.");
      }

      joint_names_ = joint_model_group_->getVariableNames();
      if (joint_names_.empty())
      {
        throw std::runtime_error("MoveIt group '" + planning_group_ + "' has no joints.");
      }

      if (tip_link_.empty())
      {
        const std::vector<std::string> &link_names = joint_model_group_->getLinkModelNames();
        if (link_names.empty())
        {
          throw std::runtime_error("MoveIt group '" + planning_group_ + "' has no links.");
        }
        tip_link_ = link_names.back();
      }

      tip_link_model_ = robot_model_->getLinkModel(tip_link_);
      if (!tip_link_model_)
      {
        throw std::runtime_error("Tip link '" + tip_link_ + "' was not found.");
      }
      link7_link_model_ =
          robot_model_->getLinkModel(link7_collision_link_);
      if ((link7_cbf_enabled_ || connector_cbf_enabled_) &&
          !link7_link_model_)
      {
        throw std::runtime_error(
            "Link7 collision link '" + link7_collision_link_ +
            "' was not found.");
      }

      robot_state_.reset(new robot_state::RobotState(robot_model_));
      robot_state_->setToDefaultValues();

      joint_position_.resize(static_cast<int>(joint_names_.size()));
      joint_velocity_.resize(static_cast<int>(joint_names_.size()));
      home_position_.resize(static_cast<int>(joint_names_.size()));
      joint_position_.setZero();
      joint_velocity_.setZero();
      home_position_.setZero();
    }

    void initializeObstacleInfo()
    {
      obstacles_ = makeLinkAvoidanceObstacleInfos();
      tip_body_ = rokae_demo::makeBoxCollisionBody(
          "tip_body", tip_link_,
          Eigen::Vector3d(0.08, 0.025, 0.03),
          tip_body_offset_local_);
      if (link7_cbf_enabled_)
      {
        std::vector<double> side_angles(
            link7_prism_side_offsets_.size(), 0.0);
        const double full_turn = 2.0 * std::acos(-1.0);
        for (std::size_t side = 0;
             side < side_angles.size(); ++side)
        {
          side_angles[side] =
              link7_prism_yaw_ +
              full_turn * static_cast<double>(side) /
                  static_cast<double>(side_angles.size());
        }
        link7_body_ =
            rokae_demo::makeIrregularPrismCollisionBody(
                "link7_irregular_octagonal_prism",
                link7_collision_link_, link7_prism_center_local_,
                side_angles, link7_prism_side_offsets_,
                link7_prism_half_length_);
      }
      if (connector_cbf_enabled_)
      {
        connector_body_ = rokae_demo::makeBoxCollisionBody(
            "link7_tip_rectangular_connector",
            link7_collision_link_, connector_box_half_extents_,
            connector_box_center_local_);
      }
      if (halfspace_cbf_tree_kappa_ <= 0.0 ||
          halfspace_cbf_sample_kappa_ <= 0.0 ||
          halfspace_cbf_bidirectional_kappa_ <= 0.0 ||
          halfspace_cbf_safe_distance_ < 0.0 ||
          halfspace_cbf_edge_sample_spacing_ <= 0.0 ||
          halfspace_cbf_edge_sample_bias_ <
              0.5 * halfspace_cbf_edge_sample_spacing_ ||
          (link7_cbf_enabled_ &&
           (link7_prism_side_offsets_.size() != 8 ||
            std::any_of(
                link7_prism_side_offsets_.begin(),
                link7_prism_side_offsets_.end(),
                [](double offset)
                {
                  return !std::isfinite(offset) || offset <= 0.0;
                }) ||
            link7_prism_half_length_ <= 0.0 ||
            link7_cbf_tree_kappa_ <= 0.0 ||
            link7_cbf_sample_kappa_ <= 0.0 ||
            link7_cbf_bidirectional_kappa_ <= 0.0 ||
            link7_cbf_edge_sample_spacing_ <= 0.0 ||
            link7_cbf_edge_sample_bias_ <
                0.5 * link7_cbf_edge_sample_spacing_ ||
            !std::isfinite(link7_cbf_calibration_offset_))) ||
          (connector_cbf_enabled_ &&
           ((connector_box_half_extents_.array() <= 0.0).any() ||
            !connector_box_half_extents_.allFinite() ||
            !connector_box_center_local_.allFinite() ||
            !std::isfinite(connector_cbf_calibration_offset_))))
      {
        throw std::runtime_error(
            "Invalid collision-body or half-space CBF parameters.");
      }
      tip_boundary_samples_local_ =
          rokae_demo::makeBoundarySamples(
              tip_body_, halfspace_cbf_edge_sample_spacing_);
      if (link7_cbf_enabled_)
      {
        link7_boundary_samples_local_ =
            rokae_demo::makeBoundarySamples(
                link7_body_, link7_cbf_edge_sample_spacing_);
      }
      if (connector_cbf_enabled_)
      {
        connector_boundary_samples_local_ =
            rokae_demo::makeBoundarySamples(
                connector_body_, link7_cbf_edge_sample_spacing_);
      }

      if (!halfspace_cbf_tree_path_.empty())
      {
        std::string tree_error;
        if (!halfspace_cbf_tree_.loadSimplifiedTree(
                halfspace_cbf_tree_path_, &tree_error))
        {
          throw std::runtime_error(
              "Failed to load simplified half-space CBF tree '" +
              halfspace_cbf_tree_path_ + "': " + tree_error);
        }
        ROS_INFO_STREAM(
            "Loaded simplified half-space CBF tree: "
            << halfspace_cbf_tree_path_
            << ", leaves=" << halfspace_cbf_tree_.leafCount()
            << ", nodes=" << halfspace_cbf_tree_.nodeCount()
            << ", tip samples="
            << tip_boundary_samples_local_.size()
            << ", link7 samples="
            << link7_boundary_samples_local_.size()
            << ", connector samples="
            << connector_boundary_samples_local_.size());
      }
      else if (enable_safety_constraints_)
      {
        throw std::runtime_error(
            "halfspace_cbf_tree_path is required when safety constraints "
            "are enabled.");
      }

      ROS_INFO_STREAM("Loaded " << obstacles_.size()
                                << " obstacle boxes for bidirectional tree-CBF geometry.");
      for (const rokae_demo::ObstacleInfo &obstacle : obstacles_)
      {
        ROS_INFO_STREAM(obstacle.name << " center=[" << obstacle.center.transpose()
                                      << "], half_extents=[" << obstacle.half_extents.transpose() << "]");
      }
      ROS_INFO_STREAM(
          "Loaded tip collision box with "
          << tip_body_.body_vertices.cols() << " vertices and "
          << tip_boundary_samples_local_.size() << " boundary samples; "
          << "local_center=[" << tip_body_offset_local_.transpose()
          << "], "
          << "kappa(tree/sample/bidirectional)="
          << halfspace_cbf_tree_kappa_ << "/"
          << halfspace_cbf_sample_kappa_ << "/"
          << halfspace_cbf_bidirectional_kappa_
          << ", edge_spacing=" << halfspace_cbf_edge_sample_spacing_
          << ", edge_bias=" << halfspace_cbf_edge_sample_bias_
          << ", calibration_offset="
          << halfspace_cbf_calibration_offset_ << ".");
      if (link7_cbf_enabled_)
      {
        ROS_INFO_STREAM(
            "Loaded link7 irregular octagonal prism on '"
            << link7_collision_link_ << "': center=["
            << link7_prism_center_local_.transpose()
            << "], side_offsets=["
            << Eigen::Map<const Eigen::VectorXd>(
                   link7_prism_side_offsets_.data(),
                   link7_prism_side_offsets_.size())
                   .transpose()
            << "], half_length=" << link7_prism_half_length_
            << ", samples="
            << link7_boundary_samples_local_.size()
            << ", kappas=["
            << link7_cbf_tree_kappa_ << " "
            << link7_cbf_sample_kappa_ << " "
            << link7_cbf_bidirectional_kappa_ << "]"
            << ", edge_bias=" << link7_cbf_edge_sample_bias_
            << ", calibration=" << link7_cbf_calibration_offset_
            << ", enforce="
            << (link7_cbf_enforce_ ? "true" : "false"));
      }
      if (connector_cbf_enabled_)
      {
        ROS_INFO_STREAM(
            "Loaded rectangular link7-tip connector on '"
            << link7_collision_link_ << "': center=["
            << connector_box_center_local_.transpose()
            << "], half_extents=["
            << connector_box_half_extents_.transpose()
            << "], samples="
            << connector_boundary_samples_local_.size()
            << ", kappas=["
            << link7_cbf_tree_kappa_ << " "
            << link7_cbf_sample_kappa_ << " "
            << link7_cbf_bidirectional_kappa_ << "]"
            << ", calibration="
            << connector_cbf_calibration_offset_
            << ", enforce="
            << (connector_cbf_enforce_ ? "true" : "false"));
      }

      pose_log_file_.open(pose_log_path_);
      if (pose_log_file_.is_open())
      {
        pose_log_file_ << std::fixed << std::setprecision(6);
        pose_log_file_ << "# timestamp tip_px tip_py tip_pz tip_r11 tip_r12 tip_r13 tip_r21 tip_r22 tip_r23 tip_r31 tip_r32 tip_r33"
                       << " link7_px link7_py link7_pz link7_r11 link7_r12 link7_r13 link7_r21 link7_r22 link7_r23 link7_r31 link7_r32 link7_r33";
        for (const rokae_demo::ObstacleInfo &obstacle : obstacles_)
        {
          pose_log_file_ << " " << obstacle.name << "_cx " << obstacle.name << "_cy " << obstacle.name << "_cz "
                         << obstacle.name << "_hx " << obstacle.name << "_hy " << obstacle.name << "_hz";
        }
        pose_log_file_ << "\n";
        ROS_INFO_STREAM("Pose log opened: " << pose_log_path_);
      }
      else
      {
        ROS_WARN_STREAM("Failed to open pose log file: " << pose_log_path_);
      }

      paper_log_file_.open(paper_log_path_);
      if (paper_log_file_.is_open())
      {
        paper_log_file_ << std::fixed << std::setprecision(6);
        paper_log_file_ << "# timestamp";
        for (const std::string &joint_name : joint_names_)
        {
          paper_log_file_ << " " << joint_name << "_velocity";
        }
        paper_log_file_ << " clf_V cbf_h tip_cbf_h link7_cbf_h"
                        << " connector_cbf_h"
                        << " sigma guide_Tx guide_Ty guide_Tz"
                        << " cir_active cir_strength"
                        << " cir_directional_velocity"
                        << " cir_target_strength"
                        << " ref_px ref_py ref_pz"
                        << " ref_vx ref_vy ref_vz"
                        << " ref_ax ref_ay ref_az\n";
        ROS_INFO_STREAM("Paper log opened: " << paper_log_path_);
      }
      else
      {
        ROS_WARN_STREAM("Failed to open paper log file: " << paper_log_path_);
      }
    }

    void jointStateCallback(const sensor_msgs::JointStateConstPtr &msg)
    {
      if (msg->name.empty() || msg->position.empty())
      {
        return;
      }

      for (std::size_t joint_index = 0; joint_index < joint_names_.size(); ++joint_index)
      {
        const std::string &joint_name = joint_names_[joint_index];
        const std::vector<std::string>::const_iterator it =
            std::find(msg->name.begin(), msg->name.end(), joint_name);
        if (it == msg->name.end())
        {
          ROS_WARN_THROTTLE(2.0, "Joint state is missing joint '%s'.", joint_name.c_str());
          return;
        }

        const std::size_t msg_index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
        if (msg_index >= msg->position.size())
        {
          return;
        }

        joint_position_(static_cast<int>(joint_index)) = msg->position[msg_index];
        if (msg_index < msg->velocity.size())
        {
          joint_velocity_(static_cast<int>(joint_index)) = msg->velocity[msg_index];
        }
      }

      last_joint_state_wall_time_ = ros::WallTime::now();
      updateRobotState();

      if (!have_state_)
      {
        have_state_ = true;
        if (enable_position_init_)
        {
          if (init_joint_position_.size() != joint_position_.size())
          {
            throw std::runtime_error("init_joint_position size does not match robot DOF.");
          }
          stage_ = Stage::kPositionInit;
          init_reached_since_ = ros::Time(0);
          last_init_filter_time_ = ros::Time(0);
          init_filtered_velocity_ = Eigen::VectorXd::Zero(joint_position_.size());
          ROS_INFO_STREAM("Starting velocity initialization to q_init.");
        }
        else
        {
          initializeTrackingReference();
          last_scene_update_time_ = ros::Time(0);
          stage_ = Stage::kClfTracking;
        }
      }
    }

    void targetCallback(const std_msgs::Float64MultiArrayConstPtr &msg)
    {
      if (msg->data.size() < kCartesianTaskDim)
      {
        ROS_WARN_THROTTLE(2.0, "Target topic requires at least 3 values: x y z.");
        return;
      }

      for (int i = 0; i < kCartesianTaskDim; ++i)
      {
        target_position_(i) = msg->data[static_cast<std::size_t>(i)];
      }

      if (!target_initialized_)
      {
        ROS_INFO("Target set: destination=[%.4f, %.4f, %.4f]",
                 target_position_.x(), target_position_.y(), target_position_.z());
      }
      target_initialized_ = true;

      use_external_desired_velocity_ = false;
      external_desired_position_velocity_.setZero();
      if (msg->data.size() >= 2 * kCartesianTaskDim)
      {
        for (int i = 0; i < kCartesianTaskDim; ++i)
        {
          external_desired_position_velocity_(i) =
              msg->data[static_cast<std::size_t>(kCartesianTaskDim + i)];
        }
        use_external_desired_velocity_ = true;
      }
    }

    void update()
    {
      if (!have_state_)
      {
        return;
      }

      const double joint_state_age =
          (ros::WallTime::now() - last_joint_state_wall_time_).toSec();
      if (joint_state_timeout_fault_ || joint_state_age > joint_state_timeout_)
      {
        publishZeroCommand();
        if (!joint_state_timeout_fault_)
        {
          joint_state_timeout_fault_ = true;
          ROS_ERROR(
              "Joint-state watchdog tripped: no complete state for %.3f s "
              "(limit %.3f s). Publishing zero velocity; fault is latched "
              "until this node is restarted.",
              joint_state_age, joint_state_timeout_);
        }
        return;
      }

      updateRobotState();

      if (!initial_pose_printed_)
      {
        initial_pose_printed_ = true;
        const Eigen::Vector3d tip_pos = currentTipPosition();
        const Eigen::Matrix3d tip_rot = currentTipRotation();
        ROS_INFO("Initial tip pose: position=[%.4f, %.4f, %.4f]", tip_pos.x(), tip_pos.y(), tip_pos.z());
        ROS_INFO("  rotation matrix: [%.4f, %.4f, %.4f]", tip_rot(0, 0), tip_rot(0, 1), tip_rot(0, 2));
        ROS_INFO("                   [%.4f, %.4f, %.4f]", tip_rot(1, 0), tip_rot(1, 1), tip_rot(1, 2));
        ROS_INFO("                   [%.4f, %.4f, %.4f]", tip_rot(2, 0), tip_rot(2, 1), tip_rot(2, 2));
      }

      if (enable_safety_constraints_)
      {
        updateSceneInfo();
      }

      if (stage_ == Stage::kPositionInit)
      {
        publishCollisionMarkers(
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity());
        updatePositionInitialization();
        return;
      }

      if (stage_ != Stage::kClfTracking || !target_initialized_)
      {
        return;
      }

      const Eigen::Vector3d position = currentTipPosition();
      const Eigen::Vector3d goal_error = target_position_ - position;

      if (goal_error.norm() <= goal_tolerance_)
      {
        preview_reference_.reset(position);
        last_preview_reference_time_ = ros::Time::now();
        publishZeroCommand();
        const Eigen::Matrix3d tip_rot = currentTipRotation();
        ROS_INFO_THROTTLE(2.0, "CLF-QP target reached. Final pose: position=[%.4f, %.4f, %.4f], error=%.5f m",
                          position.x(), position.y(), position.z(), goal_error.norm());
        ROS_INFO_THROTTLE(2.0, "  rotation matrix: [%.4f, %.4f, %.4f]", tip_rot(0, 0), tip_rot(0, 1), tip_rot(0, 2));
        ROS_INFO_THROTTLE(2.0, "                   [%.4f, %.4f, %.4f]", tip_rot(1, 0), tip_rot(1, 1), tip_rot(1, 2));
        ROS_INFO_THROTTLE(2.0, "                   [%.4f, %.4f, %.4f]", tip_rot(2, 0), tip_rot(2, 1), tip_rot(2, 2));
        return;
      }

      Eigen::Vector3d position_error = Eigen::Vector3d::Zero();
      Eigen::Vector3d desired_position_velocity = Eigen::Vector3d::Zero();
      computePreviewReference(
          position, goal_error, position_error,
          desired_position_velocity);

      Eigen::MatrixXd jacobian;
      robot_state_->getJacobian(joint_model_group_, tip_link_model_, Eigen::Vector3d::Zero(),
                                jacobian);
      CbfData tip_cbf_data = makeInactiveCbfData();
      CbfData link7_cbf_data = makeInactiveCbfData();
      CbfData connector_cbf_data = makeInactiveCbfData();
      std::vector<JointCbfConstraint> cbf_constraints;
      if (enable_safety_constraints_)
      {
        const TreeCbfEvaluation tip_evaluation =
            computeHalfspaceTreeCbfData(
                halfspace_cbf_tree_, obstacles_, tip_body_,
                tip_boundary_samples_local_, halfspace_cbf_tree_kappa_,
                halfspace_cbf_sample_kappa_,
                halfspace_cbf_bidirectional_kappa_,
                halfspace_cbf_safe_distance_,
                halfspace_cbf_edge_sample_bias_,
                halfspace_cbf_calibration_offset_);
        tip_cbf_data = tip_evaluation.combined;
        JointCbfConstraint tip_constraint;
        tip_constraint.body_name = tip_body_.name;
        tip_constraint.h = tip_cbf_data.h;
        tip_constraint.dhdt = tip_cbf_data.dhdt;
        tip_constraint.dhdq =
            tip_cbf_data.dhdx * jacobian;
        cbf_constraints.push_back(tip_constraint);
        ROS_INFO_THROTTLE(
            0.5,
            "Tip tree CBF: combined=%.6f, raw=%.6f, calibration=%.6f, "
            "A->B=%.6f, B->A=%.6f, "
            "weights=[%.3f %.3f], |grad_q|=%.6f, samples=%zu",
            tip_evaluation.combined.h,
            tip_evaluation.raw_combined_value,
            halfspace_cbf_calibration_offset_,
            tip_evaluation.forward_value,
            tip_evaluation.reverse_value,
            tip_evaluation.forward_weight,
            tip_evaluation.reverse_weight,
            tip_constraint.dhdq.norm(),
            tip_evaluation.agent_sample_count);

        if (link7_cbf_enabled_ || connector_cbf_enabled_)
        {
          Eigen::MatrixXd link7_jacobian;
          robot_state_->getJacobian(
              joint_model_group_, link7_link_model_,
              Eigen::Vector3d::Zero(), link7_jacobian);
          if (link7_cbf_enabled_)
          {
            const TreeCbfEvaluation link7_evaluation =
                computeHalfspaceTreeCbfData(
                    halfspace_cbf_tree_, obstacles_, link7_body_,
                    link7_boundary_samples_local_,
                    link7_cbf_tree_kappa_,
                    link7_cbf_sample_kappa_,
                    link7_cbf_bidirectional_kappa_,
                    halfspace_cbf_safe_distance_,
                    link7_cbf_edge_sample_bias_,
                    link7_cbf_calibration_offset_);
            link7_cbf_data = link7_evaluation.combined;
            JointCbfConstraint link7_constraint;
            link7_constraint.body_name = link7_body_.name;
            link7_constraint.h = link7_cbf_data.h;
            link7_constraint.dhdt = link7_cbf_data.dhdt;
            link7_constraint.dhdq =
                link7_cbf_data.dhdx * link7_jacobian;
            if (link7_cbf_enforce_)
            {
              cbf_constraints.push_back(link7_constraint);
            }
            const double joint7_gradient =
                link7_constraint.dhdq.size() >= 7
                    ? link7_constraint.dhdq(6)
                    : std::numeric_limits<double>::quiet_NaN();
            ROS_INFO_THROTTLE(
                0.5,
                "Link7 tree CBF: combined=%.6f, raw=%.6f, "
                "A->B=%.6f, B->A=%.6f, |grad_q|=%.6f, "
                "dh/dq7=%.3e, samples=%zu, enforced=%s",
                link7_evaluation.combined.h,
                link7_evaluation.raw_combined_value,
                link7_evaluation.forward_value,
                link7_evaluation.reverse_value,
                link7_constraint.dhdq.norm(), joint7_gradient,
                link7_evaluation.agent_sample_count,
                link7_cbf_enforce_ ? "true" : "false");
          }

          if (connector_cbf_enabled_)
          {
            const TreeCbfEvaluation connector_evaluation =
                computeHalfspaceTreeCbfData(
                    halfspace_cbf_tree_, obstacles_,
                    connector_body_,
                    connector_boundary_samples_local_,
                    link7_cbf_tree_kappa_,
                    link7_cbf_sample_kappa_,
                    link7_cbf_bidirectional_kappa_,
                    halfspace_cbf_safe_distance_,
                    link7_cbf_edge_sample_bias_,
                    connector_cbf_calibration_offset_);
            connector_cbf_data = connector_evaluation.combined;
            JointCbfConstraint connector_constraint;
            connector_constraint.body_name =
                connector_body_.name;
            connector_constraint.h = connector_cbf_data.h;
            connector_constraint.dhdt =
                connector_cbf_data.dhdt;
            connector_constraint.dhdq =
                connector_cbf_data.dhdx * link7_jacobian;
            if (connector_cbf_enforce_)
            {
              cbf_constraints.push_back(connector_constraint);
            }
            const double joint7_gradient =
                connector_constraint.dhdq.size() >= 7
                    ? connector_constraint.dhdq(6)
                    : std::numeric_limits<double>::quiet_NaN();
            ROS_INFO_THROTTLE(
                0.5,
                "Connector tree CBF: combined=%.6f, raw=%.6f, "
                "A->B=%.6f, B->A=%.6f, |grad_q|=%.6f, "
                "dh/dq7=%.3e, samples=%zu, enforced=%s",
                connector_evaluation.combined.h,
                connector_evaluation.raw_combined_value,
                connector_evaluation.forward_value,
                connector_evaluation.reverse_value,
                connector_constraint.dhdq.norm(),
                joint7_gradient,
                connector_evaluation.agent_sample_count,
                connector_cbf_enforce_ ? "true" : "false");
          }
        }
      }
      const CirData cir_data =
          enable_safety_constraints_
              ? computeCirData(goal_error, tip_cbf_data)
              : CirData();
      const Eigen::MatrixXd position_jacobian = jacobian.topRows(kCartesianTaskDim);
      const Eigen::MatrixXd orientation_jacobian = jacobian.bottomRows(kCartesianTaskDim);
      const Eigen::Vector2d orientation_error = computeOrientationError();

      ClfQpDiagnostics diagnostics;
      const Eigen::VectorXd command =
          controller_.computeCommand(joint_position_, home_position_, joint_velocity_, position_error,
                                     desired_position_velocity, cbf_constraints,
                                     position_jacobian,
                                     orientation_jacobian, orientation_error,
                                     cir_data,
                                     diagnostics);
      diagnostics.tip_cbf_value = tip_cbf_data.h;
      diagnostics.link7_cbf_value = link7_cbf_data.h;
      diagnostics.connector_cbf_value = connector_cbf_data.h;
      publishCollisionMarkers(
          tip_cbf_data.h, link7_cbf_data.h,
          connector_cbf_data.h);

      if (!diagnostics.solved)
      {
        ROS_WARN_THROTTLE(1.0, "CLF-QP solve failed. Publishing zero velocity.");
        publishZeroCommand();
        return;
      }

      const Eigen::VectorXd published_command =
          controller_config_.velocity_command_compensation *
          command;
      const double cir_directional_velocity =
          (cir_data.direction * position_jacobian *
           published_command)(0);
      publishCommand(published_command);
      writePaperLog(
          ros::Time::now(), published_command,
          diagnostics, cir_data, cir_directional_velocity);
      ROS_INFO_THROTTLE(0.5, "CLF-CBF-CIR-QP V=%.6f, h_min=%.6f, h_tip=%.6f, h_link7=%.6f, h_connector=%.6f, CIR=%s, b_cir=%.4f/%.4f, T_cir*v=%.4f, |v_ref|=%.4f m/s, |e_p|=%.4f m, |e_r|=%.4f, sigma=%.6f",
                        diagnostics.clf_value, diagnostics.cbf_value,
                        diagnostics.tip_cbf_value,
                        diagnostics.link7_cbf_value,
                        diagnostics.connector_cbf_value,
                        cir_data.active ? "on" : "off",
                        diagnostics.cir_strength,
                        cir_data.target_strength,
                        cir_directional_velocity,
                        preview_reference_.velocity().norm(),
                        diagnostics.position_error_norm, diagnostics.orientation_error_norm,
                        diagnostics.slack);
      ROS_INFO_THROTTLE(0.5, "dq_cmd: [%.4f %.4f %.4f %.4f %.4f %.4f %.4f]",
                        published_command(0),
                        published_command(1),
                        published_command(2),
                        published_command(3),
                        published_command(4),
                        published_command(5),
                        published_command(6));
    }

    void updateRobotState()
    {
      for (std::size_t i = 0; i < joint_names_.size(); ++i)
      {
        robot_state_->setVariablePosition(joint_names_[i], joint_position_(static_cast<int>(i)));
        robot_state_->setVariableVelocity(joint_names_[i], joint_velocity_(static_cast<int>(i)));
      }
      robot_state_->updateLinkTransforms();
    }

    Eigen::Vector3d currentTipPosition() const
    {
      return robot_state_->getGlobalLinkTransform(tip_link_).translation();
    }

    Eigen::Matrix3d currentTipRotation() const
    {
      return robot_state_->getGlobalLinkTransform(tip_link_).linear();
    }

    void updateSceneInfo()
    {
      const ros::Time now = ros::Time::now();
      double dt = 0.0;
      if (!last_scene_update_time_.isZero())
      {
        dt = std::max(0.0, (now - last_scene_update_time_).toSec());
      }
      last_scene_update_time_ = now;

      for (rokae_demo::ObstacleInfo &obstacle : obstacles_)
      {
        rokae_demo::updateObstacleInfo(obstacle, dt);
      }
      static const Eigen::Matrix3d R_agent_comp =
          Eigen::AngleAxisd(-12.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      rokae_demo::updateCollisionBody(
          tip_body_, currentTipPosition(),
          currentTipRotation() * R_agent_comp);
      if (link7_cbf_enabled_ || connector_cbf_enabled_)
      {
        const Eigen::Isometry3d &link7_transform =
            robot_state_->getGlobalLinkTransform(
                link7_collision_link_);
        if (link7_cbf_enabled_)
        {
          rokae_demo::updateCollisionBody(
              link7_body_, link7_transform.translation(),
              link7_transform.linear());
        }
        if (connector_cbf_enabled_)
        {
          rokae_demo::updateCollisionBody(
              connector_body_, link7_transform.translation(),
              link7_transform.linear());
        }
      }

      ROS_INFO_THROTTLE(
          2.0,
          "Scene updated. dt=%.4f, tip origin=[%.3f %.3f %.3f], "
          "link7 origin=[%.3f %.3f %.3f]",
          dt, tip_body_.center.x(), tip_body_.center.y(),
          tip_body_.center.z(), link7_body_.center.x(),
          link7_body_.center.y(), link7_body_.center.z());

      if (pose_log_file_.is_open())
      {
        pose_log_file_ << now.toSec() << " "
                       << tip_body_.center.x() << " " << tip_body_.center.y() << " " << tip_body_.center.z() << " "
                       << tip_body_.rotation(0, 0) << " " << tip_body_.rotation(0, 1) << " " << tip_body_.rotation(0, 2) << " "
                       << tip_body_.rotation(1, 0) << " " << tip_body_.rotation(1, 1) << " " << tip_body_.rotation(1, 2) << " "
                       << tip_body_.rotation(2, 0) << " " << tip_body_.rotation(2, 1) << " " << tip_body_.rotation(2, 2)
                       << " " << link7_body_.center.x() << " " << link7_body_.center.y() << " " << link7_body_.center.z() << " "
                       << link7_body_.rotation(0, 0) << " " << link7_body_.rotation(0, 1) << " " << link7_body_.rotation(0, 2) << " "
                       << link7_body_.rotation(1, 0) << " " << link7_body_.rotation(1, 1) << " " << link7_body_.rotation(1, 2) << " "
                       << link7_body_.rotation(2, 0) << " " << link7_body_.rotation(2, 1) << " " << link7_body_.rotation(2, 2);
        for (const rokae_demo::ObstacleInfo &obstacle : obstacles_)
        {
          pose_log_file_ << " " << obstacle.center.x() << " " << obstacle.center.y() << " " << obstacle.center.z()
                         << " " << obstacle.half_extents.x() << " " << obstacle.half_extents.y() << " " << obstacle.half_extents.z();
        }
        pose_log_file_ << "\n";
      }
    }

    void writePaperLog(const ros::Time &stamp,
                       const Eigen::VectorXd &joint_velocity_command,
                       const ClfQpDiagnostics &diagnostics,
                       const CirData &cir_data,
                       double cir_directional_velocity)
    {
      if (!paper_log_file_.is_open())
      {
        return;
      }

      paper_log_file_ << stamp.toSec();
      for (int i = 0; i < joint_velocity_command.size(); ++i)
      {
        paper_log_file_ << " " << joint_velocity_command(i);
      }
      paper_log_file_ << " " << diagnostics.clf_value
                      << " " << diagnostics.cbf_value
                      << " " << diagnostics.tip_cbf_value
                      << " " << diagnostics.link7_cbf_value
                      << " " << diagnostics.connector_cbf_value
                      << " " << diagnostics.slack
                      << " " << cir_data.direction.x()
                      << " " << cir_data.direction.y()
                      << " " << cir_data.direction.z()
                      << " " << (cir_data.active ? 1 : 0)
                      << " " << cir_data.strength
                      << " " << cir_directional_velocity
                      << " " << cir_data.target_strength
                      << " " << preview_reference_.position().x()
                      << " " << preview_reference_.position().y()
                      << " " << preview_reference_.position().z()
                      << " " << preview_reference_.velocity().x()
                      << " " << preview_reference_.velocity().y()
                      << " " << preview_reference_.velocity().z()
                      << " " << preview_reference_.acceleration().x()
                      << " " << preview_reference_.acceleration().y()
                      << " " << preview_reference_.acceleration().z()
                      << "\n";
    }

    CbfData makeInactiveCbfData() const
    {
      CbfData data;
      data.h = 1000.0;
      data.dhdt = 0.0;
      data.dhdx.setZero();
      return data;
    }

    Eigen::Vector2d computeOrientationError() const
    {
      Eigen::Matrix3d desired_rotation;
      desired_rotation << 1.0, 0.0, 0.0,
          0.0, -1.0, 0.0,
          0.0, 0.0, -1.0;

      const Eigen::Matrix3d current_rotation =
          robot_state_->getGlobalLinkTransform(tip_link_).linear();
      const Eigen::Matrix3d relative_rotation = desired_rotation.transpose() * current_rotation;

      Eigen::Vector3d small_angle;
      small_angle << 0.5 * (relative_rotation(2, 1) - relative_rotation(1, 2)),
          0.5 * (relative_rotation(0, 2) - relative_rotation(2, 0)),
          0.5 * (relative_rotation(1, 0) - relative_rotation(0, 1));

      Eigen::Vector2d orientation_error;
      orientation_error << -small_angle(0), small_angle(1);
      return orientation_error;
    }

    void updatePositionInitialization()
    {
      const Eigen::VectorXd init_error_vector = init_joint_position_ - joint_position_;
      const double init_error = init_error_vector.cwiseAbs().maxCoeff();
      const ros::Time now = ros::Time::now();
      if (init_error <= init_joint_tolerance_)
      {
        publishZeroCommand();
        if (init_reached_since_.isZero())
        {
          init_reached_since_ = now;
        }

        if ((now - init_reached_since_).toSec() >= init_hold_time_)
        {
          initializeTrackingReference();
          last_scene_update_time_ = ros::Time(0);
          stage_ = Stage::kClfTracking;
          ROS_INFO_STREAM("Velocity initialization finished. Starting CLF-QP tracking.");
          const Eigen::Vector3d init_pos = currentTipPosition();
          const Eigen::Matrix3d init_rot = currentTipRotation();
          ROS_INFO("  Init pose: position=[%.4f, %.4f, %.4f]", init_pos.x(), init_pos.y(), init_pos.z());
          ROS_INFO("  rotation matrix: [%.4f, %.4f, %.4f]", init_rot(0, 0), init_rot(0, 1), init_rot(0, 2));
          ROS_INFO("                   [%.4f, %.4f, %.4f]", init_rot(1, 0), init_rot(1, 1), init_rot(1, 2));
          ROS_INFO("                   [%.4f, %.4f, %.4f]", init_rot(2, 0), init_rot(2, 1), init_rot(2, 2));
        }
        return;
      }

      init_reached_since_ = ros::Time(0);
      Eigen::VectorXd raw_command = limitedInitializationVelocity(init_error_vector);
      double dt = (now - last_init_filter_time_).toSec();
      if (dt <= 0.0 || dt > 0.1)
      {
        dt = 1.0 / std::max(publish_rate_, 1.0);
      }
      const double alpha = std::exp(-2.0 * M_PI * init_velocity_filter_cutoff_ * dt);
      init_filtered_velocity_ =
          alpha * init_filtered_velocity_ + (1.0 - alpha) * raw_command;
      last_init_filter_time_ = now;
      publishCommand(
          controller_config_.velocity_command_compensation *
          init_filtered_velocity_);
      ROS_INFO_THROTTLE(1.0, "Velocity initialization error: %.5f rad", init_error);
    }

    Eigen::VectorXd limitedInitializationVelocity(const Eigen::VectorXd &init_error_vector) const
    {
      Eigen::VectorXd command = Eigen::VectorXd::Zero(init_error_vector.size());
      const double velocity_limit =
          std::max(
              0.0,
              std::min(
                  init_max_abs_velocity_,
                  controller_config_.max_abs_velocity));
      const double deadband = std::max(0.0, std::min(init_joint_deadband_, init_joint_tolerance_));
      for (int i = 0; i < command.size(); ++i)
      {
        if (std::abs(init_error_vector(i)) <= deadband)
        {
          continue;
        }
        command(i) = init_velocity_gain_ * init_error_vector(i);
        command(i) = std::max(-velocity_limit, std::min(velocity_limit, command(i)));
      }
      return command;
    }

    void initializeTrackingReference()
    {
      if (enable_position_init_ && init_joint_position_.size() == joint_position_.size())
      {
        home_position_ = init_joint_position_;
      }
      else
      {
        home_position_ = joint_position_;
      }
      updateRobotState();
      resetCirState();
      const Eigen::Vector3d current_position =
          currentTipPosition();
      preview_reference_.reset(current_position);
      last_preview_reference_time_ = ros::Time::now();

      if (!target_initialized_)
      {
        if (target_offset_.size() == kCartesianTaskDim)
        {
          target_position_ = current_position + target_offset_;
        }
        else
        {
          target_position_ = current_position;
        }
        target_initialized_ = true;
        ROS_INFO_STREAM("No target_position parameter was provided. Initial target set to "
                        << target_position_.transpose());
      }
    }

    void resetCirState()
    {
      cir_constraint_active_ = false;
      cir_off_candidate_since_ = ros::Time(0);
      cir_direction_prev_.setZero();
      has_cir_direction_prev_ = false;
      cir_strength_prev_ = 0.0;
      has_cir_strength_prev_ = true;
      last_cir_strength_update_time_ = ros::Time::now();
      cir_sign_ = 1.0;
      cir_sign_locked_ = false;
      cir_sign_lock_cnt_ = 0;
      cir_obs_normal_prev_.setZero();
      has_cir_obs_normal_prev_ = false;
    }

    void computePreviewReference(
        const Eigen::Vector3d &current_position,
        const Eigen::Vector3d &goal_error,
        Eigen::Vector3d &position_error,
        Eigen::Vector3d &desired_position_velocity)
    {
      const double distance = goal_error.norm();
      if (distance <= goal_tolerance_)
      {
        preview_reference_.reset(current_position);
        last_preview_reference_time_ = ros::Time::now();
        position_error.setZero();
        desired_position_velocity.setZero();
        return;
      }

      const Eigen::Vector3d direction = goal_error / distance;
      double preview_distance = std::min(preview_distance_max_, distance);
      if (distance > preview_distance_min_)
      {
        preview_distance = std::max(preview_distance, preview_distance_min_);
      }

      const Eigen::Vector3d raw_preview_position =
          current_position + preview_distance * direction;
      const ros::Time now = ros::Time::now();
      double dt =
          (now - last_preview_reference_time_).toSec();
      if (dt <= 0.0 || dt > 0.1)
      {
        dt = 1.0 / std::max(publish_rate_, 1.0);
      }
      last_preview_reference_time_ = now;
      const double reference_speed_limit =
          std::min(
              desired_speed_limit_,
              desired_speed_gain_ * distance);
      preview_reference_.update(
          raw_preview_position, target_position_, dt,
          preview_reference_natural_frequency_,
          preview_reference_damping_ratio_,
          preview_reference_acceleration_limit_,
          reference_speed_limit);
      position_error =
          preview_reference_.position() - current_position;

      if (use_external_desired_velocity_)
      {
        desired_position_velocity = external_desired_position_velocity_;
        return;
      }

      desired_position_velocity =
          preview_reference_.velocity();
    }

    CirData computeCirData(const Eigen::Vector3d &goal_error,
                           const CbfData &cbf_data)
    {
      CirData data;
      constexpr double kEpsilon = 1e-9;

      Eigen::Vector3d goal_direction(goal_error.x(), goal_error.y(), 0.0);
      const double goal_xy_norm = goal_direction.norm();
      if (goal_xy_norm > kEpsilon)
      {
        goal_direction /= goal_xy_norm;
      }
      else if (has_cir_direction_prev_)
      {
        goal_direction = cir_direction_prev_;
      }
      else
      {
        goal_direction = Eigen::Vector3d::UnitX();
      }

      const Eigen::Vector3d obstacle_gradient =
          cbf_data.dhdx.block<1, 3>(0, 0).transpose();
      Eigen::Vector3d obstacle_normal(
          obstacle_gradient.x(), obstacle_gradient.y(), 0.0);
      const double obstacle_normal_norm = obstacle_normal.norm();
      const bool obstacle_gradient_valid = obstacle_normal_norm > kEpsilon;
      if (obstacle_gradient_valid)
      {
        obstacle_normal /= obstacle_normal_norm;
      }

      const double safe_distance = controller_config_.cir_safe_distance;
      const double critical_distance = controller_config_.cir_critical_distance;
      const double goal_distance = goal_error.norm();
      const double distance_gate = smoothStep(
          (safe_distance - cbf_data.h) /
          (safe_distance - critical_distance));
      const double goal_gate = smoothStep(
          (goal_distance - controller_config_.cir_goal_off_distance) /
          (controller_config_.cir_goal_on_distance -
           controller_config_.cir_goal_off_distance));

      double conflict_gate = 1.0;
      if (goal_distance > kEpsilon &&
          obstacle_gradient.norm() > kEpsilon)
      {
        const double conflict =
            -obstacle_gradient.normalized().dot(
                goal_error / goal_distance);
        conflict_gate = smoothStep(
            (conflict - controller_config_.cir_conflict_offset) /
            controller_config_.cir_conflict_width);
      }

      const double target_strength =
          controller_config_.cir_b_max * distance_gate *
          goal_gate * conflict_gate;
      const ros::Time now = ros::Time::now();

      if (!cir_constraint_active_)
      {
        if (target_strength >= controller_config_.cir_activation_on)
        {
          cir_constraint_active_ = true;
          cir_off_candidate_since_ = ros::Time(0);
          ROS_INFO_STREAM(
              "CIR constraint activated: target_strength="
              << target_strength);
        }
      }
      else if (target_strength <=
               controller_config_.cir_activation_off)
      {
        if (cir_off_candidate_since_.isZero())
        {
          cir_off_candidate_since_ = now;
        }
        if ((now - cir_off_candidate_since_).toSec() >=
            controller_config_.cir_deactivation_hold)
        {
          cir_constraint_active_ = false;
          cir_off_candidate_since_ = ros::Time(0);
          cir_strength_prev_ = 0.0;
          has_cir_strength_prev_ = true;
          cir_sign_locked_ = false;
          cir_sign_lock_cnt_ = 0;
          cir_direction_prev_ = goal_direction;
          has_cir_direction_prev_ = true;
          cir_obs_normal_prev_.setZero();
          has_cir_obs_normal_prev_ = false;
          ROS_INFO_STREAM(
              "CIR constraint deactivated after "
              << controller_config_.cir_deactivation_hold
              << " s hold: target_strength=" << target_strength);
        }
      }
      else
      {
        cir_off_candidate_since_ = ros::Time(0);
      }

      data.target_strength = target_strength;
      data.active = cir_constraint_active_;
      if (!cir_constraint_active_)
      {
        // Keep the inactive direction meaningful for diagnostics, but do not
        // carry an old obstacle-tangent direction into the next activation.
        cir_strength_prev_ = 0.0;
        has_cir_strength_prev_ = true;
        last_cir_strength_update_time_ = now;
        cir_sign_locked_ = false;
        cir_sign_lock_cnt_ = 0;
        cir_direction_prev_ = goal_direction;
        has_cir_direction_prev_ = true;
        cir_obs_normal_prev_.setZero();
        has_cir_obs_normal_prev_ = false;
        data.direction = goal_direction.transpose();
        data.strength = 0.0;
        return data;
      }

      const double normalized_proximity = clamp01(
          (safe_distance - cbf_data.h) /
          (safe_distance - critical_distance));
      const double rotation_angle =
          controller_config_.cir_theta_min +
          (controller_config_.cir_theta_max -
           controller_config_.cir_theta_min) *
              (1.0 - std::exp(-controller_config_.cir_gamma_theta *
                              normalized_proximity));

      if (cir_sign_locked_)
      {
        bool unlock = !obstacle_gradient_valid;
        if (has_cir_obs_normal_prev_ && obstacle_gradient_valid)
        {
          const double cosine = std::max(
              -1.0, std::min(1.0, obstacle_normal.dot(cir_obs_normal_prev_)));
          unlock =
              unlock ||
              std::acos(cosine) >
                  controller_config_.cir_sign_unlock_angle;
        }
        if (cir_sign_lock_cnt_ >
                controller_config_.cir_sign_lock_period &&
            obstacle_gradient_valid && cbf_data.h > critical_distance)
        {
          unlock = true;
        }
        if (unlock)
        {
          cir_sign_locked_ = false;
          cir_sign_lock_cnt_ = 0;
        }
      }

      Eigen::Vector3d raw_direction = goal_direction;
      if (obstacle_gradient_valid && cir_sign_locked_)
      {
        raw_direction =
            Eigen::AngleAxisd(cir_sign_ * rotation_angle,
                              Eigen::Vector3d::UnitZ()) *
            obstacle_normal;
        ++cir_sign_lock_cnt_;
      }
      else if (obstacle_gradient_valid)
      {
        const Eigen::Vector3d right =
            Eigen::AngleAxisd(rotation_angle, Eigen::Vector3d::UnitZ()) *
            obstacle_normal;
        const Eigen::Vector3d left =
            Eigen::AngleAxisd(-rotation_angle, Eigen::Vector3d::UnitZ()) *
            obstacle_normal;
        const double right_score =
            controller_config_.cir_w_goal_T * right.dot(goal_direction) +
            controller_config_.cir_w_smooth_T *
                (has_cir_direction_prev_
                     ? right.dot(cir_direction_prev_)
                     : 0.0) +
            controller_config_.cir_w_bias_T;
        const double left_score =
            controller_config_.cir_w_goal_T * left.dot(goal_direction) +
            controller_config_.cir_w_smooth_T *
                (has_cir_direction_prev_
                     ? left.dot(cir_direction_prev_)
                     : 0.0);
        if (right_score >= left_score)
        {
          raw_direction = right;
          cir_sign_ = 1.0;
        }
        else
        {
          raw_direction = left;
          cir_sign_ = -1.0;
        }
        cir_sign_locked_ = true;
        cir_sign_lock_cnt_ = 0;
      }

      Eigen::Vector3d filtered_direction = raw_direction;
      if (has_cir_direction_prev_)
      {
        filtered_direction =
            (1.0 - controller_config_.cir_alpha_t_normal) *
                cir_direction_prev_ +
            controller_config_.cir_alpha_t_normal * raw_direction;
      }
      const double filtered_norm = filtered_direction.norm();
      if (filtered_norm > kEpsilon)
      {
        filtered_direction /= filtered_norm;
      }
      else
      {
        filtered_direction = goal_direction;
      }

      cir_direction_prev_ = filtered_direction;
      has_cir_direction_prev_ = true;
      if (obstacle_gradient_valid)
      {
        cir_obs_normal_prev_ = obstacle_normal;
        has_cir_obs_normal_prev_ = true;
      }

      double filtered_target_strength = target_strength;
      if (has_cir_strength_prev_)
      {
        filtered_target_strength =
            (1.0 - controller_config_.cir_b_eff_alpha) *
                cir_strength_prev_ +
            controller_config_.cir_b_eff_alpha * target_strength;
      }
      double dt =
          (now - last_cir_strength_update_time_).toSec();
      if (dt <= 0.0 || dt > 0.1)
      {
        dt = 1.0 / std::max(publish_rate_, 1.0);
      }
      last_cir_strength_update_time_ = now;
      const double strength = rokae_demo::rateLimitScalar(
          filtered_target_strength, cir_strength_prev_,
          controller_config_.cir_strength_rate_limit, dt);
      cir_strength_prev_ = strength;
      has_cir_strength_prev_ = true;

      data.direction = filtered_direction.transpose();
      data.strength = strength;
      return data;
    }

    void appendCollisionBodyMarkers(
        visualization_msgs::MarkerArray &marker_array,
        const rokae_demo::ConvexCollisionBody &body,
        const std::vector<Eigen::Vector3d> &local_samples,
        double cbf_value,
        int marker_id_base) const
    {
      std_msgs::ColorRGBA color;
      color.a = 0.9;
      if (cbf_value < 0.0)
      {
        color.r = 1.0;
        color.g = 0.05;
        color.b = 0.05;
      }
      else if (cbf_value < controller_config_.cir_safe_distance)
      {
        color.r = 1.0;
        color.g = 0.55;
        color.b = 0.0;
      }
      else
      {
        color.r = 0.1;
        color.g = 0.85;
        color.b = 0.25;
      }

      visualization_msgs::Marker edges;
      edges.header.frame_id = robot_model_->getModelFrame();
      edges.header.stamp = ros::Time::now();
      edges.ns = "link_collision_edges";
      edges.id = marker_id_base;
      edges.type = visualization_msgs::Marker::LINE_LIST;
      edges.action = visualization_msgs::Marker::ADD;
      edges.pose.orientation.w = 1.0;
      edges.scale.x = 0.004;
      edges.color = color;
      for (const std::pair<int, int> &edge : body.edges)
      {
        geometry_msgs::Point first;
        geometry_msgs::Point second;
        first.x = body.world_vertices(0, edge.first);
        first.y = body.world_vertices(1, edge.first);
        first.z = body.world_vertices(2, edge.first);
        second.x = body.world_vertices(0, edge.second);
        second.y = body.world_vertices(1, edge.second);
        second.z = body.world_vertices(2, edge.second);
        edges.points.push_back(first);
        edges.points.push_back(second);
      }
      marker_array.markers.push_back(edges);

      visualization_msgs::Marker samples;
      samples.header = edges.header;
      samples.ns = "link_collision_samples";
      samples.id = marker_id_base + 1;
      samples.type = visualization_msgs::Marker::POINTS;
      samples.action = visualization_msgs::Marker::ADD;
      samples.pose.orientation.w = 1.0;
      samples.scale.x = 0.008;
      samples.scale.y = 0.008;
      samples.color.r = 0.1;
      samples.color.g = 0.45;
      samples.color.b = 1.0;
      samples.color.a = 0.8;
      for (const Eigen::Vector3d &local_sample : local_samples)
      {
        const Eigen::Vector3d world_sample =
            body.center + body.rotation * local_sample;
        geometry_msgs::Point point;
        point.x = world_sample.x();
        point.y = world_sample.y();
        point.z = world_sample.z();
        samples.points.push_back(point);
      }
      marker_array.markers.push_back(samples);

      visualization_msgs::Marker label;
      label.header = edges.header;
      label.ns = "link_collision_labels";
      label.id = marker_id_base + 2;
      label.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      label.action = visualization_msgs::Marker::ADD;
      label.pose.orientation.w = 1.0;
      const Eigen::Vector3d label_position =
          body.world_vertices.rowwise().mean();
      label.pose.position.x = label_position.x();
      label.pose.position.y = label_position.y();
      label.pose.position.z = label_position.z() + 0.04;
      label.scale.z = 0.035;
      label.color = color;
      std::ostringstream text;
      text << body.name << " h=" << std::fixed
           << std::setprecision(4) << cbf_value;
      label.text = text.str();
      marker_array.markers.push_back(label);
    }

    void publishCollisionMarkers(
        double tip_cbf_value,
        double link7_cbf_value,
        double connector_cbf_value)
    {
      if (!visualize_collision_bodies_ ||
          !collision_marker_pub_ ||
          collision_marker_rate_ <= 0.0)
      {
        return;
      }
      const ros::Time now = ros::Time::now();
      if (!last_collision_marker_time_.isZero() &&
          (now - last_collision_marker_time_).toSec() <
              1.0 / collision_marker_rate_)
      {
        return;
      }
      last_collision_marker_time_ = now;

      visualization_msgs::MarkerArray marker_array;
      visualization_msgs::Marker clear;
      clear.header.frame_id = robot_model_->getModelFrame();
      clear.header.stamp = now;
      clear.action = visualization_msgs::Marker::DELETEALL;
      marker_array.markers.push_back(clear);
      appendCollisionBodyMarkers(
          marker_array, tip_body_, tip_boundary_samples_local_,
          tip_cbf_value, 0);
      if (link7_cbf_enabled_)
      {
        appendCollisionBodyMarkers(
            marker_array, link7_body_,
            link7_boundary_samples_local_,
            link7_cbf_value, 10);
      }
      if (connector_cbf_enabled_)
      {
        appendCollisionBodyMarkers(
            marker_array, connector_body_,
            connector_boundary_samples_local_,
            connector_cbf_value, 20);
      }
      collision_marker_pub_.publish(marker_array);
    }

    void publishCommand(const Eigen::VectorXd &command)
    {
      std_msgs::Float64MultiArray msg;
      msg.data.resize(static_cast<std::size_t>(command.size()));
      for (int i = 0; i < command.size(); ++i)
      {
        msg.data[static_cast<std::size_t>(i)] = command(i);
      }
      command_pub_.publish(msg);
    }

    void publishZeroCommand()
    {
      if (joint_names_.empty())
      {
        return;
      }

      Eigen::VectorXd zero(joint_names_.size());
      zero.setZero();
      publishCommand(zero);
    }

    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Publisher command_pub_;
    ros::Publisher collision_marker_pub_;
    ros::Subscriber joint_state_sub_;
    ros::Subscriber target_sub_;

    std::string joint_state_topic_;
    std::string command_topic_;
    std::string target_topic_;
    std::string planning_group_;
    std::string robot_description_;
    std::string tip_link_;
    std::string link7_collision_link_;

    double publish_rate_ = 100.0;
    double joint_state_timeout_ = 0.1;
    double goal_tolerance_ = 0.002;
    double desired_speed_limit_ = 0.12;
    double desired_speed_gain_ = 3.0;
    double preview_distance_max_ = 0.08;
    double preview_distance_min_ = 0.015;
    double preview_reference_natural_frequency_ = 4.0;
    double preview_reference_damping_ratio_ = 1.0;
    double preview_reference_acceleration_limit_ = 0.15;
    bool enable_position_init_ = true;
    bool enable_safety_constraints_ = false;
    std::string halfspace_cbf_tree_path_;
    double halfspace_cbf_tree_kappa_ = 200.0;
    double halfspace_cbf_sample_kappa_ = 200.0;
    double halfspace_cbf_bidirectional_kappa_ = 200.0;
    double halfspace_cbf_safe_distance_ = 0.001;
    double halfspace_cbf_edge_sample_spacing_ = 0.01;
    double halfspace_cbf_edge_sample_bias_ = 0.0051;
    double halfspace_cbf_calibration_offset_ = 0.016063286;
    Eigen::Vector3d tip_body_offset_local_ =
        Eigen::Vector3d(0.0, 0.0, 0.15);
    bool link7_cbf_enabled_ = true;
    bool link7_cbf_enforce_ = false;
    double link7_cbf_tree_kappa_ = 200.0;
    double link7_cbf_sample_kappa_ = 200.0;
    double link7_cbf_bidirectional_kappa_ = 200.0;
    Eigen::Vector3d link7_prism_center_local_ =
        Eigen::Vector3d(0.0, 0.026536826, -0.063468724);
    std::vector<double> link7_prism_side_offsets_ = {
        0.050030534, 0.065716822, 0.077736830, 0.065713116,
        0.050017891, 0.068798231, 0.077736830, 0.068793990};
    double link7_prism_half_length_ = 0.068468724;
    double link7_prism_yaw_ = 0.0;
    double link7_cbf_edge_sample_spacing_ = 0.01;
    double link7_cbf_edge_sample_bias_ = 0.0051;
    double link7_cbf_calibration_offset_ = 0.014346937;
    bool connector_cbf_enabled_ = true;
    bool connector_cbf_enforce_ = false;
    double connector_cbf_calibration_offset_ = 0.014881105;
    Eigen::Vector3d connector_box_center_local_ =
        Eigen::Vector3d(0.0, 0.0, 0.0625);
    Eigen::Vector3d connector_box_half_extents_ =
        Eigen::Vector3d(0.025, 0.025, 0.0575);
    bool visualize_collision_bodies_ = true;
    std::string collision_marker_topic_ =
        "/er7p_link_collision_bodies";
    double collision_marker_rate_ = 10.0;
    double init_joint_tolerance_ = 0.01;
    double init_hold_time_ = 0.5;
    double init_velocity_gain_ = 1.2;
    double init_max_abs_velocity_ = 0.6;
    double init_joint_deadband_ = 0.004;
    double init_velocity_filter_cutoff_ = 20.0;

    Eigen::VectorXd init_filtered_velocity_;
    ros::Time last_init_filter_time_;

    robot_model::RobotModelPtr robot_model_;
    robot_state::RobotStatePtr robot_state_;
    const robot_state::JointModelGroup *joint_model_group_ = nullptr;
    const robot_model::LinkModel *tip_link_model_ = nullptr;
    const robot_model::LinkModel *link7_link_model_ = nullptr;

    std::vector<std::string> joint_names_;
    Eigen::VectorXd joint_position_;
    Eigen::VectorXd joint_velocity_;
    Eigen::VectorXd home_position_;
    Eigen::VectorXd init_joint_position_;

    Eigen::Vector3d target_position_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d external_desired_position_velocity_ = Eigen::Vector3d::Zero();
    Eigen::VectorXd target_offset_;
    std::vector<rokae_demo::ObstacleInfo> obstacles_;
    rokae_demo::ConvexCollisionBody tip_body_;
    rokae_demo::ConvexCollisionBody link7_body_;
    rokae_demo::ConvexCollisionBody connector_body_;
    rokae_demo::halfspace::SmoothHalfspaceCbf halfspace_cbf_tree_;
    std::vector<Eigen::Vector3d> tip_boundary_samples_local_;
    std::vector<Eigen::Vector3d> link7_boundary_samples_local_;
    std::vector<Eigen::Vector3d>
        connector_boundary_samples_local_;

    std::string pose_log_path_;
    std::ofstream pose_log_file_;
    std::string paper_log_path_;
    std::ofstream paper_log_file_;

    bool have_state_ = false;
    ros::WallTime last_joint_state_wall_time_;
    bool joint_state_timeout_fault_ = false;
    bool target_initialized_ = false;
    bool use_external_desired_velocity_ = false;
    bool initial_pose_printed_ = false;
    Stage stage_ = Stage::kWaitingForState;
    ros::Time init_reached_since_;
    ros::Time last_scene_update_time_;
    ros::Time last_collision_marker_time_;
    rokae_demo::SmoothPreviewReference preview_reference_;
    ros::Time last_preview_reference_time_;
    bool cir_constraint_active_ = false;
    ros::Time cir_off_candidate_since_;
    Eigen::Vector3d cir_direction_prev_ = Eigen::Vector3d::Zero();
    bool has_cir_direction_prev_ = false;
    double cir_strength_prev_ = 0.0;
    bool has_cir_strength_prev_ = false;
    ros::Time last_cir_strength_update_time_;
    double cir_sign_ = 1.0;
    bool cir_sign_locked_ = false;
    int cir_sign_lock_cnt_ = 0;
    Eigen::Vector3d cir_obs_normal_prev_ = Eigen::Vector3d::Zero();
    bool has_cir_obs_normal_prev_ = false;

    ClfQpConfig controller_config_;
    ClfQpController controller_;
  };

} // namespace

#ifndef ROKAE_DEMO_LINK_AVOIDANCE_NO_MAIN
int main(int argc, char **argv)
{
  ros::init(argc, argv, "ER7p_joint_velocity_control_link_avoidance_cpp");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  try
  {
    ER7pClfQpNode node(nh, pnh);
    node.spin();
  }
  catch (const std::exception &e)
  {
    ROS_FATAL_STREAM(
        "Failed to start ER7p link-avoidance CBF development controller: "
        << e.what());
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
#endif
