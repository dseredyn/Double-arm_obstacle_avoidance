// =====================================================================
// avoidance_system.hpp — Layer 2: outer collision repair system (= MATLAB System v3)
// =====================================================================
//   Outer collision repair loop: Clamped Spline initial trajectory -> collision detection -> find targets ->
//   call inner Newton optimization -> Spline reconstruction -> recheck (up to max_refinement_iter rounds)
//   Includes CSV export (all data except plots)
//
//   [MATLAB] Corresponding class: Dual_Arm_avoidance_system_v3
//   All angles in degrees; independent of MoveIt (pure mathematics, usable standalone)
// =====================================================================
#ifndef DUAL_ARM_AVOIDANCE_PLANNER_AVOIDANCE_SYSTEM_HPP
#define DUAL_ARM_AVOIDANCE_PLANNER_AVOIDANCE_SYSTEM_HPP

#include "dual_arm_alm_newton_planner/newton_solver.hpp"
#include <Eigen/Dense>
#include <vector>
#include <string>

namespace dual_arm_alm_newton_planner
{

// [MATLAB] trajectory struct
struct Trajectory {
  Eigen::VectorXd time;   // (T) step indices
  Eigen::MatrixXd posA;   // (Tx6) arm A joint angles
  Eigen::MatrixXd posB;   // (Tx6) arm B joint angles
  Eigen::MatrixXd pos;    // (Tx12) [posA, posB]
};

// [MATLAB] Indices returned by find_collision_targets
struct CollisionIndices {
  int minidx = 0;
  int maxidx = 0;
  std::vector<int> targets;   // 5 control points (0-indexed): [Head, q1, peak, q3, Tail]
};

// [MATLAB] iter_log entry (snapshot of each outer repair round for export)
struct IterLogEntry {
  Trajectory          traj_in;       // Trajectory before repair
  Trajectory          traj_out;      // Trajectory after repair
  Eigen::VectorXd     path_D_max_in;  // max_D at each step before repair
  Eigen::VectorXd     path_D_max_out; // max_D at each step after repair
  std::vector<int>    targets_in;     // 5 points (indices before repair)
  std::vector<int>    targets_out;    // 5 points (indices in the new trajectory)
  SolverLog           solver_log;     // Inner Newton log for this round
};

class AvoidanceSystem
{
public:
  // [MATLAB] Constructor (A_waypoints, B_waypoints, path_weight, DANGER_THRESHOLD=0.4)
  //   A_waypoints/B_waypoints: 2x6 (start row + end row), degrees
  AvoidanceSystem(const Eigen::MatrixXd& A_waypoints,
                  const Eigen::MatrixXd& B_waypoints,
                  double path_weight,
                  double danger_threshold    = 0.35,
                  // Adjustable parameters below (with defaults; MATLAB defaults used if omitted)
                  double collision_tolerance = 0.1,
                  double fix_tolerance       = 0.1,
                  int    max_refinement_iter = 15,
                  double smooth_w            = 0.3,
                  double smooth_w_H          = 1.0,
                  double smooth_w_T          = 1.0,
                  double smooth_w_neighbor   = 1.0);

  // [MATLAB] run_optimization: main collision repair loop
  void run_optimization();

  // ===== Getters (only getters exposed externally) =====
  const Trajectory& get_optimized_trajectory() const { return trajectory_opt_; }
  const Trajectory& get_original_trajectory()  const { return trajectory_ori_; }
  bool has_collision() const { return is_collision_; }

  // [NEW] Pass through inner solver verbose flag (applied when run_solver_global constructs the solver)
  // [NEW] Iteration limit injection (adjustable in YAML)
  void set_alm_iters(int k_outer, int k_inner) { alm_k_outer_ = k_outer; alm_k_inner_ = k_inner; }

  // [NEW] ALM parameter injection (adjustable in YAML; recommended solver defaults if not called)
  //   ⚠ c0 must not exceed c_max (classical PHR multiplier update, without upper-bound safeguard)
  void set_alm_params(double mu0, double c0, double c_max,
                      double beta_c, double gamma_v)
  {
    alm_mu0_ = mu0; alm_c0_ = c0; alm_c_max_ = c_max;
    alm_beta_c_ = beta_c; alm_gamma_v_ = gv_clamp(gamma_v);
  }
  static double gv_clamp(double g) { return (g > 0.0 && g < 1.0) ? g : 0.5; }  // gamma_v must be in (0,1)
  bool is_optimized()  const { return is_optimized_; }

  // ===== CSV Export ([REVISE] unified entry point; four old exporters removed) =====
  // [NEW] export_unified: unified export (sole public entry point)
  //   level 1 = 6 standard paper files, level 2 = +constraints_all/path_original/path_evolution
  void export_unified(const std::string& prefix, int level) const;

private:
  // ===== Robot/problem settings =====
  Eigen::Matrix4d robotA_base_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d robotB_base_ = Eigen::Matrix4d::Identity();
  Eigen::MatrixXd A_waypoints_;   // 2x6
  Eigen::MatrixXd B_waypoints_;   // 2x6

  double danger_threshold_    = 0.35;
  double path_weight_         = 0.5;
  double collision_tolerance_ = 0.15;
  double fix_tolerance_       = 0.1;
  double STEP_MAX_DEG_        = 0.5;
  int    max_refinement_iter_ = 15;
  // Smoothing weights (passed to NewtonSolver)
  double smooth_w_            = 0.3;
  double smooth_w_H_          = 1.0;
  double smooth_w_T_          = 1.0;
  double smooth_w_neighbor_   = 1.0;

  // ===== State =====
  Trajectory      trajectory_ori_;
  Trajectory      trajectory_opt_;
  Eigen::VectorXd path_D_ori_;       // (T) original max_D per step
  Eigen::VectorXd path_D_opt_;
  Eigen::MatrixXd path_D_all_ori_;   // (T x num_D) all original constraint D values (for export)
  bool   is_collision_ = true;
  bool   is_optimized_ = false;
  int    refinement_count_ = 0;
  int    alm_k_outer_ = 50;
  int    alm_k_inner_ = 200;
  // [NEW] ALM parameters (defaults = recommended Newton values)
  double alm_mu0_    = 10.0;
  double alm_c0_     = 5.0;
  double alm_c_max_  = 2000.0;
  double alm_beta_c_ = 2.0;
  double alm_gamma_v_= 0.5;
  std::vector<double> refinement_history_;
  std::vector<double> time_ms_;            // Inner computation time per round
  std::vector<IterLogEntry> iter_log_;

  // ===== Private methods (= MATLAB private) =====
  void generate_initial_trajectory();
  void check_collision(const Trajectory& traj,
                       Eigen::VectorXd& path_D_max, bool& is_collision,
                       Eigen::MatrixXd* path_D_all = nullptr) const;
  CollisionIndices find_collision_targets(const Eigen::VectorXd& path_D) const;
  Trajectory regenerate_trajectory_global(const Trajectory& old_traj,
                                           const Eigen::MatrixXd& Xa_opt,
                                           const Eigen::MatrixXd& Xb_opt,
                                           const CollisionIndices& indices,
                                           std::vector<int>& targets_out) const;
  // Call inner Newton: return Xa_opt/Xb_opt (M x 6) + log
  void run_solver_global(const Trajectory& traj, const std::vector<int>& targets,
                         Eigen::MatrixXd& Xa_opt, Eigen::MatrixXd& Xb_opt,
                         SolverLog& solver_log);

  // ===== Clamped Cubic Spline utilities =====
  // Given t_knots (n), values Y (dim x n), endpoint slopes v0/v1 (dim), query points t_query (q)
  //   -> return (q x dim) interpolation result
  static Eigen::MatrixXd clamped_cubic_spline(const Eigen::VectorXd& t_knots,
                                              const Eigen::MatrixXd& Y,
                                              const Eigen::VectorXd& v0,
                                              const Eigen::VectorXd& v1,
                                              const Eigen::VectorXd& t_query);
};

}  // namespace dual_arm_alm_newton_planner

#endif
