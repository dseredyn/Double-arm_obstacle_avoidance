// =====================================================================
// newton_solver.hpp — Layer 1: inner Newton optimizer (= MATLAB Dual_Arm_Inequality_ALM_Newton_v6)
// =====================================================================
//   ALM (PHR) outer loop + Newton inner loop: d = -(H\\G) solved by LDLT, alpha=1 pure Newton step
//   ⚠ Newton version uses Hessian and LDLT: direction d = -(H\\G), alpha=1 pure Newton step (no line search)
//   Mathematical model identical to CG_v7 / GD_v6 (only inner solution method is Newton)
//
//   [MATLAB] Corresponding class: Dual_Arm_Inequality_ALM_Newton_v6
//   Coordinates/units: all angles in degrees (as in MATLAB); distances in mm
//   Use Eigen::Matrix4d (fixed size) for 4x4 FK; dynamic size for matrices involving num_D
// =====================================================================
#ifndef DUAL_ARM_ALM_NEWTON_PLANNER_NEWTON_SOLVER_HPP
#define DUAL_ARM_ALM_NEWTON_PLANNER_NEWTON_SOLVER_HPP

#include <Eigen/Dense>
#include <vector>
#include <string>

namespace dual_arm_alm_newton_planner
{

// [MATLAB] Bounding sphere definition: {link_id (0-indexed), radius, local coordinates x/y/z}
struct BubbleDef {
  int    link_id;   // Link to which the sphere is attached (arm_frame, 0-indexed)
  double radius;
  double cx, cy, cz;
};

// [MATLAB] Log structure returned by run_alm (corresponds to 33 log columns; verbose section optional)
//   The avoidance_system export function reads these fields
struct SolverLog {
  // --- Scalar results ---
  int    outer_iter       = 0;     // Number of outer ALM iterations
  int    total_inner      = 0;     // Total inner steps
  int    outer_break_iter = -1;    // Convergence iteration (-1 = not converged)
  int    diverge_iter     = -1;    // Divergence iteration (-1 = no divergence)
  double c_final          = 5.0;   // Final penalty parameter c
  double final_G_norm     = 0.0;   // Final ||G||
  bool   feasibility_mode = false; // Fallback when c reaches its upper bound

  // --- Outer history (length = outer_iter) ---
  std::vector<double> L_history;         // Lagrangian
  std::vector<double> f_history_f;       // Smoothing cost f
  std::vector<double> f_history_fa;      // fA
  std::vector<double> f_history_fb;      // fB
  std::vector<double> penality_history;  // Penalty term
  std::vector<double> maxD_history;      // max_D per iteration
  std::vector<double> c_history;         // c per iteration
  std::vector<double> mu_max_history;    // max(mu) per iteration
  std::vector<double> vk_history;        // Dual gradient V_k
  std::vector<double> v_pure_history;    // Primal feasibility v_pure
  std::vector<double> compl_history;     // Complementarity
  std::vector<double> G_last_history;    // ||G|| at the last step of each iteration
  std::vector<double> d_last_history;    // ||d|| at the last step of each iteration
  std::vector<int>    inner_iter;        // Inner steps per iteration

  // --- Inner history (length = total_inner) ---
  std::vector<double> G_norm_history;
  std::vector<double> d_norm_history;
  std::vector<double> alpha_history;     // Step size (always 1 for Newton)

  // --- Final vectors ---
  Eigen::VectorXd mu_final;   // (num_C)
  Eigen::VectorXd final_D;    // (num_C) all constraint D values in the last iteration
};

class NewtonSolver
{
public:
  // [MATLAB] Constructor Dual_Arm_Inequality_ALM_Newton_v6(X, robotA_base, robot_base, DANGER_THRESHOLD, path_weight)
  //   X: (P+2) x 12 matrix (head + P intermediate points + tail), each row [A1..6, B1..6] (degrees)
  NewtonSolver(const Eigen::MatrixXd& X,
           const Eigen::Matrix4d& robotA_base,
           const Eigen::Matrix4d& robotB_base,
           double danger_threshold,
           double path_weight,
           // Smoothing weights (with defaults)
           double smooth_w          = 0.3,
           double smooth_w_H        = 1.0,
           double smooth_w_T        = 1.0,
           double smooth_w_neighbor = 1.0);

  // [MATLAB] run_alm: returns log; obtain X_final via get_X_final()
  SolverLog run_alm();

  // Getter (outer layer accesses results only through getters)
  const Eigen::VectorXd& get_X_final() const { return X_final_; }
  int get_M() const { return M_; }          // Number of intermediate optimization points
  int get_num_D() const { return num_D_; }  // Number of constraints per point (= K_AB)

  // [NEW] Iteration limit injection (adjustable in YAML; K_inner also applied to the first iteration)
  void set_iter_limits(int k_outer, int k_inner)
  {
    if (k_outer > 0) K_outer_ = k_outer;
    if (k_inner > 0) { K_inner_ = k_inner; K_inner_first_ = k_inner; }
  }

  // [NEW] ALM parameter injection (YAML → manager → avoidance_system → here; call before run_alm)
  //   Rebuild the mu_ vector using mu0 (overrides constructor default initialization)
  //   Classical PHR multiplier update (Bertsekas 1982, eq.17), without upper-bound safeguard (reset removed)
  //   ⚠ c0 must not exceed c_max — otherwise penalty scheduling behavior is undefined
  void set_alm_params(double mu0, double c0, double c_max,
                      double beta_c, double gamma_v)
  {
    mu_ = Eigen::VectorXd::Constant(num_C_, mu0);
    c_ = c0; c_max_ = c_max;
    beta_c_ = beta_c; gamma_v_ = gamma_v;
  }

  // ===== Shared static utilities (= MATLAB static methods) =====

  // [MATLAB] transmatrix(1, dir, deg): rotation matrix (angle in degrees)
  static Eigen::Matrix4d make_rotation(char axis, double angle_deg);
  // [MATLAB] transmatrix(2, dir, val): translation matrix (mm)
  static Eigen::Matrix4d make_translation(char axis, double dist_mm);

  // [MATLAB] calc_df(R1,R2,P1,P2): sphere-pair danger factor sj = exp(ln0.5/(Ri+Rj)^2 * d^2)
  //   P1:(n1x3), P2:(n2x3), R1:(n1), R2:(n2) -> sj:(n1 x n2)
  static Eigen::MatrixXd calc_df(const Eigen::VectorXd& R1, const Eigen::VectorXd& R2,
                                 const Eigen::MatrixXd& P1, const Eigen::MatrixXd& P2);

  // [MATLAB] get_collision_masks(): 16x18 inter-arm mask (link-level cAB expanded to sphere level)
  static Eigen::Array<bool, 16, 18> get_collision_masks();

  // [MATLAB] robot_arm_bubble_RA610_1476: RA610 FK -> 16 spheres (4 pedestal + 12 arm)
  //   Returns bubble:(16x3) sphere centers, r:(16) radii, T_ee:4x4 end-effector transform
  static void robot_arm_bubble_RA610(const Eigen::Matrix4d& T_base, const double J[6],
                                     Eigen::MatrixXd& bubble, Eigen::VectorXd& r,
                                     Eigen::Matrix4d& T_ee);
  // [MATLAB] robot_arm_bubble_RA605_710: RA605 FK -> 18 spheres (8 pedestal + 10 arm)
  static void robot_arm_bubble_RA605(const Eigen::Matrix4d& T_base, const double J[6],
                                     Eigen::MatrixXd& bubble, Eigen::VectorXd& r,
                                     Eigen::Matrix4d& T_ee);

private:
  // ===== Dimensions (determined at construction) =====
  int M_     = 0;   // Number of intermediate optimization points (= P)
  int num_D_ = 0;   // Number of constraints per point (= K_AB, after mask filtering)
  int num_X_ = 0;   // = 2 * M * 6
  int num_C_ = 0;   // = M * num_D

  // ===== Robot/problem settings =====
  Eigen::Matrix4d A_base_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d B_base_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 2, 6> X_H_;   // Head point [A; B]
  Eigen::Matrix<double, 2, 6> X_T_;   // Tail point [A; B]
  Eigen::MatrixXd oriPos_;            // (M x 12) original intermediate joint angles (smoothing reference)
  Eigen::VectorXd Xm_initial_;        // (num_X) initial decision vector
  Eigen::VectorXd X_final_;           // (num_X) result

  double danger_threshold_ = 0.35;
  double path_weight_      = 0.5;
  double delta_            = 0.01;   // Finite difference step h

  // Smoothing cost weights
  double smooth_w_          = 0.3;
  double smooth_w_H_        = 1.0;
  double smooth_w_T_        = 1.0;
  double smooth_w_neighbor_ = 1.0;

  // mask -> linear indices (true positions in 16x18 matrix, column-major)
  std::vector<int> lin_idx_AB_;  // Length = K_AB
  int K_AB_ = 0;

  // ===== ALM parameters (= Newton_v6 defaults, same as CG_v7) =====
  Eigen::VectorXd mu_;          // (num_C) multipliers, all initially 10
  double c_                   = 5.0;
  double c_max_               = 2000.0; // Same for all three solvers (= YAML); Newton@2000 verified stable on real hardware
  double beta_c_              = 2.0;    // Same for all three solvers (= YAML)
  double gamma_v_             = 0.5;
  double epsilon_v_           = 0.01;
  double epsilon_g_           = 0.1;
  double epsilon_compl_       = 0.1;
  double epsilon_inner_       = 1.0;
  double epsilon_inner_min_   = 0.1;
  double epsilon_inner_decay_ = 0.5;
  int    K_outer_             = 50;
  int    K_inner_             = 200;
  int    K_inner_first_       = 200;


  // ===== Inner numerical methods (= MATLAB instance methods) =====
  Eigen::VectorXd compute_Dm(const Eigen::VectorXd& X, int m) const;          // D at point m (num_D)
  Eigen::VectorXd compute_Dx_all(const Eigen::VectorXd& X) const;             // D for all points (num_C)
  Eigen::VectorXd compute_G_smooth(const Eigen::VectorXd& X) const;           // Smoothing gradient (num_X)
  Eigen::VectorXd compute_G_c(const Eigen::VectorXd& X,
                              const Eigen::MatrixXd& D_base, const std::vector<Eigen::MatrixXd>& D_plus,
                              const Eigen::VectorXd& mu_loc, double c_loc) const;   // Full gradient
  void compute_D_cache(const Eigen::VectorXd& X,
                       Eigen::MatrixXd& D_base, std::vector<Eigen::MatrixXd>& D_plus,
                       std::vector<Eigen::MatrixXd>& D_minus) const;  // 3 return values (central difference cache)
  double cost_function_F(const Eigen::VectorXd& X) const;
  void   cost_function_F_split(const Eigen::VectorXd& X, double& f, double& fa, double& fb) const;
  double cost_Xm(const Eigen::MatrixXd& Xa, const Eigen::MatrixXd& Xori,
                 const Eigen::RowVectorXd& XH, const Eigen::RowVectorXd& XT) const;
  double cost_L_loc(const Eigen::VectorXd& X, const Eigen::VectorXd& mu_loc, double c_loc) const;

  // ===== Newton-specific (= new MATLAB Newton_v6 methods) =====
  // [MATLAB] compute_Dm_local: compute D_m from a single-point 12D local joint vector (recompute FK for off-diagonal double perturbations in Hessian)
  Eigen::VectorXd compute_Dm_local(const Eigen::VectorXd& Xm_local) const;
  // [MATLAB] alm_penalty_from_D: scalar penalty psi = (1/2c)*sum{[max(0,mu+c*g)]^2 - mu^2} (using precomputed D_m)
  double alm_penalty_from_D(const Eigen::VectorXd& D_m, const Eigen::VectorXd& mu_m, double c_loc) const;
  // [MATLAB] alm_penalty_sum: as above but recompute FK (for off-diagonal double perturbation g_pp)
  double alm_penalty_sum(const Eigen::VectorXd& Xm_local, const Eigen::VectorXd& mu_m, double c_loc) const;
  // [MATLAB] compute_H_smooth: smoothing term Hessian (central differences on diagonal, forward-forward off diagonal)
  Eigen::MatrixXd compute_H_smooth(const Eigen::VectorXd& X) const;
  // [MATLAB] compute_H_c: ALM Hessian = H_smooth + H_collision (block-diagonal 12x12)
  Eigen::MatrixXd compute_H_c(const Eigen::VectorXd& X,
                              const Eigen::MatrixXd& D_base,
                              const std::vector<Eigen::MatrixXd>& D_plus,
                              const std::vector<Eigen::MatrixXd>& D_minus,
                              const Eigen::VectorXd& mu_loc, double c_loc) const;

  // Index helper: position of the 12 dimensions of point m (0-indexed) in X (returns 0-indexed start)
  inline int base_x(int m) const { return m * 12; }

  // ===== Bounding sphere constants (compile-time, initialized with {...} in .cpp) =====
  static const std::vector<BubbleDef> PEDESTAL_A;  // RA610 pedestal: 4 spheres
  static const std::vector<BubbleDef> BUBBLES_A;   // RA610 arm: 12 spheres
  static const std::vector<BubbleDef> PEDESTAL_B;  // RA605 pedestal: 8 spheres
  static const std::vector<BubbleDef> BUBBLES_B;   // RA605 arm: 10 spheres
};

}  // namespace dual_arm_alm_newton_planner

#endif  // DUAL_ARM_ALM_NEWTON_PLANNER_NEWTON_SOLVER_HPP
