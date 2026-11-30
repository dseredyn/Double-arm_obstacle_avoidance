// =====================================================================
// newton_solver.hpp — Layer 1: pure Lagrangian inner optimizer (full-dimensional Newton)
//   = MATLAB Dual_Arm_Lagrangian_Newton_v2
// =====================================================================
//   Pure Lagrangian (S²-slack) + full-dimensional Newton (1116×1116 KKT Hessian, LDLT) + α=1 pure step
//   ⚠ Different mathematical object from the ALM family:
//     Decision variables V = [X; λ; S] ∈ ℝ^1116 (λ/S are decision variables, not multipliers updated in an outer loop)
//     Lagrangian  L(V) = f(X) + w_d · λᵀ · (D(X) − θ·1 + S²)
//        (slack reformulation: h_i = D_i − θ + s_i² = 0, Bertsekas §3.3.2)
//     Gradient G = [G_X; G_λ; G_S] is the full first-order KKT residual:
//        G_X = ∇f + w_d Σ λ_i ∇D_i        (stationarity, num_X)
//        G_λ = w_d · (D − θ + S²)          (primal feasibility, num_C)
//        G_S = 2 w_d · S ⊙ λ              (complementarity, num_C)
//     Direction d = −H⁻¹G (9-block KKT Hessian; ⚠ indefinite saddle point → LDLT may be unstable, sole change)
//     Step size α = 1 (pure Newton step, no line search)
//     Step size α from 1D Newton line search (LS_DELTA=0.01, unlike ALM's 0.001)
//
//   Convergence = phys_ok && stable_ok && stat_ok (⚠ Newton enables stat_ok):
//     Newton solves the full KKT system → ‖G‖ can be driven close to 0, so stat_ok = (‖G‖ ≤ TOL_STAT) is meaningful.
//     This is the key difference from GD/CG (GD/CG ‖G‖ does not converge at saddle point, stat_ok disabled).
//
//   [MATLAB] Corresponding class: Dual_Arm_Lagrangian_Newton_v2
//   Coordinates/units: all angles in degrees (as in MATLAB); distances in mm
//   Geometry (FK/spheres/calc_df/mask) is bitwise identical to the ALM/Newton family (same robot model)
// =====================================================================
#ifndef DUAL_ARM_LAG_NEWTON_PLANNER_GD_SOLVER_HPP
#define DUAL_ARM_LAG_NEWTON_PLANNER_GD_SOLVER_HPP

#include <Eigen/Dense>
#include <vector>
#include <string>

namespace dual_arm_lag_newton_planner
{

// [MATLAB] Bounding sphere definition: {link_id (0-indexed), radius, local coordinates x/y/z}
struct BubbleDef {
  int    link_id;   // Link to which sphere is attached (arm_frame, 0-indexed); use -1 for pedestal spheres
  double radius;
  double cx, cy, cz;
};

// =====================================================================
// SolverLog — complete trace returned by run_lag
//   The outer avoidance_system export function reads these fields
//   ⚠ Unlike ALM SolverLog: no c/μ scheduling here; includes KKT residuals + λ/S diagnostics instead
// =====================================================================
struct SolverLog {
  // --- Scalar results ---
  int    total_iter    = 0;     // Actual number of main-loop iterations
  int    converge_iter = -1;    // Convergence iteration (-1 = not converged; phys_ok && stable_ok)
  int    diverge_iter  = -1;    // Divergence iteration (-1 = no divergence; ‖G‖>1e9 or NaN/Inf)

  // --- Initial/final summary (for export comparison) ---
  double max_D_init     = 0.0;
  double max_D_final    = 0.0;
  int    violation_init = 0;
  int    violation_final= 0;

  // --- Per-iteration history (length = total_iter) ---
  // (Cost breakdown requested by user for external reporting)
  std::vector<double> L_history;       // Lagrangian L
  std::vector<double> f_history;       // Pure smoothing cost f = pw·fA + (1−pw)·fB
  std::vector<double> fa_history;      // fA (arm A smoothing cost)
  std::vector<double> fb_history;      // fB (arm B smoothing cost)
  std::vector<double> penalty_history; // w_d · λᵀ · h
  std::vector<double> maxD_history;    // max(D) per iteration

  // Step diagnostics
  std::vector<double> G_norm_history;  // ‖G‖ (gradient norm over all V)
  std::vector<double> d_norm_history;  // ‖d‖
  std::vector<double> alpha_history;   // Line search step size α

  // KKT residual components (specific to pure Lagrangian)
  std::vector<double> r_stat_history;  // ‖G_X‖           stationarity
  std::vector<double> r_prim_history;  // ‖h‖ = ‖D−θ+S²‖  primal feasibility
  std::vector<double> r_comp_history;  // ‖λ ⊙ S‖         complementarity
  std::vector<double> r_dual_history;  // ‖min(λ,0)‖       dual feasibility (λ≥0)
  std::vector<double> lam_neg_history; // Σ min(λ,0)       cumulative negative drift of λ
  std::vector<double> kkt_history;     // √(r_stat²+r_prim²+r_comp²+r_dual²)
  std::vector<double> G_lam_norm_history; // ‖G_λ‖ (= r_prim·w_d, logged separately)
  std::vector<double> G_S_norm_history;   // ‖G_S‖

  // λ / S ranges and counts
  std::vector<double> lam_max_history;
  std::vector<double> lam_min_history;
  std::vector<double> S_max_history;
  std::vector<double> S_min_history;
  std::vector<int>    active_count_history;    // sum(λ > 1e-6)
  std::vector<int>    violation_count_history; // sum(D > θ)
  std::vector<int>    ls_inner_history;        // Inner line search steps
  std::vector<int>    ls_fallback_history;     // (Newton α=1, no line search, always 0)
  std::vector<double> cond_H_history;          // [Newton] Estimate cond(H) per step (computed only in verbose mode, otherwise NaN)

  // --- Final vectors ---
  Eigen::VectorXd final_D;    // (num_C) final full constraint D values
  Eigen::VectorXd lam_final;  // (num_C)
  Eigen::VectorXd S_final;    // (num_C)
};

class NewtonSolver
{
public:
  // [MATLAB] Dual_Arm_Lagrangian_Newton_v2(X, robotA_base, robotB_base, DANGER_THRESHOLD, path_weight)
  //   X: (P+2) x 12 matrix (head + P intermediate points + tail), each row [A1..6, B1..6] (degrees)
  NewtonSolver(const Eigen::MatrixXd& X,
           const Eigen::Matrix4d& robotA_base,
           const Eigen::Matrix4d& robotB_base,
           double danger_threshold,
           double path_weight,
           // Smoothing weights (MATLAB defaults all 1)
           double smooth_w          = 0.3,
           double smooth_w_H        = 1.0,
           double smooth_w_T        = 1.0,
           double smooth_w_neighbor = 1.0);

  // [MATLAB] run_newton (renamed run_lag in C++): returns log; obtain X_final via get_X_final()
  SolverLog run_lag();

  // ===== Getter =====
  // Get final X (num_X = 36 dimensions), i.e. X segment of V_final (for avoidance_system reshape)
  const Eigen::VectorXd& get_X_final() const { return X_final_; }
  // Get full V_final (num_X + 2·num_C = 1116 dimensions)
  const Eigen::VectorXd& get_V_final() const { return V_final_; }
  int get_M() const { return M_; }          // Number of intermediate optimization points
  int get_num_D() const { return num_D_; }  // Number of constraints per point (= K_AB)

  void set_verbose(bool v) { verbose_log_ = v; }

  // [NEW] Pure Lagrangian parameter injection (YAML → manager → avoidance_system → here; call before run_lag)
  //   ⚠ λ_0 has a different physical meaning from ALM μ_0: here λ is an initial decision variable
  void set_lag_params(double wd, double lam0, double s0,
                      double tol_phys_margin, double tol_stable,
                      double tol_stat, int max_iter)
  {
    wd_              = wd;
    lam0_            = lam0;   s0_ = s0;
    TOL_PHYS_MARGIN_ = tol_phys_margin;
    TOL_STABLE_      = tol_stable;
    TOL_STAT_        = tol_stat;        // ⚠ Newton-specific: stat_ok enabled
    max_solver_iter_ = max_iter;
    rebuild_initial_V_();   // Rebuild V_0 using new λ0/S0 (overrides constructor initialization)
  }

  // [NEW] Iteration limit injection (interface aligned with ALM family set_iter_limits)
  void set_iter_limits(int max_iter)
  {
    if (max_iter > 0) max_solver_iter_ = max_iter;
  }

  // ===== Shared static utilities (= MATLAB static methods; bitwise identical to ALM/Newton family) =====

  // [MATLAB] transmatrix(1, dir, deg): rotation matrix (angle in degrees)
  static Eigen::Matrix4d make_rotation(char axis, double angle_deg);
  // [MATLAB] transmatrix(2, dir, val): translation matrix (mm)
  static Eigen::Matrix4d make_translation(char axis, double dist_mm);

  // [MATLAB] calc_df(R1,R2,P1,P2): sphere-pair danger factor sj = exp(ln0.5/(Ri+Rj)^2 · d^2)
  static Eigen::MatrixXd calc_df(const Eigen::VectorXd& R1, const Eigen::VectorXd& R2,
                                 const Eigen::MatrixXd& P1, const Eigen::MatrixXd& P2);

  // [MATLAB] get_collision_masks(): 16x18 inter-arm mask (link-level cAB expanded to sphere level, K_AB=180)
  static Eigen::Array<bool, 16, 18> get_collision_masks();

  // [MATLAB] robot_arm_bubble_RA610_1476: RA610 FK → 16 spheres (4 pedestal + 12 arm)
  static void robot_arm_bubble_RA610(const Eigen::Matrix4d& T_base, const double J[6],
                                     Eigen::MatrixXd& bubble, Eigen::VectorXd& r,
                                     Eigen::Matrix4d& T_ee);
  // [MATLAB] robot_arm_bubble_RA605_710: RA605 FK → 18 spheres (8 pedestal + 10 arm)
  static void robot_arm_bubble_RA605(const Eigen::Matrix4d& T_base, const double J[6],
                                     Eigen::MatrixXd& bubble, Eigen::VectorXd& r,
                                     Eigen::Matrix4d& T_ee);

private:
  // ===== Dimensions (determined at construction) =====
  int M_         = 0;   // Number of intermediate optimization points (= P)
  int N_         = 6;   // Number of joints per arm
  int num_D_     = 0;   // Number of constraints per point (= K_AB, after mask filtering)
  int num_X_     = 0;   // = 2 · M · N
  int num_C_     = 0;   // = M · num_D
  int total_dim_ = 0;   // = num_X + 2·num_C  (= 1116)

  // ===== Robot/problem settings =====
  Eigen::Matrix4d A_base_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d B_base_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 2, 6> X_H_;   // Head point [A; B]
  Eigen::Matrix<double, 2, 6> X_T_;   // Tail point [A; B]
  Eigen::MatrixXd oriPos_;            // (M x 12) original intermediate joint angles (smoothing reference)
  Eigen::VectorXd Xm_initial_;        // V_0 = [X_0; λ_0; S_0]   (total_dim)
  Eigen::VectorXd V_final_;           // (total_dim) result V
  Eigen::VectorXd X_final_;           // (num_X) X segment of result V

  double danger_threshold_ = 0.35;
  double path_weight_      = 0.5;
  double delta_            = 0.01;   // Finite difference perturbation h (shared by FK and cost FD, = MATLAB delta)

  // Smoothing cost weights (= MATLAB smooth_weights, all 1 by default)
  double smooth_w_          = 0.3;
  double smooth_w_H_        = 1.0;
  double smooth_w_T_        = 1.0;
  double smooth_w_neighbor_ = 1.0;

  // ===== Pure Lagrangian parameters (= Newton_v2 defaults) =====
  double wd_               = 1.0;    // Dual strength (penalty coefficient)
  double lam0_             = 30.0;   // λ_0 ⚠ comment says 10, actual code = 30
  double s0_               = 1.0;    // S_0  (S²=1)
  double TOL_PHYS_MARGIN_  = 0.01;   // max_D ≤ θ + margin
  double TOL_STABLE_       = 0.01;   // |Δmax_D| ≤ TOL_STABLE (original MATLAB value 0.005, adjusted to 0.01)
  double TOL_STAT_         = 0.1;    // ⚠ Enabled for Newton: ‖G‖ ≤ TOL_STAT (disabled for GD/CG)
  int    max_solver_iter_  = 500;

  bool   verbose_log_      = false;

  // mask → linear indices (true positions in 16x18 matrix, column-major)
  std::vector<int> lin_idx_AB_;
  int K_AB_ = 0;

  // ===== Index helpers (V = [X; λ; S], all 0-indexed) =====
  inline int idx_Xam(int m) const { return m * 2 * N_; }            // Start of 6 arm A joints at point m
  inline int idx_Xbm(int m) const { return m * 2 * N_ + N_; }       // Start of 6 arm B joints at point m
  inline int idx_Xm (int m) const { return m * 2 * N_; }            // Start of 12 [Xa;Xb] joints at point m
  inline int idx_lam(int m) const { return num_X_ + m * num_D_; }   // Start of λ at point m (global V index)
  inline int idx_Sm (int m) const { return num_X_ + num_C_ + m * num_D_; } // Start of S at point m (global V index)
  inline int idx_lam_local(int m) const { return m * num_D_; }      // Start of λ at point m (within λ segment)

  // ===== Inner numerical methods (= MATLAB instance methods) =====
  Eigen::VectorXd compute_Dm(const Eigen::VectorXd& X, int m) const;     // D at point m (num_D)
  Eigen::VectorXd compute_Dx_all(const Eigen::VectorXd& X) const;        // D for all points (num_C)
  void compute_D_cache(const Eigen::VectorXd& V,
                       Eigen::MatrixXd& D_base,                          // (num_D x M)
                       std::vector<Eigen::MatrixXd>& D_plus,             // M forward matrices of size (num_D x 12)
                       std::vector<Eigen::MatrixXd>& D_minus) const;     // M backward matrices of size (num_D x 12) (central differences)
  Eigen::VectorXd compute_G_smooth(const Eigen::VectorXd& V) const;      // ∇_X f (num_X)
  Eigen::VectorXd compute_G(const Eigen::VectorXd& V,
                            const Eigen::MatrixXd& D_base,
                            const std::vector<Eigen::MatrixXd>& D_plus) const;  // Full KKT residual (total_dim)
  double cost_function_L(const Eigen::VectorXd& V, Eigen::VectorXd& Dx_all_out) const;
  double cost_function_F(const Eigen::VectorXd& V) const;
  void   cost_function_F_split(const Eigen::VectorXd& V,
                               double& f, double& fa, double& fb) const;  // [NEW] Separate fa/fb for external reporting
  double cost_Xm(const Eigen::MatrixXd& Xa, const Eigen::MatrixXd& Xori,
                 const Eigen::RowVectorXd& XH, const Eigen::RowVectorXd& XT) const;
  // [MATLAB] compute_H_smooth: smoothing term Hessian ∇²_X f (full num_X×num_X dense FD; neighbor coupling is not block-diagonal)
  Eigen::MatrixXd compute_H_smooth(const Eigen::VectorXd& V) const;
  // [MATLAB] weighted_D_sum: w_d·Σ λ⊙D(Xm_local) (for Hessian off-diagonal double perturbations)
  double weighted_D_sum(const Eigen::VectorXd& Xm_local, const Eigen::VectorXd& lam_m) const;
  // [MATLAB] compute_H: full 1116×1116 9-block KKT Hessian
  Eigen::MatrixXd compute_H(const Eigen::VectorXd& V,
                            const Eigen::MatrixXd& D_base,
                            const std::vector<Eigen::MatrixXd>& D_plus,
                            const std::vector<Eigen::MatrixXd>& D_minus) const;

  // Rebuild V_0 with current lam0_/s0_/X (shared by constructor and set_lag_params)
  void rebuild_initial_V_();

  // ===== Bounding sphere constants (compile-time, initialized with {...} in .cpp; bitwise identical to ALM) =====
  static const std::vector<BubbleDef> PEDESTAL_A;  // RA610 pedestal: 4 spheres
  static const std::vector<BubbleDef> BUBBLES_A;   // RA610 arm: 12 spheres
  static const std::vector<BubbleDef> PEDESTAL_B;  // RA605 pedestal: 8 spheres
  static const std::vector<BubbleDef> BUBBLES_B;   // RA605 arm: 10 spheres
};

}  // namespace dual_arm_lag_newton_planner

#endif  // DUAL_ARM_LAG_NEWTON_PLANNER_GD_SOLVER_HPP
