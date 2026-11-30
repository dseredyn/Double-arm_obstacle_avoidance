// =====================================================================
// planner_manager.hpp — Layer 3: MoveIt2 PlannerManager/PlanningContext
// =====================================================================
//   MoveIt2 plugin interface wrapper (thin wrapper connecting AvoidanceSystem to MoveIt)
//   ⚠ Algorithm uses degrees internally; MoveIt interface uses radians -> convert at solve() boundary
//   ⚠ Joint names: arm A big_joint_1~6, arm B small_joint_1~6 (adjust to your SRDF)
// =====================================================================
#ifndef DUAL_ARM_LAG_NEWTON_PLANNER_PLANNER_MANAGER_HPP
#define DUAL_ARM_LAG_NEWTON_PLANNER_PLANNER_MANAGER_HPP

#include <moveit/planning_interface/planning_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <rclcpp/rclcpp.hpp>

#include "dual_arm_lag_newton_planner/avoidance_system.hpp"
#include <string>

namespace dual_arm_lag_newton_planner
{

// =====================================================================
// PlanningContext: execution unit for a single planning request (solve)
// =====================================================================
class DualArmPlanningContext : public planning_interface::PlanningContext
{
public:
  DualArmPlanningContext(const std::string& name, const std::string& group,
                         const rclcpp::Node::SharedPtr& node)
    : planning_interface::PlanningContext(name, group), node_(node) {}

  // Main planning entry point
  void solve(planning_interface::MotionPlanResponse& res) override;
  // DetailedResponse delegates to the above (legacy mode)
  void solve(planning_interface::MotionPlanDetailedResponse& res) override;

  bool terminate() override { return true; }   // This planner does not support stopping midway
  void clear() override {}

  // Parameters passed from YAML
  double path_weight_         = 0.5;
  double danger_threshold_    = 0.4;
  double collision_tolerance_ = 0.1;
  double fix_tolerance_       = 0.1;
  int    max_refinement_iter_ = 15;
  double smooth_w_            = 0.3;
  double smooth_w_H_          = 1.0;
  double smooth_w_T_          = 1.0;
  double smooth_w_neighbor_   = 1.0;
  std::string joint_prefix_A_ = "big_joint_";
  std::string joint_prefix_B_ = "small_joint_";
  // Time parameterization
  bool   time_optimal_      = true;
  double path_total_time_   = 20.0;
  double min_time_interval_ = 0.05;

  // [NEW] Diagnostic output (YAML switches, all disabled by default)
  std::string export_csv_prefix_;       // Nonempty → export CSV after each planning request
  bool        solver_verbose_ = false;  // Pass through to inner solver (record full G/d vectors)
  int         export_level_   = 0;      // [NEW] 0 = no export, 1 = standard 6 files, 2 = all 9 files
  // [NEW] Pure Lagrangian parameters (defaults = Gradient_v2 values)
  double lag_wd_ = 1.0; double lag_lam0_ = 30.0; double lag_s0_ = 1.0;
  double lag_tol_phys_ = 0.01; double lag_tol_stable_ = 0.01; double lag_tol_stat_ = 0.1; int lag_max_iter_ = 500;

private:
  rclcpp::Node::SharedPtr node_;
};

// =====================================================================
// PlannerManager: plugin entry point (loaded by MoveIt)
// =====================================================================
class DualArmLagNewtonPlannerManager : public planning_interface::PlannerManager
{
public:
  DualArmLagNewtonPlannerManager() = default;
  ~DualArmLagNewtonPlannerManager() override = default;

  // ⚠ Parameter order: (model, node, ns) — verified with legacy version
  bool initialize(const moveit::core::RobotModelConstPtr& model,
                  const rclcpp::Node::SharedPtr& node,
                  const std::string& parameter_namespace) override;

  std::string getDescription() const override { return "Dual-Arm Avoidance Planner (Lagrangian-Newton)"; }

  void getPlanningAlgorithms(std::vector<std::string>& algs) const override;

  void setPlannerConfigurations(const planning_interface::PlannerConfigurationMap& pcs) override;

  planning_interface::PlanningContextPtr getPlanningContext(
      const planning_scene::PlanningSceneConstPtr& planning_scene,
      const planning_interface::MotionPlanRequest& req,
      moveit_msgs::msg::MoveItErrorCodes& error_code) const override;

  bool canServiceRequest(const planning_interface::MotionPlanRequest& req) const override;

private:
  // Reread all parameters from parameter server (called by initialize and every getPlanningContext,
  //   so YAML/rqt changes apply to the next planning request). const because getPlanningContext is const.
  void load_parameters() const;

  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelConstPtr robot_model_;
  std::string parameter_namespace_;
  // mutable: load_parameters() is const but must update these values
  mutable double path_weight_         = 0.5;
  mutable double danger_threshold_    = 0.4;
  mutable double collision_tolerance_ = 0.1;
  mutable double fix_tolerance_       = 0.1;
  mutable int    max_refinement_iter_ = 15;
  mutable double smooth_w_            = 0.3;
  mutable double smooth_w_H_          = 1.0;
  mutable double smooth_w_T_          = 1.0;
  mutable double smooth_w_neighbor_   = 1.0;
  mutable std::string joint_prefix_A_ = "big_joint_";
  mutable std::string joint_prefix_B_ = "small_joint_";
  mutable bool   time_optimal_      = true;
  mutable double path_total_time_   = 20.0;
  mutable double min_time_interval_ = 0.05;
  mutable std::string export_csv_prefix_;       // [NEW] Nonempty → export CSV after planning
  mutable bool        solver_verbose_ = false;  // [NEW] Inner verbose log
  mutable int         export_level_   = 0;      // [NEW] Export level
  mutable double lag_wd_ = 1.0; mutable double lag_lam0_ = 30.0; mutable double lag_s0_ = 1.0;
  mutable double lag_tol_phys_ = 0.01; mutable double lag_tol_stable_ = 0.01; mutable double lag_tol_stat_ = 0.1; mutable int lag_max_iter_ = 500;
};

}  // namespace dual_arm_lag_newton_planner

#endif
