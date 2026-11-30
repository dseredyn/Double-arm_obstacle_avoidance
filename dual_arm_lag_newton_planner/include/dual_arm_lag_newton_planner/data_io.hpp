// =====================================================================
// data_io.hpp — CSV writing utilities (standard library only, no dependencies)
// =====================================================================
//   Multiple sheets map to multiple files (MATLAB writecell 'Sheet' -> individual .csv files)
//   Write only, no reading (waypoints provided directly by caller)
// =====================================================================
#ifndef DUAL_ARM_LAG_NEWTON_PLANNER_DATA_IO_HPP
#define DUAL_ARM_LAG_NEWTON_PLANNER_DATA_IO_HPP

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace dual_arm_lag_newton_planner
{

// Write a matrix to CSV (with header)
//   header: column names (length must equal mat.cols(); empty means no header)
//   mat: data (one record per row)
void write_csv(const std::string& path,
               const std::vector<std::string>& header,
               const Eigen::MatrixXd& mat);

// Write CSV with mixed header, string first column and numeric values (e.g. Targets table with Pt names in first column)
//   row_labels: first-column string for each row (length = mat.rows())
//   header: column names (including first column, length = mat.cols()+1)
void write_csv_labeled(const std::string& path,
                       const std::vector<std::string>& header,
                       const std::vector<std::string>& row_labels,
                       const Eigen::MatrixXd& mat);

}  // namespace dual_arm_lag_newton_planner

#endif
