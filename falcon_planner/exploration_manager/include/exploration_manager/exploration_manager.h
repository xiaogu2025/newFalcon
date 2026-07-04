#ifndef _EXPLORATION_MANAGER_H_
#define _EXPLORATION_MANAGER_H_

#include <memory>
#include <vector>

#include <Eigen/Eigen>
#include <glog/logging.h>
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>

#include "exploration_manager/ellipse_opportunity_waypoint_inserter.h"
#include "exploration_preprocessing/frontier_finder.h"
#include "exploration_preprocessing/hierarchical_grid.h"
#include "traj_utils/planning_visualization.h"
#include "voxel_mapping/map_server.h"

using Eigen::Vector3d;
using std::shared_ptr;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class EDTEnvironment;
class FastPlannerManager;
class FrontierFinder;
class HGrid;

struct ExplorationParam;
struct ExplorationData;
struct ExplorationExpData;

enum EXPL_RESULT { FAIL, SUCCEED, NO_GRID };

class ExplorationManager {
public:
  typedef shared_ptr<ExplorationManager> Ptr;

  ExplorationManager();
  ~ExplorationManager();

  void initialize(ros::NodeHandle &nh);

  int updateFrontierStruct(const Eigen::Vector3d &pos);

  int planExploreMotionHGrid(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc,
                             const Vector3d &yaw);
  EXPL_RESULT planTrajToView(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc,
                             const Vector3d &yaw, const Vector3d &next_pos, const double &next_yaw);

  void initializeHierarchicalGrid(const Vector3d &pos, const Vector3d &vel);

  shared_ptr<ExplorationData> ed_;
  shared_ptr<ExplorationParam> ep_;
  shared_ptr<ExplorationExpData> ee_;

  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FrontierFinder> frontier_finder_;
  shared_ptr<HierarchicalGrid> hierarchical_grid_;
  shared_ptr<PlanningVisualization> visualization_;

private:
  struct TSPConfig {
    int dimension_;
    string problem_name_;

    bool skip_first_ = false;
    bool skip_last_ = false;
    int result_id_offset_ = 1;
  };

  shared_ptr<EDTEnvironment> edt_environment_;
  voxel_mapping::MapServer::Ptr map_server_;

  // ========================== EOWI 椭圆机会 waypoint 插入模块 ==========================
  // use_eowi_：是否启用 EOWI。默认 true，关闭时仍走公共 base_local_path 轨迹生成底座。
  bool use_eowi_ = true;

  // local_path_max_len_：保留原始 FALCON 的局部轨迹长度保护，默认 7m。
  // 作用：目标很远时，本轮只优化前 7m；如果设为 <=0，则关闭截断并使用完整 A* path。
  double local_path_max_len_ = 7.0;

  // eowi_inserter_：EOWI 前端模块，只负责找机会 waypoint，不直接生成 B-spline。
  std::shared_ptr<EllipseOpportunityWaypointInserter> eowi_inserter_;

  // eowi_marker_pub_：直接发布 EOWI 的椭圆范围、保留区域、候选 viewpoint 和最终路径到 RViz。
  ros::Publisher eowi_marker_pub_;

  // clearEOWIVisualization：删除上一轮 EOWI RViz marker，避免旧椭圆和旧区域残留。
  void clearEOWIVisualization();

  // publishEOWIVisualization：把 EOWI 椭圆范围、Step2 保留区域、候选点和路径发布到 RViz。
  void publishEOWIVisualization(const EllipseOpportunityWaypointInserter::Result &result,
                                const vector<Vector3d> &base_local_path);

  // searchPathWithAstar：统一封装原始 A*，避免 planTrajToView 和 EOWI 重复写 A* 搜索逻辑。
  bool searchPathWithAstar(const Vector3d &from, const Vector3d &to, vector<Vector3d> &path,
                           double &path_len);

  // truncatePathByLength：复用原始 planTrajToView 的“最多执行前 7m”局部路径保护。
  void truncatePathByLength(const vector<Vector3d> &path, double max_len,
                            vector<Vector3d> &truncated_path);

  // planTrajFromPathAndYawWaypoints：给定已经准备好的 A* path 和可选中间 yaw，直接调用原始 B-spline 生成函数。
  EXPL_RESULT planTrajFromPathAndYawWaypoints(const Vector3d &pos, const Vector3d &vel,
                                              const Vector3d &acc, const Vector3d &yaw,
                                              const vector<Vector3d> &path,
                                              const double &goal_yaw,
                                              const vector<double> &inserted_yaws,
                                              const vector<double> &inserted_yaw_progress);

  // planTrajWithEOWIOrFallback：新的局部轨迹入口；EOWI 可产生 position insert 或 yaw-only，失败则复用 base_local_path。
  EXPL_RESULT planTrajWithEOWIOrFallback(const Vector3d &pos, const Vector3d &vel,
                                         const Vector3d &acc, const Vector3d &yaw,
                                         const Vector3d &next_pos, const double &next_yaw);

  // yaw 工具函数：将 yaw 规整到 [-pi, pi)，并计算两个 yaw 的最小差值。
  static double normalizeYawForEOWI(double yaw);
  static double yawDiffForEOWI(double yaw1, double yaw2);
  static double unwrapYawNear(double yaw, double reference);

  vector<int> dijkstra(vector<vector<double>> &graph, int start, int end);

  // Refine local tour for next few frontiers, using more diverse viewpoints
  void refineLocalTourHGrid(const Vector3d &cur_pos, const Vector3d &cur_vel,
                            const Vector3d &cur_yaw, const Vector3d &next_pos,
                            const vector<vector<Vector3d>> &n_points,
                            const vector<vector<double>> &n_yaws, vector<Vector3d> &refined_pts,
                            vector<double> &refined_yaws);

  void solveTSP(const Eigen::MatrixXd &cost_matrix, const TSPConfig &config,
                vector<int> &result_indices, double &total_cost);

  void clearExplorationData();

  template <typename T>
  void saveCostMatrix(const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> &mat,
                      const string &filename);

  double latest_frontier_time_;
};

} // namespace fast_planner

#endif