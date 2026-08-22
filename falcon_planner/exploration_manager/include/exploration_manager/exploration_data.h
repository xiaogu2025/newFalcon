#ifndef _EXPLORATION_DATA_H_
#define _EXPLORATION_DATA_H_

#include <vector>

#include <Eigen/Eigen>

#include <trajectory/Bspline.h>

using Eigen::Vector3d;
using std::pair;
using std::vector;

namespace fast_planner {
struct FSMData {
  bool triggered_, have_odom_, static_state_;
  vector<string> state_str_;

  Eigen::Vector3d odom_pos_, odom_vel_; // odometry state
  Eigen::Quaterniond odom_orient_;
  double odom_yaw_;

  Eigen::Vector3d start_pos_, start_vel_, start_acc_, start_yaw_; // start state
  vector<Eigen::Vector3d> start_poss;
  trajectory::Bspline newest_traj_;

  ros::Time fsm_init_time_;
};

struct FSMParam {
  double replan_thresh1_;
  double replan_thresh2_;
  double replan_thresh3_;
  double replan_duration_; // second
  
  double replan_duration_fast_;
  double replan_duration_default_;
  double replan_duration_slow_;
};

struct ExplorationData {
  ros::Time start_time_, finish_time_;

  vector<vector<Vector3d>> frontiers_;
  vector<vector<Vector3d>> dormant_frontiers_;
  vector<vector<Vector3d>> tiny_frontiers_;
  vector<pair<Vector3d, Vector3d>> frontier_boxes_;

  // ========================== 区域感知 viewpoint 调试数据 ==========================
  // frontier_region_types_：每个有效 frontier 的区域类型，0=large，1=small，2=small_group，3=dormant。
  vector<int> frontier_region_types_;
  // frontier_point_nums_：每个有效 frontier 的原始点数，用于判断小区域和离线分析残留规模。
  vector<int> frontier_point_nums_;
  // frontier_bbox_diags_：每个有效 frontier 的 bbox 对角线长度，用于判断是否小于 FOV 可快速覆盖。
  vector<double> frontier_bbox_diags_;
  // frontier_small_group_ids_：每个有效 frontier 的小区域 group id；-1 表示没有进入集中探索 group。
  vector<int> frontier_small_group_ids_;
  // frontier_small_group_sizes_：每个有效 frontier 所属 group 的大小；大区域或单独小区域通常为 1。
  vector<int> frontier_small_group_sizes_;

  vector<Vector3d> points_;
  vector<Vector3d> averages_;
  vector<Vector3d> views_;
  vector<Vector3d> views1_, views2_;
  vector<double> yaws_;
  vector<Vector3d> global_tour_;
  vector<Vector3d> frontier_tour_;

  vector<int> refined_ids_;
  vector<vector<Vector3d>> n_points_;
  vector<vector<double>> n_yaws_;
  vector<Vector3d> unrefined_points_;
  vector<Vector3d> refined_points_;
  vector<Vector3d> refined_views_; // points + dir(yaw)
  vector<Vector3d> refined_views1_, refined_views2_;
  vector<Vector3d> n_views1_, n_views2_;
  vector<Vector3d> refined_tour_;

  Vector3d next_goal_ = Vector3d::Zero();
  vector<Vector3d> path_next_goal_;
  Vector3d next_pos_ = Vector3d::Zero();
  double next_yaw_ = 0.0;

  // ========================== EOWI 调试与可视化数据 ==========================
  // eowi_used_：本轮局部轨迹是否真正使用 EOWI 插入点。
  bool eowi_used_ = false;
  // eowi_inserted_waypoints_：EOWI 最终插入到局部轨迹中的中间 waypoint，不含起点和主目标点。
  vector<Vector3d> eowi_inserted_waypoints_;
  // eowi_inserted_yaws_：每个 EOWI waypoint 对应的 yaw，通常朝向对应 frontier cluster。
  vector<double> eowi_inserted_yaws_;
  // eowi_inserted_yaw_progress_：每个 yaw 在最终 merged path 上的归一化进度，用于映射 yaw B-spline idx。
  vector<double> eowi_inserted_yaw_progress_;
  // eowi_inserted_cluster_ids_：每个插入点对应的 frontier cluster id，用于日志分析。
  vector<int> eowi_inserted_cluster_ids_;
  // eowi_yaw_only_yaws_：EOWI 判断“位置路径已经足够贴近 viewpoint”时，只插入 yaw 观察约束，不插 position waypoint。
  vector<double> eowi_yaw_only_yaws_;
  // eowi_yaw_only_progress_：每个 yaw-only 约束在 base_local_path 上的归一化进度，用于映射 yaw B-spline idx。
  vector<double> eowi_yaw_only_progress_;
  // eowi_yaw_only_cluster_ids_：每个 yaw-only 约束对应的 frontier cluster id，用于日志分析。
  vector<int> eowi_yaw_only_cluster_ids_;
  // eowi_merged_path_：EOWI 成功时的最终 position path；position insert 时为 current->wp->local_goal，yaw-only 时为 base_local_path。
  vector<Vector3d> eowi_merged_path_;
  // eowi_base_time_ / eowi_inserted_time_：插入前后估计时间，用于判断是否真的“顺路”。
  double eowi_base_time_ = 0.0;
  double eowi_inserted_time_ = 0.0;
  // eowi_ellipse_boundary_：EOWI 本轮椭圆机会范围边界，用于 RViz LINE_STRIP 显示。
  vector<Vector3d> eowi_ellipse_boundary_;
  // eowi_kept_region_points_：通过 Step2 几何筛选保留下来的 frontier cell 采样点，用于 RViz POINTS 显示。
  vector<Vector3d> eowi_kept_region_points_;
  // eowi_kept_region_centers_：通过 Step2 几何筛选保留下来的 cluster center，用于 RViz SPHERE_LIST 显示。
  vector<Vector3d> eowi_kept_region_centers_;
  // eowi_candidate_viewpoints_：通过完整 viewpoint 评估的候选 viewpoint，用于 RViz SPHERE_LIST 显示。
  vector<Vector3d> eowi_candidate_viewpoints_;

  // viewpoint planning
  // vector<Vector4d> views_;
  vector<Vector3d> views_vis1_, views_vis2_;
  vector<Vector3d> centers_, scales_;

  // Coverage planning
  vector<Vector3d> grid_tour_, last_grid_tour_, grid_tour2_, grid_tour3_;
  vector<pair<int, int>> grid_tour2_cell_centers_id_;
  vector<int> grid_ids_;
  double grid_tour_cost_, last_grid_tour_cost_;

  double mock_uncertainty_, last_loop_time_, last_loop_uncertainty_;

  Position update_bbox_min_, update_bbox_max_;

  vector<Position> trajecotry_;
};

struct ExplorationParam {
  // params
  int refined_num_;
  double refined_radius_;
  int top_view_num_;
  double max_decay_;
  string tsp_dir_; // resource dir of tsp solver

  double unknown_penalty_factor_;
  double hybrid_search_radius_;
  bool auto_start_;

  double replan_duration_;
};

struct ExplorationExpData {
  // Time analysis
  ros::Time start_time_, finish_time_;
  std::vector<double> frontier_times_;
  std::vector<double> total_times_;
  std::vector<double> space_decomp_times_;
  std::vector<double> connectivity_graph_times_;
  std::vector<std::pair<double, double>> cp_times_;
  std::vector<std::pair<double, double>> sop_times_;
};

} // namespace fast_planner

#endif