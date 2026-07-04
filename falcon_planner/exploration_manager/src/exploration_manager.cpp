#include <fstream>
#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/package.h>
#include <thread>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "exploration_manager/exploration_manager.h"
#include "exploration_manager/exploration_data.h"
#include "exploration_preprocessing/frontier_finder.h"
#include "fast_planner/planner_manager.h"
#include "lkh_tsp_solver/lkh_interface.h"
#include "pathfinding/path_cost_evaluator.h"
#include "perception_utils/perception_utils.h"
#include "raycast/raycast.h"
#include "sop_solver/sop_solver_interface.h"

using namespace Eigen;

namespace fast_planner {

ExplorationManager::ExplorationManager() {}

ExplorationManager::~ExplorationManager() {
  PathCostEvaluator::astar_.reset();
  PathCostEvaluator::caster_.reset();
  PathCostEvaluator::map_server_.reset();
}

void ExplorationManager::initialize(ros::NodeHandle &nh) {
  planner_manager_.reset(new FastPlannerManager);
  planner_manager_->init(nh);
  map_server_ = planner_manager_->map_server_;
  frontier_finder_.reset(new FrontierFinder(nh, map_server_));

  ed_.reset(new ExplorationData);
  ep_.reset(new ExplorationParam);
  ee_.reset(new ExplorationExpData);

  nh.param("/exploration_manager/auto_start", ep_->auto_start_, false);
  nh.param("/exploration_manager/hybrid_search_radius", ep_->hybrid_search_radius_, 10.0);
  nh.param("/exploration_manager/unknown_penalty_factor", ep_->unknown_penalty_factor_, 1.0);

  // Disable hybrid search for small map
  Position bbox_min, bbox_max;
  map_server_->getBox(bbox_min, bbox_max);
  double box_size = (bbox_max - bbox_min).prod();
  if (box_size < 1000.0)
    ep_->hybrid_search_radius_ = std::numeric_limits<double>::max();

  nh.param("/exploration_manager/refined_num", ep_->refined_num_, -1);
  nh.param("/exploration_manager/refined_radius", ep_->refined_radius_, -1.0);
  nh.param("/exploration_manager/top_view_num", ep_->top_view_num_, -1);
  nh.param("/exploration_manager/max_decay", ep_->max_decay_, -1.0);

  ep_->tsp_dir_ = ros::package::getPath("exploration_utils") + "/resource";

  nh.param("/uav_model/dynamics_parameters/max_linear_velocity", PathCostEvaluator::vm_, -1.0);
  nh.param("/uav_model/dynamics_parameters/max_linear_acceleration", PathCostEvaluator::am_, -1.0);
  nh.param("/uav_model/dynamics_parameters/max_yaw_velocity", PathCostEvaluator::yd_, -1.0);
  nh.param("/uav_model/dynamics_parameters/max_yaw_acceleration", PathCostEvaluator::ydd_, -1.0);

  PathCostEvaluator::astar_.reset(new Astar);
  PathCostEvaluator::astar_->init(nh, map_server_);
  PathCostEvaluator::map_server_ = map_server_;

  double resolution_ = map_server_->getResolution();
  Eigen::Vector3d origin, size;
  map_server_->getRegion(origin, size);
  PathCostEvaluator::caster_.reset(new RayCaster);
  PathCostEvaluator::caster_->setParams(resolution_, origin);

  // ========================== 初始化 EOWI 椭圆机会 waypoint 插入模块 ==========================
  // EOWI 的职责：在原始 FALCON 已经选出 next_pos / next_yaw 后，
  // 在“本次真实会执行的局部 A* path”附近寻找顺路 frontier viewpoint，
  // 并把这些 viewpoint 插入后续 B-spline 轨迹。
  EllipseOpportunityWaypointInserter::Params eowi_params;        // 创建 EOWI 参数，第一版使用保守默认值。
  eowi_params.max_vel = PathCostEvaluator::vm_ > 1e-3 ? PathCostEvaluator::vm_ : 2.0; // 和原始最大线速度对齐；若参数缺失则用保守默认值。
  eowi_params.max_acc = PathCostEvaluator::am_ > 1e-3 ? PathCostEvaluator::am_ : 2.0; // 和原始最大线加速度对齐；若参数缺失则用保守默认值。
  eowi_params.max_yaw_rate = PathCostEvaluator::yd_ > 1e-3 ? PathCostEvaluator::yd_ : 1.57; // 和原始最大 yaw 速度对齐；若参数缺失则用保守默认值。
  eowi_params.time_budget_ratio = 1.25;                          // 第一版只允许最多增加 25% 估计时间，避免明显绕路。
  eowi_params.enable_yaw_only = true;                         // 开启 yaw-only：路径已经贴近 viewpoint 时只插 yaw，不改变 position path。
  eowi_params.yaw_only_distance = 0.55;                       // viewpoint 距 base path 小于 0.55m 时优先 yaw-only。
  eowi_params.max_position_insert_distance = 2.50;            // viewpoint 距 base path 大于 2.5m 时拒绝，避免绕远。
  eowi_inserter_.reset(new EllipseOpportunityWaypointInserter(map_server_, eowi_params)); // 创建 EOWI 对象。
  eowi_inserter_->setAstar(planner_manager_->path_finder_);       // 直接复用原始 FALCON 的 A*，不使用直线或回调 fallback。
  use_eowi_ = true;                                               // 默认启用 EOWI；如果要做消融，可在代码里改为 false。
  eowi_marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
      "/planning/eowi_markers", 1, true);                         // 发布 EOWI 椭圆范围和保留区域到 RViz，latched=true 方便后打开 RViz 仍能看到。

  // Initialize hierarchical grid
  hierarchical_grid_.reset(new HierarchicalGrid(nh, map_server_));

  // Get cell heights from hierarchical grid and set in frontier finder
  std::vector<double> cell_heights;
  hierarchical_grid_->getLayerCellHeights(0, cell_heights);
  frontier_finder_->setCellHeights(cell_heights);

  // Initialize TSP par file
  ofstream par_file_hgrid_multiple_centers(ep_->tsp_dir_ + "/coverage_path.par");
  par_file_hgrid_multiple_centers << "PROBLEM_FILE = " << ep_->tsp_dir_
                                  << "/coverage_path.tsp\n";
  par_file_hgrid_multiple_centers << "GAIN23 = NO\n";
  par_file_hgrid_multiple_centers << "OUTPUT_TOUR_FILE =" << ep_->tsp_dir_
                                  << "/coverage_path.txt\n";
  par_file_hgrid_multiple_centers << "RUNS = 1\n";
}

int ExplorationManager::planExploreMotionHGrid(const Vector3d &pos, const Vector3d &vel,
                                                     const Vector3d &acc, const Vector3d &yaw) {
  ros::Time t1 = ros::Time::now();
  const ros::Time plan_start_time = t1;

  // Start planning
  // ROS_INFO("[ExplorationManager] planExploreMotionHGrid start time: %f",
  //          plan_start_time.toSec());
  // ROS_INFO("[ExplorationManager] Start pos: %f, %f, %f, vel: %f, %f, %f, acc: %f, %f, %f",
  //          pos.x(), pos.y(), pos.z(), vel.x(), vel.y(), vel.z(), acc.x(), acc.y(), acc.z());
  // LOG(INFO) << "[ExplorationManager] Start pos: " << pos.transpose()
  //           << ", vel: " << vel.transpose() << ", acc: " << acc.transpose();

  // Clear previous exploration information
  clearExplorationData();

  // Do global and local tour planning and retrieve the next viewpoint
  Vector3d next_pos;
  double next_yaw;

  // Update hierarchical grid mapping information: CCL decomposition and centering
  t1 = ros::Time::now();
  hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);
  double hgird_update_map_time = (ros::Time::now() - t1).toSec();

  // Time analysis for space decomposition and connectivity graph
  if (true) {
    double space_decomp_time, connectivity_graph_time;
    hierarchical_grid_->getLayerSpaceDecompTime(0, space_decomp_time);
    hierarchical_grid_->getLayerConnectivityGraphTime(0, connectivity_graph_time);
    ee_->space_decomp_times_.push_back(space_decomp_time);
    ee_->connectivity_graph_times_.push_back(connectivity_graph_time);
    ROS_INFO("[ExplorationManager] Hgrid update map time (total, space decomp, conn graph): "
             "%.2f, %.2f, %.2f ms",
             hgird_update_map_time * 1000, space_decomp_time * 1000,
             connectivity_graph_time * 1000);
  }

  // Insert frontiers into corresponding cells
  t1 = ros::Time::now();
  hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_);
  double hgird_input_frontiers_time = (ros::Time::now() - t1).toSec();
  ROS_INFO("[ExplorationManager] Hgrid input frontiers time: %.2f ms",
           hgird_input_frontiers_time * 1000);

  // Update hierarchical grid frontier information in each cell
  t1 = ros::Time::now();
  hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);
  double hgird_update_frontier_info_time = (ros::Time::now() - t1).toSec();
  ROS_INFO("[ExplorationManager] Hgrid update frontier info time: %.2f ms",
           hgird_update_frontier_info_time * 1000);

  int next_cell_id = -1, next_cell_id_grid_tour2 = -1;
  int next_center_id = -1;
  Position next_grid_pos;

  Position next_next_pos;
  double next_next_yaw;
  bool enable_next_next_pos = false;

  Eigen::MatrixXd cost_matrix2;
  vector<double> grid_tour2_cost;
  std::map<int, pair<int, int>> cost_mat_id_to_cell_center_id;

  t1 = ros::Time::now();
  cost_mat_id_to_cell_center_id.clear();
  // cost mat computation
  PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE);
  hierarchical_grid_->calculateCostMatrix2(pos, vel, yaw[0], ed_->grid_tour2_, cost_matrix2,
                                           cost_mat_id_to_cell_center_id);
  PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);

  double hgrid_cost_matrix2_time = (ros::Time::now() - t1).toSec();
  double hgrid_tsp2_time = 0.0;

  vector<int> tsp_indices;

  if (cost_matrix2.rows() <= 1) {
    ROS_WARN("[ExplorationManager] Cost matrix 2 size: %d", cost_matrix2.rows());
    return NO_GRID;
  } else if (cost_matrix2.rows() == 2) {
    ed_->grid_tour2_.clear();
    ed_->grid_tour2_.push_back(pos);
    ed_->grid_tour2_.push_back(hierarchical_grid_->getLayerCellCenters(
        0, cost_mat_id_to_cell_center_id[1].first, cost_mat_id_to_cell_center_id[1].second));
    next_cell_id = cost_mat_id_to_cell_center_id[1].first;

    grid_tour2_cost.clear();
    grid_tour2_cost.push_back(cost_matrix2(0, 1));
  } else {
    // multiple centers in one cell --> grid_tour2_

    TSPConfig hgrid_tsp_config;
    hgrid_tsp_config.dimension_ = cost_matrix2.rows();
    hgrid_tsp_config.problem_name_ = "coverage_path";
    hgrid_tsp_config.skip_first_ = true;
    hgrid_tsp_config.result_id_offset_ = 1; // get mat id not cell id

    t1 = ros::Time::now();

    vector<int> indices;
    double cost;
    solveTSP(cost_matrix2, hgrid_tsp_config, indices, cost);

    hgrid_tsp2_time = (ros::Time::now() - t1).toSec();

    ed_->grid_tour2_.clear();
    ed_->grid_tour2_.push_back(pos);
    ed_->grid_tour2_cell_centers_id_.clear();
    ed_->grid_tour2_cell_centers_id_.push_back(make_pair(-1, -1));

    grid_tour2_cost.clear();
    grid_tour2_cost.resize(indices.size());

    // // print indices
    // string indices_string;
    // for (auto idx : indices) {
    //   indices_string += std::to_string(idx) + ", ";
    // }
    // ROS_INFO("[ExplorationManager] Hgrid tour 2 indices: %s", indices_string.c_str());

    int last_index = 0;
    for (int i = 0; i < indices.size(); ++i) {
      pair<int, int> cell_id_center_id_pair = cost_mat_id_to_cell_center_id[indices[i]];
      // i is mat id
      int cell_id = cell_id_center_id_pair.first;
      int center_id = cell_id_center_id_pair.second;

      if (i == 0) {
        next_cell_id = cell_id;
        next_cell_id_grid_tour2 = cell_id;
        next_center_id = center_id;
        ROS_INFO("[ExplorationManager] Hgrid tour 2 next cell id: %d, center id: %d",
                 next_cell_id, next_center_id);
      }

      // Get center from cell cell_id
      Position center;
      hierarchical_grid_->getLayerCellCenters(0, cell_id, center_id, center);
      ed_->grid_tour2_.push_back(center);
      ed_->grid_tour2_cell_centers_id_.push_back(make_pair(cell_id, center_id));

      // Record cost for each segment
      grid_tour2_cost[i] = ((int)(cost_matrix2(last_index, indices[i]) * 100)) / 100.0;
      last_index = indices[i];
    }
    tsp_indices = indices;

    double grid_tour2_cost_sum = 0.0;
    for (auto cost : grid_tour2_cost) {
      grid_tour2_cost_sum += cost;
    }
    CHECK_NEAR(cost, grid_tour2_cost_sum, 1e-4);

    // print grid_tour2_cost
    // string grid_tour2_cost_string;
    // for (auto cost : grid_tour2_cost) {
    //   grid_tour2_cost_string += std::to_string(cost) + ", ";
    // }
    // ROS_INFO("[ExplorationManager] Hgrid tour 2 cost: %s", grid_tour2_cost_string.c_str());

    if (true) {
      // drawText grid_tour2_cost on the midpoint of each segment
      static int last_grid_tour2_cost_size = 0;
      for (int i = 0; i < last_grid_tour2_cost_size; ++i) {
        visualization_->removeText("grid_tour2_cost", i, PlanningVisualization::PUBLISHER::HGRID);
      }

      for (int i = 0; i < ed_->grid_tour2_.size() - 1; ++i) {
        visualization_->drawText(
            ed_->grid_tour2_[i] + 0.5 * (ed_->grid_tour2_[i + 1] - ed_->grid_tour2_[i]) +
                Eigen::Vector3d(0, 0, 0.5),
            to_string(grid_tour2_cost[i]), 0.2, PlanningVisualization::Color::Black(),
            "grid_tour2_cost", i, PlanningVisualization::PUBLISHER::HGRID);
      }
      last_grid_tour2_cost_size = grid_tour2_cost.size();
    }
  }

  // print sizes
  ROS_INFO("[ExplorationManager] Hgrid tour 2 cost matrix size: %d, indices size: %d, grid "
           "tour 2 size: %d",
           cost_matrix2.rows(), tsp_indices.size(), ed_->grid_tour2_.size());

  ROS_INFO("[ExplorationManager] Hgrid cost matrix 2 time: %.2f ms, TSP 2 time: %.2f ms",
           hgrid_cost_matrix2_time * 1000, hgrid_tsp2_time * 1000);
  ee_->cp_times_.push_back(make_pair(hgrid_cost_matrix2_time, hgrid_tsp2_time));

  // Time analysis
  // Get needed grids and frontiers
  vector<int> frontier_ids, frontier_ids_no_tsp;
  vector<Position> frontiers_vps;

  // Get frontiers in the first cell
  // hierarchical_grid_->getLayerCellFrontiers(0, ed_->grid_ids_[0],
  //                                           frontier_ids_no_tsp,
  //                                           frontiers_vps);
  // Changed to test hgrid multiple centers
  UniformGrid::CENTER_TYPE next_center_type;
  hierarchical_grid_->getLayerCellCenterType(0, next_cell_id, next_center_id, next_center_type);
  if (next_center_id != -1 && next_center_type != UniformGrid::CENTER_TYPE::UNKNOWN) {
    hierarchical_grid_->getLayerCellCenterFrontiers(0, next_cell_id, next_center_id,
                                                    frontier_ids_no_tsp, frontiers_vps);
  } else {
    // Only for the last cell and next center is an unknown center
    // If next center is unknown, get frontiers in the whole cell
    // next center idx is larger than the active free centers size, will cause allocation error
    hierarchical_grid_->getLayerCellFrontiers(0, next_cell_id, frontier_ids_no_tsp, frontiers_vps);
  }

  // Get all frontiers from next cell
  // hierarchical_grid_->getLayerCellFrontiers(0, next_cell_id,
  //                                           frontier_ids_no_tsp,
  //                                           frontiers_vps);

  if (true) {
    // print frontier_ids_no_tsp
    string frontier_ids_no_tsp_string;
    for (auto id : frontier_ids_no_tsp) {
      frontier_ids_no_tsp_string += std::to_string(id) + ", ";
    }
    ROS_INFO(
        "[ExplorationManager] Next cell id: %d, Frontier ids no tsp include unreachable: %s",
        next_cell_id, frontier_ids_no_tsp_string.c_str());
  }

  // Check current cell id and next cell id
  int current_cell_id;
  bool flag_different_current_next = false;
  current_cell_id = hierarchical_grid_->getLayerCellId(0, pos);
  if (current_cell_id != next_cell_id) {
    flag_different_current_next = true;

    ROS_WARN("[ExplorationManager] Current cell id: %d, next cell id: %d", current_cell_id,
             next_cell_id);

    // If different, frontiers in current cell is also needed to be considered into CP
    // Two step:
    // 1. add frontiers into sop problems (easy)
    // 2. remove current cell centers from cp (hard)
    vector<int> frontier_ids_current;
    vector<Position> frontiers_vps_current;
    hierarchical_grid_->getLayerCellFrontiers(0, current_cell_id, frontier_ids_current,
                                              frontiers_vps_current);
    frontier_ids_no_tsp.insert(frontier_ids_no_tsp.end(), frontier_ids_current.begin(),
                               frontier_ids_current.end());
    frontiers_vps.insert(frontiers_vps.end(), frontiers_vps_current.begin(),
                         frontiers_vps_current.end());

    string frontier_ids_current_string;
    for (auto id : frontier_ids_current) {
      frontier_ids_current_string += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Current cell id: %d, Frontier ids no tsp include "
             "unreachable: %s",
             current_cell_id, frontier_ids_current_string.c_str());
  }

  frontier_ids = frontier_ids_no_tsp;

  // Deploy new CP strategy with frontiers
  // TODO: insert frontier viewpoints into CP
  // CP: grid_tour2_, size = n
  // frontier vps: frontier_ids, size = m
  // grid_tour2_cost, size = n - 1, cost of each segment
  // cost matrix: (n + m) * (n + m)
  // cost matrix: n * n part could reuse the previous one
  // if (active_cell_ids.size() > 1 && frontier_ids.size() > 0) {
  if (frontier_ids.size() > 0) {
    auto checkPathUnknown = [&](const vector<Position> &path) {
      for (int i = 0; i < path.size() - 1; ++i) {
        Position start_pos = path[i];
        Position end_pos = path[i + 1];

        // Raycast
        PathCostEvaluator::caster_->input(start_pos, end_pos);
        VoxelIndex idx;
        while (PathCostEvaluator::caster_->nextId(idx)) {
          if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
              voxel_mapping::OccupancyType::UNKNOWN) {
            return true;
          }
        }
      }

      return false;
    };

    t1 = ros::Time::now();

    Eigen::MatrixXd cost_matrix_tmp1, cost_matrix_tmp2, cost_matrix_tmp3;
    cost_matrix_tmp1.resize(frontier_ids.size(), frontier_ids.size());
    cost_matrix_tmp2.resize(frontier_ids.size(), ed_->grid_tour2_.size()); // From frt to CP
    cost_matrix_tmp3.resize(ed_->grid_tour2_.size(), frontier_ids.size()); // From CP to frt

    double astar_resolution_ori = PathCostEvaluator::astar_->getResolution();
    double astar_max_search_time_ori = PathCostEvaluator::astar_->getMaxSearchTime();
    PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE2);
    // Get cost matrix for frontiers, cost_matrix_tmp1
    for (int i = 0; i < frontier_ids.size(); ++i) {
      for (int j = i; j < frontier_ids.size(); ++j) {
        if (i == j) {
          cost_matrix_tmp1(i, j) = 0.0;
        } else {
          vector<Position> path;
          double cost = PathCostEvaluator::computeCostUnknown(
              ed_->points_[frontier_ids[i]], ed_->points_[frontier_ids[j]],
              ed_->yaws_[frontier_ids[i]], ed_->yaws_[frontier_ids[j]], Eigen::Vector3d::Zero(),
              0.0, path);
          if (checkPathUnknown(path) && cost < 499.0) {
            cost *= ep_->unknown_penalty_factor_;
          }

          cost_matrix_tmp1(i, j) = cost;
          cost_matrix_tmp1(j, i) = cost;

          // CHECK_LT(cost, 499.0) << "Cost from frontier " << frontier_ids[i] << " to "
          //                       << frontier_ids[j] << " is high (unreachable)";
        }
      }
    }

    // Get cost matrix for frontiers and grid tour, cost_matrix_tmp2 and cost_matrix_tmp3
    for (int i = 0; i < frontier_ids.size(); ++i) {
      for (int j = 0; j < ed_->grid_tour2_.size(); ++j) {
        vector<Position> path;

        // cost1: from frt to CP
        // cost2: from CP to frt
        double cost1, cost2;

        // Only compute cost in a certain range
        if ((ed_->points_[frontier_ids[i]] - ed_->grid_tour2_[j]).norm() >
            ep_->hybrid_search_radius_) {
          cost1 = (ed_->points_[frontier_ids[i]] - ed_->grid_tour2_[j]).norm() + 1000.0;
          cost2 = (ed_->points_[frontier_ids[i]] - ed_->grid_tour2_[j]).norm() + 1000.0;

          pair<int, int> cell_center_id_pair = ed_->grid_tour2_cell_centers_id_[j];

          // ROS_WARN("[ExplorationManager] Frontier %d to CP %d (Cell %d, Center %d) is too "
          //          "far away",
          //          frontier_ids[i], j, cell_center_id_pair.first, cell_center_id_pair.second);
        } else {
          if (j == 0) {
            // Current position, add yaw cost
            cost1 = PathCostEvaluator::computeCost(ed_->points_[frontier_ids[i]],
                                                   ed_->grid_tour2_[j], ed_->yaws_[frontier_ids[i]],
                                                   yaw[0], Vector3d::Zero(), 0.0, path);
            cost2 = cost1;
          } else {
            // Nodes on CP add estimated yaw cost
            Eigen::Vector3d cp_yaw_dir =
                (j == ed_->grid_tour2_.size() - 1)
                    ? (ed_->grid_tour2_[j] - ed_->grid_tour2_[j - 1]).normalized()
                    : (ed_->grid_tour2_[j + 1] - ed_->grid_tour2_[j]).normalized();
            cp_yaw_dir.z() = 0.0;
            cp_yaw_dir.normalized();

            double yaw_cp = atan2(cp_yaw_dir[1], cp_yaw_dir[0]);

            // ed_->yaws_[frontier_ids[i]] to vp_yaw_dir
            Eigen::Vector3d vp_yaw_dir = Eigen::Vector3d(cos(ed_->yaws_[frontier_ids[i]]),
                                                         sin(ed_->yaws_[frontier_ids[i]]), 0.0);

            cost1 = PathCostEvaluator::computeCostUnknown(
                ed_->points_[frontier_ids[i]], ed_->grid_tour2_[j], ed_->yaws_[frontier_ids[i]],
                yaw_cp, Vector3d::Zero(), 0.0, path);
            if (checkPathUnknown(path) && cost1 < 499.0) {
              // std::cout << "From " << frontier_ids[i] << " to " << j << " is unknown" <<
              // std::endl;
              cost1 *= ep_->unknown_penalty_factor_;
            }
            path.clear();

            // CHECK_LT(cost1, 499.0) << "Cost from frontier " << frontier_ids[i] << " to CP" << j
            //                        << " is high (unreachable)";

            cost2 = cost1;

            CHECK_GT(cost2, 1e-4) << "Cost from CP" << j << " to frontier " << frontier_ids[i]
                                  << " is zero";

            // CHECK_LT(cost2, 499.0) << "Cost from CP" << j << " to frontier " << frontier_ids[i]
            //                        << " is high (unreachable)";
          }
        }
        cost_matrix_tmp2(i, j) = cost1;
        cost_matrix_tmp3(j, i) = cost2;
      }
    }
    PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);

    double sop_cost_matrix_time = (ros::Time::now() - t1).toSec();
    ROS_INFO("[ExplorationManager] SOP cost matrix time: %.2f ms",
             sop_cost_matrix_time * 1000.0);

    int scale_factor = 10; // sop cost matrix scale factor from double to int
    Eigen::MatrixXi cost_matrix_sop =
        Eigen::MatrixXi::Zero(ed_->grid_tour2_.size() + frontier_ids.size(),
                              ed_->grid_tour2_.size() + frontier_ids.size());
    // cout << "cost_matrix_sop size:  " << cost_matrix_sop.rows() << "  " << cost_matrix_sop.cols()
    //      << endl;

    // Precedence constraint, if grid_tour2_[i] is after grid_tour2_[j], then cost_mat[i,j] = -1
    for (int i = 0; i < ed_->grid_tour2_.size(); ++i) {
      for (int j = 0; j < ed_->grid_tour2_.size(); ++j) {
        if (i == j) {
          cost_matrix_sop(i, j) = 0;
        } else if (i > j) {
          cost_matrix_sop(i, j) = -1;
        } else if (j == i + 1) {
          cost_matrix_sop(i, j) = (int)(grid_tour2_cost[i] * scale_factor);
          // if (j == ed_->grid_tour2_.size() - 1)
          //   cost_matrix_sop(i, j) = 1000000;
        } else {
          // Accumulate cost
          double cost = 0.0;
          for (int k = i; k < j; ++k) {
            cost += grid_tour2_cost[k] * scale_factor;
          }

          double cost_tsp = 100.0;
          if (i == 0) {
            cost_tsp = cost_matrix2(0, tsp_indices[j - 1]);
          } else {
            cost_tsp = cost_matrix2(tsp_indices[i - 1], tsp_indices[j - 1]);
          }
          cost_tsp *= scale_factor;

          // cost_matrix_sop(i, j) = (int)cost;
          cost_matrix_sop(i, j) = std::min((int)cost, (int)cost_tsp);
        }
      }
    }

    // cost_matrix_sop(0, ed_->grid_tour2_.size() - 1) = 1000000;
    // Add cost_matrix_tmp1 and cost_matrix_tmp2 to cost_matrix_sop
    // MatrixXd to MatrixXi
    cost_matrix_sop.block(ed_->grid_tour2_.size(), ed_->grid_tour2_.size(), frontier_ids.size(),
                          frontier_ids.size()) = (cost_matrix_tmp1 * scale_factor).cast<int>();
    cost_matrix_sop.block(ed_->grid_tour2_.size(), 0, frontier_ids.size(),
                          ed_->grid_tour2_.size()) = (cost_matrix_tmp2 * scale_factor).cast<int>();
    cost_matrix_sop.block(0, ed_->grid_tour2_.size(), ed_->grid_tour2_.size(),
                          frontier_ids.size()) = (cost_matrix_tmp3 * scale_factor).cast<int>();

    // Change element in cost_matrix_sop if > 10000 then change to 10000
    for (int i = 0; i < cost_matrix_sop.rows(); ++i) {
      for (int j = 0; j < cost_matrix_sop.cols(); ++j) {
        cost_matrix_sop(i, j) = std::min(cost_matrix_sop(i, j), 10000);
      }
    }

    // Frontiers precedence constraint, all frontiers must be visited after current position
    for (int i = ed_->grid_tour2_.size(); i < cost_matrix_sop.rows(); ++i) {
      cost_matrix_sop(i, 0) = -1;
    }

    // print cost matrix sop
    // std::cout << "Cost matrix sop:" << std::endl;
    // std::cout << cost_matrix_sop << std::endl;

    // Remove next position from cost_matrix_sop
    Eigen::MatrixXi cost_matrix_sop_remove_next =
        Eigen::MatrixXi::Zero(ed_->grid_tour2_.size() + frontier_ids.size() - 1,
                              ed_->grid_tour2_.size() + frontier_ids.size() - 1);
    cost_matrix_sop_remove_next.block(0, 0, 1, 1) = cost_matrix_sop.block(0, 0, 1, 1);
    cost_matrix_sop_remove_next.block(0, 1, 1, cost_matrix_sop_remove_next.rows() - 1) =
        cost_matrix_sop.block(0, 2, 1, cost_matrix_sop_remove_next.rows() - 1);
    cost_matrix_sop_remove_next.block(1, 0, cost_matrix_sop_remove_next.rows() - 1, 1) =
        cost_matrix_sop.block(2, 0, cost_matrix_sop_remove_next.rows() - 1, 1);
    cost_matrix_sop_remove_next.block(1, 1, cost_matrix_sop_remove_next.rows() - 1,
                                      cost_matrix_sop_remove_next.rows() - 1) =
        cost_matrix_sop.block(2, 2, cost_matrix_sop_remove_next.rows() - 1,
                              cost_matrix_sop_remove_next.rows() - 1);

    // std::cout << "Cost matrix sop no next:" << std::endl;
    // std::cout << cost_matrix_sop_remove_next << std::endl;

    t1 = ros::Time::now();
    vector<int> sop_path;
    solveSOP(cost_matrix_sop_remove_next, sop_path);

    double sop_time = (ros::Time::now() - t1).toSec();
    ROS_INFO("[ExplorationManager] SOP time: %.2f ms", sop_time * 1000.0);
    CHECK_LE(sop_time, 1.0) << "SOP solver internal error detected, solver blocked with unknown "
                               "error. Please restart the planner";
    ee_->sop_times_.push_back(make_pair(sop_cost_matrix_time, sop_time));

    // Draw SOP path
    vector<Vector3d> grid_tour_tmp;
    for (int i : sop_path) {
      if (i < ed_->grid_tour2_.size() - 1) {
        if (i == 0)
          grid_tour_tmp.push_back(ed_->grid_tour2_[i]);
        else
          grid_tour_tmp.push_back(ed_->grid_tour2_[i + 1]); // next pos is removed
      } else {
        grid_tour_tmp.push_back(ed_->points_[frontier_ids[i - (ed_->grid_tour2_.size() - 1)]]);
      }
    }
    for (auto &pt : grid_tour_tmp) {
      pt.z() -= 0.5;
    }
    visualization_->drawLines(grid_tour_tmp, 0.1, PlanningVisualization::Color::Yellow(),
                              "hgrid_tour_mc_frt", 0, PlanningVisualization::PUBLISHER::HGRID);

    // Extract frontier ids from sop_path
    vector<int> frontier_ids_from_sop_path;
    for (int i : sop_path) {
      if (i == 0)
        continue;
      if (i >= ed_->grid_tour2_.size() - 1)
        frontier_ids_from_sop_path.push_back(frontier_ids[i - (ed_->grid_tour2_.size() - 1)]);
      else {
        next_cell_id = hierarchical_grid_->getLayerCellId(0, ed_->grid_tour2_[i + 1]);
        next_grid_pos = ed_->grid_tour2_[i + 1];
        break;
      }
    }
    frontier_ids = frontier_ids_from_sop_path;

    // Print frontier ids from sop_path
    string frontier_ids_from_sop_path_str;
    for (auto id : frontier_ids_from_sop_path) {
      frontier_ids_from_sop_path_str += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Frontier ids from sop_path: %s",
             frontier_ids_from_sop_path_str.c_str());
  }

  if (false) {
    // Debug information: visulize the frontier IDs at frontier center
    static std::vector<int> last_frontier_ids;
    // Clear previous frontier ids
    for (auto i : last_frontier_ids)
      visualization_->removeText("frontier_id_active", i,
                                 PlanningVisualization::PUBLISHER::FRONTIER);
    // Publish new frontier ids
    for (auto i : frontier_ids)
      visualization_->drawText(ed_->averages_[i], to_string(i), 1.5,
                               PlanningVisualization::Color::White(), "frontier_id_active", i,
                               PlanningVisualization::PUBLISHER::FRONTIER);
    last_frontier_ids = frontier_ids;
  }

  // Plan with different strategies according to the hgrid planning result
  if (ed_->grid_tour2_.size() <= 1) {
    // Finish exploration
    ROS_INFO("[ExplorationManager] ed_->grid_tour2_.size() <= 1, no grid");
    return NO_GRID;
  } else if (frontier_ids.size() == 0) {
    // The assigned grid cell contains no frontier viewpoints
    ROS_WARN("[ExplorationManager] No frontier viewpoint in next grid cell");

    // Find a viewpoint from frontiers with averages in the grid cell
    // This can help explore the next grid cell first, maintain CP consistency
    vector<int> cell_frontier_ids;
    vector<Position> cell_frontier_viewpoints;
    vector<double> cell_frontier_yaws;
    vector<double> cell_frontier_costs;
    for (int i = 0; i < ed_->averages_.size(); i++) {
      if (hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]) == next_cell_id_grid_tour2) {
        // If the frontier's average is in the next grid cell, evaluate its cost from current
        // position
        vector<Eigen::Vector3d> path;
        double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
                                                     vel, yaw[1], path);
        if (cost > 499.0) {
          ROS_WARN("[ExplorationManager] Frontier %d average is in the next grid cell but "
                   "cannot be reached",
                   i);
          continue;
        }

        cell_frontier_viewpoints.push_back(ed_->points_[i]);
        cell_frontier_yaws.push_back(ed_->yaws_[i]);
        cell_frontier_costs.push_back(cost);

        ROS_INFO(
            "[ExplorationManager] Frontier %d average is in the next grid cell with cost: "
            "%.2lf, viewpoint: %.2lf, %.2lf, %.2lf",
            i, cell_frontier_costs.back(), ed_->points_[i].x(), ed_->points_[i].y(),
            ed_->points_[i].z());
        // break;
      }
    }

    if (cell_frontier_viewpoints.size() == 0) {
      // No frontier in next grid of grid_tour2, find a nearest viewpoint in sop_path
      for (int i = 0; i < ed_->averages_.size(); i++) {
        if (hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]) == next_cell_id) {
          // If the frontier's average is in the next grid cell, evaluate its cost from current
          // position
          vector<Eigen::Vector3d> path;
          double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
                                                       vel, yaw[1], path);
          if (cost > 499.0) {
            ROS_WARN("[ExplorationManager] Frontier %d average is in the next grid cell but "
                     "cannot be reached",
                     i);
            continue;
          }

          cell_frontier_viewpoints.push_back(ed_->points_[i]);
          cell_frontier_yaws.push_back(ed_->yaws_[i]);
          cell_frontier_costs.push_back(cost);

          ROS_INFO(
              "[ExplorationManager] Frontier %d average is in the next grid cell with cost: "
              "%.2lf, viewpoint: %.2lf, %.2lf, %.2lf",
              i, cell_frontier_costs.back(), ed_->points_[i].x(), ed_->points_[i].y(),
              ed_->points_[i].z());
          // break;
        }
      }
    }

    if (cell_frontier_viewpoints.size() > 0) {
      // Find the viewpoint with minimum cost, greedy
      std::vector<double>::iterator min_cost_it =
          std::min_element(cell_frontier_costs.begin(), cell_frontier_costs.end());
      int min_cost_id = std::distance(cell_frontier_costs.begin(), min_cost_it);

      next_pos = cell_frontier_viewpoints[min_cost_id];
      next_yaw = cell_frontier_yaws[min_cost_id];
    } else {
      // No frontier in next grid, find a nearest viewpoint
      ROS_WARN("[ExplorationManager] No frontier average in next grid cell either");

      Eigen::Vector3d grid_center = ed_->grid_tour2_[1];
      double min_cost = std::numeric_limits<double>::max();
      int min_cost_id = -1;
      for (int i = 0; i < ed_->points_.size(); ++i) {
        // Find a nearest viewpoint from next cell (to maintain CP consistency)
        // But using nearest viewpoint from next cell has reachability issue
        // Using nearest viewpoint from current position will break CP consistency
        vector<Eigen::Vector3d> path;
        // Add yaw consideration (looking at the next cell is better)
        Eigen::Vector3d dir_heuristic = grid_center - ed_->points_[i];
        dir_heuristic = Eigen::Vector3d(dir_heuristic.x(), dir_heuristic.y(), 0.0);
        dir_heuristic.normalize();
        Eigen::Vector3d cross_vec = Eigen::Vector3d::UnitX().cross(dir_heuristic);
        double yaw_heuristic = acos(dir_heuristic.dot(Eigen::Vector3d::UnitX()));
        if (cross_vec.z() < 0)
          yaw_heuristic = -yaw_heuristic;
        double cost = PathCostEvaluator::computeCostUnknown(grid_center, ed_->points_[i],
                                                            yaw_heuristic, ed_->yaws_[i],
                                                            Eigen::Vector3d::Zero(), 0.0, path);

        if (cost < min_cost) {
          min_cost = cost;
          min_cost_id = i;
        }
      }

      // Check reachability from current position
      vector<Eigen::Vector3d> path;
      double cost = PathCostEvaluator::computeCost(pos, ed_->points_[min_cost_id], yaw[0],
                                                   ed_->yaws_[min_cost_id], vel, yaw[1], path);
      if (cost > 499.0) {
        ROS_WARN("[ExplorationManager] Frontier %d average is near next cell but not "
                 "reachable from current position",
                 min_cost_id);

        min_cost = std::numeric_limits<double>::max();
        min_cost_id = -1;
        for (int i = 0; i < ed_->points_.size(); ++i) {
          // Find a nearest viewpoint from current position
          vector<Eigen::Vector3d> path;
          double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
                                                       vel, yaw[1], path);

          if (cost < min_cost) {
            min_cost = cost;
            min_cost_id = i;
          }
        }
      }

      next_pos = ed_->points_[min_cost_id];
      next_yaw = ed_->yaws_[min_cost_id];
    }

    // For visualization
    ed_->refined_tour_ = {pos, next_pos};
    ed_->refined_points_ = {next_pos};
    ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};

    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], next_yaw);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
      ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
    }
  } else if (frontier_ids.size() == 1) {
    ROS_WARN("[ExplorationManager] Single frontier in next grid cell");
    // print frontier_ids
    string frontier_ids_str;
    for (auto id : frontier_ids) {
      frontier_ids_str += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Frontier ids: %s", frontier_ids_str.c_str());

    // Single frontier, find the min cost viewpoint for it
    ed_->refined_ids_ = {frontier_ids[0]};
    ed_->unrefined_points_ = {ed_->points_[frontier_ids[0]]};
    frontier_finder_->getViewpointsInfo(pos, {frontier_ids[0]}, ep_->top_view_num_, ep_->max_decay_,
                                        ed_->n_points_, ed_->n_yaws_);
    ROS_INFO("[ExplorationManager] Frontier id: %d,  #n_points: %d, #n_yaws: %d",
             frontier_ids[0], ed_->n_points_[0].size(), ed_->n_yaws_[0].size());

    // if (ed_->grid_ids_.size() <= 1) {
    if (ed_->grid_tour2_.size() <= 2) { // Only current position and next cell center
      // next_pos = ed_->points_[frontier_ids[0]];
      // next_yaw = ed_->yaws_[frontier_ids[0]];

      // Only one grid is assigned
      // frontier_ids has the only frontier in the grid, find the min cost viewpoint for it
      double min_cost = 100000;
      int min_cost_id = -1;
      vector<Vector3d> tmp_path;
      for (int i = 0; i < ed_->n_points_[0].size(); ++i) {
        auto tmp_cost = PathCostEvaluator::computeCost(pos, ed_->n_points_[0][i], yaw[0],
                                                       ed_->n_yaws_[0][i], vel, yaw[1], tmp_path);
        if (tmp_cost < min_cost) {
          min_cost = tmp_cost;
          min_cost_id = i;
        }
      }
      next_pos = ed_->n_points_[0][min_cost_id];
      next_yaw = ed_->n_yaws_[0][min_cost_id];

    } else {
      // ed_->grid_ids_.size() >= 2
      // ed_->grid_tour_.size() >= 3
      // More than one grid, the next grid is considered for path planning
      Eigen::Vector3d grid_pos;
      double grid_yaw;

      vector<double> refined_yaws;
      refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
                           ed_->refined_points_, refined_yaws);
      ROS_INFO("[ExplorationManager] Refined points: %d", ed_->refined_points_.size());
      if (ed_->refined_points_.empty()) {
        // No refined points, use the first viewpoint
        next_pos = ed_->points_[frontier_ids[0]];
        next_yaw = ed_->yaws_[frontier_ids[0]];
      } else {
        next_pos = ed_->refined_points_[0];
        next_yaw = refined_yaws[0];
      }
    }
    ed_->refined_points_ = {next_pos};
    ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};

    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], next_yaw);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
      ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
    }
  } else {
    // More than two frontiers are assigned
    ROS_WARN("[ExplorationManager] Multiple frontiers in next grid cell");
    // print frontier_ids
    string frontier_ids_str;
    for (auto id : frontier_ids) {
      frontier_ids_str += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Frontier ids: %s", frontier_ids_str.c_str());

    // Do refinement for the next few viewpoints in the global tour
    t1 = ros::Time::now();

    int knum = min(int(frontier_ids.size()), ep_->refined_num_);
    for (int i = 0; i < knum; ++i) {
      auto tmp = ed_->points_[frontier_ids[i]];
      ed_->unrefined_points_.push_back(tmp);
      ed_->refined_ids_.push_back(frontier_ids[i]);
      if ((tmp - pos).norm() > ep_->refined_radius_ && ed_->refined_ids_.size() >= 2)
        break;
    }

    // cout << "getViewpointsInfo" << endl;
    // Get top N viewpoints for the next K frontiers
    frontier_finder_->getViewpointsInfo(pos, ed_->refined_ids_, ep_->top_view_num_, ep_->max_decay_,
                                        ed_->n_points_, ed_->n_yaws_);
    for (int i = 0; i < ed_->n_points_.size(); ++i) {
      ROS_INFO("[ExplorationManager] Frontier id: %d,  #n_points: %d, #n_yaws: %d",
               ed_->refined_ids_[i], ed_->n_points_[i].size(), ed_->n_yaws_[i].size());
    }

    // cout << "refineLocalTourHGrid" << endl;
    vector<double> refined_yaws;
    refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
                         ed_->refined_points_, refined_yaws);
    if (ed_->refined_points_.empty()) {
      // No refined points, use the first viewpoint
      next_pos = ed_->points_[frontier_ids[0]];
      next_yaw = ed_->yaws_[frontier_ids[0]];
    } else {
      next_pos = ed_->refined_points_[0];
      next_yaw = refined_yaws[0];
    }

    next_next_pos = ed_->refined_points_[1];
    next_next_yaw = refined_yaws[1];
    enable_next_next_pos = true;

    // // HACK Code, to bypass the refinement
    // next_pos = ed_->points_[frontier_ids[0]];
    // next_yaw = ed_->yaws_[frontier_ids[0]];

    // Get refined view direction for visualization
    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      Vector3d view =
          ed_->refined_points_[i] + 2.0 * Vector3d(cos(refined_yaws[i]), sin(refined_yaws[i]), 0);
      ed_->refined_views_.push_back(view);
    }

    // Get refined view FOV for visualization
    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], refined_yaws[i]);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
      ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
    }

    double local_time = (ros::Time::now() - t1).toSec();
    ROS_INFO("[ExplorationManager] Local refine t: %.4lf", local_time);
  }

  CHECK_EQ(ed_->n_points_.size(), ed_->n_yaws_.size());
  for (size_t i = 0; i < ed_->n_points_.size(); ++i) {
    for (size_t j = 0; j < ed_->n_points_[i].size(); ++j) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->n_points_[i][j], ed_->n_yaws_[i][j]);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->n_views1_.insert(ed_->n_views1_.end(), v1.begin(), v1.end());
      ed_->n_views2_.insert(ed_->n_views2_.end(), v2.begin(), v2.end());
    }
  }

  ed_->next_pos_ = next_pos;
  ed_->next_yaw_ = next_yaw;
  ROS_INFO("[ExplorationManager] Next pos: %.2lf, %.2lf, %.2lf, yaw: %.2lf", next_pos[0],
           next_pos[1], next_pos[2], next_yaw);
  LOG(INFO) << "[ExplorationManager] Next pos: " << next_pos[0] << ", " << next_pos[1] << ", "
            << next_pos[2] << ", yaw: " << next_yaw;

  // Local planner
  // 原始逻辑：直接调用 planTrajToView(pos, vel, acc, yaw, next_pos, next_yaw)，
  // 它会自己 A* 搜 pos->next_pos，并生成单目标 B-spline。
  // 新逻辑：先统一准备 base A* path，再尝试 EOWI 插入机会 waypoint；
  // 如果 EOWI 成功，则使用 current->inserted_wp->local_goal 的 merged A* path 生成 B-spline；
  // 如果 EOWI 失败，则使用原始 base_local_path 生成 B-spline；
  // 极端失败时直接返回 FAIL，不再调用 planTrajToView()，避免重复 A* 和旧逻辑覆盖。
  if (planTrajWithEOWIOrFallback(pos, vel, acc, yaw, next_pos, next_yaw) == FAIL) {
    return FAIL;
  }

  // Time analysis for total planning
  double plan_total_time = (ros::Time::now() - plan_start_time).toSec();
  // ROS_BLUE_STREAM("[ExplorationManager] Exploration planner total time: "
  //                 << std::setprecision(4) << plan_total_time * 1000.0 << "ms, replan duration: "
  //                 << ep_->replan_duration_ * 1000.0 << "ms");
  // ROS_ERROR_COND(plan_total_time > ep_->replan_duration_,
  //                "[ExplorationManager] Total time too long!");
  ee_->total_times_.push_back(plan_total_time);

  // if (false) {
  //   static std::vector<double> computing_times;
  //   static double computing_times_sum = 0.0;
  //   computing_times.push_back(plan_total_time);
  //   computing_times_sum += computing_times.back();
  //   double computing_time_avg = computing_times_sum / computing_times.size();
  //   // ROS_INFO("[ExplorationManager] Average computation time: %2.3fs",
  //   computing_time_avg); std::ofstream computing_time_file;
  //   computing_time_file.open("/home/eason/workspace/exploration_ws/exp_computing_times",
  //                            std::ios::app);
  //   computing_time_file << computing_times.back() << std::endl;
  //   computing_time_file.close();
  // }

  return SUCCEED;
}


void ExplorationManager::clearEOWIVisualization() {
  // 这个函数只负责清空 RViz 里上一次 EOWI 发布的 marker。
  // 为什么需要单独清空：如果某一轮没有 EOWI 结果，旧椭圆和旧保留区域不应该继续留在 RViz 中误导判断。
  if (!eowi_marker_pub_) return;                                  // publisher 还没初始化时直接返回。
  visualization_msgs::MarkerArray array;                          // MarkerArray 一次发布多个 marker 操作。
  visualization_msgs::Marker marker;                              // 创建一个 DELETEALL marker。
  marker.header.frame_id = "world";                              // FALCON 仿真常用 world 坐标系；若你的 RViz 固定坐标不同，可改成 map。
  marker.header.stamp = ros::Time::now();                         // 使用当前 ROS 时间戳。
  marker.ns = "eowi";                                             // 命名空间统一为 eowi。
  marker.id = 0;                                                   // id 对 DELETEALL 不重要。
  marker.action = visualization_msgs::Marker::DELETEALL;           // 删除本 topic 下所有旧 marker。
  array.markers.push_back(marker);                                 // 放入数组。
  eowi_marker_pub_.publish(array);                                 // 发布删除命令。
}

void ExplorationManager::publishEOWIVisualization(
    const EllipseOpportunityWaypointInserter::Result &result,
    const vector<Vector3d> &base_local_path) {
  // 这个函数把 EOWI 的关键中间结果发布到 RViz。
  // 可视化内容包括：base path、椭圆机会范围、Step2 保留区域、候选 viewpoint、最终 merged path。
  if (!eowi_marker_pub_) return;                                  // publisher 还没初始化时直接返回。

  visualization_msgs::MarkerArray array;                          // 本轮要发布的 marker 数组。
  visualization_msgs::Marker clear_marker;                        // 先清空旧 marker，防止残留。
  clear_marker.header.frame_id = "world";                         // 坐标系与后续 marker 保持一致。
  clear_marker.header.stamp = ros::Time::now();                    // 当前时间。
  clear_marker.ns = "eowi";                                       // 所有 marker 使用同一命名空间。
  clear_marker.id = 0;                                             // 删除 marker 的 id。
  clear_marker.action = visualization_msgs::Marker::DELETEALL;     // 删除旧 marker。
  array.markers.push_back(clear_marker);                           // 加入删除操作。

  auto toPoint = [](const Vector3d &p) {                           // 局部 lambda：Eigen::Vector3d 转 geometry_msgs::Point。
    geometry_msgs::Point q;                                        // 创建 ROS 点。
    q.x = p.x();                                                   // 写入 x。
    q.y = p.y();                                                   // 写入 y。
    q.z = p.z();                                                   // 写入 z。
    return q;                                                      // 返回 ROS 点。
  };                                                               // lambda 结束。

  auto makeBaseMarker = [](int id, int type, const std::string &ns) { // 局部 lambda：创建 marker 的公共字段。
    visualization_msgs::Marker marker;                             // 创建 marker。
    marker.header.frame_id = "world";                             // 坐标系。
    marker.header.stamp = ros::Time::now();                        // 时间戳。
    marker.ns = ns;                                                // marker 命名空间。
    marker.id = id;                                                // marker id。
    marker.type = type;                                            // marker 类型。
    marker.action = visualization_msgs::Marker::ADD;               // 添加或更新 marker。
    marker.pose.orientation.w = 1.0;                               // 单位四元数，避免 RViz 警告。
    return marker;                                                 // 返回 marker。
  };                                                               // lambda 结束。

  int id = 1;                                                       // 从 1 开始编号，0 留给 DELETEALL。

  if (base_local_path.size() >= 2) {                               // base path 至少有两个点才显示线段。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 base path 线条。
        id++, visualization_msgs::Marker::LINE_STRIP, "eowi_base_path");
    marker.scale.x = 0.035;                                        // 线宽。
    marker.color.r = 0.6;                                          // 灰色 base path。
    marker.color.g = 0.6;
    marker.color.b = 0.6;
    marker.color.a = 0.9;
    for (const auto &p : base_local_path) marker.points.push_back(toPoint(p)); // 添加 base path 点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (result.ellipse_boundary_points.size() >= 3) {                // 椭圆边界至少需要 3 个点。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建椭圆 LINE_STRIP。
        id++, visualization_msgs::Marker::LINE_STRIP, "eowi_ellipse");
    marker.scale.x = 0.045;                                        // 椭圆线宽。
    marker.color.r = 1.0;                                          // 黄色椭圆。
    marker.color.g = 0.85;
    marker.color.b = 0.0;
    marker.color.a = 0.95;
    for (const auto &p : result.ellipse_boundary_points) marker.points.push_back(toPoint(p)); // 添加椭圆采样点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (!result.kept_region_points.empty()) {                        // Step2 保留区域 cell 非空时显示。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 POINTS marker。
        id++, visualization_msgs::Marker::POINTS, "eowi_kept_region_cells");
    marker.scale.x = 0.12;                                         // 点宽。
    marker.scale.y = 0.12;                                         // 点高。
    marker.color.r = 0.0;                                          // 绿色表示通过椭圆/走廊/PCA 筛选的保留区域。
    marker.color.g = 1.0;
    marker.color.b = 0.25;
    marker.color.a = 0.75;
    for (const auto &p : result.kept_region_points) marker.points.push_back(toPoint(p)); // 添加抽样 cell。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (!result.kept_region_centers.empty()) {                       // Step2 保留区域中心非空时显示。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 SPHERE_LIST marker。
        id++, visualization_msgs::Marker::SPHERE_LIST, "eowi_kept_region_centers");
    marker.scale.x = 0.28;                                         // 球直径 x。
    marker.scale.y = 0.28;                                         // 球直径 y。
    marker.scale.z = 0.28;                                         // 球直径 z。
    marker.color.r = 0.0;                                          // 青绿色中心点。
    marker.color.g = 0.9;
    marker.color.b = 0.9;
    marker.color.a = 0.9;
    for (const auto &p : result.kept_region_centers) marker.points.push_back(toPoint(p)); // 添加中心点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (!result.candidate_viewpoints.empty()) {                      // 完整评估通过的候选 viewpoint 非空时显示。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建候选 viewpoint 球。
        id++, visualization_msgs::Marker::SPHERE_LIST, "eowi_candidate_viewpoints");
    marker.scale.x = 0.36;                                         // 球直径 x。
    marker.scale.y = 0.36;                                         // 球直径 y。
    marker.scale.z = 0.36;                                         // 球直径 z。
    marker.color.r = 1.0;                                          // 橙色表示候选 viewpoint。
    marker.color.g = 0.45;
    marker.color.b = 0.0;
    marker.color.a = 0.95;
    for (const auto &p : result.candidate_viewpoints) marker.points.push_back(toPoint(p)); // 添加候选 viewpoint。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (result.merged_astar_path.size() >= 2 && result.success) {     // EOWI 成功时显示最终 path。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 merged path 线条。
        id++, visualization_msgs::Marker::LINE_STRIP, "eowi_merged_path");
    marker.scale.x = 0.06;                                         // 线宽略大于 base path。
    marker.color.r = 0.9;                                          // 紫色表示 EOWI 最终路径。
    marker.color.g = 0.1;
    marker.color.b = 1.0;
    marker.color.a = 0.95;
    for (const auto &p : result.merged_astar_path) marker.points.push_back(toPoint(p)); // 添加 path 点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  eowi_marker_pub_.publish(array);                                 // 一次性发布所有 EOWI marker。
}

double ExplorationManager::normalizeYawForEOWI(double yaw) {
  // 把任意 yaw 规整到 [-pi, pi)，避免 yaw 插值绕远路。
  while (yaw >= M_PI) yaw -= 2.0 * M_PI;        // 大于等于 pi 时，减去一个周期。
  while (yaw < -M_PI) yaw += 2.0 * M_PI;        // 小于 -pi 时，加上一个周期。
  return yaw;                                   // 返回规整后的 yaw。
}

double ExplorationManager::yawDiffForEOWI(double yaw1, double yaw2) {
  // 计算两个 yaw 的最小角距离，范围 [0, pi]。
  const double diff = fabs(normalizeYawForEOWI(yaw1 - yaw2)); // 先求差值，再规整，再取绝对值。
  return std::min(diff, 2.0 * M_PI - diff);                   // 防御式写法，确保取最短角距离。
}

double ExplorationManager::unwrapYawNear(double yaw, double reference) {
  // 把 yaw 平移若干个 2pi，使它尽量靠近 reference。
  // 原因：B-spline yaw 优化器更适合连续 yaw 序列；如果直接在 pi/-pi 处跳变，会导致大角速度。
  double y = normalizeYawForEOWI(yaw);             // 先规整到标准范围。
  double r = reference;                            // reference 可以是已经 unwrapped 的 yaw。
  while (y - r > M_PI) y -= 2.0 * M_PI;            // 如果 y 比 reference 大超过 pi，就向下平移一圈。
  while (y - r < -M_PI) y += 2.0 * M_PI;           // 如果 y 比 reference 小超过 pi，就向上平移一圈。
  return y;                                        // 返回和 reference 连续的 yaw。
}

bool ExplorationManager::searchPathWithAstar(const Vector3d &from, const Vector3d &to,
                                             vector<Vector3d> &path, double &path_len) {
  // 统一封装原始 FALCON 的 A* 搜索逻辑。
  // 为什么要单独封装：planTrajToView、EOWI 接入、fallback 都需要 A*；统一封装后可以避免重复代码。
  path.clear();                                    // 清空输出路径，避免失败时保留旧数据。
  path_len = 0.0;                                  // 清空输出长度。

  if (!planner_manager_ || !planner_manager_->path_finder_) { // path_finder_ 是 FastPlannerManager 初始化出来的原始 A*。
    ROS_ERROR("[ExplorationManager] searchPathWithAstar: path_finder is null.");
    return false;                                  // 没有 A* 对象，搜索失败。
  }

  planner_manager_->path_finder_->reset();         // 每次搜索前 reset，清理 open/close/path node 状态。
  planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT); // 第一轮使用原始 DEFAULT profile。
  int status = planner_manager_->path_finder_->search(from, to);       // 搜索 from -> to。

  if (status != Astar::REACH_END) {                // DEFAULT 没搜到终点时，沿用原始 planTrajToView 的 fallback 思路。
    planner_manager_->path_finder_->reset();       // 切换 profile 前 reset。
    planner_manager_->path_finder_->setProfile(Astar::PROFILE::MEDIUM); // 第二轮使用 MEDIUM profile，提高可达搜索鲁棒性。
    status = planner_manager_->path_finder_->search(from, to);          // 再搜一次。
  }

  planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);  // 不管成功失败，都恢复 DEFAULT，避免影响后续模块。

  if (status != Astar::REACH_END) {                // 两轮都没有到达终点。
    path.clear();                                  // 输出空路径。
    path_len = 0.0;                                // 输出长度 0。
    return false;                                  // 返回失败。
  }

  path = planner_manager_->path_finder_->getPath(); // 取出 A* 回溯路径。
  if (path.empty()) {                               // 防御：搜索成功但 path 为空。
    path_len = 0.0;
    return false;
  }

  planner_manager_->path_finder_->shortenPath(path); // 复用原始 shortenPath，去掉冗余折点，让后续 B-spline 更平滑。
  if (path.empty()) {                                // shorten 后仍然为空，认为失败。
    path_len = 0.0;
    return false;
  }

  path_len = Astar::pathLength(path);                // 用原始 Astar::pathLength 计算折线路径长度。
  return true;                                       // 搜索成功。
}

void ExplorationManager::truncatePathByLength(const vector<Vector3d> &path, double max_len,
                                              vector<Vector3d> &truncated_path) {
  // 按路径累计长度截断 A* path。
  // 这保留了原始 planTrajToView 的 7m 局部规划保护：目标很远时，本轮只执行前一段。
  truncated_path.clear();                            // 清空输出。
  if (path.empty()) return;                           // 输入为空时直接返回。

  if (max_len <= 1e-3) {                              // 如果 max_len <= 0，表示关闭截断保护。
    truncated_path = path;                            // 直接使用完整路径。
    return;                                           // 返回。
  }

  double acc_len = 0.0;                                // 累计长度。
  truncated_path.push_back(path.front());              // 起点必须保留。

  for (size_t i = 1; i < path.size(); ++i) {           // 从第二个点开始累加。
    const Vector3d prev = truncated_path.back();       // 当前输出路径的最后一个点。
    const Vector3d cur = path[i];                      // 输入路径的当前点。
    const double seg_len = (cur - prev).norm();        // 当前段长度。

    if (acc_len + seg_len >= max_len) {                // 如果加入整段会超过最大长度。
      const double remain = std::max(0.0, max_len - acc_len); // 还允许前进的长度。
      if (seg_len > 1e-6 && remain > 1e-6) {            // 当前段非退化且还有剩余长度。
        const Vector3d cut = prev + (cur - prev) * (remain / seg_len); // 在线段上插值出精确截断点。
        truncated_path.push_back(cut);                 // 把截断点作为本轮 local goal。
      }
      break;                                           // 达到截断长度后停止。
    }

    truncated_path.push_back(cur);                     // 当前点未超过 max_len，可以保留。
    acc_len += seg_len;                                // 更新累计长度。
  }

  if (truncated_path.size() < 2 && path.size() >= 2) {  // 防御：如果 max_len 太小导致只有起点。
    truncated_path.push_back(path[1]);                  // 至少保留一小段，避免 trajectory 输入无效。
  }
}

EXPL_RESULT ExplorationManager::planTrajFromPathAndYawWaypoints(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &acc, const Vector3d &yaw,
    const vector<Vector3d> &path, const double &goal_yaw_raw,
    const vector<double> &inserted_yaws_raw, const vector<double> &inserted_yaw_progress) {
  // 这个函数是新的公共 B-spline 生成底座。
  // 输入已经准备好的 A* path；它不再自己 A* 搜索，因此可以被 EOWI 成功分支和原始 fallback 分支共用。
  if (path.size() < 2) {                              // 轨迹至少需要起点和终点。
    ROS_ERROR("[ExplorationManager] planTrajFromPathAndYawWaypoints: path has fewer than 2 points.");
    return FAIL;
  }

  if ((path.front() - pos).norm() > 1.0) {             // 防御：path 起点离当前规划起点太远，说明上游传错 path。
    ROS_WARN("[ExplorationManager] planTrajFromPathAndYawWaypoints: path.front is far from current pos.");
  }

  // ---------- 1. 计算 yaw 时间下界 ----------
  // 原始 planTrajToView 只考虑 current_yaw -> goal_yaw；
  // 这里如果 EOWI 插入了中间 yaw，就累加 current -> inserted... -> goal 的 yaw 最小时间。
  vector<double> yaw_sequence;                         // yaw_sequence 保存起点 yaw、中间 yaw、终点 yaw。
  yaw_sequence.push_back(normalizeYawForEOWI(yaw[0]));  // 起点 yaw。
  for (double y : inserted_yaws_raw) {                  // 遍历 EOWI 插入 yaw。
    yaw_sequence.push_back(normalizeYawForEOWI(y));     // 中间 yaw 先规整到 [-pi, pi)。
  }
  yaw_sequence.push_back(normalizeYawForEOWI(goal_yaw_raw)); // 终点 yaw。

  double time_lb = 0.0;                                 // yaw 造成的位置轨迹时间下界。
  for (size_t i = 1; i < yaw_sequence.size(); ++i) {    // 遍历相邻 yaw。
    time_lb += yawDiffForEOWI(yaw_sequence[i], yaw_sequence[i - 1]) /
               std::max(1e-3, PathCostEvaluator::yd_); // 累加每段 yaw 旋转所需最短时间。
  }

  // ---------- 2. 调用原始 position B-spline 生成函数 ----------
  // 这里没有重写轨迹优化器，而是直接复用原始 FALCON 的 planExplorationPositionTraj。
  planner_manager_->planExplorationPositionTraj(path, vel, acc, time_lb, false); // 生成 position/velocity/acceleration B-spline。

  if (planner_manager_->local_data_.position_traj_.getTimeSum() < time_lb) { // 防御：轨迹时间没有满足 yaw 下界。
    ROS_ERROR("[ExplorationManager] Time lower bound not satisfied, time_lb: %.2lf, traj_time: %.2lf",
              time_lb, planner_manager_->local_data_.position_traj_.getTimeSum());
  }

  // ---------- 3. 生成 yaw B-spline waypoint 约束 ----------
  auto t1 = ros::Time::now();                          // 记录 yaw 规划开始时间。
  const int seg_num = 12;                               // 原始 yaw optimizer 使用 12 段，这里保持一致。
  const double dt_yaw = planner_manager_->local_data_.duration_ / seg_num; // 每个 yaw 段对应的实际时间。

  double start_yaw = normalizeYawForEOWI(yaw[0]);       // 起点 yaw。
  double goal_yaw = unwrapYawNear(goal_yaw_raw, start_yaw); // 终点 yaw 平移到靠近 start_yaw 的连续值。

  std::vector<Eigen::Vector3d> yaw_waypts;              // yaw optimizer 的中间约束点。
  std::vector<int> yaw_waypts_idx;                      // 每个 yaw 约束点对应的段索引。

  double prev_unwrapped_yaw = start_yaw;                // 用于中间 yaw 连续展开。
  int last_idx = 0;                                     // 记录上一个 yaw waypoint 的 idx，保证 idx 递增。

  for (size_t i = 0; i < inserted_yaws_raw.size(); ++i) { // 遍历 EOWI 插入 yaw。
    double progress = 0.0;                              // 当前 yaw 在轨迹上的归一化进度。
    if (i < inserted_yaw_progress.size()) {             // 如果 EOWI 提供了真实 path progress。
      progress = std::max(0.0, std::min(1.0, inserted_yaw_progress[i])); // 限制到 [0,1]。
    } else {                                            // 如果没有 progress，就退化成均匀分布。
      progress = static_cast<double>(i + 1) / static_cast<double>(inserted_yaws_raw.size() + 1);
    }

    int idx = static_cast<int>(std::round(progress * seg_num)); // 把 [0,1] progress 映射到 [0,12] idx。
    idx = std::max(1, std::min(seg_num - 1, idx));       // 中间 waypoint 不能放在 0 或 seg_num。
    if (idx <= last_idx) idx = std::min(seg_num - 1, last_idx + 1); // 保证 idx 严格递增，避免 optimizer 约束冲突。
    if (idx <= last_idx) continue;                       // 如果已经没有可用 idx，就跳过该 yaw。

    double y_unwrapped = unwrapYawNear(inserted_yaws_raw[i], prev_unwrapped_yaw); // 让当前 yaw 靠近上一个 yaw。
    yaw_waypts.push_back(Eigen::Vector3d(y_unwrapped, 0.0, 0.0)); // yaw waypoint 用 Vector3d 表示 [yaw, 0, 0]。
    yaw_waypts_idx.push_back(idx);                       // 保存 yaw waypoint 对应 idx。
    prev_unwrapped_yaw = y_unwrapped;                    // 更新连续 yaw 参考。
    last_idx = idx;                                      // 更新 last idx。
  }

  goal_yaw = unwrapYawNear(goal_yaw, prev_unwrapped_yaw); // 终点 yaw 再相对最后一个中间 yaw 连续展开。

  if (yaw_waypts.empty()) {                              // 如果没有 EOWI yaw，中间 yaw 为空。
    // 保留原始 planTrajToView 的简单 yaw 插值逻辑：每隔 2 段放一个 yaw waypoint，避免 yaw 轨迹过于松散。
    double yaw_diff = goal_yaw - start_yaw;              // 连续展开后的 yaw 差。
    int yaw_dir = yaw_diff >= 0.0 ? 1 : -1;              // yaw 旋转方向。
    yaw_diff = std::fabs(yaw_diff);                      // yaw 差绝对值。
    const bool flag_fast_yaw = (yaw_diff > PathCostEvaluator::yd_ * dt_yaw * seg_num); // 是否超过最大 yaw 能力。
    for (int i = 1; i < seg_num; i += 2) {               // 和原始逻辑一致：idx=1,3,5,...。
      double yaw_waypt = 0.0;                            // 当前 yaw waypoint。
      if (flag_fast_yaw) {                               // 如果需要快速转动，则按总差值均匀插值。
        yaw_waypt = start_yaw + yaw_diff * static_cast<double>(i) / seg_num * yaw_dir;
      } else {                                           // 否则按最大 yaw 速度逐段推进。
        yaw_waypt = start_yaw + PathCostEvaluator::yd_ * dt_yaw * i * yaw_dir;
      }
      if ((goal_yaw - yaw_waypt) * yaw_dir < 0.0) yaw_waypt = goal_yaw; // 防止超过目标 yaw。
      yaw_waypts.push_back(Eigen::Vector3d(yaw_waypt, 0.0, 0.0)); // 保存 yaw waypoint。
      yaw_waypts_idx.push_back(i);                      // 保存 yaw idx。
    }
  }

  // ---------- 4. 调用原始 yaw B-spline 生成函数 ----------
  planner_manager_->planExplorationYawWaypointsTraj(start_yaw, yaw[1], goal_yaw, yaw_waypts,
                                                    yaw_waypts_idx); // 生成 yaw/yawdot/yawddot B-spline。
  visualization_->drawYawWaypointsTraj(planner_manager_->local_data_.position_traj_,
                                       planner_manager_->local_data_.yaw_traj_, dt_yaw, yaw_waypts,
                                       yaw_waypts_idx);              // 复用原始 RViz 可视化。

  const double yaw_time = (ros::Time::now() - t1).toSec(); // 统计 yaw 轨迹规划时间。
  ROS_INFO("[ExplorationManager] Path-to-Bspline done, path_pts=%zu, eowi_yaw_pts=%zu, yaw_plan_t=%.4lf",
           path.size(), inserted_yaws_raw.size(), yaw_time); // 打印简洁日志。

  return SUCCEED;                                      // position 和 yaw 轨迹都已写入 planner_manager_->local_data_。
}

EXPL_RESULT ExplorationManager::planTrajWithEOWIOrFallback(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &acc, const Vector3d &yaw,
    const Vector3d &next_pos, const double &next_yaw) {
  // 新的局部轨迹入口。
  // 它先准备 base A* path，并按原始 7m 逻辑得到本轮真实执行的 base_local_path；
  // 然后让 EOWI 在 base_local_path 的局部范围里寻找顺路插入点；
  // EOWI 成功时使用 merged_astar_path 生成轨迹，失败时使用 base_local_path 生成轨迹。
  if ((pos - next_pos).norm() < 1e-2 && fabs(yaw[0] - next_yaw) < 1e-2) { // 目标和当前状态几乎一样。
    ROS_ERROR("[ExplorationManager] planTrajWithEOWIOrFallback: next_pos/yaw same as current.");
    return FAIL;                                          // 没有规划意义，返回失败。
  }

  auto t1 = ros::Time::now();                             // 记录局部轨迹准备开始时间。

  vector<Vector3d> base_full_path;                         // 原始 current_pos -> next_pos 的完整 A* path。
  double base_full_len = 0.0;                              // 完整 A* path 长度。
  if (!searchPathWithAstar(pos, next_pos, base_full_path, base_full_len)) { // 统一 A* 搜索。
    ROS_ERROR("[ExplorationManager] planTrajWithEOWIOrFallback: base A* failed.");
    return FAIL;                                          // base path 不可达，无法规划。
  }

  ed_->path_next_goal_ = base_full_path;                   // 保存完整 path，供原始可视化/调试使用。

  vector<Vector3d> base_local_path;                        // 本轮真实要优化的局部 path。
  truncatePathByLength(base_full_path, local_path_max_len_, base_local_path); // 保留原始 7m 保护。
  if (base_local_path.size() < 2) {                         // 截断后 path 无效。
    ROS_ERROR("[ExplorationManager] planTrajWithEOWIOrFallback: local path invalid.");
    return FAIL;                                          // 返回失败。
  }

  const Vector3d local_goal = base_local_path.back();       // 本轮局部轨迹真实终点；路径远时它不是 next_pos。
  ed_->next_goal_ = local_goal;                             // 保存本轮 local goal。

  ed_->eowi_used_ = false;                                  // 默认本轮不使用 EOWI。
  ed_->eowi_inserted_waypoints_.clear();                    // 清空上一轮 EOWI 插入点。
  ed_->eowi_inserted_yaws_.clear();                         // 清空上一轮 EOWI yaw。
  ed_->eowi_inserted_yaw_progress_.clear();                 // 清空上一轮 yaw progress。
  ed_->eowi_inserted_cluster_ids_.clear();                  // 清空上一轮 position insert 对应 cluster id。
  ed_->eowi_yaw_only_yaws_.clear();                         // 清空上一轮 yaw-only yaw 约束。
  ed_->eowi_yaw_only_progress_.clear();                     // 清空上一轮 yaw-only 进度。
  ed_->eowi_yaw_only_cluster_ids_.clear();                  // 清空上一轮 yaw-only 对应 cluster id。
  ed_->eowi_merged_path_.clear();                           // 清空上一轮最终 position path。
  ed_->eowi_base_time_ = 0.0;                               // 清空上一轮 base time。
  ed_->eowi_inserted_time_ = 0.0;                           // 清空上一轮 inserted time。

  bool try_eowi = use_eowi_ && eowi_inserter_ && !ed_->frontiers_.empty() &&
                  ed_->points_.size() == ed_->frontiers_.size(); // ed_->points_ 与 ed_->frontiers_ 对齐时才启用。

  if (try_eowi) {                                           // 如果 frontier 与 viewpoint 对齐，则尝试 EOWI。
    const double base_local_len = Astar::pathLength(base_local_path); // 计算 local path 长度，传给 EOWI，避免 EOWI 重复搜索 base A*。
    auto eowi_result = eowi_inserter_->planWithPreparedBasePath(
        pos, vel, acc, yaw[0], yaw[1], local_goal, next_yaw, ed_->frontiers_, ed_->points_,
        ed_->yaws_, base_local_path, base_local_len);        // EOWI 只在本轮 local path 范围内工作，不再处理远处 next_pos。

    ROS_INFO("[EOWI] %s", eowi_result.debug_summary.c_str()); // 打印 EOWI 摘要，确认候选、position insert、yaw-only 是否生效。
    ed_->eowi_ellipse_boundary_ = eowi_result.ellipse_boundary_points;   // 保存本轮椭圆范围，用于日志/可视化检查。
    ed_->eowi_kept_region_points_ = eowi_result.kept_region_points;      // 保存 Step2 保留区域 cell 采样点。
    ed_->eowi_kept_region_centers_ = eowi_result.kept_region_centers;    // 保存 Step2 保留区域中心。
    ed_->eowi_candidate_viewpoints_ = eowi_result.candidate_viewpoints;  // 保存完整候选 viewpoint。
    publishEOWIVisualization(eowi_result, base_local_path);              // 发布椭圆、保留区域和候选点到 RViz。

    if (eowi_result.success && !eowi_result.merged_astar_path.empty()) { // EOWI 至少产生 position insert 或 yaw-only 约束。
      vector<double> eowi_yaws_for_traj = eowi_result.inserted_yaws; // 先放入 position insert 的 yaw。
      vector<double> eowi_progress_for_traj = eowi_result.inserted_yaw_progress; // 先放入 position insert 的进度。
      eowi_yaws_for_traj.insert(eowi_yaws_for_traj.end(),          // 再合并 yaw-only yaw。
                                eowi_result.yaw_only_yaws.begin(),
                                eowi_result.yaw_only_yaws.end());
      eowi_progress_for_traj.insert(eowi_progress_for_traj.end(),  // 再合并 yaw-only 进度。
                                    eowi_result.yaw_only_progress.begin(),
                                    eowi_result.yaw_only_progress.end());

      ed_->eowi_used_ = true;                                      // 标记本轮使用 EOWI 结果。
      ed_->eowi_inserted_waypoints_ = eowi_result.inserted_waypoints; // 保存 position insert waypoint。
      ed_->eowi_inserted_yaws_ = eowi_result.inserted_yaws;         // 保存 position insert yaw。
      ed_->eowi_inserted_yaw_progress_ = eowi_result.inserted_yaw_progress; // 保存 position insert yaw 进度。
      ed_->eowi_inserted_cluster_ids_ = eowi_result.inserted_cluster_ids; // 保存 position insert cluster id。
      ed_->eowi_yaw_only_yaws_ = eowi_result.yaw_only_yaws;         // 保存 yaw-only yaw。
      ed_->eowi_yaw_only_progress_ = eowi_result.yaw_only_progress; // 保存 yaw-only 进度。
      ed_->eowi_yaw_only_cluster_ids_ = eowi_result.yaw_only_cluster_ids; // 保存 yaw-only cluster id。
      ed_->eowi_merged_path_ = eowi_result.merged_astar_path;       // 保存最终 position path。
      ed_->eowi_base_time_ = eowi_result.base_time;                 // 保存 base duration 估计。
      ed_->eowi_inserted_time_ = eowi_result.inserted_time;         // 保存 EOWI 后 duration 估计。

      const EXPL_RESULT ret = planTrajFromPathAndYawWaypoints(
          pos, vel, acc, yaw, eowi_result.merged_astar_path, next_yaw,
          eowi_yaws_for_traj, eowi_progress_for_traj);              // 用 EOWI 的 path/yaw 约束生成 B-spline。
      if (ret == SUCCEED) {                                        // EOWI 轨迹生成成功。
        const double t = (ros::Time::now() - t1).toSec();           // 统计局部规划耗时。
        ROS_INFO("[EOWI] used pos_insert=%zu, yaw_only=%zu, local planner t=%.4lf",
                 eowi_result.inserted_waypoints.size(),
                 eowi_result.yaw_only_yaws.size(), t);             // 打印本轮 EOWI 类型和耗时。
        return SUCCEED;                                            // EOWI 成功后直接返回，不再走旧 planTrajToView。
      }

      ROS_WARN("[EOWI] EOWI B-spline generation failed; fallback to prepared base_local_path without extra A*."); // EOWI 结果生成轨迹失败。
      ed_->eowi_used_ = false;                                     // fallback 后不把该轮计为有效使用 EOWI。
    }
  }

  if (!try_eowi) {                                                // 如果本轮没有尝试 EOWI。
    clearEOWIVisualization();                                      // 清掉旧的 EOWI RViz marker，避免旧结果误导。
  }

  // EOWI 没启用、没找到点、或 EOWI path 生成失败时，直接用 base_local_path 生成原始单目标轨迹。
  // 这一步不再调用 planTrajToView，因此不会重复 A* 搜 pos->next_pos。
  const EXPL_RESULT fallback_ret = planTrajFromPathAndYawWaypoints(
      pos, vel, acc, yaw, base_local_path, next_yaw, {}, {}); // 空 inserted_yaws 表示使用原始 yaw 插值逻辑。

  if (fallback_ret == FAIL) {                                // 极端情况下，base_local_path 也无法生成 B-spline。
    ROS_ERROR("[EOWI] base local path generation failed; return FAIL without re-calling planTrajToView to avoid duplicate A*."); // 不再 emergency 调旧函数，避免重复 A* 和递归式兜底。
    return FAIL;                                                   // 直接失败，让上层 FSM 按原流程处理。
  }

  const double t = (ros::Time::now() - t1).toSec();           // 统计 fallback 局部规划时间。
  ROS_INFO("[EOWI] fallback base local path, local planner t=%.4lf", t); // 打印 fallback 信息。
  return SUCCEED;                                            // fallback 轨迹生成成功。
}

EXPL_RESULT ExplorationManager::planTrajToView(const Vector3d &pos, const Vector3d &vel,
                                               const Vector3d &acc, const Vector3d &yaw,
                                               const Vector3d &next_pos,
                                               const double &next_yaw) {
  // 保留原始函数名作为兼容入口和紧急 fallback。
  // 现在它不再重复写一大段 A* + yaw 代码，而是复用 searchPathWithAstar、truncatePathByLength、planTrajFromPathAndYawWaypoints。
  if ((pos - next_pos).norm() < 1e-2 && fabs(yaw[0] - next_yaw) < 1e-2) { // 目标和当前状态几乎一样。
    ROS_ERROR("[ExplorationManager] planTrajToView: next_pos and next_yaw are the same as current pos and yaw");
    return FAIL;                                             // 返回失败。
  }

  vector<Vector3d> full_path;                                 // current_pos -> next_pos 的完整 A* path。
  double full_len = 0.0;                                      // 完整 A* path 长度。
  if (!searchPathWithAstar(pos, next_pos, full_path, full_len)) { // 统一 A* 搜索。
    ROS_ERROR("[ExplorationManager] planTrajToView: A* failed.");
    return FAIL;                                             // A* 失败。
  }

  ed_->path_next_goal_ = full_path;                           // 保存完整 path。

  vector<Vector3d> local_path;                                // 本轮优化的局部 path。
  truncatePathByLength(full_path, local_path_max_len_, local_path); // 复用 7m 截断保护。
  if (local_path.size() < 2) {                                // 局部 path 无效。
    ROS_ERROR("[ExplorationManager] planTrajToView: local path invalid.");
    return FAIL;                                             // 返回失败。
  }

  ed_->next_goal_ = local_path.back();                        // 保存本轮 local goal。
  return planTrajFromPathAndYawWaypoints(pos, vel, acc, yaw, local_path, next_yaw, {}, {}); // 生成原始单目标轨迹。
}

int ExplorationManager::updateFrontierStruct(const Eigen::Vector3d &pos) {

  auto t1 = ros::Time::now();
  ed_->views_.clear();
  ed_->views1_.clear();
  ed_->views2_.clear();

  // Search frontiers and group them into clusters
  frontier_finder_->searchFrontiers();

  Position update_bbox_min, update_bbox_max;
  frontier_finder_->getUpdateBBox(update_bbox_min, update_bbox_max);
  ed_->update_bbox_min_ = update_bbox_min;
  ed_->update_bbox_max_ = update_bbox_max;

  double frontier_time = (ros::Time::now() - t1).toSec();
  t1 = ros::Time::now();

  // Find viewpoints (x,y,z,yaw) for all clusters; find the informative ones
  frontier_finder_->computeFrontiersToVisit();

  // Retrieve the updated info
  frontier_finder_->getFrontiers(ed_->frontiers_);
  frontier_finder_->getTinyFrontiers(ed_->tiny_frontiers_);
  frontier_finder_->getDormantFrontiers(ed_->dormant_frontiers_);
  frontier_finder_->getFrontierBoxes(ed_->frontier_boxes_);

  frontier_finder_->getTopViewpointsInfo(pos, ed_->points_, ed_->yaws_, ed_->averages_);
  for (int i = 0; i < ed_->points_.size(); ++i) {
    ed_->views_.push_back(ed_->points_[i] +
                          2.0 * Vector3d(cos(ed_->yaws_[i]), sin(ed_->yaws_[i]), 0));

    vector<Vector3d> v1, v2;
    frontier_finder_->percep_utils_->setPose(ed_->points_[i], ed_->yaws_[i]);
    frontier_finder_->percep_utils_->getFOV(v1, v2);
    ed_->views1_.insert(ed_->views1_.end(), v1.begin(), v1.end());
    ed_->views2_.insert(ed_->views2_.end(), v2.begin(), v2.end());
  }
  if (ed_->frontiers_.empty()) {
    ROS_WARN("[ExplorationManager] No frontier");
    return 0;
  }

  double view_time = (ros::Time::now() - t1).toSec();
  // t1 = ros::Time::now();

  // double mat_time = (ros::Time::now() - t1).toSec();

  ROS_INFO("[ExplorationManager] Frontier number: %d, dormant frontier number: %d",
           ed_->frontiers_.size(), ed_->dormant_frontiers_.size());

  double total_time = frontier_time + view_time;
  ROS_INFO("[ExplorationManager] Frontier search t: %.2f ms, viewpoint t:  %.2f ms, "
           "frontier update total t: %.2f ms",
           frontier_time * 1000, view_time * 1000, total_time * 1000);
  LOG(INFO) << "[ExplorationManager] Frontier search t: " << frontier_time
            << ", viewpoint t: " << view_time << ", frontier update total t: " << total_time;

  latest_frontier_time_ = total_time;

  ee_->frontier_times_.push_back(total_time);

  return ed_->frontiers_.size();
}

vector<int> ExplorationManager::dijkstra(vector<vector<double>> &graph, int start, int end) {
  int N = graph.size();
  double INF = 1000.0;
  vector<double> dist(N, INF);
  vector<int> prev(N, -1);
  priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
  dist[start] = 0;
  pq.push(make_pair(0, start));
  while (!pq.empty()) {
    int u = pq.top().second;
    pq.pop();
    if (u == end) {
      break;
    }
    for (int v = 0; v < N; v++) {
      if (graph[u][v] < INF && dist[u] + graph[u][v] < dist[v]) {
        dist[v] = dist[u] + graph[u][v];
        prev[v] = u;
        pq.push(make_pair(dist[v], v));
      }
    }
  }
  vector<int> path;
  for (int u = end; u != -1; u = prev[u]) {
    path.push_back(u);
  }
  reverse(path.begin(), path.end());
  return path;
}

void ExplorationManager::refineLocalTourHGrid(
    const Vector3d &cur_pos, const Vector3d &cur_vel, const Vector3d &cur_yaw,
    const Vector3d &next_pos, const vector<vector<Vector3d>> &n_points,
    const vector<vector<double>> &n_yaws, vector<Vector3d> &refined_pts,
    vector<double> &refined_yaws) {
  int dim = 0;
  for (int i = 0; i < n_points.size(); ++i) {
    dim += n_points[i].size();
  }

  dim += 2; // Add current and next position

  vector<vector<double>> cost_matrix(dim, vector<double>(dim, 1000.0));

  vector<Vector3d> n_points_flatten;
  vector<double> n_yaws_flatten;
  vector<int> n_sizes;

  for (int i = 0; i < n_points.size(); ++i) {
    n_points_flatten.insert(n_points_flatten.end(), n_points[i].begin(), n_points[i].end());
    n_yaws_flatten.insert(n_yaws_flatten.end(), n_yaws[i].begin(), n_yaws[i].end());
    n_sizes.push_back(n_points[i].size());
  }

  int cummulative_size = 0;
  for (int i = 0; i < n_points.size(); ++i) {
    if (i == 0) {
      // Current position to first frontier's n_points
      // isAllInf is a failsafe for the case where all costs are inf, which will cause the
      // dijkstra to fail (no path found between two layers)
      bool isAllInf = true;
      for (unsigned int j = 0; j < n_points[i].size(); ++j) {
        vector<Position> tmp_path;
        cost_matrix[0][j + 1] = PathCostEvaluator::computeCost(
            cur_pos, n_points[i][j], cur_yaw[0], n_yaws[i][j], cur_vel, 0.0, tmp_path);
        if (cost_matrix[0][j + 1] < 1000.0)
          isAllInf = false;
        // DISBALED: Cannot go back to current position
        // cost_matrix[j + 1][0] = cost_matrix[0][j + 1];
      }
      if (isAllInf) {
        for (unsigned int j = 0; j < n_points[i].size(); ++j) {
          cost_matrix[0][j + 1] -= 1000.0;
        }
      }
    }

    if (i == n_points.size() - 1) {
      // to next pos, last column of cost mat
      bool isAllInf = true;
      for (unsigned int j = 0; j < n_points[i].size(); ++j) {
        vector<Position> tmp_path;
        cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] =
            PathCostEvaluator::computeCostUnknown(n_points[i][j], next_pos, n_yaws[i][j], 0.0,
                                                  Vector3d::Zero(), 0.0, tmp_path);
        if (cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] < 1000.0)
          isAllInf = false;
      }
      if (isAllInf) {
        for (unsigned int j = 0; j < n_points[i].size(); ++j) {
          cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] -= 1000.0;
        }
      }

      break;
    }

    int current_points_size = n_points[i].size();
    int next_points_size = n_points[i + 1].size();

    // Current points to next points
    for (int j = 0; j < current_points_size; ++j) {
      bool isAllInf = true;
      for (int k = 0; k < next_points_size; ++k) {
        vector<Position> tmp_path;
        cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] =
            PathCostEvaluator::computeCostUnknown(n_points[i][j], n_points[i + 1][k], n_yaws[i][j],
                                                  n_yaws[i + 1][k], Vector3d::Zero(), 0.0,
                                                  tmp_path);
        if (cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] <
            1000.0)
          isAllInf = false;
      }
      if (isAllInf) {
        for (int k = 0; k < next_points_size; ++k) {
          cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] -=
              1000.0;
        }
      }
    }

    cummulative_size += current_points_size;
  }

  vector<int> path_idx = dijkstra(cost_matrix, 0, dim - 1);

  refined_pts.clear();
  refined_yaws.clear();

  for (int idx : path_idx) {
    if (idx == 0) {
      continue;
      // refined_pts.push_back(cur_pos);
      // refined_yaws.push_back(cur_yaw[0]);
    } else if (idx == dim - 1) {
      continue;
      // refined_pts.push_back(next_pos);
      // refined_yaws.push_back(0.0);
    } else {
      refined_pts.push_back(n_points_flatten[idx - 1]);
      refined_yaws.push_back(n_yaws_flatten[idx - 1]);
    }
  }

  // Extract optimal local tour (for visualization)
  ed_->refined_tour_.push_back(cur_pos);
  // PathCostEvaluator::astar_->lambda_heu_ = 1.0;
  // PathCostEvaluator::astar_->setResolution(0.2);
  for (auto pt : refined_pts) {
    vector<Vector3d> path;
    // if (PathCostEvaluator::searchPath(ed_->refined_tour_.back(), pt, path))
    //   ed_->refined_tour_.insert(ed_->refined_tour_.end(), path.begin(), path.end());
    // else
    ed_->refined_tour_.push_back(pt);
  }
}

void ExplorationManager::solveTSP(const Eigen::MatrixXd &cost_matrix, const TSPConfig &config,
                                        vector<int> &result_indices, double &total_cost) {
  CHECK_EQ(cost_matrix.rows(), cost_matrix.cols()) << "TSP cost matrix must be square";

  ros::Time t1 = ros::Time::now();
  // Write params and cost matrix to problem file
  ofstream prob_file(ep_->tsp_dir_ + "/" + config.problem_name_ + ".tsp");

  // Problem specification part, follow the format of TSPLIB
  string prob_spec = "NAME : " + config.problem_name_ +
                     "\nTYPE : ATSP\nDIMENSION : " + to_string(config.dimension_) +
                     "\nEDGE_WEIGHT_TYPE : "
                     "EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX\nEDGE_WEIGHT_SECTION\n";
  prob_file << prob_spec;

  // Use Asymmetric TSP
  const int scale = 100;
  for (int i = 0; i < config.dimension_; ++i) {
    for (int j = 0; j < config.dimension_; ++j) {
      int int_cost = cost_matrix(i, j) * scale;
      prob_file << int_cost << " ";
    }
    prob_file << "\n";
  }

  prob_file << "EOF";
  prob_file.close();

  // ROS_INFO("[ExplorationManager] TSP problem file time: %.2f ms",
  //          (ros::Time::now() - t1).toSec() * 1000);
  t1 = ros::Time::now();

  // Call LKH TSP solver
  solveTSPLKH((ep_->tsp_dir_ + "/" + config.problem_name_ + ".par").c_str());

  // ROS_INFO("[ExplorationManager] TSP solver time: %.2f ms",
  //          (ros::Time::now() - t1).toSec() * 1000);

  // Read result indices from the tour section of result file
  ifstream fin(ep_->tsp_dir_ + "/" + config.problem_name_ + ".txt");
  string res;
  // Go to tour section
  while (getline(fin, res)) {
    // Read total cost
    if (res.find("COMMENT : Length") != std::string::npos) {
      int cost_res = stoi(res.substr(19));
      total_cost = (double)cost_res / 100.0;
      // ROS_INFO("[ExplorationManager] TSP problem name: %s, total cost: %.2f",
      //          config.problem_name_.c_str(), cost);
      LOG(INFO) << "[ExplorationManager] TSP problem name: " << config.problem_name_
                << ", total cost: " << total_cost;
    }
    if (res.compare("TOUR_SECTION") == 0)
      break;
  }
  // Read indices
  while (getline(fin, res)) {
    int id = stoi(res);

    // Ignore the first state (current state)
    if (id == 1 && config.skip_first_) {
      continue;
    }

    // Ignore the last state (next grid or virtual depot)
    if (id == config.dimension_ && config.skip_last_) {
      break;
    }

    // EOF
    if (id == -1)
      break;

    result_indices.push_back(id - config.result_id_offset_);
  }
  fin.close();
}

void ExplorationManager::initializeHierarchicalGrid(const Vector3d &pos,
                                                          const Vector3d &vel) {
  // New hierarchical grid update
  hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);
  hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_);
  hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);

  // Get current position cell id
  int current_cell_id;
  current_cell_id = hierarchical_grid_->getLayerCellId(0, pos);
  // ROS_WARN("[ExplorationManager] Current cell id: %d", current_cell_id);

  // New cost mat computation
  Eigen::MatrixXd cost_matrix2;
  std::map<int, pair<int, int>> cost_mat_id_to_cell_center_id;
  // PathCostEvaluator::astar_->setResolution(1.0);
  planner_manager_->path_finder_->setProfile(Astar::PROFILE::COARSE);
  hierarchical_grid_->calculateCostMatrix2(pos, vel, 0.0, ed_->grid_tour2_, cost_matrix2,
                                           cost_mat_id_to_cell_center_id);
  planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);

  // PathCostEvaluator::astar_->setResolution(0.5);

  if (cost_matrix2.rows() < 2) {
    ROS_WARN("[ExplorationManager] Cost matrix size less than 2.");
    return;
  }

  TSPConfig hgrid_tsp_config;
  hgrid_tsp_config.dimension_ = cost_matrix2.rows();
  hgrid_tsp_config.problem_name_ = "coverage_path";
  hgrid_tsp_config.skip_first_ = true;
  hgrid_tsp_config.result_id_offset_ = 1; // get mat id not cell id

  vector<int> indices;
  double cost;
  solveTSP(cost_matrix2, hgrid_tsp_config, indices, cost);

  ed_->grid_tour2_.clear();
  ed_->grid_tour2_.push_back(pos);

  for (int i = 0; i < indices.size(); ++i) {
    // i is mat id
    pair<int, int> cell_id_center_id_pair = cost_mat_id_to_cell_center_id[indices[i]];
    int cell_id = cell_id_center_id_pair.first;
    int center_id = cell_id_center_id_pair.second;

    // Get center center_id from cell cell_id
    Position center;
    hierarchical_grid_->getLayerCellCenters(0, cell_id, center_id, center);
    ed_->grid_tour2_.push_back(center);
  }
}

void ExplorationManager::clearExplorationData() {
  ed_->frontier_tour_.clear();
  ed_->n_points_.clear();
  ed_->n_yaws_.clear();
  ed_->refined_ids_.clear();
  ed_->unrefined_points_.clear();
  ed_->refined_points_.clear();
  ed_->refined_views_.clear();

  ed_->refined_views1_.clear();
  ed_->refined_views2_.clear();
  ed_->n_views1_.clear();
  ed_->n_views2_.clear();
  ed_->refined_tour_.clear();
}

template <typename T>
void ExplorationManager::saveCostMatrix(
    const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> &mat, const string &filename) {
  ofstream file(filename);
  if (file.is_open()) {
    for (int i = 0; i < mat.rows(); ++i) {
      for (int j = 0; j < mat.cols(); ++j) {
        file << mat(i, j) << ", ";
      }
      file << endl;
    }
    file.close();
  } else {
    ROS_ERROR("[ExplorationManager] Unable to open file: %s", filename.c_str());
  }
}
} // namespace fast_planner 