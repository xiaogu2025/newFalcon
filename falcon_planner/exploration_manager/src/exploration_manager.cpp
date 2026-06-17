// #include <fstream>
// #include <iostream>
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <ros/package.h>
// #include <thread>
// #include <visualization_msgs/Marker.h>

// #include "exploration_manager/exploration_manager.h"
// #include "exploration_manager/exploration_data.h"
// #include "exploration_preprocessing/frontier_finder.h"
// #include "fast_planner/planner_manager.h"
// #include "lkh_tsp_solver/lkh_interface.h"
// #include "pathfinding/path_cost_evaluator.h"
// #include "perception_utils/perception_utils.h"
// #include "raycast/raycast.h"
// #include "sop_solver/sop_solver_interface.h"

// using namespace Eigen;

// namespace fast_planner {

// ExplorationManager::ExplorationManager() {}

// ExplorationManager::~ExplorationManager() {
//   PathCostEvaluator::astar_.reset();
//   PathCostEvaluator::caster_.reset();
//   PathCostEvaluator::map_server_.reset();
// }

// void ExplorationManager::initialize(ros::NodeHandle &nh) {
//   planner_manager_.reset(new FastPlannerManager);
//   planner_manager_->init(nh);
//   map_server_ = planner_manager_->map_server_;
//   frontier_finder_.reset(new FrontierFinder(nh, map_server_));

//   ed_.reset(new ExplorationData);
//   ep_.reset(new ExplorationParam);
//   ee_.reset(new ExplorationExpData);

//   nh.param("/exploration_manager/auto_start", ep_->auto_start_, false);
//   nh.param("/exploration_manager/hybrid_search_radius", ep_->hybrid_search_radius_, 10.0);
//   nh.param("/exploration_manager/unknown_penalty_factor", ep_->unknown_penalty_factor_, 1.0);

//   // Disable hybrid search for small map
//   Position bbox_min, bbox_max;
//   map_server_->getBox(bbox_min, bbox_max);
//   double box_size = (bbox_max - bbox_min).prod();
//   if (box_size < 1000.0)
//     ep_->hybrid_search_radius_ = std::numeric_limits<double>::max();

//   nh.param("/exploration_manager/refined_num", ep_->refined_num_, -1);
//   nh.param("/exploration_manager/refined_radius", ep_->refined_radius_, -1.0);
//   nh.param("/exploration_manager/top_view_num", ep_->top_view_num_, -1);
//   nh.param("/exploration_manager/max_decay", ep_->max_decay_, -1.0);

//   ep_->tsp_dir_ = ros::package::getPath("exploration_utils") + "/resource";

//   nh.param("/uav_model/dynamics_parameters/max_linear_velocity", PathCostEvaluator::vm_, -1.0);
//   nh.param("/uav_model/dynamics_parameters/max_linear_acceleration", PathCostEvaluator::am_, -1.0);
//   nh.param("/uav_model/dynamics_parameters/max_yaw_velocity", PathCostEvaluator::yd_, -1.0);
//   nh.param("/uav_model/dynamics_parameters/max_yaw_acceleration", PathCostEvaluator::ydd_, -1.0);

//   PathCostEvaluator::astar_.reset(new Astar);
//   PathCostEvaluator::astar_->init(nh, map_server_);
//   PathCostEvaluator::map_server_ = map_server_;

//   double resolution_ = map_server_->getResolution();
//   Eigen::Vector3d origin, size;
//   map_server_->getRegion(origin, size);
//   PathCostEvaluator::caster_.reset(new RayCaster);
//   PathCostEvaluator::caster_->setParams(resolution_, origin);

//   // Initialize hierarchical grid
//   hierarchical_grid_.reset(new HierarchicalGrid(nh, map_server_)); 

//   // Get cell heights from hierarchical grid and set in frontier finder
//   std::vector<double> cell_heights;
//   hierarchical_grid_->getLayerCellHeights(0, cell_heights);
//   frontier_finder_->setCellHeights(cell_heights);


//   // Initialize CP-ORP local target re-ranking module
//   nh.param("/cp_orp/enable", use_cp_orp_, false);
//   cp_orp_planner_.reset(new CPORPPlanner);
//   cp_orp_planner_->init(nh);



//   // Initialize TSP par file
//   ofstream par_file_hgrid_multiple_centers(ep_->tsp_dir_ + "/coverage_path.par");
//   par_file_hgrid_multiple_centers << "PROBLEM_FILE = " << ep_->tsp_dir_
//                                   << "/coverage_path.tsp\n";
//   par_file_hgrid_multiple_centers << "GAIN23 = NO\n";
//   par_file_hgrid_multiple_centers << "OUTPUT_TOUR_FILE =" << ep_->tsp_dir_
//                                   << "/coverage_path.txt\n";
//   par_file_hgrid_multiple_centers << "RUNS = 1\n";
// }

// int ExplorationManager::planExploreMotionHGrid(const Vector3d &pos, const Vector3d &vel,
//                                                      const Vector3d &acc, const Vector3d &yaw) {
//   ros::Time t1 = ros::Time::now();




                                          
//   if (use_cp_orp_ && cp_orp_planner_) {
//     cp_orp_planner_->onPlanningRoundStart();
//   }



//   const ros::Time plan_start_time = t1;

//   // Start planning
//   // ROS_INFO("[ExplorationManager] planExploreMotionHGrid start time: %f",
//   //          plan_start_time.toSec());
//   // ROS_INFO("[ExplorationManager] Start pos: %f, %f, %f, vel: %f, %f, %f, acc: %f, %f, %f",
//   //          pos.x(), pos.y(), pos.z(), vel.x(), vel.y(), vel.z(), acc.x(), acc.y(), acc.z());
//   // LOG(INFO) << "[ExplorationManager] Start pos: " << pos.transpose()
//   //           << ", vel: " << vel.transpose() << ", acc: " << acc.transpose();

//   // Clear previous exploration information
//   clearExplorationData();

//   // Do global and local tour planning and retrieve the next viewpoint
//   Vector3d next_pos;
//   double next_yaw;

//   // Update hierarchical grid mapping information: CCL decomposition and centering
//   t1 = ros::Time::now();
//   hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_,
//                                                          ed_->update_bbox_max_);
//   double hgird_update_map_time = (ros::Time::now() - t1).toSec();

//   // Time analysis for space decomposition and connectivity graph
//   if (true) {
//     double space_decomp_time, connectivity_graph_time;
//     hierarchical_grid_->getLayerSpaceDecompTime(0, space_decomp_time);
//     hierarchical_grid_->getLayerConnectivityGraphTime(0, connectivity_graph_time);
//     ee_->space_decomp_times_.push_back(space_decomp_time);
//     ee_->connectivity_graph_times_.push_back(connectivity_graph_time);
//     ROS_INFO("[ExplorationManager] Hgrid update map time (total, space decomp, conn graph): "
//              "%.2f, %.2f, %.2f ms",
//              hgird_update_map_time * 1000, space_decomp_time * 1000,
//              connectivity_graph_time * 1000);
//   }

//   // Insert frontiers into corresponding cells
//   t1 = ros::Time::now();
//   hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_);
//   double hgird_input_frontiers_time = (ros::Time::now() - t1).toSec();
//   ROS_INFO("[ExplorationManager] Hgrid input frontiers time: %.2f ms",
//            hgird_input_frontiers_time * 1000);

//   // Update hierarchical grid frontier information in each cell
//   t1 = ros::Time::now();
//   hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_,
//                                                          ed_->update_bbox_max_);
//   double hgird_update_frontier_info_time = (ros::Time::now() - t1).toSec();
//   ROS_INFO("[ExplorationManager] Hgrid update frontier info time: %.2f ms",
//            hgird_update_frontier_info_time * 1000);

//   int next_cell_id = -1, next_cell_id_grid_tour2 = -1;
//   int next_center_id = -1;
//   Position next_grid_pos;

//   Position next_next_pos;
//   double next_next_yaw;
//   bool enable_next_next_pos = false;

//   Eigen::MatrixXd cost_matrix2;
//   vector<double> grid_tour2_cost;
//   std::map<int, pair<int, int>> cost_mat_id_to_cell_center_id;

//   t1 = ros::Time::now();
//   cost_mat_id_to_cell_center_id.clear();
//   // cost mat computation
//   PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE);
//   hierarchical_grid_->calculateCostMatrix2(pos, vel, yaw[0], ed_->grid_tour2_, cost_matrix2,
//                                            cost_mat_id_to_cell_center_id);
//   PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);

//   double hgrid_cost_matrix2_time = (ros::Time::now() - t1).toSec();
//   double hgrid_tsp2_time = 0.0;

//   vector<int> tsp_indices;

//   if (cost_matrix2.rows() <= 1) {
//     ROS_WARN("[ExplorationManager] Cost matrix 2 size: %d", cost_matrix2.rows());
//     return NO_GRID;
//   } else if (cost_matrix2.rows() == 2) {
//     ed_->grid_tour2_.clear();
//     ed_->grid_tour2_.push_back(pos);
//     ed_->grid_tour2_.push_back(hierarchical_grid_->getLayerCellCenters(
//         0, cost_mat_id_to_cell_center_id[1].first, cost_mat_id_to_cell_center_id[1].second));
//     next_cell_id = cost_mat_id_to_cell_center_id[1].first;

//     grid_tour2_cost.clear();
//     grid_tour2_cost.push_back(cost_matrix2(0, 1));
//   } else {
//     // multiple centers in one cell --> grid_tour2_

//     TSPConfig hgrid_tsp_config;
//     hgrid_tsp_config.dimension_ = cost_matrix2.rows();
//     hgrid_tsp_config.problem_name_ = "coverage_path";
//     hgrid_tsp_config.skip_first_ = true;
//     hgrid_tsp_config.result_id_offset_ = 1; // get mat id not cell id

//     t1 = ros::Time::now();

//     vector<int> indices;
//     double cost;
//     solveTSP(cost_matrix2, hgrid_tsp_config, indices, cost);

//     hgrid_tsp2_time = (ros::Time::now() - t1).toSec();

//     ed_->grid_tour2_.clear();
//     ed_->grid_tour2_.push_back(pos);
//     ed_->grid_tour2_cell_centers_id_.clear();
//     ed_->grid_tour2_cell_centers_id_.push_back(make_pair(-1, -1));

//     grid_tour2_cost.clear();
//     grid_tour2_cost.resize(indices.size());

//     // // print indices
//     // string indices_string;
//     // for (auto idx : indices) {
//     //   indices_string += std::to_string(idx) + ", ";
//     // }
//     // ROS_INFO("[ExplorationManager] Hgrid tour 2 indices: %s", indices_string.c_str());

//     int last_index = 0;
//     for (int i = 0; i < indices.size(); ++i) {
//       pair<int, int> cell_id_center_id_pair = cost_mat_id_to_cell_center_id[indices[i]];
//       // i is mat id
//       int cell_id = cell_id_center_id_pair.first;
//       int center_id = cell_id_center_id_pair.second;

//       if (i == 0) {
//         next_cell_id = cell_id;
//         next_cell_id_grid_tour2 = cell_id;
//         next_center_id = center_id;
//         ROS_INFO("[ExplorationManager] Hgrid tour 2 next cell id: %d, center id: %d",
//                  next_cell_id, next_center_id);
//       }

//       // Get center from cell cell_id
//       Position center;
//       hierarchical_grid_->getLayerCellCenters(0, cell_id, center_id, center);
//       ed_->grid_tour2_.push_back(center);
//       ed_->grid_tour2_cell_centers_id_.push_back(make_pair(cell_id, center_id));

//       // Record cost for each segment
//       grid_tour2_cost[i] = ((int)(cost_matrix2(last_index, indices[i]) * 100)) / 100.0;
//       last_index = indices[i];
//     }
//     tsp_indices = indices;

//     double grid_tour2_cost_sum = 0.0;
//     for (auto cost : grid_tour2_cost) {
//       grid_tour2_cost_sum += cost;
//     }
//     CHECK_NEAR(cost, grid_tour2_cost_sum, 1e-4);

//     // print grid_tour2_cost
//     // string grid_tour2_cost_string;
//     // for (auto cost : grid_tour2_cost) {
//     //   grid_tour2_cost_string += std::to_string(cost) + ", ";
//     // }
//     // ROS_INFO("[ExplorationManager] Hgrid tour 2 cost: %s", grid_tour2_cost_string.c_str());

//     if (true) {
//       // drawText grid_tour2_cost on the midpoint of each segment
//       static int last_grid_tour2_cost_size = 0;
//       for (int i = 0; i < last_grid_tour2_cost_size; ++i) {
//         visualization_->removeText("grid_tour2_cost", i, PlanningVisualization::PUBLISHER::HGRID);
//       }

//       for (int i = 0; i < ed_->grid_tour2_.size() - 1; ++i) {
//         visualization_->drawText(
//             ed_->grid_tour2_[i] + 0.5 * (ed_->grid_tour2_[i + 1] - ed_->grid_tour2_[i]) +
//                 Eigen::Vector3d(0, 0, 0.5),
//             to_string(grid_tour2_cost[i]), 0.2, PlanningVisualization::Color::Black(),
//             "grid_tour2_cost", i, PlanningVisualization::PUBLISHER::HGRID);
//       }
//       last_grid_tour2_cost_size = grid_tour2_cost.size();
//     }
//   }

//   // print sizes
//   ROS_INFO("[ExplorationManager] Hgrid tour 2 cost matrix size: %d, indices size: %d, grid "
//            "tour 2 size: %d",
//            cost_matrix2.rows(), tsp_indices.size(), ed_->grid_tour2_.size());

//   ROS_INFO("[ExplorationManager] Hgrid cost matrix 2 time: %.2f ms, TSP 2 time: %.2f ms",
//            hgrid_cost_matrix2_time * 1000, hgrid_tsp2_time * 1000);
//   ee_->cp_times_.push_back(make_pair(hgrid_cost_matrix2_time, hgrid_tsp2_time));

//   // Time analysis
//   // Get needed grids and frontiers
//   vector<int> frontier_ids, frontier_ids_no_tsp;
//   vector<Position> frontiers_vps;

//   // Get frontiers in the first cell
//   // hierarchical_grid_->getLayerCellFrontiers(0, ed_->grid_ids_[0],
//   //                                           frontier_ids_no_tsp,
//   //                                           frontiers_vps);
//   // Changed to test hgrid multiple centers
//   UniformGrid::CENTER_TYPE next_center_type;
//   hierarchical_grid_->getLayerCellCenterType(0, next_cell_id, next_center_id, next_center_type);
//   if (next_center_id != -1 && next_center_type != UniformGrid::CENTER_TYPE::UNKNOWN) {
//     hierarchical_grid_->getLayerCellCenterFrontiers(0, next_cell_id, next_center_id,
//                                                     frontier_ids_no_tsp, frontiers_vps);
//   } else {
//     // Only for the last cell and next center is an unknown center
//     // If next center is unknown, get frontiers in the whole cell
//     // next center idx is larger than the active free centers size, will cause allocation error
//     hierarchical_grid_->getLayerCellFrontiers(0, next_cell_id, frontier_ids_no_tsp, frontiers_vps);
//   }

//   // Get all frontiers from next cell
//   // hierarchical_grid_->getLayerCellFrontiers(0, next_cell_id,
//   //                                           frontier_ids_no_tsp,
//   //                                           frontiers_vps);

//   if (true) {
//     // print frontier_ids_no_tsp
//     string frontier_ids_no_tsp_string;
//     for (auto id : frontier_ids_no_tsp) {
//       frontier_ids_no_tsp_string += std::to_string(id) + ", ";
//     }
//     ROS_INFO(
//         "[ExplorationManager] Next cell id: %d, Frontier ids no tsp include unreachable: %s",
//         next_cell_id, frontier_ids_no_tsp_string.c_str());
//   }

//   // Check current cell id and next cell id
//   int current_cell_id;
//   bool flag_different_current_next = false;
//   current_cell_id = hierarchical_grid_->getLayerCellId(0, pos);
//   if (current_cell_id != next_cell_id) {
//     flag_different_current_next = true;

//     ROS_WARN("[ExplorationManager] Current cell id: %d, next cell id: %d", current_cell_id,
//              next_cell_id);

//     // If different, frontiers in current cell is also needed to be considered into CP
//     // Two step:
//     // 1. add frontiers into sop problems (easy)
//     // 2. remove current cell centers from cp (hard)
//     vector<int> frontier_ids_current;
//     vector<Position> frontiers_vps_current;
//     hierarchical_grid_->getLayerCellFrontiers(0, current_cell_id, frontier_ids_current,
//                                               frontiers_vps_current);
//     frontier_ids_no_tsp.insert(frontier_ids_no_tsp.end(), frontier_ids_current.begin(),
//                                frontier_ids_current.end());
//     frontiers_vps.insert(frontiers_vps.end(), frontiers_vps_current.begin(),
//                          frontiers_vps_current.end());

//     string frontier_ids_current_string;
//     for (auto id : frontier_ids_current) {
//       frontier_ids_current_string += std::to_string(id) + ", ";
//     }
//     ROS_INFO("[ExplorationManager] Current cell id: %d, Frontier ids no tsp include "
//              "unreachable: %s",
//              current_cell_id, frontier_ids_current_string.c_str());
//   }




//   // CP-ORP pre-SOP augmentation.
//   // 只处理“全局后段 residual”，并且 LOCAL_PATCH 期间跳过，
//   // 避免局部补丁任务被新的全局 residual 重排打断。
//   if (use_cp_orp_ && cp_orp_planner_ && !cp_orp_planner_->isLocalPatchActive()) {
//     cp_orp_planner_->augmentFrontiersBeforeSOP(
//         pos,
//         yaw[0],
//         vel,
//         yaw[1],
//         ed_->grid_tour2_,
//         ed_->points_,
//         ed_->yaws_,
//         ed_->averages_,
//         ed_->frontiers_,
//         frontier_ids_no_tsp,
//         frontiers_vps);
//   }







//   frontier_ids = frontier_ids_no_tsp;

//   // Deploy new CP strategy with frontiers
//   // TODO: insert frontier viewpoints into CP
//   // CP: grid_tour2_, size = n
//   // frontier vps: frontier_ids, size = m
//   // grid_tour2_cost, size = n - 1, cost of each segment
//   // cost matrix: (n + m) * (n + m)
//   // cost matrix: n * n part could reuse the previous one
//   // if (active_cell_ids.size() > 1 && frontier_ids.size() > 0) {
//   if (frontier_ids.size() > 0) {
//     auto checkPathUnknown = [&](const vector<Position> &path) {
//       for (int i = 0; i < path.size() - 1; ++i) {
//         Position start_pos = path[i];
//         Position end_pos = path[i + 1];

//         // Raycast
//         PathCostEvaluator::caster_->input(start_pos, end_pos);
//         VoxelIndex idx;
//         while (PathCostEvaluator::caster_->nextId(idx)) {
//           if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
//               voxel_mapping::OccupancyType::UNKNOWN) {
//             return true;
//           }
//         }
//       }

//       return false;
//     };

//     t1 = ros::Time::now();

//     Eigen::MatrixXd cost_matrix_tmp1, cost_matrix_tmp2, cost_matrix_tmp3;
//     cost_matrix_tmp1.resize(frontier_ids.size(), frontier_ids.size());
//     cost_matrix_tmp2.resize(frontier_ids.size(), ed_->grid_tour2_.size()); // From frt to CP
//     cost_matrix_tmp3.resize(ed_->grid_tour2_.size(), frontier_ids.size()); // From CP to frt

//     double astar_resolution_ori = PathCostEvaluator::astar_->getResolution();
//     double astar_max_search_time_ori = PathCostEvaluator::astar_->getMaxSearchTime();
//     PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE2);
//     // Get cost matrix for frontiers, cost_matrix_tmp1
//     for (int i = 0; i < frontier_ids.size(); ++i) {
//       for (int j = i; j < frontier_ids.size(); ++j) {
//         if (i == j) {
//           cost_matrix_tmp1(i, j) = 0.0;
//         } else {
//           vector<Position> path;
//           double cost = PathCostEvaluator::computeCostUnknown(
//               ed_->points_[frontier_ids[i]], ed_->points_[frontier_ids[j]],
//               ed_->yaws_[frontier_ids[i]], ed_->yaws_[frontier_ids[j]], Eigen::Vector3d::Zero(),
//               0.0, path);
//           if (checkPathUnknown(path) && cost < 499.0) {
//             cost *= ep_->unknown_penalty_factor_;
//           }

//           cost_matrix_tmp1(i, j) = cost;
//           cost_matrix_tmp1(j, i) = cost;

//           // CHECK_LT(cost, 499.0) << "Cost from frontier " << frontier_ids[i] << " to "
//           //                       << frontier_ids[j] << " is high (unreachable)";
//         }
//       }
//     }

//     // Get cost matrix for frontiers and grid tour, cost_matrix_tmp2 and cost_matrix_tmp3
//     for (int i = 0; i < frontier_ids.size(); ++i) {
//       for (int j = 0; j < ed_->grid_tour2_.size(); ++j) {
//         vector<Position> path;

//         // cost1: from frt to CP
//         // cost2: from CP to frt
//         double cost1, cost2;

//         // Only compute cost in a certain range
//         if ((ed_->points_[frontier_ids[i]] - ed_->grid_tour2_[j]).norm() >
//             ep_->hybrid_search_radius_) {
//           cost1 = (ed_->points_[frontier_ids[i]] - ed_->grid_tour2_[j]).norm() + 1000.0;
//           cost2 = (ed_->points_[frontier_ids[i]] - ed_->grid_tour2_[j]).norm() + 1000.0;

//           pair<int, int> cell_center_id_pair = ed_->grid_tour2_cell_centers_id_[j];

//           // ROS_WARN("[ExplorationManager] Frontier %d to CP %d (Cell %d, Center %d) is too "
//           //          "far away",
//           //          frontier_ids[i], j, cell_center_id_pair.first, cell_center_id_pair.second);
//         } else {
//           if (j == 0) {
//             // Current position, add yaw cost
//             cost1 = PathCostEvaluator::computeCost(ed_->points_[frontier_ids[i]],
//                                                    ed_->grid_tour2_[j], ed_->yaws_[frontier_ids[i]],
//                                                    yaw[0], Vector3d::Zero(), 0.0, path);
//             cost2 = cost1;
//           } else {
//             // Nodes on CP add estimated yaw cost
//             Eigen::Vector3d cp_yaw_dir =
//                 (j == ed_->grid_tour2_.size() - 1)
//                     ? (ed_->grid_tour2_[j] - ed_->grid_tour2_[j - 1]).normalized()
//                     : (ed_->grid_tour2_[j + 1] - ed_->grid_tour2_[j]).normalized();
//             cp_yaw_dir.z() = 0.0;
//             cp_yaw_dir.normalized();

//             double yaw_cp = atan2(cp_yaw_dir[1], cp_yaw_dir[0]);

//             // ed_->yaws_[frontier_ids[i]] to vp_yaw_dir
//             Eigen::Vector3d vp_yaw_dir = Eigen::Vector3d(cos(ed_->yaws_[frontier_ids[i]]),
//                                                          sin(ed_->yaws_[frontier_ids[i]]), 0.0);

//             cost1 = PathCostEvaluator::computeCostUnknown(
//                 ed_->points_[frontier_ids[i]], ed_->grid_tour2_[j], ed_->yaws_[frontier_ids[i]],
//                 yaw_cp, Vector3d::Zero(), 0.0, path);
//             if (checkPathUnknown(path) && cost1 < 499.0) {
//               // std::cout << "From " << frontier_ids[i] << " to " << j << " is unknown" <<
//               // std::endl;
//               cost1 *= ep_->unknown_penalty_factor_;
//             }
//             path.clear();

//             // CHECK_LT(cost1, 499.0) << "Cost from frontier " << frontier_ids[i] << " to CP" << j
//             //                        << " is high (unreachable)";

//             cost2 = cost1;

//             CHECK_GT(cost2, 1e-4) << "Cost from CP" << j << " to frontier " << frontier_ids[i]
//                                   << " is zero";

//             // CHECK_LT(cost2, 499.0) << "Cost from CP" << j << " to frontier " << frontier_ids[i]
//             //                        << " is high (unreachable)";
//           }
//         }
//         cost_matrix_tmp2(i, j) = cost1;
//         cost_matrix_tmp3(j, i) = cost2;
//       }
//     }
//     PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);

//     double sop_cost_matrix_time = (ros::Time::now() - t1).toSec();
//     ROS_INFO("[ExplorationManager] SOP cost matrix time: %.2f ms",
//              sop_cost_matrix_time * 1000.0);

//     int scale_factor = 10; // sop cost matrix scale factor from double to int
//     Eigen::MatrixXi cost_matrix_sop = Eigen::MatrixXi::Zero(ed_->grid_tour2_.size() + frontier_ids.size(),
//                                                             ed_->grid_tour2_.size() + frontier_ids.size());
//     // cout << "cost_matrix_sop size:  " << cost_matrix_sop.rows() << "  " << cost_matrix_sop.cols()
//     //      << endl;

//     // Precedence constraint, if grid_tour2_[i] is after grid_tour2_[j], then cost_mat[i,j] = -1
//     for (int i = 0; i < ed_->grid_tour2_.size(); ++i) {
//       for (int j = 0; j < ed_->grid_tour2_.size(); ++j) {
//         if (i == j) {
//           cost_matrix_sop(i, j) = 0;
//         } else if (i > j) {
//           cost_matrix_sop(i, j) = -1;
//         } else if (j == i + 1) {
//           cost_matrix_sop(i, j) = (int)(grid_tour2_cost[i] * scale_factor);
//           // if (j == ed_->grid_tour2_.size() - 1)
//           //   cost_matrix_sop(i, j) = 1000000;
//         } else {
//           // Accumulate cost
//           double cost = 0.0;
//           for (int k = i; k < j; ++k) {
//             cost += grid_tour2_cost[k] * scale_factor;
//           }

//           double cost_tsp = 100.0;
//           if (i == 0) {
//             cost_tsp = cost_matrix2(0, tsp_indices[j - 1]);
//           } else {
//             cost_tsp = cost_matrix2(tsp_indices[i - 1], tsp_indices[j - 1]);
//           }
//           cost_tsp *= scale_factor;

//           // cost_matrix_sop(i, j) = (int)cost;
//           cost_matrix_sop(i, j) = std::min((int)cost, (int)cost_tsp);
//         }
//       }
//     }

//     // cost_matrix_sop(0, ed_->grid_tour2_.size() - 1) = 1000000;
//     // Add cost_matrix_tmp1 and cost_matrix_tmp2 to cost_matrix_sop
//     // MatrixXd to MatrixXi
//     cost_matrix_sop.block(ed_->grid_tour2_.size(), 
//                           ed_->grid_tour2_.size(), 
//                           frontier_ids.size(),
//                           frontier_ids.size()) = (cost_matrix_tmp1 * scale_factor).cast<int>();
//     cost_matrix_sop.block(ed_->grid_tour2_.size(), 
//                           0, 
//                           frontier_ids.size(),
//                           ed_->grid_tour2_.size()) = (cost_matrix_tmp2 * scale_factor).cast<int>();
//     cost_matrix_sop.block(0, 
//                           ed_->grid_tour2_.size(), 
//                           ed_->grid_tour2_.size(),
//                           frontier_ids.size()) = (cost_matrix_tmp3 * scale_factor).cast<int>();

//     // Change element in cost_matrix_sop if > 10000 then change to 10000
//     for (int i = 0; i < cost_matrix_sop.rows(); ++i) {
//       for (int j = 0; j < cost_matrix_sop.cols(); ++j) {
//         cost_matrix_sop(i, j) = std::min(cost_matrix_sop(i, j), 10000);
//       }
//     }

//     // Frontiers precedence constraint, all frontiers must be visited after current position
//     for (int i = ed_->grid_tour2_.size(); i < cost_matrix_sop.rows(); ++i) {
//       cost_matrix_sop(i, 0) = -1;
//     }

//     // print cost matrix sop
//     // std::cout << "Cost matrix sop:" << std::endl;
//     // std::cout << cost_matrix_sop << std::endl;

//     // Remove next position from cost_matrix_sop
//     Eigen::MatrixXi cost_matrix_sop_remove_next = Eigen::MatrixXi::Zero(ed_->grid_tour2_.size() + frontier_ids.size() - 1,
//                                                                         ed_->grid_tour2_.size() + frontier_ids.size() - 1);
//     cost_matrix_sop_remove_next.block(0, 0, 1, 1) = cost_matrix_sop.block(0, 0, 1, 1);
//     cost_matrix_sop_remove_next.block(0, 1, 1, cost_matrix_sop_remove_next.rows() - 1) = cost_matrix_sop.block(0, 2, 1, cost_matrix_sop_remove_next.rows() - 1);
//     cost_matrix_sop_remove_next.block(1, 0, cost_matrix_sop_remove_next.rows() - 1, 1) = cost_matrix_sop.block(2, 0, cost_matrix_sop_remove_next.rows() - 1, 1);
//     cost_matrix_sop_remove_next.block(1, 1, cost_matrix_sop_remove_next.rows() - 1,cost_matrix_sop_remove_next.rows() - 1) =
//                                               cost_matrix_sop.block(2, 2, cost_matrix_sop_remove_next.rows() - 1,
//                                                                     cost_matrix_sop_remove_next.rows() - 1);

//     // std::cout << "Cost matrix sop no next:" << std::endl;
//     // std::cout << cost_matrix_sop_remove_next << std::endl;

//     t1 = ros::Time::now();
//     vector<int> sop_path;
//     solveSOP(cost_matrix_sop_remove_next, sop_path);

//     double sop_time = (ros::Time::now() - t1).toSec();
//     ROS_INFO("[ExplorationManager] SOP time: %.2f ms", sop_time * 1000.0);
//     CHECK_LE(sop_time, 1.0) << "SOP solver internal error detected, solver blocked with unknown "
//                                "error. Please restart the planner";
//     ee_->sop_times_.push_back(make_pair(sop_cost_matrix_time, sop_time));

//     // Draw SOP path
//     vector<Vector3d> grid_tour_tmp;
//     for (int i : sop_path) {
//       if (i < ed_->grid_tour2_.size() - 1) {
//         if (i == 0)
//           grid_tour_tmp.push_back(ed_->grid_tour2_[i]);
//         else
//           grid_tour_tmp.push_back(ed_->grid_tour2_[i + 1]); // next pos is removed
//       } else {
//         grid_tour_tmp.push_back(ed_->points_[frontier_ids[i - (ed_->grid_tour2_.size() - 1)]]);
//       }
//     }
//     for (auto &pt : grid_tour_tmp) {
//       pt.z() -= 0.5;
//     }
//     visualization_->drawLines(grid_tour_tmp, 0.1, PlanningVisualization::Color::Yellow(),
//                               "hgrid_tour_mc_frt", 0, PlanningVisualization::PUBLISHER::HGRID);

//     // Extract frontier ids from sop_path
//     vector<int> frontier_ids_from_sop_path;
//     for (int i : sop_path) {
//       if (i == 0)
//         continue;
//       if (i >= ed_->grid_tour2_.size() - 1)
//         frontier_ids_from_sop_path.push_back(frontier_ids[i - (ed_->grid_tour2_.size() - 1)]);
//       else {
//         next_cell_id = hierarchical_grid_->getLayerCellId(0, ed_->grid_tour2_[i + 1]);
//         next_grid_pos = ed_->grid_tour2_[i + 1];
//         break;
//       }
//     }
//     frontier_ids = frontier_ids_from_sop_path;



//     // Print frontier ids from sop_path
//     string frontier_ids_from_sop_path_str;
//     for (auto id : frontier_ids_from_sop_path) {
//       frontier_ids_from_sop_path_str += std::to_string(id) + ", ";
//     }
//     ROS_INFO("[ExplorationManager] Frontier ids from sop_path: %s",
//              frontier_ids_from_sop_path_str.c_str());
//   }

//   if (false) {
//     // Debug information: visulize the frontier IDs at frontier center
//     static std::vector<int> last_frontier_ids;
//     // Clear previous frontier ids
//     for (auto i : last_frontier_ids)
//       visualization_->removeText("frontier_id_active", i,
//                                  PlanningVisualization::PUBLISHER::FRONTIER);
//     // Publish new frontier ids
//     for (auto i : frontier_ids)
//       visualization_->drawText(ed_->averages_[i], to_string(i), 1.5,
//                                PlanningVisualization::Color::White(), "frontier_id_active", i,
//                                PlanningVisualization::PUBLISHER::FRONTIER);
//     last_frontier_ids = frontier_ids;
//   }

//   // Plan with different strategies according to the hgrid planning result
//   if (ed_->grid_tour2_.size() <= 1) {
//     // Finish exploration
//     ROS_INFO("[ExplorationManager] ed_->grid_tour2_.size() <= 1, no grid");
//     return NO_GRID;
//   } else if (frontier_ids.size() == 0) {
//     // The assigned grid cell contains no frontier viewpoints
//     ROS_WARN("[ExplorationManager] No frontier viewpoint in next grid cell");

//     // Find a viewpoint from frontiers with averages in the grid cell
//     // This can help explore the next grid cell first, maintain CP consistency
//     vector<int> cell_frontier_ids;
//     vector<Position> cell_frontier_viewpoints;
//     vector<double> cell_frontier_yaws;
//     vector<double> cell_frontier_costs;
//     for (int i = 0; i < ed_->averages_.size(); i++) {
//       if (hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]) == next_cell_id_grid_tour2) {
//         // If the frontier's average is in the next grid cell, evaluate its cost from current
//         // position
//         vector<Eigen::Vector3d> path;
//         double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
//                                                      vel, yaw[1], path);
//         if (cost > 499.0) {
//           ROS_WARN("[ExplorationManager] Frontier %d average is in the next grid cell but "
//                    "cannot be reached",
//                    i);
//           continue;
//         }

//         cell_frontier_viewpoints.push_back(ed_->points_[i]);
//         cell_frontier_yaws.push_back(ed_->yaws_[i]);
//         cell_frontier_costs.push_back(cost);

//         ROS_INFO(
//             "[ExplorationManager] Frontier %d average is in the next grid cell with cost: "
//             "%.2lf, viewpoint: %.2lf, %.2lf, %.2lf",
//             i, cell_frontier_costs.back(), ed_->points_[i].x(), ed_->points_[i].y(),
//             ed_->points_[i].z());
//         // break;
//       }
//     }

//     if (cell_frontier_viewpoints.size() == 0) {
//       // No frontier in next grid of grid_tour2, find a nearest viewpoint in sop_path
//       for (int i = 0; i < ed_->averages_.size(); i++) {
//         if (hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]) == next_cell_id) {
//           // If the frontier's average is in the next grid cell, evaluate its cost from current
//           // position
//           vector<Eigen::Vector3d> path;
//           double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
//                                                        vel, yaw[1], path);
//           if (cost > 499.0) {
//             ROS_WARN("[ExplorationManager] Frontier %d average is in the next grid cell but "
//                      "cannot be reached",
//                      i);
//             continue;
//           }

//           cell_frontier_viewpoints.push_back(ed_->points_[i]);
//           cell_frontier_yaws.push_back(ed_->yaws_[i]);
//           cell_frontier_costs.push_back(cost);

//           ROS_INFO(
//               "[ExplorationManager] Frontier %d average is in the next grid cell with cost: "
//               "%.2lf, viewpoint: %.2lf, %.2lf, %.2lf",
//               i, cell_frontier_costs.back(), ed_->points_[i].x(), ed_->points_[i].y(),
//               ed_->points_[i].z());
//           // break;
//         }
//       }
//     }

//     if (cell_frontier_viewpoints.size() > 0) {
//       // Find the viewpoint with minimum cost, greedy
//       std::vector<double>::iterator min_cost_it =
//           std::min_element(cell_frontier_costs.begin(), cell_frontier_costs.end());
//       int min_cost_id = std::distance(cell_frontier_costs.begin(), min_cost_it);

//       next_pos = cell_frontier_viewpoints[min_cost_id];
//       next_yaw = cell_frontier_yaws[min_cost_id];
//     } else {
//       // No frontier in next grid, find a nearest viewpoint
//       ROS_WARN("[ExplorationManager] No frontier average in next grid cell either");

//       Eigen::Vector3d grid_center = ed_->grid_tour2_[1];
//       double min_cost = std::numeric_limits<double>::max();
//       int min_cost_id = -1;
//       for (int i = 0; i < ed_->points_.size(); ++i) {
//         // Find a nearest viewpoint from next cell (to maintain CP consistency)
//         // But using nearest viewpoint from next cell has reachability issue
//         // Using nearest viewpoint from current position will break CP consistency
//         vector<Eigen::Vector3d> path;
//         // Add yaw consideration (looking at the next cell is better)
//         Eigen::Vector3d dir_heuristic = grid_center - ed_->points_[i];
//         dir_heuristic = Eigen::Vector3d(dir_heuristic.x(), dir_heuristic.y(), 0.0);
//         dir_heuristic.normalize();
//         Eigen::Vector3d cross_vec = Eigen::Vector3d::UnitX().cross(dir_heuristic);
//         double yaw_heuristic = acos(dir_heuristic.dot(Eigen::Vector3d::UnitX()));
//         if (cross_vec.z() < 0)
//           yaw_heuristic = -yaw_heuristic;
//         double cost = PathCostEvaluator::computeCostUnknown(grid_center, ed_->points_[i],
//                                                             yaw_heuristic, ed_->yaws_[i],
//                                                             Eigen::Vector3d::Zero(), 0.0, path);

//         if (cost < min_cost) {
//           min_cost = cost;
//           min_cost_id = i;
//         }
//       }

//       // Check reachability from current position
//       vector<Eigen::Vector3d> path;
//       double cost = PathCostEvaluator::computeCost(pos, ed_->points_[min_cost_id], yaw[0],
//                                                    ed_->yaws_[min_cost_id], vel, yaw[1], path);
//       if (cost > 499.0) {
//         ROS_WARN("[ExplorationManager] Frontier %d average is near next cell but not "
//                  "reachable from current position",
//                  min_cost_id);

//         min_cost = std::numeric_limits<double>::max();
//         min_cost_id = -1;
//         for (int i = 0; i < ed_->points_.size(); ++i) {
//           // Find a nearest viewpoint from current position
//           vector<Eigen::Vector3d> path;
//           double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
//                                                        vel, yaw[1], path);

//           if (cost < min_cost) {
//             min_cost = cost;
//             min_cost_id = i;
//           }
//         }
//       }

//       next_pos = ed_->points_[min_cost_id];
//       next_yaw = ed_->yaws_[min_cost_id];
//     }

//     // For visualization
//     ed_->refined_tour_ = {pos, next_pos};
//     ed_->refined_points_ = {next_pos};
//     ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};

//     for (int i = 0; i < ed_->refined_points_.size(); ++i) {
//       vector<Vector3d> v1, v2;
//       frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], next_yaw);
//       frontier_finder_->percep_utils_->getFOV(v1, v2);
//       ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
//       ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
//     }
//   } else if (frontier_ids.size() == 1) {
//     ROS_WARN("[ExplorationManager] Single frontier in next grid cell");
//     // print frontier_ids
//     string frontier_ids_str;
//     for (auto id : frontier_ids) {
//       frontier_ids_str += std::to_string(id) + ", ";
//     }
//     ROS_INFO("[ExplorationManager] Frontier ids: %s", frontier_ids_str.c_str());

//     // Single frontier, find the min cost viewpoint for it
//     ed_->refined_ids_ = {frontier_ids[0]};
//     ed_->unrefined_points_ = {ed_->points_[frontier_ids[0]]};
//     frontier_finder_->getViewpointsInfo(pos, {frontier_ids[0]}, ep_->top_view_num_, ep_->max_decay_,
//                                         ed_->n_points_, ed_->n_yaws_);
//     ROS_INFO("[ExplorationManager] Frontier id: %d,  #n_points: %d, #n_yaws: %d",
//              frontier_ids[0], ed_->n_points_[0].size(), ed_->n_yaws_[0].size());

//     // if (ed_->grid_ids_.size() <= 1) {
//     if (ed_->grid_tour2_.size() <= 2) { // Only current position and next cell center
//       // next_pos = ed_->points_[frontier_ids[0]];
//       // next_yaw = ed_->yaws_[frontier_ids[0]];

//       // Only one grid is assigned
//       // frontier_ids has the only frontier in the grid, find the min cost viewpoint for it
//       double min_cost = 100000;
//       int min_cost_id = -1;
//       vector<Vector3d> tmp_path;
//       for (int i = 0; i < ed_->n_points_[0].size(); ++i) {
//         auto tmp_cost = PathCostEvaluator::computeCost(pos, ed_->n_points_[0][i], yaw[0],
//                                                        ed_->n_yaws_[0][i], vel, yaw[1], tmp_path);
//         if (tmp_cost < min_cost) {
//           min_cost = tmp_cost;
//           min_cost_id = i;
//         }
//       }
//       next_pos = ed_->n_points_[0][min_cost_id];
//       next_yaw = ed_->n_yaws_[0][min_cost_id];

//     } else {
//       // ed_->grid_ids_.size() >= 2
//       // ed_->grid_tour_.size() >= 3
//       // More than one grid, the next grid is considered for path planning
//       Eigen::Vector3d grid_pos;
//       double grid_yaw;

//       vector<double> refined_yaws;
//       refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
//                            ed_->refined_points_, refined_yaws);
//       ROS_INFO("[ExplorationManager] Refined points: %d", ed_->refined_points_.size());
//       if (ed_->refined_points_.empty()) {
//         // No refined points, use the first viewpoint
//         next_pos = ed_->points_[frontier_ids[0]];
//         next_yaw = ed_->yaws_[frontier_ids[0]];
//       } else {
//         next_pos = ed_->refined_points_[0];
//         next_yaw = refined_yaws[0];
//       }
//     }
//     ed_->refined_points_ = {next_pos};
//     ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};

//     for (int i = 0; i < ed_->refined_points_.size(); ++i) {
//       vector<Vector3d> v1, v2;
//       frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], next_yaw);
//       frontier_finder_->percep_utils_->getFOV(v1, v2);
//       ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
//       ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
//     }
//   } else {
//     // More than two frontiers are assigned
//     ROS_WARN("[ExplorationManager] Multiple frontiers in next grid cell");
//     // print frontier_ids
//     string frontier_ids_str;
//     for (auto id : frontier_ids) {
//       frontier_ids_str += std::to_string(id) + ", ";
//     }
//     ROS_INFO("[ExplorationManager] Frontier ids: %s", frontier_ids_str.c_str());

//     // Do refinement for the next few viewpoints in the global tour
//     t1 = ros::Time::now();

//     int knum = min(int(frontier_ids.size()), ep_->refined_num_);
//     for (int i = 0; i < knum; ++i) {
//       auto tmp = ed_->points_[frontier_ids[i]];
//       ed_->unrefined_points_.push_back(tmp);
//       ed_->refined_ids_.push_back(frontier_ids[i]);
//       if ((tmp - pos).norm() > ep_->refined_radius_ && ed_->refined_ids_.size() >= 2)
//         break;
//     }

//     // cout << "getViewpointsInfo" << endl;
//     // Get top N viewpoints for the next K frontiers
//     frontier_finder_->getViewpointsInfo(pos, ed_->refined_ids_, ep_->top_view_num_, ep_->max_decay_,
//                                         ed_->n_points_, ed_->n_yaws_);
//     for (int i = 0; i < ed_->n_points_.size(); ++i) {
//       ROS_INFO("[ExplorationManager] Frontier id: %d,  #n_points: %d, #n_yaws: %d",
//                ed_->refined_ids_[i], ed_->n_points_[i].size(), ed_->n_yaws_[i].size());
//     }

//     // cout << "refineLocalTourHGrid" << endl;
//     vector<double> refined_yaws;
//     refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
//                          ed_->refined_points_, refined_yaws);
//     if (ed_->refined_points_.empty()) {
//       // No refined points, use the first viewpoint
//       next_pos = ed_->points_[frontier_ids[0]];
//       next_yaw = ed_->yaws_[frontier_ids[0]];
//     } else {
//       next_pos = ed_->refined_points_[0];
//       next_yaw = refined_yaws[0];
//     }

//     next_next_pos = ed_->refined_points_[1];
//     next_next_yaw = refined_yaws[1];
//     enable_next_next_pos = true;

//     // // HACK Code, to bypass the refinement
//     // next_pos = ed_->points_[frontier_ids[0]];
//     // next_yaw = ed_->yaws_[frontier_ids[0]];

//     // Get refined view direction for visualization
//     for (int i = 0; i < ed_->refined_points_.size(); ++i) {
//       Vector3d view =
//           ed_->refined_points_[i] + 2.0 * Vector3d(cos(refined_yaws[i]), sin(refined_yaws[i]), 0);
//       ed_->refined_views_.push_back(view);
//     }

//     // Get refined view FOV for visualization
//     for (int i = 0; i < ed_->refined_points_.size(); ++i) {
//       vector<Vector3d> v1, v2;
//       frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], refined_yaws[i]);
//       frontier_finder_->percep_utils_->getFOV(v1, v2);
//       ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
//       ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
//     }

//     double local_time = (ros::Time::now() - t1).toSec();
//     ROS_INFO("[ExplorationManager] Local refine t: %.4lf", local_time);
//   }

//   CHECK_EQ(ed_->n_points_.size(), ed_->n_yaws_.size());
//   for (size_t i = 0; i < ed_->n_points_.size(); ++i) {
//     for (size_t j = 0; j < ed_->n_points_[i].size(); ++j) {
//       vector<Vector3d> v1, v2;
//       frontier_finder_->percep_utils_->setPose(ed_->n_points_[i][j], ed_->n_yaws_[i][j]);
//       frontier_finder_->percep_utils_->getFOV(v1, v2);
//       ed_->n_views1_.insert(ed_->n_views1_.end(), v1.begin(), v1.end());
//       ed_->n_views2_.insert(ed_->n_views2_.end(), v2.begin(), v2.end());
//     }
//   }






//   // ============================================================
//   // CP-ORP global target forward-view constraint
//   // 只约束 FALCON 原始 global next_pos，不约束 LOCAL_PATCH。
//   // 如果当前已经在 LOCAL_PATCH / RESUME_GLOBAL，则不能用这个约束杀掉 patch target。
//   // ============================================================
//   if (use_cp_orp_ && cp_orp_planner_ && !cp_orp_planner_->isLocalPatchActive()) {
//     bool allowed = cp_orp_planner_->isGlobalTargetAllowedByForwardView(
//         pos,
//         yaw[0],
//         next_pos);

//     if (!allowed) {
//       bool found_alternative = false;

//       // 先尝试从当前 SOP 后的 frontier_ids 里找一个满足前向视角的全局候选。
//       for (int fid : frontier_ids) {
//         if (fid < 0) continue;
//         if (fid >= int(ed_->points_.size())) continue;
//         if (fid >= int(ed_->yaws_.size())) continue;

//         const Vector3d& cand_pos = ed_->points_[fid];
//         double cand_yaw = ed_->yaws_[fid];

//         if (!cp_orp_planner_->isGlobalTargetAllowedByForwardView(
//                 pos, yaw[0], cand_pos)) {
//           continue;
//         }

//         next_pos = cand_pos;
//         next_yaw = cand_yaw;
//         found_alternative = true;

//         ROS_INFO("[ExplorationManager][CPORP-FWD] Replace rejected global target with fid=%d: "
//                 "pos=(%.2f, %.2f, %.2f), yaw=%.2f",
//                 fid,
//                 next_pos.x(), next_pos.y(), next_pos.z(),
//                 next_yaw);
//         break;
//       }

//       // 如果当前 frontier_ids 里没有合法候选，则本轮不强行选后方目标。
//       // 这里建议返回 FAIL，让 FSM 下一轮重新规划，而不是继续执行后方目标。
//       if (!found_alternative) {
//         ROS_WARN("[ExplorationManager][CPORP-FWD] Reject global next target because it is outside "
//                 "forward FOV / behind yaw, and no forward alternative is found. Replan next round.");
//         return FAIL;
//       }
//     }
//   }





//   // CP-ORP LOCAL_PATCH state machine.
//   // FALCON 已经计算出 global next_pos / next_yaw；
//   // 如果当前主路径附近存在遗留小区域，则锁定 global next_pos，
//   // 临时执行 local patch queue，完成后再接回 locked global target。
//   bool cp_orp_override_target = false;
//   int cp_orp_target_frontier_id = -1;

//   if (use_cp_orp_ && cp_orp_planner_) {
//     Vector3d patch_pos = next_pos;
//     double patch_yaw = next_yaw;
//     int patch_frontier_id = -1;

//     cp_orp_override_target = cp_orp_planner_->updateLocalPatchAndGetTarget(
//         pos,
//         yaw[0],
//         vel,
//         yaw[1],
//         next_pos,
//         next_yaw,
//         ed_->points_,
//         ed_->yaws_,
//         ed_->averages_,
//         ed_->frontiers_,
//         frontier_ids,
//         patch_pos,
//         patch_yaw,
//         patch_frontier_id);

//     if (cp_orp_override_target) {
//       ROS_INFO("[ExplorationManager][CPORP-PATCH] Override target fid=%d: "
//                "global_pos=(%.2f, %.2f, %.2f), patch_pos=(%.2f, %.2f, %.2f), yaw=%.2f",
//                patch_frontier_id,
//                next_pos.x(), next_pos.y(), next_pos.z(),
//                patch_pos.x(), patch_pos.y(), patch_pos.z(),
//                patch_yaw);

//       next_pos = patch_pos;
//       next_yaw = patch_yaw;
//       cp_orp_target_frontier_id = patch_frontier_id;
//     }
//   }

//   // CP-ORP yaw repair.
//   // LOCAL_PATCH 目标或普通 FALCON 目标都可以使用 yaw 微调；
//   // 这里只修 yaw，不改 next_pos，防止再次改变锁定主路径/patch 路径。
//   if (use_cp_orp_ && cp_orp_planner_) {
//     double repaired_yaw = next_yaw;
//     int repaired_frontier_id = -1;

//     bool repaired = cp_orp_planner_->repairYawForNearbyResiduals(
//         pos,
//         yaw[0],
//         next_pos,
//         next_yaw,
//         ed_->points_,
//         ed_->averages_,
//         ed_->frontiers_,
//         frontier_ids,
//         repaired_yaw,
//         repaired_frontier_id);

//     if (repaired) {
//       ROS_INFO("[ExplorationManager][CPORP-YAW] Repair target yaw by local residual fid=%d: "
//                "old_yaw=%.2f, new_yaw=%.2f",
//                repaired_frontier_id,
//                next_yaw,
//                repaired_yaw);

//       next_yaw = repaired_yaw;
//     }
//   }

//   // 连续目标 yaw 约束，默认不超过 120 度。
//   if (use_cp_orp_ && cp_orp_planner_) {
//     next_yaw = cp_orp_planner_->constrainTargetYawContinuity(next_yaw);
//   }




//   ed_->next_pos_ = next_pos;
//   ed_->next_yaw_ = next_yaw;


//   if (use_cp_orp_ && cp_orp_planner_) {
//     cp_orp_planner_->updateMomentum(pos, next_pos);

//     int selected_frontier_id = cp_orp_target_frontier_id;
//     if (selected_frontier_id < 0 && !frontier_ids.empty()) {
//       selected_frontier_id = frontier_ids.front();
//     }

//     cp_orp_planner_->updateSelectedTarget(selected_frontier_id, next_pos, next_yaw);
//   }



//   ROS_INFO("[ExplorationManager] Next pos: %.2lf, %.2lf, %.2lf, yaw: %.2lf", next_pos[0],
//            next_pos[1], next_pos[2], next_yaw);
//   LOG(INFO) << "[ExplorationManager] Next pos: " << next_pos[0] << ", " << next_pos[1] << ", "
//             << next_pos[2] << ", yaw: " << next_yaw;









//   // Local planner
//   // Require next_pos, next_yaw from global planner
//   // pos, vel, acc, yaw: current states
//   if (planTrajToView(pos, vel, acc, yaw, next_pos, next_yaw) == FAIL) {
//     return FAIL;
//   }

//   // Time analysis for total planning
//   double plan_total_time = (ros::Time::now() - plan_start_time).toSec();
//   // ROS_BLUE_STREAM("[ExplorationManager] Exploration planner total time: "
//   //                 << std::setprecision(4) << plan_total_time * 1000.0 << "ms, replan duration: "
//   //                 << ep_->replan_duration_ * 1000.0 << "ms");
//   // ROS_ERROR_COND(plan_total_time > ep_->replan_duration_,
//   //                "[ExplorationManager] Total time too long!");
//   ee_->total_times_.push_back(plan_total_time);

//   // if (false) {
//   //   static std::vector<double> computing_times;
//   //   static double computing_times_sum = 0.0;
//   //   computing_times.push_back(plan_total_time);
//   //   computing_times_sum += computing_times.back();
//   //   double computing_time_avg = computing_times_sum / computing_times.size();
//   //   // ROS_INFO("[ExplorationManager] Average computation time: %2.3fs",
//   //   computing_time_avg); std::ofstream computing_time_file;
//   //   computing_time_file.open("/home/eason/workspace/exploration_ws/exp_computing_times",
//   //                            std::ios::app);
//   //   computing_time_file << computing_times.back() << std::endl;
//   //   computing_time_file.close();
//   // }

//   return SUCCEED;
// }

// EXPL_RESULT ExplorationManager::planTrajToView(const Vector3d &pos, const Vector3d &vel,
//                                                      const Vector3d &acc, const Vector3d &yaw,
//                                                      const Vector3d &next_pos,
//                                                      const double &next_yaw) {
//   // ROS_INFO("[ExplorationManager] planTrajToView next yaw: %.2lf", next_yaw);

//   if ((pos - next_pos).norm() < 1e-2 && fabs(yaw[0] - next_yaw) < 1e-2) {
//     ROS_ERROR("[ExplorationManager] planTrajToView: next_pos and next_yaw are the same as "
//               "current pos and yaw");
//     // CHECK(false) << "next_pos and next_yaw are the same as current pos and yaw";
//     return FAIL;
//   }

//   // Plan trajectory (position and yaw) to the next viewpoint
//   auto t1 = ros::Time::now();

//   // Compute time lower bound of yaw and use in trajectory generation
//   double diff = fabs(next_yaw - yaw[0]);
//   double time_lb = min(diff, 2 * M_PI - diff) / PathCostEvaluator::yd_;

//   Vector3d next_pos_local = next_pos;
//   double next_yaw_local = next_yaw;

//   // Generate trajectory of x,y,z
//   planner_manager_->path_finder_->reset();
//   if (planner_manager_->path_finder_->search(pos, next_pos_local) != Astar::REACH_END) {
//     ROS_ERROR(
//         "[ExplorationManager] planTrajToView: No path to next viewpoint using default A*");

//     // It is possible to have a long trajectory
//     planner_manager_->path_finder_->reset();
//     planner_manager_->path_finder_->setProfile(Astar::PROFILE::MEDIUM);
//     if (planner_manager_->path_finder_->search(pos, next_pos_local) != Astar::REACH_END) {
//       ROS_ERROR(
//           "[ExplorationManager] planTrajToView: No path to next viewpoint using coarse A*");
//       planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);
//       return FAIL;
//     }
//     planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);
//   }

//   ed_->path_next_goal_ = planner_manager_->path_finder_->getPath();
//   planner_manager_->path_finder_->shortenPath(ed_->path_next_goal_);

//   const double radius_far = 7.0;
//   const double radius_close = 0.0;
//   const double len = Astar::pathLength(ed_->path_next_goal_);
//   if (len > radius_far) {
//     double len2 = 0.0;
//     vector<Eigen::Vector3d> truncated_path = {ed_->path_next_goal_.front()};
//     for (int i = 1; i < ed_->path_next_goal_.size() && len2 < radius_far; ++i) {
//       auto cur_pt = ed_->path_next_goal_[i];
//       len2 += (cur_pt - truncated_path.back()).norm();
//       truncated_path.push_back(cur_pt);
//     }
//     ed_->next_goal_ = truncated_path.back();
//     planner_manager_->planExplorationPositionTraj(truncated_path, vel, acc, time_lb, false);
//   } else {
//     ed_->next_goal_ = next_pos_local;
//     planner_manager_->planExplorationPositionTraj(ed_->path_next_goal_, vel, acc, time_lb, false);
//   }

//   if (planner_manager_->local_data_.position_traj_.getTimeSum() < time_lb)
//     ROS_ERROR("[ExplorationManager] Time lower bound not satified in planTrajToView, "
//               "time_lb: %.2lf, traj_time: %.2lf",
//               time_lb, planner_manager_->local_data_.position_traj_.getTimeSum());

//   double traj_plan_time = (ros::Time::now() - t1).toSec();

//   t1 = ros::Time::now();

//   // round yaw and next_yaw to [-pi, pi]
//   auto wrapYaw = [](double yaw) {
//     while (yaw >= M_PI)
//       yaw -= 2 * M_PI;
//     while (yaw < -M_PI)
//       yaw += 2 * M_PI;
//     return yaw;
//   };

//   auto yawDiff = [](const double &yaw1, const double &yaw2) {
//     double diff = fabs(yaw1 - yaw2);
//     diff = std::min(diff, 2 * M_PI - diff);
//     return diff;
//   };

//   double start_yaw = wrapYaw(yaw[0]);
//   double goal_yaw = wrapYaw(next_yaw_local);

//   std::vector<Eigen::Vector3d> yaw_waypts;
//   std::vector<int> yaw_waypts_idx;
//   const int seg_num = 12; // same as yaw bspline opt
//   double dt_yaw = planner_manager_->local_data_.duration_ / seg_num;

//   if (false) {
//     const int seg_skip_num = 3;    // min = 1
//     const int yaw_samples_num = 8; // yaw samples number for one waypt
//     std::vector<Position> waypts;
//     for (int i = seg_skip_num; i < seg_num; i += seg_skip_num) {
//       double tc = dt_yaw * i;
//       Position waypt = planner_manager_->local_data_.position_traj_.evaluateDeBoorT(tc);
//       waypts.push_back(waypt);
//     }

//     // sample yaw on waypts
//     std::vector<std::vector<double>> yaw_waypts_samples;
//     std::vector<std::vector<double>> yaw_waypts_samples_gain; // number of visible unknown voxels
//     yaw_waypts_samples.resize(waypts.size());
//     yaw_waypts_samples_gain.resize(waypts.size());
//     const vector<Position> &voxels_cam = frontier_finder_->percep_utils_->cam_fov_voxels_;
//     for (size_t i = 0; i < waypts.size(); ++i) {
//       const Position &waypt = waypts[i];
//       for (int j = 0; j < yaw_samples_num; ++j) {
//         yaw_waypts_samples[i].push_back(-M_PI + j * 2 * M_PI / yaw_samples_num);
//       }
//       yaw_waypts_samples_gain[i].resize(yaw_waypts_samples[i].size(), 0.0);

//       // Calculate gain for each yaw sample at waypt
//       for (size_t j = 0; j < yaw_waypts_samples[i].size(); ++j) {
//         double yaw_waypt_sample = yaw_waypts_samples[i][j];
//         Eigen::Matrix3d R_wb;
//         R_wb << cos(yaw_waypt_sample), -sin(yaw_waypt_sample), 0.0, sin(yaw_waypt_sample),
//             cos(yaw_waypt_sample), 0.0, 0.0, 0.0, 1.0;

//         // vector<VoxelAddress> voxels_world_unknown;
//         double voxel_weight = 0.0;
//         for (const Position &p : voxels_cam) {
//           Position p_w = R_wb * p + waypt;
//           if (!map_server_->getTSDF()->isInMap(p_w)) {
//             p_w = map_server_->getTSDF()->closestPointInMap(p_w, waypt);
//           }

//           frontier_finder_->raycaster_->input(waypt, p_w);
//           VoxelIndex idx;
//           bool blocked = false;
//           while (frontier_finder_->raycaster_->nextId(idx)) {
//             if (map_server_->getOccupancyGrid()->isInBox(idx) == false) {
//               break;
//             }
//             if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
//                 voxel_mapping::OccupancyType::OCCUPIED) {
//               blocked = true;
//               break;
//             }

//             if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
//                 voxel_mapping::OccupancyType::UNKNOWN) {
//               // voxels_world_unknown.push_back(map_server_->getTSDF()->indexToAddress(idx));
//               Position voxel_pos = map_server_->getTSDF()->indexToPosition(idx);
//               voxel_weight += (1.0 / (1.0 + (voxel_pos - p_w).norm()));
//             }
//           }
//           if (blocked)
//             continue;
//         }
//         yaw_waypts_samples_gain[i][j] = voxel_weight;
//       }
//     }

//     // print yaw_waypts_samples_gain
//     // std::cout << "yaw_waypts_samples_gain: " << std::endl;
//     // for (size_t i = 0; i < yaw_waypts_samples_gain.size(); ++i) {
//     //   for (size_t j = 0; j < yaw_waypts_samples_gain[i].size(); ++j) {
//     //     std::cout << yaw_waypts_samples_gain[i][j] << " ";
//     //   }
//     //   std::cout << std::endl;
//     // }

//     int dim = yaw_waypts_samples.size() * yaw_waypts_samples[0].size() + 2;
//     vector<vector<double>> cost_matrix_yaw_waypts(dim, vector<double>(dim, 1000.0));

//     double max_yaw_change_seg = dt_yaw * PathCostEvaluator::yd_ * seg_skip_num;
//     // double max_yaw_change_seg = 2 * M_PI;
//     // std::cout << "max_yaw_change_seg: " << max_yaw_change_seg << std::endl;
//     for (size_t i = 0; i < yaw_waypts_samples.size(); ++i) {
//       // i-th waypt samples
//       const std::vector<double> &yaw_waypt_samples = yaw_waypts_samples[i];

//       if (i == 0) {
//         for (size_t j = 0; j < yaw_waypt_samples.size(); ++j) {
//           const double &yaw_waypt_sample = yaw_waypt_samples[j];
//           if (yawDiff(start_yaw, yaw_waypt_sample) < max_yaw_change_seg) {
//             cost_matrix_yaw_waypts[0][j + 1] = -yaw_waypts_samples_gain[i][j];
//           }
//         }
//       }

//       if (i == yaw_waypts_samples.size() - 1) {
//         for (size_t j = 0; j < yaw_waypt_samples.size(); ++j) {
//           const double &yaw_waypt_sample = yaw_waypt_samples[j];
//           if (yawDiff(yaw_waypt_sample, goal_yaw) < max_yaw_change_seg) {
//             cost_matrix_yaw_waypts[dim - 1 - yaw_waypt_samples.size() + j][dim - 1] =
//                 -yaw_waypts_samples_gain[i][j];
//           }
//         }

//         break;
//       }

//       const std::vector<double> &yaw_waypt_samples_next = yaw_waypts_samples[i + 1];
//       for (size_t j = 0; j < yaw_waypt_samples.size(); ++j) {
//         const double &yaw_waypt_sample = yaw_waypt_samples[j];
//         for (size_t k = 0; k < yaw_waypt_samples_next.size(); ++k) {
//           const double &yaw_waypt_sample_next = yaw_waypt_samples_next[k];
//           if (yawDiff(yaw_waypt_sample, yaw_waypt_sample_next) < max_yaw_change_seg) {
//             cost_matrix_yaw_waypts[i * yaw_waypt_samples.size() + j + 1]
//                                   [(i + 1) * yaw_waypt_samples_next.size() + k + 1] =
//                                       -yaw_waypts_samples_gain[i + 1][k];
//           }
//         }
//       }
//     }

//     // std::cout << "cost_matrix_yaw_waypts: " << std::endl;
//     // for (size_t i = 0; i < cost_matrix_yaw_waypts.size(); ++i) {
//     //   for (size_t j = 0; j < cost_matrix_yaw_waypts[i].size(); ++j) {
//     //     std::cout << cost_matrix_yaw_waypts[i][j] << " ";
//     //   }
//     //   std::cout << std::endl;
//     // }

//     vector<int> yaw_waypts_path_idx = dijkstra(cost_matrix_yaw_waypts, 0, dim - 1);
//     // std::cout << "yaw_waypts_path_idx: " << std::endl;
//     // for (size_t i = 0; i < yaw_waypts_path_idx.size(); ++i) {
//     //   std::cout << yaw_waypts_path_idx[i] << " ";
//     // }
//     // std::cout << std::endl;

//     if (yaw_waypts_path_idx.size() > 1) {
//       for (const int &idx : yaw_waypts_path_idx) {
//         if (idx == 0 || idx == dim - 1)
//           continue;

//         int i = (idx - 1) / yaw_samples_num;
//         int j = (idx - 1) % yaw_samples_num;
//         double yaw_waypt_sample = yaw_waypts_samples[i][j];
//         yaw_waypts.push_back(Eigen::Vector3d(yaw_waypt_sample, 0, 0));
//         yaw_waypts_idx.push_back((i + 1) * seg_skip_num);
//       }
//     }

//     // std::cout << "start yaw_waypts end: " << std::endl;
//     // std::cout << start_yaw << " ";
//     // for (size_t i = 0; i < yaw_waypts.size(); ++i) {
//     //   std::cout << yaw_waypts[i].x() << " ";
//     // }
//     // std::cout << goal_yaw << std::endl;
//     // std::cout << std::endl;

//     // std::cout << "yaw_waypts_idx: " << std::endl;
//     // for (size_t i = 0; i < yaw_waypts_idx.size(); ++i) {
//     //   std::cout << yaw_waypts_idx[i] << " ";
//     // }
//     // std::cout << std::endl;

//     // modify yaw waypoints and goal yaw to be smooth
//     for (size_t i = 0; i < yaw_waypts.size(); ++i) {
//       double current_yaw = wrapYaw(yaw_waypts[i].x());
//       double &current_yaw_ref = yaw_waypts[i].x();
//       double previous_yaw;
//       double previous_yaw_ori;
//       if (i == 0) {
//         previous_yaw = wrapYaw(start_yaw);
//         previous_yaw_ori = start_yaw;
//       } else {
//         previous_yaw = wrapYaw(yaw_waypts[i - 1].x());
//         previous_yaw_ori = yaw_waypts[i - 1].x();
//       }

//       double diff = current_yaw - previous_yaw;

//       if (fabs(diff) <= M_PI) {
//         current_yaw_ref = previous_yaw_ori + diff;
//       } else if (diff > M_PI) {
//         current_yaw_ref = previous_yaw_ori + diff - 2 * M_PI;
//       } else {
//         current_yaw_ref = previous_yaw_ori + diff + 2 * M_PI;
//       }

//       if (i == yaw_waypts.size() - 1) {
//         double diff = wrapYaw(goal_yaw) - current_yaw;
//         if (fabs(diff) <= M_PI) {
//           goal_yaw = current_yaw_ref + diff;
//         } else if (diff > M_PI) {
//           goal_yaw = current_yaw_ref + diff - 2 * M_PI;
//         } else {
//           goal_yaw = current_yaw_ref + diff + 2 * M_PI;
//         }
//       }
//     }

//     if (yaw_waypts.empty()) {
//       double diff = wrapYaw(goal_yaw) - wrapYaw(start_yaw);
//       if (fabs(diff) <= M_PI) {
//         goal_yaw = start_yaw + diff;
//       } else if (diff > M_PI) {
//         goal_yaw = start_yaw + diff - 2 * M_PI;
//       } else {
//         goal_yaw = start_yaw + diff + 2 * M_PI;
//       }
//     }

//     // std::cout << "start yaw_waypts end modified: " << std::endl;
//     // std::cout << start_yaw << " ";
//     // for (size_t i = 0; i < yaw_waypts.size(); ++i) {
//     //   std::cout << yaw_waypts[i].x() << " ";
//     // }
//     // std::cout << goal_yaw << std::endl;
//     // std::cout << std::endl;
//   }

//   yaw_waypts.clear();
//   yaw_waypts_idx.clear();

//   if (goal_yaw > start_yaw) {
//     if (goal_yaw - start_yaw > M_PI) {
//       goal_yaw -= 2 * M_PI;
//     }
//   } else {
//     if (start_yaw - goal_yaw > M_PI) {
//       goal_yaw += 2 * M_PI;
//     }
//   }

//   int yaw_dir = (goal_yaw - start_yaw) > 0 ? 1 : -1;
//   double yaw_diff = (yaw_dir == 1) ? (goal_yaw - start_yaw) : (start_yaw - goal_yaw);
//   bool flag_fast_yaw = (yaw_diff > PathCostEvaluator::yd_ * dt_yaw * seg_num);
//   for (int i = 1; i < seg_num; i += 2) {
//     double yaw_waypt = 0.0;
//     if (flag_fast_yaw)
//       yaw_waypt = start_yaw + yaw_diff * i / seg_num * yaw_dir;
//     else
//       yaw_waypt = start_yaw + PathCostEvaluator::yd_ * dt_yaw * i * yaw_dir;
//     if ((goal_yaw - yaw_waypt) * yaw_dir < 0)
//       yaw_waypt = goal_yaw;
//     yaw_waypts.push_back(Eigen::Vector3d(yaw_waypt, 0, 0));
//     yaw_waypts_idx.push_back(i);
//   }

//   planner_manager_->planExplorationYawWaypointsTraj(start_yaw, yaw[1], goal_yaw, yaw_waypts,
//                                                     yaw_waypts_idx);
//   visualization_->drawYawWaypointsTraj(planner_manager_->local_data_.position_traj_,
//                                        planner_manager_->local_data_.yaw_traj_, dt_yaw, yaw_waypts,
//                                        yaw_waypts_idx);

//   double yaw_time = (ros::Time::now() - t1).toSec();

//   ROS_INFO("[ExplorationManager] Traj plan t: %.4lf, yaw plan t: %.4lf", traj_plan_time,
//            yaw_time);

//   return SUCCEED;
// }

// int ExplorationManager::updateFrontierStruct(const Eigen::Vector3d &pos) {

//   auto t1 = ros::Time::now();
//   ed_->views_.clear();
//   ed_->views1_.clear();
//   ed_->views2_.clear();

//   // Search frontiers and group them into clusters
//   frontier_finder_->searchFrontiers();

//   Position update_bbox_min, update_bbox_max;
//   frontier_finder_->getUpdateBBox(update_bbox_min, update_bbox_max);
//   ed_->update_bbox_min_ = update_bbox_min;
//   ed_->update_bbox_max_ = update_bbox_max;

//   double frontier_time = (ros::Time::now() - t1).toSec();
//   t1 = ros::Time::now();

//   // Find viewpoints (x,y,z,yaw) for all clusters; find the informative ones
//   frontier_finder_->computeFrontiersToVisit();

//   // Retrieve the updated info
//   frontier_finder_->getFrontiers(ed_->frontiers_);
//   frontier_finder_->getTinyFrontiers(ed_->tiny_frontiers_);
//   frontier_finder_->getDormantFrontiers(ed_->dormant_frontiers_);
//   frontier_finder_->getFrontierBoxes(ed_->frontier_boxes_);

//   frontier_finder_->getTopViewpointsInfo(pos, ed_->points_, ed_->yaws_, ed_->averages_);
//   for (int i = 0; i < ed_->points_.size(); ++i) {
//     ed_->views_.push_back(ed_->points_[i] +
//                           2.0 * Vector3d(cos(ed_->yaws_[i]), sin(ed_->yaws_[i]), 0));

//     vector<Vector3d> v1, v2;
//     frontier_finder_->percep_utils_->setPose(ed_->points_[i], ed_->yaws_[i]);
//     frontier_finder_->percep_utils_->getFOV(v1, v2);
//     ed_->views1_.insert(ed_->views1_.end(), v1.begin(), v1.end());
//     ed_->views2_.insert(ed_->views2_.end(), v2.begin(), v2.end());
//   }
//   if (ed_->frontiers_.empty()) {
//     ROS_WARN("[ExplorationManager] No frontier");
//     return 0;
//   }

//   double view_time = (ros::Time::now() - t1).toSec();
//   // t1 = ros::Time::now();

//   // double mat_time = (ros::Time::now() - t1).toSec();

//   ROS_INFO("[ExplorationManager] Frontier number: %d, dormant frontier number: %d",
//            ed_->frontiers_.size(), ed_->dormant_frontiers_.size());

//   double total_time = frontier_time + view_time;
//   ROS_INFO("[ExplorationManager] Frontier search t: %.2f ms, viewpoint t:  %.2f ms, "
//            "frontier update total t: %.2f ms",
//            frontier_time * 1000, view_time * 1000, total_time * 1000);
//   LOG(INFO) << "[ExplorationManager] Frontier search t: " << frontier_time
//             << ", viewpoint t: " << view_time << ", frontier update total t: " << total_time;

//   latest_frontier_time_ = total_time;

//   ee_->frontier_times_.push_back(total_time);

//   return ed_->frontiers_.size();
// }

// vector<int> ExplorationManager::dijkstra(vector<vector<double>> &graph, int start, int end) {
//   int N = graph.size();
//   double INF = 1000.0;
//   vector<double> dist(N, INF);
//   vector<int> prev(N, -1);
//   priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
//   dist[start] = 0;
//   pq.push(make_pair(0, start));
//   while (!pq.empty()) {
//     int u = pq.top().second;
//     pq.pop();
//     if (u == end) {
//       break;
//     }
//     for (int v = 0; v < N; v++) {
//       if (graph[u][v] < INF && dist[u] + graph[u][v] < dist[v]) {
//         dist[v] = dist[u] + graph[u][v];
//         prev[v] = u;
//         pq.push(make_pair(dist[v], v));
//       }
//     }
//   }
//   vector<int> path;
//   for (int u = end; u != -1; u = prev[u]) {
//     path.push_back(u);
//   }
//   reverse(path.begin(), path.end());
//   return path;
// }

// void ExplorationManager::refineLocalTourHGrid(
//     const Vector3d &cur_pos, const Vector3d &cur_vel, const Vector3d &cur_yaw,
//     const Vector3d &next_pos, const vector<vector<Vector3d>> &n_points,
//     const vector<vector<double>> &n_yaws, vector<Vector3d> &refined_pts,
//     vector<double> &refined_yaws) {
//   int dim = 0;
//   for (int i = 0; i < n_points.size(); ++i) {
//     dim += n_points[i].size();
//   }

//   dim += 2; // Add current and next position

//   vector<vector<double>> cost_matrix(dim, vector<double>(dim, 1000.0));

//   vector<Vector3d> n_points_flatten;
//   vector<double> n_yaws_flatten;
//   vector<int> n_sizes;

//   for (int i = 0; i < n_points.size(); ++i) {
//     n_points_flatten.insert(n_points_flatten.end(), n_points[i].begin(), n_points[i].end());
//     n_yaws_flatten.insert(n_yaws_flatten.end(), n_yaws[i].begin(), n_yaws[i].end());
//     n_sizes.push_back(n_points[i].size());
//   }

//   int cummulative_size = 0;
//   for (int i = 0; i < n_points.size(); ++i) {
//     if (i == 0) {
//       // Current position to first frontier's n_points
//       // isAllInf is a failsafe for the case where all costs are inf, which will cause the
//       // dijkstra to fail (no path found between two layers)
//       bool isAllInf = true;
//       for (unsigned int j = 0; j < n_points[i].size(); ++j) {
//         vector<Position> tmp_path;
//         cost_matrix[0][j + 1] = PathCostEvaluator::computeCost(
//             cur_pos, n_points[i][j], cur_yaw[0], n_yaws[i][j], cur_vel, 0.0, tmp_path);
//         if (cost_matrix[0][j + 1] < 1000.0)
//           isAllInf = false;
//         // DISBALED: Cannot go back to current position
//         // cost_matrix[j + 1][0] = cost_matrix[0][j + 1];
//       }
//       if (isAllInf) {
//         for (unsigned int j = 0; j < n_points[i].size(); ++j) {
//           cost_matrix[0][j + 1] -= 1000.0;
//         }
//       }
//     }

//     if (i == n_points.size() - 1) {
//       // to next pos, last column of cost mat
//       bool isAllInf = true;
//       for (unsigned int j = 0; j < n_points[i].size(); ++j) {
//         vector<Position> tmp_path;
//         cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] =
//             PathCostEvaluator::computeCostUnknown(n_points[i][j], next_pos, n_yaws[i][j], 0.0,
//                                                   Vector3d::Zero(), 0.0, tmp_path);
//         if (cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] < 1000.0)
//           isAllInf = false;
//       }
//       if (isAllInf) {
//         for (unsigned int j = 0; j < n_points[i].size(); ++j) {
//           cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] -= 1000.0;
//         }
//       }

//       break;
//     }

//     int current_points_size = n_points[i].size();
//     int next_points_size = n_points[i + 1].size();

//     // Current points to next points
//     for (int j = 0; j < current_points_size; ++j) {
//       bool isAllInf = true;
//       for (int k = 0; k < next_points_size; ++k) {
//         vector<Position> tmp_path;
//         cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] =
//             PathCostEvaluator::computeCostUnknown(n_points[i][j], n_points[i + 1][k], n_yaws[i][j],
//                                                   n_yaws[i + 1][k], Vector3d::Zero(), 0.0,
//                                                   tmp_path);
//         if (cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] <
//             1000.0)
//           isAllInf = false;
//       }
//       if (isAllInf) {
//         for (int k = 0; k < next_points_size; ++k) {
//           cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] -=
//               1000.0;
//         }
//       }
//     }

//     cummulative_size += current_points_size;
//   }

//   vector<int> path_idx = dijkstra(cost_matrix, 0, dim - 1);

//   refined_pts.clear();
//   refined_yaws.clear();

//   for (int idx : path_idx) {
//     if (idx == 0) {
//       continue;
//       // refined_pts.push_back(cur_pos);
//       // refined_yaws.push_back(cur_yaw[0]);
//     } else if (idx == dim - 1) {
//       continue;
//       // refined_pts.push_back(next_pos);
//       // refined_yaws.push_back(0.0);
//     } else {
//       refined_pts.push_back(n_points_flatten[idx - 1]);
//       refined_yaws.push_back(n_yaws_flatten[idx - 1]);
//     }
//   }

//   // Extract optimal local tour (for visualization)
//   ed_->refined_tour_.push_back(cur_pos);
//   // PathCostEvaluator::astar_->lambda_heu_ = 1.0;
//   // PathCostEvaluator::astar_->setResolution(0.2);
//   for (auto pt : refined_pts) {
//     vector<Vector3d> path;
//     // if (PathCostEvaluator::searchPath(ed_->refined_tour_.back(), pt, path))
//     //   ed_->refined_tour_.insert(ed_->refined_tour_.end(), path.begin(), path.end());
//     // else
//     ed_->refined_tour_.push_back(pt);
//   }
// }

// void ExplorationManager::solveTSP(const Eigen::MatrixXd &cost_matrix, const TSPConfig &config,
//                                         vector<int> &result_indices, double &total_cost) {
//   CHECK_EQ(cost_matrix.rows(), cost_matrix.cols()) << "TSP cost matrix must be square";

//   ros::Time t1 = ros::Time::now();
//   // Write params and cost matrix to problem file
//   ofstream prob_file(ep_->tsp_dir_ + "/" + config.problem_name_ + ".tsp");

//   // Problem specification part, follow the format of TSPLIB
//   string prob_spec = "NAME : " + config.problem_name_ +
//                      "\nTYPE : ATSP\nDIMENSION : " + to_string(config.dimension_) +
//                      "\nEDGE_WEIGHT_TYPE : "
//                      "EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX\nEDGE_WEIGHT_SECTION\n";
//   prob_file << prob_spec;

//   // Use Asymmetric TSP
//   const int scale = 100;
//   for (int i = 0; i < config.dimension_; ++i) {
//     for (int j = 0; j < config.dimension_; ++j) {
//       int int_cost = cost_matrix(i, j) * scale;
//       prob_file << int_cost << " ";
//     }
//     prob_file << "\n";
//   }

//   prob_file << "EOF";
//   prob_file.close();

//   // ROS_INFO("[ExplorationManager] TSP problem file time: %.2f ms",
//   //          (ros::Time::now() - t1).toSec() * 1000);
//   t1 = ros::Time::now();

//   // Call LKH TSP solver
//   solveTSPLKH((ep_->tsp_dir_ + "/" + config.problem_name_ + ".par").c_str());

//   // ROS_INFO("[ExplorationManager] TSP solver time: %.2f ms",
//   //          (ros::Time::now() - t1).toSec() * 1000);

//   // Read result indices from the tour section of result file
//   ifstream fin(ep_->tsp_dir_ + "/" + config.problem_name_ + ".txt");
//   string res;
//   // Go to tour section
//   while (getline(fin, res)) {
//     // Read total cost
//     if (res.find("COMMENT : Length") != std::string::npos) {
//       int cost_res = stoi(res.substr(19));
//       total_cost = (double)cost_res / 100.0;
//       // ROS_INFO("[ExplorationManager] TSP problem name: %s, total cost: %.2f",
//       //          config.problem_name_.c_str(), cost);
//       LOG(INFO) << "[ExplorationManager] TSP problem name: " << config.problem_name_
//                 << ", total cost: " << total_cost;
//     }
//     if (res.compare("TOUR_SECTION") == 0)
//       break;
//   }
//   // Read indices
//   while (getline(fin, res)) {
//     int id = stoi(res);

//     // Ignore the first state (current state)
//     if (id == 1 && config.skip_first_) {
//       continue;
//     }

//     // Ignore the last state (next grid or virtual depot)
//     if (id == config.dimension_ && config.skip_last_) {
//       break;
//     }

//     // EOF
//     if (id == -1)
//       break;

//     result_indices.push_back(id - config.result_id_offset_);
//   }
//   fin.close();
// }

// void ExplorationManager::initializeHierarchicalGrid(const Vector3d &pos,
//                                                           const Vector3d &vel) {
//   // New hierarchical grid update
//   hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_,
//                                                          ed_->update_bbox_max_);
//   hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_);
//   hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_,
//                                                          ed_->update_bbox_max_);

//   // Get current position cell id
//   int current_cell_id;
//   current_cell_id = hierarchical_grid_->getLayerCellId(0, pos);
//   // ROS_WARN("[ExplorationManager] Current cell id: %d", current_cell_id);

//   // New cost mat computation
//   Eigen::MatrixXd cost_matrix2;
//   std::map<int, pair<int, int>> cost_mat_id_to_cell_center_id;
//   // PathCostEvaluator::astar_->setResolution(1.0);
//   planner_manager_->path_finder_->setProfile(Astar::PROFILE::COARSE);
//   hierarchical_grid_->calculateCostMatrix2(pos, vel, 0.0, ed_->grid_tour2_, cost_matrix2,
//                                            cost_mat_id_to_cell_center_id);
//   planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);

//   // PathCostEvaluator::astar_->setResolution(0.5);

//   if (cost_matrix2.rows() < 2) {
//     ROS_WARN("[ExplorationManager] Cost matrix size less than 2.");
//     return;
//   }

//   TSPConfig hgrid_tsp_config;
//   hgrid_tsp_config.dimension_ = cost_matrix2.rows();
//   hgrid_tsp_config.problem_name_ = "coverage_path";
//   hgrid_tsp_config.skip_first_ = true;
//   hgrid_tsp_config.result_id_offset_ = 1; // get mat id not cell id

//   vector<int> indices;
//   double cost;
//   solveTSP(cost_matrix2, hgrid_tsp_config, indices, cost);

//   ed_->grid_tour2_.clear();
//   ed_->grid_tour2_.push_back(pos);

//   for (int i = 0; i < indices.size(); ++i) {
//     // i is mat id
//     pair<int, int> cell_id_center_id_pair = cost_mat_id_to_cell_center_id[indices[i]];
//     int cell_id = cell_id_center_id_pair.first;
//     int center_id = cell_id_center_id_pair.second;

//     // Get center center_id from cell cell_id
//     Position center;
//     hierarchical_grid_->getLayerCellCenters(0, cell_id, center_id, center);
//     ed_->grid_tour2_.push_back(center);
//   }
// }

// void ExplorationManager::clearExplorationData() {
//   ed_->frontier_tour_.clear();
//   ed_->n_points_.clear();
//   ed_->n_yaws_.clear();
//   ed_->refined_ids_.clear();
//   ed_->unrefined_points_.clear();
//   ed_->refined_points_.clear();
//   ed_->refined_views_.clear();

//   ed_->refined_views1_.clear();
//   ed_->refined_views2_.clear();
//   ed_->n_views1_.clear();
//   ed_->n_views2_.clear();
//   ed_->refined_tour_.clear();
// }

// template <typename T>
// void ExplorationManager::saveCostMatrix(
//     const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> &mat, const string &filename) {
//   ofstream file(filename);
//   if (file.is_open()) {
//     for (int i = 0; i < mat.rows(); ++i) {
//       for (int j = 0; j < mat.cols(); ++j) {
//         file << mat(i, j) << ", ";
//       }
//       file << endl;
//     }
//     file.close();
//   } else {
//     ROS_ERROR("[ExplorationManager] Unable to open file: %s", filename.c_str());
//   }
// }
// } // namespace fast_planner


#include <fstream>
#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/package.h>
#include <thread>
#include <visualization_msgs/Marker.h>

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

  // Initialize hierarchical grid
  hierarchical_grid_.reset(new HierarchicalGrid(nh, map_server_)); 

  // Get cell heights from hierarchical grid and set in frontier finder
  std::vector<double> cell_heights;
  hierarchical_grid_->getLayerCellHeights(0, cell_heights);
  frontier_finder_->setCellHeights(cell_heights);


  // Initialize CP-ORP local target re-ranking module
  nh.param("/cp_orp/enable", use_cp_orp_, false);
  cp_orp_planner_.reset(new CPORPPlanner);
  cp_orp_planner_->init(nh);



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




                                          
  if (use_cp_orp_ && cp_orp_planner_) {
    cp_orp_planner_->onPlanningRoundStart();
  }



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

  // ------------------------------------------------------------
  // CP-ORP: Global cell-tour hysteresis / sliding-window stabilizer.
  // 物理含义：ed_->grid_tour2_ 是全局区域(cell)访问顺序。
  // 如果每轮 TSP 都把前几个 cell 大幅重排，会导致全局探索区域顺序抖动。
  // 这里不锁死整条路径，只稳定前 prefix_len 个仍然有效的 cell，后缀仍然使用本轮新 TSP。
  // ------------------------------------------------------------
  if (use_cp_orp_ && cp_orp_planner_ && ed_->grid_tour2_.size() > 2) {
    bool enable_cell_tour_hysteresis = true;
    int cell_stable_prefix_len = 2;
    double cell_keep_ratio = 1.20;
    double cell_keep_abs = 1.0;
    double cell_same_dist = 1.5;
    double cell_w_yaw_time = 0.3;
    double cell_w_switch = 0.8;

    ros::param::param("/cp_orp/enable_cell_tour_hysteresis", enable_cell_tour_hysteresis, true);
    ros::param::param("/cp_orp/cell_stable_prefix_len", cell_stable_prefix_len, 2);
    ros::param::param("/cp_orp/cell_keep_ratio", cell_keep_ratio, 1.20);
    ros::param::param("/cp_orp/cell_keep_abs", cell_keep_abs, 1.0);
    ros::param::param("/cp_orp/cell_same_dist", cell_same_dist, 1.5);
    ros::param::param("/cp_orp/cell_w_yaw_time", cell_w_yaw_time, 0.3);
    ros::param::param("/cp_orp/cell_w_switch", cell_w_switch, 0.8);

    static vector<Vector3d> last_stable_grid_tour;
    static vector<pair<int, int>> last_stable_grid_pairs;

    auto angleDiffLocal = [](double a, double b) -> double {
      return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b)));
    };

    auto sameCellPos = [&](const Vector3d& a, const Vector3d& b) -> bool {
      Vector3d d = a - b;
      d.z() = 0.0;
      return d.norm() <= cell_same_dist;
    };

    auto cellStillUseful = [&](const Vector3d& cell_pos, const pair<int, int>& cell_pair) -> bool {
      int cid = cell_pair.first;
      if (cid < 0) cid = hierarchical_grid_->getLayerCellId(0, cell_pos);
      if (cid < 0) return false;

      vector<int> ids;
      vector<Position> vps;
      hierarchical_grid_->getLayerCellFrontiers(0, cid, ids, vps);
      return !ids.empty();
    };

    auto cellEffectiveCost = [&](const Vector3d& target_cell, bool is_last_committed) -> double {
      Vector3d d = target_cell - pos;
      d.z() = 0.0;
      if (d.norm() < 1e-3) return 0.0;

      double target_yaw = std::atan2(d.y(), d.x());
      double yaw_time = angleDiffLocal(target_yaw, yaw[0]) / std::max(1e-3, PathCostEvaluator::yd_);

      vector<Vector3d> path;
      double path_cost = PathCostEvaluator::computeCost(pos, target_cell, yaw[0], target_yaw, vel, yaw[1], path);
      if (!std::isfinite(path_cost) || path_cost > 499.0) {
        path_cost = d.norm() + 1000.0;
      }

      double switch_penalty = is_last_committed ? 0.0 : 1.0;
      return path_cost + cell_w_yaw_time * yaw_time + cell_w_switch * switch_penalty;
    };

    auto alreadyInTour = [&](const Vector3d& c, const vector<Vector3d>& tour) -> bool {
      for (const auto& p : tour) {
        if (sameCellPos(c, p)) return true;
      }
      return false;
    };

    if (enable_cell_tour_hysteresis && !last_stable_grid_tour.empty()) {
      vector<Vector3d> new_tour = ed_->grid_tour2_;
      vector<pair<int, int>> new_pairs = ed_->grid_tour2_cell_centers_id_;
      vector<Vector3d> stable_tour;
      vector<pair<int, int>> stable_pairs;

      stable_tour.push_back(pos);
      stable_pairs.push_back(make_pair(-1, -1));

      double new_first_cost = cellEffectiveCost(new_tour[1], false);
      int max_prefix = std::min<int>(cell_stable_prefix_len, int(last_stable_grid_tour.size()) - 1);

      for (int i = 1; i <= max_prefix; ++i) {
        Vector3d old_cell = last_stable_grid_tour[i];
        pair<int, int> old_pair = (i < int(last_stable_grid_pairs.size())) ?
                                      last_stable_grid_pairs[i] :
                                      make_pair(hierarchical_grid_->getLayerCellId(0, old_cell), -1);

        if (!cellStillUseful(old_cell, old_pair)) continue;
        if (!cp_orp_planner_->isGlobalTargetAllowedByForwardView(pos, yaw[0], old_cell)) continue;

        double old_cost = cellEffectiveCost(old_cell, true);
        if (old_cost <= new_first_cost * cell_keep_ratio + cell_keep_abs) {
          stable_tour.push_back(old_cell);
          stable_pairs.push_back(old_pair);
          ROS_INFO("[ExplorationManager][CPORP-CELL-HYST] keep prefix cell #%d id=%d cost_old=%.3f cost_new_first=%.3f",
                   i, old_pair.first, old_cost, new_first_cost);
        } else {
          break;
        }
      }

      for (int i = 1; i < int(new_tour.size()); ++i) {
        if (alreadyInTour(new_tour[i], stable_tour)) continue;
        stable_tour.push_back(new_tour[i]);
        if (i < int(new_pairs.size())) stable_pairs.push_back(new_pairs[i]);
        else stable_pairs.push_back(make_pair(hierarchical_grid_->getLayerCellId(0, new_tour[i]), -1));
      }

      if (stable_tour.size() >= 2) {
        ed_->grid_tour2_ = stable_tour;
        ed_->grid_tour2_cell_centers_id_ = stable_pairs;
        next_cell_id = stable_pairs[1].first;
        next_center_id = stable_pairs[1].second;
        next_cell_id_grid_tour2 = next_cell_id;
        next_grid_pos = ed_->grid_tour2_[1];

        grid_tour2_cost.clear();
        grid_tour2_cost.resize(ed_->grid_tour2_.size() - 1, 0.0);
        for (int i = 0; i < int(ed_->grid_tour2_.size()) - 1; ++i) {
          Vector3d seg = ed_->grid_tour2_[i + 1] - ed_->grid_tour2_[i];
          seg.z() = 0.0;
          double yaw_a = yaw[0];
          double yaw_b = (seg.norm() > 1e-3) ? std::atan2(seg.y(), seg.x()) : yaw_a;
          vector<Vector3d> path;
          double c = PathCostEvaluator::computeCost(ed_->grid_tour2_[i], ed_->grid_tour2_[i + 1],
                                                    yaw_a, yaw_b,
                                                    (i == 0 ? vel : Vector3d::Zero()),
                                                    (i == 0 ? yaw[1] : 0.0), path);
          if (!std::isfinite(c) || c > 499.0) c = (ed_->grid_tour2_[i + 1] - ed_->grid_tour2_[i]).norm();
          grid_tour2_cost[i] = c;
        }

        ROS_INFO("[ExplorationManager][CPORP-CELL-HYST] stable grid_tour2 size=%zu next_cell=%d",
                 ed_->grid_tour2_.size(), next_cell_id);
      }
    }

    last_stable_grid_tour = ed_->grid_tour2_;
    last_stable_grid_pairs = ed_->grid_tour2_cell_centers_id_;
  }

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




  // CP-ORP pre-SOP augmentation.
  // LOCAL_PATCH/RESUME_GLOBAL 期间不做全局 residual 插入，避免局部补丁打乱主路径。
  if (use_cp_orp_ && cp_orp_planner_ && !cp_orp_planner_->isLocalPatchActive()) {
    cp_orp_planner_->augmentFrontiersBeforeSOP(
        pos,
        yaw[0],
        vel,
        yaw[1],
        ed_->grid_tour2_,
        ed_->points_,
        ed_->yaws_,
        ed_->averages_,
        ed_->frontiers_,
        frontier_ids_no_tsp,
        frontiers_vps);

    // 全局候选进入 SOP 前硬过滤：
    // 1) cur_pos -> viewpoint 有 occupied/unknown 阻隔，舍弃；
    // 2) viewpoint 在当前 yaw 后方，舍弃；
    // 3) viewpoint 超过前向 FOV，舍弃。
    // 注意：这里只过滤全局候选，不过滤 LOCAL_PATCH 目标。
    vector<int> kept_ids;
    vector<Position> kept_vps;
    kept_ids.reserve(frontier_ids_no_tsp.size());
    kept_vps.reserve(frontiers_vps.size());

    for (size_t i = 0; i < frontier_ids_no_tsp.size() && i < frontiers_vps.size(); ++i) {
      if (cp_orp_planner_->isGlobalTargetAllowedByForwardView(pos, yaw[0], frontiers_vps[i])) {
        kept_ids.push_back(frontier_ids_no_tsp[i]);
        kept_vps.push_back(frontiers_vps[i]);
      } else {
        ROS_INFO("[ExplorationManager][CPORP-GLOBAL-FILTER] remove fid=%d before SOP",
                 frontier_ids_no_tsp[i]);
      }
    }

    ROS_INFO("[ExplorationManager][CPORP-GLOBAL-FILTER] candidates before=%zu after=%zu",
             frontier_ids_no_tsp.size(), kept_ids.size());

    frontier_ids_no_tsp.swap(kept_ids);
    frontiers_vps.swap(kept_vps);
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
    Eigen::MatrixXi cost_matrix_sop = Eigen::MatrixXi::Zero(ed_->grid_tour2_.size() + frontier_ids.size(),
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
    cost_matrix_sop.block(ed_->grid_tour2_.size(), 
                          ed_->grid_tour2_.size(), 
                          frontier_ids.size(),
                          frontier_ids.size()) = (cost_matrix_tmp1 * scale_factor).cast<int>();
    cost_matrix_sop.block(ed_->grid_tour2_.size(), 
                          0, 
                          frontier_ids.size(),
                          ed_->grid_tour2_.size()) = (cost_matrix_tmp2 * scale_factor).cast<int>();
    cost_matrix_sop.block(0, 
                          ed_->grid_tour2_.size(), 
                          ed_->grid_tour2_.size(),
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
    Eigen::MatrixXi cost_matrix_sop_remove_next = Eigen::MatrixXi::Zero(ed_->grid_tour2_.size() + frontier_ids.size() - 1,
                                                                        ed_->grid_tour2_.size() + frontier_ids.size() - 1);
    cost_matrix_sop_remove_next.block(0, 0, 1, 1) = cost_matrix_sop.block(0, 0, 1, 1);
    cost_matrix_sop_remove_next.block(0, 1, 1, cost_matrix_sop_remove_next.rows() - 1) = cost_matrix_sop.block(0, 2, 1, cost_matrix_sop_remove_next.rows() - 1);
    cost_matrix_sop_remove_next.block(1, 0, cost_matrix_sop_remove_next.rows() - 1, 1) = cost_matrix_sop.block(2, 0, cost_matrix_sop_remove_next.rows() - 1, 1);
    cost_matrix_sop_remove_next.block(1, 1, cost_matrix_sop_remove_next.rows() - 1,cost_matrix_sop_remove_next.rows() - 1) =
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

  // ------------------------------------------------------------
  // CP-ORP 全局目标约束工具：
  // 1) 只在“当前局部候选范围”里选约束内 PathCost 最低的点，不再全图乱选；
  // 2) refineLocalTourHGrid() 前会先过滤候选 viewpoint，使 refine 输入本身满足约束；
  // 3) LOCAL_PATCH 不使用这个硬约束。
  // ------------------------------------------------------------
  vector<Vector3d> cp_orp_current_global_candidates;
  vector<double> cp_orp_current_global_candidate_yaws;
  vector<int> cp_orp_current_global_candidate_ids;

  auto clearCurrentGlobalCandidates = [&]() {
    cp_orp_current_global_candidates.clear();
    cp_orp_current_global_candidate_yaws.clear();
    cp_orp_current_global_candidate_ids.clear();
  };

  auto addCurrentGlobalCandidate = [&](const Vector3d& cand_pos, double cand_yaw, int fid) {
    cp_orp_current_global_candidates.push_back(cand_pos);
    cp_orp_current_global_candidate_yaws.push_back(cand_yaw);
    cp_orp_current_global_candidate_ids.push_back(fid);
  };

  auto globalTargetAllowed = [&](const Vector3d& target) -> bool {
    if (!use_cp_orp_ || !cp_orp_planner_ || cp_orp_planner_->isLocalPatchActive()) {
      return true;
    }
    return cp_orp_planner_->isGlobalTargetAllowedByForwardView(pos, yaw[0], target);
  };

  auto computeGlobalEffectiveCost = [&](const Vector3d& cand_pos,
                                      double cand_yaw,
                                      int cand_id,
                                      int last_id_for_switch) -> double {
    vector<Vector3d> path;
    double path_cost = PathCostEvaluator::computeCost(pos, cand_pos, yaw[0], cand_yaw, vel, yaw[1], path);
    if (!std::isfinite(path_cost) || path_cost > 499.0) return std::numeric_limits<double>::max();

    double global_w_yaw_time = 0.5;
    double global_w_switch = 0.3;
    ros::param::param("/cp_orp/global_w_yaw_time", global_w_yaw_time, 0.5);
    ros::param::param("/cp_orp/global_w_switch", global_w_switch, 0.3);

    double yaw_delta = std::atan2(std::sin(cand_yaw - yaw[0]), std::cos(cand_yaw - yaw[0]));
    double yaw_time = std::fabs(yaw_delta) / std::max(1e-3, PathCostEvaluator::yd_);
    double switch_penalty = (last_id_for_switch >= 0 && cand_id != last_id_for_switch) ? 1.0 : 0.0;

    return path_cost + global_w_yaw_time * yaw_time + global_w_switch * switch_penalty;
  };

  auto selectConstrainedLowestCostTarget = [&](const vector<Vector3d>& cand_points,
                                               const vector<double>& cand_yaws,
                                               const vector<int>& cand_ids,
                                               Vector3d& out_pos,
                                               double& out_yaw,
                                               int& out_frontier_id,
                                               const std::string& reason) -> bool {
    if (cand_points.empty() || cand_points.size() != cand_yaws.size()) {
      return false;
    }

    double best_cost = std::numeric_limits<double>::max();
    int best_idx = -1;

    for (int i = 0; i < int(cand_points.size()); ++i) {
      if (!globalTargetAllowed(cand_points[i])) continue;

      int cand_id = (i < int(cand_ids.size())) ? cand_ids[i] : -1;
      double cost = computeGlobalEffectiveCost(cand_points[i], cand_yaws[i], cand_id, -1);
      if (!std::isfinite(cost) || cost == std::numeric_limits<double>::max()) continue;

      if (cost < best_cost) {
        best_cost = cost;
        best_idx = i;
      }
    }

    if (best_idx < 0) return false;

    out_pos = cand_points[best_idx];
    out_yaw = cand_yaws[best_idx];
    out_frontier_id = (best_idx < int(cand_ids.size())) ? cand_ids[best_idx] : -1;

    ROS_INFO("[ExplorationManager][CPORP-GLOBAL-FALLBACK] %s choose constrained local min-cost fid=%d cost=%.3f pos=(%.2f, %.2f, %.2f)",
             reason.c_str(), out_frontier_id, best_cost,
             out_pos.x(), out_pos.y(), out_pos.z());
    return true;
  };

  auto filterSingleViewpointSetByGlobalConstraint = [&](vector<Vector3d>& pts,
                                                        vector<double>& yaws_vec,
                                                        int fid) -> bool {
    if (!use_cp_orp_ || !cp_orp_planner_ || cp_orp_planner_->isLocalPatchActive()) {
      return !pts.empty();
    }

    vector<Vector3d> kept_pts;
    vector<double> kept_yaws;
    kept_pts.reserve(pts.size());
    kept_yaws.reserve(yaws_vec.size());

    for (int i = 0; i < int(pts.size()) && i < int(yaws_vec.size()); ++i) {
      addCurrentGlobalCandidate(pts[i], yaws_vec[i], fid);
      if (!globalTargetAllowed(pts[i])) {
        ROS_INFO("[ExplorationManager][CPORP-REFINE-FILTER] remove fid=%d viewpoint=(%.2f, %.2f, %.2f) before refine",
                 fid, pts[i].x(), pts[i].y(), pts[i].z());
        continue;
      }
      kept_pts.push_back(pts[i]);
      kept_yaws.push_back(yaws_vec[i]);
    }

    pts.swap(kept_pts);
    yaws_vec.swap(kept_yaws);
    return !pts.empty();
  };

  auto filterMultiViewpointSetsByGlobalConstraint = [&](vector<int>& refined_ids,
                                                        vector<Vector3d>& unrefined_points,
                                                        vector<vector<Vector3d>>& n_points,
                                                        vector<vector<double>>& n_yaws) -> bool {
    if (!use_cp_orp_ || !cp_orp_planner_ || cp_orp_planner_->isLocalPatchActive()) {
      return !n_points.empty();
    }

    vector<int> kept_ids;
    vector<Vector3d> kept_unrefined;
    vector<vector<Vector3d>> kept_points;
    vector<vector<double>> kept_yaws;

    for (int k = 0; k < int(n_points.size()) && k < int(n_yaws.size()); ++k) {
      int fid = (k < int(refined_ids.size())) ? refined_ids[k] : -1;
      vector<Vector3d> pts = n_points[k];
      vector<double> ys = n_yaws[k];

      filterSingleViewpointSetByGlobalConstraint(pts, ys, fid);
      if (pts.empty()) {
        ROS_WARN("[ExplorationManager][CPORP-REFINE-FILTER] all viewpoints of fid=%d rejected before refine", fid);
        continue;
      }

      kept_ids.push_back(fid);
      if (k < int(unrefined_points.size())) kept_unrefined.push_back(unrefined_points[k]);
      else kept_unrefined.push_back(pts.front());
      kept_points.push_back(pts);
      kept_yaws.push_back(ys);
    }

    refined_ids.swap(kept_ids);
    unrefined_points.swap(kept_unrefined);
    n_points.swap(kept_points);
    n_yaws.swap(kept_yaws);
    return !n_points.empty();
  };

  auto addNextGridRangeCandidates = [&](int cell_a, int cell_b, const Vector3d& grid_center) {
    clearCurrentGlobalCandidates();

    for (int i = 0; i < int(ed_->points_.size()) && i < int(ed_->yaws_.size()); ++i) {
      bool in_range = false;
      if (i < int(ed_->averages_.size())) {
        int avg_cell = hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]);
        if (avg_cell == cell_a || avg_cell == cell_b) in_range = true;
      }
      int vp_cell = hierarchical_grid_->getLayerCellId(0, ed_->points_[i]);
      if (vp_cell == cell_a || vp_cell == cell_b) in_range = true;

      // 如果没有明确落在 cell 内，也允许 grid_center 附近一小圈候选，避免 current range 为空。
      double radius = ep_->refined_radius_ > 0.0 ? ep_->refined_radius_ : 5.0;
      if ((ed_->points_[i] - grid_center).norm() <= radius) in_range = true;

      if (in_range) addCurrentGlobalCandidate(ed_->points_[i], ed_->yaws_[i], i);
    }
  };

  // Plan with different strategies according to the hgrid planning result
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

        cell_frontier_ids.push_back(i);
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

          cell_frontier_ids.push_back(i);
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
      clearCurrentGlobalCandidates();
      for (int i = 0; i < int(cell_frontier_viewpoints.size()); ++i) {
        int fid = (i < int(cell_frontier_ids.size())) ? cell_frontier_ids[i] : -1;
        addCurrentGlobalCandidate(cell_frontier_viewpoints[i], cell_frontier_yaws[i], fid);
      }

      int chosen_fid = -1;
      if (!selectConstrainedLowestCostTarget(cell_frontier_viewpoints,
                                             cell_frontier_yaws,
                                             cell_frontier_ids,
                                             next_pos,
                                             next_yaw,
                                             chosen_fid,
                                             "no-frontier-cell-range")) {
        ROS_WARN("[ExplorationManager][CPORP-GLOBAL-FALLBACK] no constrained reachable viewpoint in current/next grid cell");
        return FAIL;
      }

      frontier_ids.clear();
      if (chosen_fid >= 0) frontier_ids.push_back(chosen_fid);
    } else {
      // No frontier in next grid. Do not search the whole map.
      // Only search a bounded range around current CP next cell / current SOP cell.
      ROS_WARN("[ExplorationManager] No frontier average in next grid cell either; search constrained local range only");

      Eigen::Vector3d grid_center = ed_->grid_tour2_[1];
      addNextGridRangeCandidates(next_cell_id_grid_tour2, next_cell_id, grid_center);

      int chosen_fid = -1;
      if (!selectConstrainedLowestCostTarget(cp_orp_current_global_candidates,
                                             cp_orp_current_global_candidate_yaws,
                                             cp_orp_current_global_candidate_ids,
                                             next_pos,
                                             next_yaw,
                                             chosen_fid,
                                             "no-frontier-near-grid-range")) {
        ROS_WARN("[ExplorationManager][CPORP-GLOBAL-FALLBACK] no constrained reachable viewpoint in bounded next-grid range");
        return FAIL;
      }

      frontier_ids.clear();
      if (chosen_fid >= 0) frontier_ids.push_back(chosen_fid);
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

    // refineLocalTourHGrid() / min-cost viewpoint 之前先过滤 viewpoint，
    // 保证单 frontier 情况下的输入候选本身满足全局硬约束。
    bool cp_orp_single_direct_selected = false;
    clearCurrentGlobalCandidates();
    if (!ed_->n_points_.empty() && !ed_->n_yaws_.empty()) {
      filterSingleViewpointSetByGlobalConstraint(ed_->n_points_[0], ed_->n_yaws_[0], frontier_ids[0]);
    }
    if (use_cp_orp_ && cp_orp_planner_ && !cp_orp_planner_->isLocalPatchActive() &&
        (ed_->n_points_.empty() || ed_->n_points_[0].empty())) {
      int chosen_fid = -1;
      if (!selectConstrainedLowestCostTarget(cp_orp_current_global_candidates,
                                             cp_orp_current_global_candidate_yaws,
                                             cp_orp_current_global_candidate_ids,
                                             next_pos,
                                             next_yaw,
                                             chosen_fid,
                                             "single-frontier-filter-empty")) {
        ROS_WARN("[ExplorationManager][CPORP-REFINE-FILTER] single frontier has no constrained reachable viewpoint");
        return FAIL;
      }
      frontier_ids.clear();
      if (chosen_fid >= 0) frontier_ids.push_back(chosen_fid);
      ed_->refined_points_ = {next_pos};
      ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};
      cp_orp_single_direct_selected = true;
    }

    // if (ed_->grid_ids_.size() <= 1) {
    if (!cp_orp_single_direct_selected && ed_->grid_tour2_.size() <= 2) { // Only current position and next cell center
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
      if (min_cost_id < 0) {
        ROS_WARN("[ExplorationManager][CPORP-REFINE-FILTER] no valid min-cost viewpoint after single-frontier filtering");
        return FAIL;
      }
      next_pos = ed_->n_points_[0][min_cost_id];
      next_yaw = ed_->n_yaws_[0][min_cost_id];

    } else if (!cp_orp_single_direct_selected) {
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
        int chosen_fid = -1;
        if (!selectConstrainedLowestCostTarget(cp_orp_current_global_candidates,
                                               cp_orp_current_global_candidate_yaws,
                                               cp_orp_current_global_candidate_ids,
                                               next_pos,
                                               next_yaw,
                                               chosen_fid,
                                               "single-refine-empty")) {
          ROS_WARN("[ExplorationManager][CPORP-REFINE-FILTER] single refine returned empty and no constrained fallback in current range");
          return FAIL;
        }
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

    // refineLocalTourHGrid() 前过滤每个 frontier 的 viewpoint，
    // 保证 refine 输入已经满足全局硬约束。
    bool cp_orp_multi_direct_selected = false;
    vector<double> refined_yaws;
    clearCurrentGlobalCandidates();
    if (!filterMultiViewpointSetsByGlobalConstraint(ed_->refined_ids_,
                                                    ed_->unrefined_points_,
                                                    ed_->n_points_,
                                                    ed_->n_yaws_)) {
      int chosen_fid = -1;
      if (!selectConstrainedLowestCostTarget(cp_orp_current_global_candidates,
                                             cp_orp_current_global_candidate_yaws,
                                             cp_orp_current_global_candidate_ids,
                                             next_pos,
                                             next_yaw,
                                             chosen_fid,
                                             "multi-refine-filter-empty")) {
        ROS_WARN("[ExplorationManager][CPORP-REFINE-FILTER] all multi-frontier viewpoints rejected in current range");
        return FAIL;
      }

      frontier_ids.clear();
      if (chosen_fid >= 0) frontier_ids.push_back(chosen_fid);
      ed_->refined_points_ = {next_pos};
      refined_yaws = {next_yaw};
      ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};
      cp_orp_multi_direct_selected = true;
    }

    // cout << "refineLocalTourHGrid" << endl;
    if (!cp_orp_multi_direct_selected) {
      refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
                           ed_->refined_points_, refined_yaws);
      if (ed_->refined_points_.empty()) {
        int chosen_fid = -1;
        if (!selectConstrainedLowestCostTarget(cp_orp_current_global_candidates,
                                               cp_orp_current_global_candidate_yaws,
                                               cp_orp_current_global_candidate_ids,
                                               next_pos,
                                               next_yaw,
                                               chosen_fid,
                                               "multi-refine-empty")) {
          ROS_WARN("[ExplorationManager][CPORP-REFINE-FILTER] multi refine returned empty and no constrained fallback in current range");
          return FAIL;
        }
        frontier_ids.clear();
        if (chosen_fid >= 0) frontier_ids.push_back(chosen_fid);
        ed_->refined_points_ = {next_pos};
        refined_yaws = {next_yaw};
      } else {
        next_pos = ed_->refined_points_[0];
        next_yaw = refined_yaws[0];
      }
    }

    if (!cp_orp_multi_direct_selected && ed_->refined_points_.size() > 1 && refined_yaws.size() > 1) {
      next_next_pos = ed_->refined_points_[1];
      next_next_yaw = refined_yaws[1];
      enable_next_next_pos = true;
    } else {
      enable_next_next_pos = false;
    }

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




  // ------------------------------------------------------------
  // CP-ORP 最终目标接管逻辑
  // 1) 先保证 FALCON global next_pos 满足全局硬约束；
  //    如果不满足，不全图找点，而是在本轮 current local candidate range 内
  //    选“约束内 + PathCost 最低”的点。
  // 2) 再尝试 LOCAL_PATCH 接管；LOCAL_PATCH 不受全局硬约束。
  // 3) 状态更新使用 global_next_pos，避免局部 patch 污染全局主路径。
  // ------------------------------------------------------------
  Vector3d cp_orp_global_next_pos = next_pos;
  double cp_orp_global_next_yaw = next_yaw;
  int cp_orp_global_frontier_id = frontier_ids.empty() ? -1 : frontier_ids.front();

  if (use_cp_orp_ && cp_orp_planner_ && !cp_orp_planner_->isLocalPatchActive()) {
    if (!cp_orp_planner_->isGlobalTargetAllowedByForwardView(pos, yaw[0], cp_orp_global_next_pos)) {
      ROS_WARN("[ExplorationManager][CPORP-GLOBAL-GUARD] original global next_pos is invalid; "
               "select constrained min-cost fallback instead");

      if (!selectConstrainedLowestCostTarget(cp_orp_current_global_candidates,
                                             cp_orp_current_global_candidate_yaws,
                                             cp_orp_current_global_candidate_ids,
                                             cp_orp_global_next_pos,
                                             cp_orp_global_next_yaw,
                                             cp_orp_global_frontier_id,
                                             "final-guard-local-range")) {
        ROS_WARN("[ExplorationManager][CPORP-GLOBAL-GUARD] no constrained reachable target in current local range");
        return FAIL;
      }

      next_pos = cp_orp_global_next_pos;
      next_yaw = cp_orp_global_next_yaw;
      frontier_ids.clear();
      if (cp_orp_global_frontier_id >= 0) {
        frontier_ids.push_back(cp_orp_global_frontier_id);
      }
    }
  }

  // ------------------------------------------------------------
  // CP-ORP 全局目标滞回：上一轮 global target 仍合法且代价没有明显变差时，继续保持。
  // 目的：减少 next_pos/frontier 级别的小幅来回切换；不是锁死，只有新目标明显更好才切换。
  // ------------------------------------------------------------
  if (use_cp_orp_ && cp_orp_planner_ && !cp_orp_planner_->isLocalPatchActive()) {
    bool enable_global_target_hysteresis = true;
    double global_target_keep_ratio = 1.15;
    double global_target_keep_abs = 0.5;
    ros::param::param("/cp_orp/enable_global_target_hysteresis", enable_global_target_hysteresis, true);
    ros::param::param("/cp_orp/global_target_keep_ratio", global_target_keep_ratio, 1.15);
    ros::param::param("/cp_orp/global_target_keep_abs", global_target_keep_abs, 0.5);

    static bool has_last_global_target = false;
    static Vector3d last_global_target_pos = Vector3d::Zero();
    static double last_global_target_yaw = 0.0;
    static int last_global_target_id = -1;

    if (enable_global_target_hysteresis && has_last_global_target &&
        cp_orp_planner_->isGlobalTargetAllowedByForwardView(pos, yaw[0], last_global_target_pos)) {
      double new_cost = computeGlobalEffectiveCost(cp_orp_global_next_pos,
                                                   cp_orp_global_next_yaw,
                                                   cp_orp_global_frontier_id,
                                                   last_global_target_id);
      double old_cost = computeGlobalEffectiveCost(last_global_target_pos,
                                                   last_global_target_yaw,
                                                   last_global_target_id,
                                                   last_global_target_id);

      if (std::isfinite(old_cost) && std::isfinite(new_cost) &&
          old_cost <= new_cost * global_target_keep_ratio + global_target_keep_abs) {
        ROS_INFO("[ExplorationManager][CPORP-GLOBAL-HYST] keep last global target fid=%d old_cost=%.3f new_cost=%.3f",
                 last_global_target_id, old_cost, new_cost);
        cp_orp_global_next_pos = last_global_target_pos;
        cp_orp_global_next_yaw = last_global_target_yaw;
        cp_orp_global_frontier_id = last_global_target_id;
        next_pos = cp_orp_global_next_pos;
        next_yaw = cp_orp_global_next_yaw;
        frontier_ids.clear();
        if (cp_orp_global_frontier_id >= 0) frontier_ids.push_back(cp_orp_global_frontier_id);
      }
    }

    last_global_target_pos = cp_orp_global_next_pos;
    last_global_target_yaw = cp_orp_global_next_yaw;
    last_global_target_id = cp_orp_global_frontier_id;
    has_last_global_target = true;
  }

  bool cp_orp_override_target = false;
  int cp_orp_target_frontier_id = -1;

  if (use_cp_orp_ && cp_orp_planner_) {
    Vector3d patch_pos = next_pos;
    double patch_yaw = next_yaw;
    int patch_frontier_id = -1;

    cp_orp_override_target = cp_orp_planner_->updateLocalPatchAndGetTarget(
        pos,
        yaw[0],
        vel,
        yaw[1],
        cp_orp_global_next_pos,
        cp_orp_global_next_yaw,
        ed_->points_,
        ed_->yaws_,
        ed_->averages_,
        ed_->frontiers_,
        frontier_ids,
        patch_pos,
        patch_yaw,
        patch_frontier_id);

    if (cp_orp_override_target) {
      ROS_INFO("[ExplorationManager][CPORP-PATCH] override target fid=%d: "
               "global=(%.2f, %.2f, %.2f), patch=(%.2f, %.2f, %.2f), yaw=%.2f",
               patch_frontier_id,
               cp_orp_global_next_pos.x(), cp_orp_global_next_pos.y(), cp_orp_global_next_pos.z(),
               patch_pos.x(), patch_pos.y(), patch_pos.z(), patch_yaw);

      next_pos = patch_pos;
      next_yaw = patch_yaw;
      cp_orp_target_frontier_id = patch_frontier_id;
    }
  }

  // 局部/全局都可以做 yaw-only repair，但它只改 yaw，不改 next_pos。
  if (use_cp_orp_ && cp_orp_planner_) {
    double repaired_yaw = next_yaw;
    int repaired_frontier_id = -1;

    bool repaired = cp_orp_planner_->repairYawForNearbyResiduals(
        pos,
        yaw[0],
        next_pos,
        next_yaw,
        ed_->points_,
        ed_->averages_,
        ed_->frontiers_,
        frontier_ids,
        repaired_yaw,
        repaired_frontier_id);

    if (repaired) {
      ROS_INFO("[ExplorationManager][CPORP-YAW-REPAIR] repaired yaw by fid=%d old=%.3f new=%.3f",
               repaired_frontier_id, next_yaw, repaired_yaw);
      next_yaw = repaired_yaw;
    }

    next_yaw = cp_orp_planner_->constrainTargetYawContinuity(next_yaw);
  }

  ed_->next_pos_ = next_pos;
  ed_->next_yaw_ = next_yaw;

  if (use_cp_orp_ && cp_orp_planner_) {
    Vector3d state_goal = cp_orp_override_target ? cp_orp_global_next_pos : next_pos;
    double state_yaw = cp_orp_override_target ? cp_orp_global_next_yaw : next_yaw;
    int selected_frontier_id = cp_orp_override_target ? cp_orp_global_frontier_id :
                               (frontier_ids.empty() ? -1 : frontier_ids.front());

    cp_orp_planner_->updateMomentum(pos, state_goal);
    cp_orp_planner_->updateSelectedTarget(selected_frontier_id, state_goal, state_yaw);
  }

  ROS_INFO("[ExplorationManager] Next pos: %.2lf, %.2lf, %.2lf, yaw: %.2lf", next_pos[0],
           next_pos[1], next_pos[2], next_yaw);
  LOG(INFO) << "[ExplorationManager] Next pos: " << next_pos[0] << ", " << next_pos[1] << ", "
            << next_pos[2] << ", yaw: " << next_yaw;

  // ------------------------------------------------------------
  // Target dynamics diagnostic: 当前状态到目标点的速度下降需求和时间下界。
  // 这不是重新规划轨迹，只是输出诊断量，帮助判断目标点是否导致急刹/急转。
  // ------------------------------------------------------------
  {
    Vector3d d_to_target = next_pos - pos;
    double dist_to_target = d_to_target.norm();
    double cur_speed = vel.norm();
    double max_acc = std::max(1e-3, PathCostEvaluator::am_);
    double max_vel = std::max(1e-3, PathCostEvaluator::vm_);
    double max_yaw_vel = std::max(1e-3, PathCostEvaluator::yd_);

    // 若希望在目标附近把当前速度降到 0，最大减速度下需要的时间和距离。
    double stop_time_lb = cur_speed / max_acc;
    double stop_dist_lb = cur_speed * cur_speed / (2.0 * max_acc);

    // 如果要求在当前距离内停下，需要的平均减速度。
    double required_decel = 0.0;
    if (dist_to_target > 1e-3) {
      required_decel = cur_speed * cur_speed / (2.0 * dist_to_target);
    }

    double travel_time_lb = dist_to_target / max_vel;
    double yaw_delta = std::atan2(std::sin(next_yaw - yaw[0]), std::cos(next_yaw - yaw[0]));
    double yaw_time_lb = std::fabs(yaw_delta) / max_yaw_vel;

    // 梯形/三角速度曲线的粗略时间估计：比 dist / max_vel 更接近真实加减速过程。
    double d_acc = max_vel * max_vel / (2.0 * max_acc);
    double translation_time_est = 0.0;
    if (dist_to_target >= 2.0 * d_acc) {
      translation_time_est = 2.0 * (max_vel / max_acc) +
                             (dist_to_target - 2.0 * d_acc) / max_vel;
    } else {
      translation_time_est = 2.0 * std::sqrt(std::max(0.0, dist_to_target / max_acc));
    }
    double total_time_est = std::max(translation_time_est, yaw_time_lb);

    ROS_INFO("[ExplorationManager][TARGET-DYN] type=%s dist=%.3f cur_speed=%.3f "
             "stop_time_lb=%.3f stop_dist_lb=%.3f required_decel=%.3f max_acc=%.3f "
             "travel_time_lb=%.3f trans_time_est=%.3f yaw_delta=%.3f yaw_time_lb=%.3f total_time_est=%.3f",
             cp_orp_override_target ? "LOCAL_PATCH_OR_RESUME" : "GLOBAL",
             dist_to_target, cur_speed, stop_time_lb, stop_dist_lb, required_decel, max_acc,
             travel_time_lb, translation_time_est, yaw_delta, yaw_time_lb, total_time_est);
  }

  // Local planner
  // Require next_pos, next_yaw from global planner
  // pos, vel, acc, yaw: current states
  if (planTrajToView(pos, vel, acc, yaw, next_pos, next_yaw) == FAIL) {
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

EXPL_RESULT ExplorationManager::planTrajToView(const Vector3d &pos, const Vector3d &vel,
                                                     const Vector3d &acc, const Vector3d &yaw,
                                                     const Vector3d &next_pos,
                                                     const double &next_yaw) {
  // ROS_INFO("[ExplorationManager] planTrajToView next yaw: %.2lf", next_yaw);

  if ((pos - next_pos).norm() < 1e-2 && fabs(yaw[0] - next_yaw) < 1e-2) {
    ROS_ERROR("[ExplorationManager] planTrajToView: next_pos and next_yaw are the same as "
              "current pos and yaw");
    // CHECK(false) << "next_pos and next_yaw are the same as current pos and yaw";
    return FAIL;
  }

  // Plan trajectory (position and yaw) to the next viewpoint
  auto t1 = ros::Time::now();

  // Compute time lower bound of yaw and use in trajectory generation
  double diff = fabs(next_yaw - yaw[0]);
  double time_lb = min(diff, 2 * M_PI - diff) / PathCostEvaluator::yd_;

  Vector3d next_pos_local = next_pos;
  double next_yaw_local = next_yaw;

  // Generate trajectory of x,y,z
  planner_manager_->path_finder_->reset();
  if (planner_manager_->path_finder_->search(pos, next_pos_local) != Astar::REACH_END) {
    ROS_ERROR(
        "[ExplorationManager] planTrajToView: No path to next viewpoint using default A*");

    // It is possible to have a long trajectory
    planner_manager_->path_finder_->reset();
    planner_manager_->path_finder_->setProfile(Astar::PROFILE::MEDIUM);
    if (planner_manager_->path_finder_->search(pos, next_pos_local) != Astar::REACH_END) {
      ROS_ERROR(
          "[ExplorationManager] planTrajToView: No path to next viewpoint using coarse A*");
      planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);
      return FAIL;
    }
    planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);
  }

  ed_->path_next_goal_ = planner_manager_->path_finder_->getPath();
  planner_manager_->path_finder_->shortenPath(ed_->path_next_goal_);

  const double radius_far = 7.0;
  const double radius_close = 0.0;
  const double len = Astar::pathLength(ed_->path_next_goal_);
  if (len > radius_far) {
    double len2 = 0.0;
    vector<Eigen::Vector3d> truncated_path = {ed_->path_next_goal_.front()};
    for (int i = 1; i < ed_->path_next_goal_.size() && len2 < radius_far; ++i) {
      auto cur_pt = ed_->path_next_goal_[i];
      len2 += (cur_pt - truncated_path.back()).norm();
      truncated_path.push_back(cur_pt);
    }
    ed_->next_goal_ = truncated_path.back();
    planner_manager_->planExplorationPositionTraj(truncated_path, vel, acc, time_lb, false);
  } else {
    ed_->next_goal_ = next_pos_local;
    planner_manager_->planExplorationPositionTraj(ed_->path_next_goal_, vel, acc, time_lb, false);
  }

  if (planner_manager_->local_data_.position_traj_.getTimeSum() < time_lb)
    ROS_ERROR("[ExplorationManager] Time lower bound not satified in planTrajToView, "
              "time_lb: %.2lf, traj_time: %.2lf",
              time_lb, planner_manager_->local_data_.position_traj_.getTimeSum());

  double traj_plan_time = (ros::Time::now() - t1).toSec();

  t1 = ros::Time::now();

  // round yaw and next_yaw to [-pi, pi]
  auto wrapYaw = [](double yaw) {
    while (yaw >= M_PI)
      yaw -= 2 * M_PI;
    while (yaw < -M_PI)
      yaw += 2 * M_PI;
    return yaw;
  };

  auto yawDiff = [](const double &yaw1, const double &yaw2) {
    double diff = fabs(yaw1 - yaw2);
    diff = std::min(diff, 2 * M_PI - diff);
    return diff;
  };

  double start_yaw = wrapYaw(yaw[0]);
  double goal_yaw = wrapYaw(next_yaw_local);

  std::vector<Eigen::Vector3d> yaw_waypts;
  std::vector<int> yaw_waypts_idx;
  const int seg_num = 12; // same as yaw bspline opt
  double dt_yaw = planner_manager_->local_data_.duration_ / seg_num;

  if (false) {
    const int seg_skip_num = 3;    // min = 1
    const int yaw_samples_num = 8; // yaw samples number for one waypt
    std::vector<Position> waypts;
    for (int i = seg_skip_num; i < seg_num; i += seg_skip_num) {
      double tc = dt_yaw * i;
      Position waypt = planner_manager_->local_data_.position_traj_.evaluateDeBoorT(tc);
      waypts.push_back(waypt);
    }

    // sample yaw on waypts
    std::vector<std::vector<double>> yaw_waypts_samples;
    std::vector<std::vector<double>> yaw_waypts_samples_gain; // number of visible unknown voxels
    yaw_waypts_samples.resize(waypts.size());
    yaw_waypts_samples_gain.resize(waypts.size());
    const vector<Position> &voxels_cam = frontier_finder_->percep_utils_->cam_fov_voxels_;
    for (size_t i = 0; i < waypts.size(); ++i) {
      const Position &waypt = waypts[i];
      for (int j = 0; j < yaw_samples_num; ++j) {
        yaw_waypts_samples[i].push_back(-M_PI + j * 2 * M_PI / yaw_samples_num);
      }
      yaw_waypts_samples_gain[i].resize(yaw_waypts_samples[i].size(), 0.0);

      // Calculate gain for each yaw sample at waypt
      for (size_t j = 0; j < yaw_waypts_samples[i].size(); ++j) {
        double yaw_waypt_sample = yaw_waypts_samples[i][j];
        Eigen::Matrix3d R_wb;
        R_wb << cos(yaw_waypt_sample), -sin(yaw_waypt_sample), 0.0, sin(yaw_waypt_sample),
            cos(yaw_waypt_sample), 0.0, 0.0, 0.0, 1.0;

        // vector<VoxelAddress> voxels_world_unknown;
        double voxel_weight = 0.0;
        for (const Position &p : voxels_cam) {
          Position p_w = R_wb * p + waypt;
          if (!map_server_->getTSDF()->isInMap(p_w)) {
            p_w = map_server_->getTSDF()->closestPointInMap(p_w, waypt);
          }

          frontier_finder_->raycaster_->input(waypt, p_w);
          VoxelIndex idx;
          bool blocked = false;
          while (frontier_finder_->raycaster_->nextId(idx)) {
            if (map_server_->getOccupancyGrid()->isInBox(idx) == false) {
              break;
            }
            if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
                voxel_mapping::OccupancyType::OCCUPIED) {
              blocked = true;
              break;
            }

            if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
                voxel_mapping::OccupancyType::UNKNOWN) {
              // voxels_world_unknown.push_back(map_server_->getTSDF()->indexToAddress(idx));
              Position voxel_pos = map_server_->getTSDF()->indexToPosition(idx);
              voxel_weight += (1.0 / (1.0 + (voxel_pos - p_w).norm()));
            }
          }
          if (blocked)
            continue;
        }
        yaw_waypts_samples_gain[i][j] = voxel_weight;
      }
    }

    // print yaw_waypts_samples_gain
    // std::cout << "yaw_waypts_samples_gain: " << std::endl;
    // for (size_t i = 0; i < yaw_waypts_samples_gain.size(); ++i) {
    //   for (size_t j = 0; j < yaw_waypts_samples_gain[i].size(); ++j) {
    //     std::cout << yaw_waypts_samples_gain[i][j] << " ";
    //   }
    //   std::cout << std::endl;
    // }

    int dim = yaw_waypts_samples.size() * yaw_waypts_samples[0].size() + 2;
    vector<vector<double>> cost_matrix_yaw_waypts(dim, vector<double>(dim, 1000.0));

    double max_yaw_change_seg = dt_yaw * PathCostEvaluator::yd_ * seg_skip_num;
    // double max_yaw_change_seg = 2 * M_PI;
    // std::cout << "max_yaw_change_seg: " << max_yaw_change_seg << std::endl;
    for (size_t i = 0; i < yaw_waypts_samples.size(); ++i) {
      // i-th waypt samples
      const std::vector<double> &yaw_waypt_samples = yaw_waypts_samples[i];

      if (i == 0) {
        for (size_t j = 0; j < yaw_waypt_samples.size(); ++j) {
          const double &yaw_waypt_sample = yaw_waypt_samples[j];
          if (yawDiff(start_yaw, yaw_waypt_sample) < max_yaw_change_seg) {
            cost_matrix_yaw_waypts[0][j + 1] = -yaw_waypts_samples_gain[i][j];
          }
        }
      }

      if (i == yaw_waypts_samples.size() - 1) {
        for (size_t j = 0; j < yaw_waypt_samples.size(); ++j) {
          const double &yaw_waypt_sample = yaw_waypt_samples[j];
          if (yawDiff(yaw_waypt_sample, goal_yaw) < max_yaw_change_seg) {
            cost_matrix_yaw_waypts[dim - 1 - yaw_waypt_samples.size() + j][dim - 1] =
                -yaw_waypts_samples_gain[i][j];
          }
        }

        break;
      }

      const std::vector<double> &yaw_waypt_samples_next = yaw_waypts_samples[i + 1];
      for (size_t j = 0; j < yaw_waypt_samples.size(); ++j) {
        const double &yaw_waypt_sample = yaw_waypt_samples[j];
        for (size_t k = 0; k < yaw_waypt_samples_next.size(); ++k) {
          const double &yaw_waypt_sample_next = yaw_waypt_samples_next[k];
          if (yawDiff(yaw_waypt_sample, yaw_waypt_sample_next) < max_yaw_change_seg) {
            cost_matrix_yaw_waypts[i * yaw_waypt_samples.size() + j + 1]
                                  [(i + 1) * yaw_waypt_samples_next.size() + k + 1] =
                                      -yaw_waypts_samples_gain[i + 1][k];
          }
        }
      }
    }

    // std::cout << "cost_matrix_yaw_waypts: " << std::endl;
    // for (size_t i = 0; i < cost_matrix_yaw_waypts.size(); ++i) {
    //   for (size_t j = 0; j < cost_matrix_yaw_waypts[i].size(); ++j) {
    //     std::cout << cost_matrix_yaw_waypts[i][j] << " ";
    //   }
    //   std::cout << std::endl;
    // }

    vector<int> yaw_waypts_path_idx = dijkstra(cost_matrix_yaw_waypts, 0, dim - 1);
    // std::cout << "yaw_waypts_path_idx: " << std::endl;
    // for (size_t i = 0; i < yaw_waypts_path_idx.size(); ++i) {
    //   std::cout << yaw_waypts_path_idx[i] << " ";
    // }
    // std::cout << std::endl;

    if (yaw_waypts_path_idx.size() > 1) {
      for (const int &idx : yaw_waypts_path_idx) {
        if (idx == 0 || idx == dim - 1)
          continue;

        int i = (idx - 1) / yaw_samples_num;
        int j = (idx - 1) % yaw_samples_num;
        double yaw_waypt_sample = yaw_waypts_samples[i][j];
        yaw_waypts.push_back(Eigen::Vector3d(yaw_waypt_sample, 0, 0));
        yaw_waypts_idx.push_back((i + 1) * seg_skip_num);
      }
    }

    // std::cout << "start yaw_waypts end: " << std::endl;
    // std::cout << start_yaw << " ";
    // for (size_t i = 0; i < yaw_waypts.size(); ++i) {
    //   std::cout << yaw_waypts[i].x() << " ";
    // }
    // std::cout << goal_yaw << std::endl;
    // std::cout << std::endl;

    // std::cout << "yaw_waypts_idx: " << std::endl;
    // for (size_t i = 0; i < yaw_waypts_idx.size(); ++i) {
    //   std::cout << yaw_waypts_idx[i] << " ";
    // }
    // std::cout << std::endl;

    // modify yaw waypoints and goal yaw to be smooth
    for (size_t i = 0; i < yaw_waypts.size(); ++i) {
      double current_yaw = wrapYaw(yaw_waypts[i].x());
      double &current_yaw_ref = yaw_waypts[i].x();
      double previous_yaw;
      double previous_yaw_ori;
      if (i == 0) {
        previous_yaw = wrapYaw(start_yaw);
        previous_yaw_ori = start_yaw;
      } else {
        previous_yaw = wrapYaw(yaw_waypts[i - 1].x());
        previous_yaw_ori = yaw_waypts[i - 1].x();
      }

      double diff = current_yaw - previous_yaw;

      if (fabs(diff) <= M_PI) {
        current_yaw_ref = previous_yaw_ori + diff;
      } else if (diff > M_PI) {
        current_yaw_ref = previous_yaw_ori + diff - 2 * M_PI;
      } else {
        current_yaw_ref = previous_yaw_ori + diff + 2 * M_PI;
      }

      if (i == yaw_waypts.size() - 1) {
        double diff = wrapYaw(goal_yaw) - current_yaw;
        if (fabs(diff) <= M_PI) {
          goal_yaw = current_yaw_ref + diff;
        } else if (diff > M_PI) {
          goal_yaw = current_yaw_ref + diff - 2 * M_PI;
        } else {
          goal_yaw = current_yaw_ref + diff + 2 * M_PI;
        }
      }
    }

    if (yaw_waypts.empty()) {
      double diff = wrapYaw(goal_yaw) - wrapYaw(start_yaw);
      if (fabs(diff) <= M_PI) {
        goal_yaw = start_yaw + diff;
      } else if (diff > M_PI) {
        goal_yaw = start_yaw + diff - 2 * M_PI;
      } else {
        goal_yaw = start_yaw + diff + 2 * M_PI;
      }
    }

    // std::cout << "start yaw_waypts end modified: " << std::endl;
    // std::cout << start_yaw << " ";
    // for (size_t i = 0; i < yaw_waypts.size(); ++i) {
    //   std::cout << yaw_waypts[i].x() << " ";
    // }
    // std::cout << goal_yaw << std::endl;
    // std::cout << std::endl;
  }

  yaw_waypts.clear();
  yaw_waypts_idx.clear();

  if (goal_yaw > start_yaw) {
    if (goal_yaw - start_yaw > M_PI) {
      goal_yaw -= 2 * M_PI;
    }
  } else {
    if (start_yaw - goal_yaw > M_PI) {
      goal_yaw += 2 * M_PI;
    }
  }

  int yaw_dir = (goal_yaw - start_yaw) > 0 ? 1 : -1;
  double yaw_diff = (yaw_dir == 1) ? (goal_yaw - start_yaw) : (start_yaw - goal_yaw);
  bool flag_fast_yaw = (yaw_diff > PathCostEvaluator::yd_ * dt_yaw * seg_num);
  for (int i = 1; i < seg_num; i += 2) {
    double yaw_waypt = 0.0;
    if (flag_fast_yaw)
      yaw_waypt = start_yaw + yaw_diff * i / seg_num * yaw_dir;
    else
      yaw_waypt = start_yaw + PathCostEvaluator::yd_ * dt_yaw * i * yaw_dir;
    if ((goal_yaw - yaw_waypt) * yaw_dir < 0)
      yaw_waypt = goal_yaw;
    yaw_waypts.push_back(Eigen::Vector3d(yaw_waypt, 0, 0));
    yaw_waypts_idx.push_back(i);
  }

  planner_manager_->planExplorationYawWaypointsTraj(start_yaw, yaw[1], goal_yaw, yaw_waypts,
                                                    yaw_waypts_idx);
  visualization_->drawYawWaypointsTraj(planner_manager_->local_data_.position_traj_,
                                       planner_manager_->local_data_.yaw_traj_, dt_yaw, yaw_waypts,
                                       yaw_waypts_idx);

  double yaw_time = (ros::Time::now() - t1).toSec();

  ROS_INFO("[ExplorationManager] Traj plan t: %.4lf, yaw plan t: %.4lf", traj_plan_time,
           yaw_time);

  return SUCCEED;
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
