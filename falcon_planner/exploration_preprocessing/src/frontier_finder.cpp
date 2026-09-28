#include <Eigen/Eigenvalues>

#include <algorithm>   // std::sort / std::min / std::max，用于候选排序和阈值保护。
#include <pcl/filters/voxel_grid.h>

#include <cstdlib>    // std::getenv / std::system，用于日志目录创建。
#include <fstream>    // std::ofstream，用于小区域 viewpoint CSV 日志。
#include <functional> // std::function，用于小区域 group 并查集 find 函数。
#include <iomanip>    // std::setprecision，用于 CSV 数值格式。
#include <limits>     // std::numeric_limits，用于安全初始化。
#include <sstream>    // std::ostringstream，用于日志字符串拼接。
#include <unordered_map> // std::unordered_map，用于小区域 group 的并查集映射。
#include <unordered_set> // FU-RH: 去重 frontier 边界六邻域中的 UNKNOWN voxel address。

#include "exploration_preprocessing/frontier_finder.h"
#include "pathfinding/path_cost_evaluator.h"
#include "perception_utils/perception_utils.h"

namespace fast_planner {
FrontierFinder::FrontierFinder(ros::NodeHandle &nh, const shared_ptr<MapServer> &map_server) {
  this->map_server_ = map_server;
  int voxel_num = map_server_->getVoxelNum();
  frontier_flag_ = vector<bool>(voxel_num, false);

  nh.param("/frontier_finder/cluster_min", cluster_min_, -1);
  // Refresh: refresh_keep_cycles_ 暂时只由 frontier_finder.h 中的代码值控制，避免 ROS 参数默认值 1 覆盖手动设置的 3/5。
  refresh_keep_cycles_ = std::max(1, refresh_keep_cycles_); // Refresh: 防止代码值被误设为 0 或负数导致 refresh 状态立即失效。
  ROS_INFO("[FrontierRefresh] keep_cycles=%d (direct-code setting)", refresh_keep_cycles_); // Refresh: 启动日志明确打印真正生效的 N。
  nh.param("/frontier_finder/cluster_size_xy", cluster_size_xy_, -1.0);
  nh.param("/frontier_finder/cluster_size_z", cluster_size_z_, -1.0);
  nh.param("/frontier_finder/min_candidate_dist", min_candidate_dist_, -1.0);
  nh.param("/frontier_finder/min_candidate_clearance", min_candidate_clearance_, -1.0);
  nh.param("/frontier_finder/min_candidate_occupied_clearance", min_candidate_occupied_clearance_,
           -1.0);
  nh.param("/frontier_finder/candidate_dphi", candidate_dphi_, -1.0);
  nh.param("/frontier_finder/candidate_rmax", candidate_rmax_, -1.0);
  nh.param("/frontier_finder/candidate_rmin", candidate_rmin_, -1.0);
  nh.param("/frontier_finder/candidate_rnum", candidate_rnum_, -1);
  nh.param("/frontier_finder/down_sample", down_sample_, -1);
  nh.param("/frontier_finder/min_visib_num", min_visib_num_, -1);
  nh.param("/frontier_finder/min_view_finish_fraction", min_view_finish_fraction_, -1.0);
  nh.param("/frontier_finder/ground_height", ground_height_, 0.0);
  nh.param("/frontier_finder/ground_offset", ground_offset_, 0.0);
  nh.param("/frontier_finder/viewpoint_z_score_cutoff", viewpoint_z_score_cutoff_, 0.0);
  nh.param("/frontier_finder/cell_height_clearance", cell_height_clearance_, 0.1);

  nh.param("/frontier_finder/enable_region_aware_viewpoint", enable_region_aware_viewpoint_, true);          // true：启用大/小区域差异化 viewpoint 排序。
  nh.param("/frontier_finder/region_viewpoint_enable_csv", region_viewpoint_enable_csv_, true);              // true：输出每帧每个 frontier 的区域类型和代表点日志。
  nh.param("/frontier_finder/small_frontier_point_thresh", small_frontier_point_thresh_, 25);                // 小区域点数阈值，越小越保守。
  nh.param("/frontier_finder/small_frontier_bbox_diag_thresh", small_frontier_bbox_diag_thresh_, 1.5);       // 小区域 bbox 对角线阈值，单位 m。
  nh.param("/frontier_finder/small_view_min_candidate_dist", small_view_min_candidate_dist_, 0.20);          // 小区域允许更近的代表 viewpoint。
  nh.param("/frontier_finder/small_view_min_vis_ratio", small_view_min_vis_ratio_, 0.75);                    // 小区域 visibility 达标比例。
  nh.param("/frontier_finder/small_view_dist_weight", small_view_dist_weight_, 0.35);                        // 小区域距离代价权重。
  nh.param("/frontier_finder/small_view_yaw_weight", small_view_yaw_weight_, 0.35);                          // 小区域观测 yaw 代价权重。
  nh.param("/frontier_finder/small_view_move_weight", small_view_move_weight_, 0.25);                        // 小区域运动方向代价权重。
  nh.param("/frontier_finder/small_view_vis_weight", small_view_vis_weight_, 0.20);                          // 小区域 visibility 不足惩罚权重。
  nh.param("/frontier_finder/small_view_group_weight", small_view_group_weight_, 0.50);                      // 小区域集中覆盖奖励权重。
  nh.param("/frontier_finder/small_group_avg_dist", small_group_avg_dist_, 2.5);                             // 小区域 average 距离 group 阈值。
  nh.param("/frontier_finder/small_group_bbox_dist", small_group_bbox_dist_, 1.0);                           // 小区域 bbox 间隔 group 阈值。
  nh.param("/frontier_finder/small_group_yaw_thresh", small_group_yaw_thresh_, 0.8);                         // 小区域 group FOV/yaw 阈值。
  nh.param("/frontier_finder/small_group_view_range", small_group_view_range_, 4.5);                         // 小区域 group viewpoint 覆盖距离。
  nh.param("/frontier_finder/small_group_max_view_check", small_group_max_view_check_, 8);                   // 每对 frontier 最多检查多少个候选 viewpoint。

  nh.param("/frontier_finder/enable_virtual_attraction_viewpoint", enable_virtual_attraction_viewpoint_, true);          // true：启用 Virtual-Attraction Guided Viewpoint Selection。
  nh.param("/frontier_finder/virtual_apply_large", virtual_apply_large_, true);                                        // true：large frontier 也启用虚拟引力点排序。
  nh.param("/frontier_finder/virtual_apply_small", virtual_apply_small_, true);                                        // true：small frontier 启用虚拟引力点排序。
  nh.param("/frontier_finder/virtual_apply_small_group", virtual_apply_small_group_, true);                            // true：small_group frontier 启用虚拟引力点排序。
  nh.param("/frontier_finder/virtual_attraction_dist", virtual_attraction_dist_, 0.3);                                  // 虚拟引力点在当前 yaw 前方的距离。
  nh.param("/frontier_finder/virtual_visible_keep_ratio_large", virtual_visible_keep_ratio_large_, 0.75);               // large 的可见性保留比例。
  nh.param("/frontier_finder/virtual_visible_keep_ratio_small", virtual_visible_keep_ratio_small_, 0.60);               // small 的可见性保留比例。
  nh.param("/frontier_finder/virtual_visible_keep_ratio_group", virtual_visible_keep_ratio_group_, 0.55);               // small_group 的可见性保留比例。
  nh.param("/frontier_finder/virtual_angle_tie_thresh", virtual_angle_tie_thresh_, 0.174533);                           // 角度 tie 阈值，默认约 10 度。
  nh.param("/frontier_finder/virtual_range_tie_thresh", virtual_range_tie_thresh_, 0.30);                               // 观测半径 tie 阈值，默认 0.30m。
  nh.param("/frontier_finder/virtual_preferred_view_dist", virtual_preferred_view_dist_, -1.0);                         // 推荐观测半径；<=0 自动使用采样半径中值。

  small_frontier_point_thresh_ = std::max(1, small_frontier_point_thresh_);                                  // 保证点数阈值合法。
  small_frontier_bbox_diag_thresh_ = std::max(0.1, small_frontier_bbox_diag_thresh_);                        // 保证 bbox 阈值合法。
  small_view_min_candidate_dist_ = std::max(0.0, small_view_min_candidate_dist_);                            // 小区域最小距离允许为 0。
  small_view_min_vis_ratio_ = std::min(1.0, std::max(0.1, small_view_min_vis_ratio_));                       // visibility 比例限制到 [0.1,1.0]。
  small_group_avg_dist_ = std::max(0.1, small_group_avg_dist_);                                              // 保证 group 距离阈值合法。
  small_group_bbox_dist_ = std::max(0.0, small_group_bbox_dist_);                                            // bbox 间隔阈值允许为 0。
  small_group_yaw_thresh_ = std::min(M_PI, std::max(0.05, small_group_yaw_thresh_));                         // yaw 阈值限制到合理角度。
  small_group_view_range_ = std::max(0.1, small_group_view_range_);                                          // viewpoint 覆盖距离必须为正。
  small_group_max_view_check_ = std::max(1, small_group_max_view_check_);                                    // 至少检查 1 个候选。
  virtual_attraction_dist_ = std::max(0.0, virtual_attraction_dist_);                                        // 虚拟点距离允许为 0；为 0 时退化为当前 yaw 方向参考。
  virtual_visible_keep_ratio_large_ = std::min(1.0, std::max(0.1, virtual_visible_keep_ratio_large_));       // large 可见性比例限制到 [0.1,1.0]。
  virtual_visible_keep_ratio_small_ = std::min(1.0, std::max(0.1, virtual_visible_keep_ratio_small_));       // small 可见性比例限制到 [0.1,1.0]。
  virtual_visible_keep_ratio_group_ = std::min(1.0, std::max(0.1, virtual_visible_keep_ratio_group_));       // small_group 可见性比例限制到 [0.1,1.0]。
  virtual_angle_tie_thresh_ = std::min(M_PI, std::max(0.0, virtual_angle_tie_thresh_));                      // 角度 tie 阈值限制到 [0,pi]。
  virtual_range_tie_thresh_ = std::max(0.0, virtual_range_tie_thresh_);                                      // 距离 tie 阈值不能为负。

  raycaster_.reset(new RayCaster);
  resolution_ = map_server_->getResolution();
  Eigen::Vector3d origin, size;
  map_server_->getRegion(origin, size);
  raycaster_->setParams(resolution_, origin);

  // For low resolution map, decrease the cluster_min_ and min_visib_num_
  if (resolution_ > 0.15) {
    cluster_min_ /= 2;
    min_visib_num_ *= 0.8;
    ROS_INFO("[FrontierFinder] Low resolution map detected, decrease cluster_min to %d, decrease "
             "min_visib_num to %d",
             cluster_min_, min_visib_num_);
  }

  percep_utils_.reset(new PerceptionUtils(nh));

  initRegionAwareViewpointCsv(); // 初始化 viewpoint 区域感知日志；失败不会影响探索主流程。
}

FrontierFinder::~FrontierFinder() {}

void FrontierFinder::searchFrontiers() {
  ros::Time t1 = ros::Time::now();
  ++refresh_update_cycle_; // Refresh: 一次 searchFrontiers() 就定义为一个新的 frontier update cycle。
  tmp_frontiers_.clear();

  // Refresh: 未变化、继续保留在 frontiers_ 中的旧 frontier 在每个 update cycle 消耗一个剩余 refresh 周期。
  for (auto &frontier : frontiers_) {
    if (frontier.refresh_age_ > 0) { // Refresh: 只有仍有剩余周期时才执行递减，避免 age 变成负数。
      --frontier.refresh_age_; // Refresh: N=3 的旧 frontier 按 3->2->1->0 演化。
    }
    frontier.refreshed_this_cycle_ = (frontier.refresh_age_ > 0); // Refresh: 递减后再判定，消除 0 仍保持 true 的 off-by-one。
  }

  // Bounding box of updated region
  Vector3d update_min, update_max;
  map_server_->getTSDF()->getUpdatedBox(update_min, update_max, true);
  update_bbox_min_ = update_min;
  update_bbox_max_ = update_max;
  // ROS_INFO("[FrontierFinder] Updated box: (%.2f, %.2f, %.2f) - (%.2f, %.2f, %.2f)",
  // update_min(0),
  //          update_min(1), update_min(2), update_max(0), update_max(1), update_max(2));

  // Removed changed frontiers flags within update bbox
  auto resetFlag = [&](list<Frontier>::iterator &iter, list<Frontier> &frontiers) {
    Eigen::Vector3i idx;
    for (auto cell : iter->cells_) {
      map_server_->getTSDF()->positionToIndex(cell, idx);
      frontier_flag_[toadr(idx)] = false;
    }
    iter = frontiers.erase(iter);
  };

  // std::cout << "Before remove: " << frontiers_.size() << std::endl;

  removed_ids_.clear();
  int rmv_idx = 0;
  for (auto iter = frontiers_.begin(); iter != frontiers_.end();) {
    if (haveOverlap(iter->box_min_, iter->box_max_, update_min, update_max) &&
        isFrontierChanged(*iter)) {
      resetFlag(iter, frontiers_);
      removed_ids_.push_back(rmv_idx);
    } else {
      ++rmv_idx;
      ++iter;
    }
  }
  // std::cout << "After remove: " << frontiers_.size() << std::endl;
  for (auto iter = dormant_frontiers_.begin(); iter != dormant_frontiers_.end();) {
    if (haveOverlap(iter->box_min_, iter->box_max_, update_min, update_max) &&
        isFrontierChanged(*iter))
      resetFlag(iter, dormant_frontiers_);
    else
      ++iter;
  }
  for (auto iter = tiny_frontiers_.begin(); iter != tiny_frontiers_.end();) {
    if (haveOverlap(iter->box_min_, iter->box_max_, update_min, update_max) &&
        isFrontierChanged(*iter))
      resetFlag(iter, tiny_frontiers_);
    else
      ++iter;
  }

  // Search new frontier within box slightly inflated from updated box
  // Vector3d search_min = update_min - Vector3d(1, 1, 0.5);
  // Vector3d search_max = update_max + Vector3d(1, 1, 0.5);
  Vector3d search_min = update_min;
  Vector3d search_max = update_max;
  Vector3d box_min, box_max;
  map_server_->getBox(box_min, box_max);
  for (int k = 0; k < 3; ++k) {
    search_min[k] = max(search_min[k], box_min[k]);
    search_max[k] = min(search_max[k], box_max[k]);
  }
  Eigen::Vector3i min_id, max_id;
  map_server_->getTSDF()->positionToIndex(search_min, min_id);
  map_server_->getTSDF()->positionToIndex(search_max, max_id);

  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z) {
        // Scanning the updated region to find seeds of frontiers
        Eigen::Vector3i cur(x, y, z);
        if (frontier_flag_[toadr(cur)] == false && knownfree(cur) && isNeighborUnknown(cur)) {
          // Expand from the seed cell to find a complete frontier cluster
          expandFrontier(cur);
        }
      }
  splitLargeFrontiers(tmp_frontiers_);

  // ROS_INFO("[FrontierFinder] Frontier search time: %lf", (ros::Time::now() - t1).toSec());
}

void FrontierFinder::expandFrontier(
    const Eigen::Vector3i &first /* , const int& depth, const int& parent_id */) {
  // std::cout << "depth: " << depth << std::endl;
  auto t1 = ros::Time::now();

  // Data for clustering
  queue<Eigen::Vector3i> cell_queue;
  vector<Eigen::Vector3d> expanded;
  Vector3d pos;
  Vector2d cluster_mean;
  double z_mean;

  // map bbox
  Vector3d box_min, box_max;
  map_server_->getBox(box_min, box_max);

  Vector3i bbox_min_idx, bbox_max_idx;
  map_server_->getBoxIndex(bbox_min_idx, bbox_max_idx);

  map_server_->getTSDF()->indexToPosition(first, pos);

  auto isNearCellHeight = [&](const Eigen::Vector3d &pos) {
    for (auto height : cell_heights_) {
      // if (abs(pos[2] - height) < cell_height_clearance_) {
      if (height - pos[2] < cell_height_clearance_ && height - pos[2] > 0) {
        return true;
      }
    }

    if (abs(pos[2] - cell_heights_.back()) < cell_height_clearance_) {
      return true;
    }

    return false;
  };

  if (isNearCellHeight(pos)) {
    return;
  }

  expanded.push_back(pos);
  cell_queue.push(first);
  frontier_flag_[toadr(first)] = true;

  // Search frontier cluster based on region growing (distance clustering)
  while (!cell_queue.empty()) {
    auto cur = cell_queue.front();
    cell_queue.pop();
    auto nbrs = allNeighbors(cur);
    for (auto nbr : nbrs) {
      // Qualified cell should be inside bounding box and frontier cell not
      // clustered
      int adr = toadr(nbr);
      if (frontier_flag_[adr] == true || !map_server_->isInBox(nbr) ||
          !(knownfree(nbr) && isNeighborUnknown(nbr))) {
        continue;
      }

      map_server_->getTSDF()->indexToPosition(nbr, pos);

      // Remove noise close to ground
      if (pos[2] < ground_height_ + ground_offset_) {
        continue;
      }

      // Partition frontiers at cell heights
      if (isNearCellHeight(pos)) {
        continue;
      }

      expanded.push_back(pos);
      cluster_mean += Vector2d(pos[0], pos[1]);
      z_mean += pos[2];
      cell_queue.push(nbr);
      frontier_flag_[adr] = true;
    }
  }
  cluster_mean /= double(expanded.size());
  z_mean /= double(expanded.size());

  // if the expanded cluster is near bbox corner, the cluster min will be set small to ensure a full
  // coverage
  vector<Eigen::Vector2d> bbox_corners = {{box_min[0], box_min[1]},
                                          {box_min[0], box_max[1]},
                                          {box_max[0], box_min[1]},
                                          {box_max[0], box_max[1]}};
  bool isNearBBoxCorner = false;
  for (auto corner : bbox_corners) {
    if ((corner - cluster_mean).norm() < 2.0) {
      isNearBBoxCorner = true;
      break;
    }
  }

  int cluster_min = cluster_min_;

  // Disable above function
  // if (isNearBBoxCorner) {
  //   cluster_min = 5;
  // }

  if (expanded.size() > cluster_min) {
    // // Check z pos distribution
    // double z_abs_err = 0.0;
    // bool flatFrontier = true;
    // int cnt = 1;
    // for (auto cell : expanded) {
    //   z_abs_err += fabs(cell[2] - z_mean);
    //   if ((z_abs_err / cnt) > 1.0) {
    //     flatFrontier = false;
    //     break;
    //   }
    //   cnt++;
    // }
    // if (flatFrontier) {
    //   // Remove flat clusters
    //   for (auto cell : expanded) {
    //     Eigen::Vector3i idx;
    //     map_server_->getTSDF()->positionToIndex(cell, idx);
    //     frontier_flag_[toadr(idx)] = false;
    //   }
    //   return;
    // }

    // Compute detailed info
    Frontier frontier;
    frontier.cells_ = expanded;
    computeFrontierInfo(frontier);
    tmp_frontiers_.push_back(frontier);
  } else {
    // Tiny frontier hole filling
    Frontier tiny_frontier;
    tiny_frontier.cells_ = expanded;
    computeFrontierInfo(tiny_frontier);

    auto hasOccupiedNearby = [&](const Eigen::Vector3d &pos) {
      Eigen::Vector3i idx;
      map_server_->getTSDF()->positionToIndex(pos, idx);
      auto nbrs = allNeighbors(idx);
      for (auto nbr : nbrs) {
        if (map_server_->getOccupancy(nbr) == voxel_mapping::OccupancyType::OCCUPIED) {
          return true;
        }
      }
      return false;
    };

    auto findNearbyUnknownVoxels = [&](const vector<Eigen::Vector3d> &frontier_voxels,
                                       vector<Eigen::Vector3d> &unknown_voxels) {
      for (auto voxel : frontier_voxels) {
        Eigen::Vector3i idx;
        map_server_->getTSDF()->positionToIndex(voxel, idx);
        auto nbrs = allNeighbors(idx);
        for (auto nbr : nbrs) {
          if (map_server_->getOccupancy(nbr) == voxel_mapping::OccupancyType::UNKNOWN) {
            Eigen::Vector3d pos;
            map_server_->getTSDF()->indexToPosition(nbr, pos);
            unknown_voxels.push_back(pos);
          }
        }
      }
    };

    auto findNearbyFreeVoxels = [&](const vector<Eigen::Vector3d> &frontier_voxels,
                                    vector<Eigen::Vector3d> &free_voxels) {
      for (auto voxel : frontier_voxels) {
        Eigen::Vector3i idx;
        map_server_->getTSDF()->positionToIndex(voxel, idx);
        auto nbrs = allNeighbors(idx);
        for (auto nbr : nbrs) {
          if (map_server_->getOccupancy(nbr) == voxel_mapping::OccupancyType::FREE) {
            Eigen::Vector3d pos;
            map_server_->getTSDF()->indexToPosition(nbr, pos);
            free_voxels.push_back(pos);
          }
        }
      }
    };

    vector<Eigen::Vector3d> unknown_voxels;
    findNearbyUnknownVoxels(tiny_frontier.cells_, unknown_voxels);
    expanded.insert(expanded.end(), unknown_voxels.begin(), unknown_voxels.end());

    vector<Eigen::Vector3d> free_voxels;
    findNearbyFreeVoxels(tiny_frontier.cells_, free_voxels);
    expanded.insert(expanded.end(), free_voxels.begin(), free_voxels.end());

    std::set<int> expanded_addrs;
    for (auto cell : expanded) {
      Eigen::Vector3i idx;
      map_server_->getTSDF()->positionToIndex(cell, idx);
      expanded_addrs.insert(toadr(idx));
    }

    auto isOccupiedBoundedVoxel = [&](const Eigen::Vector3d &pos) {
      Eigen::Vector3i idx;
      map_server_->getTSDF()->positionToIndex(pos, idx);

      bool isXPositiveOccupiedBounded = false;
      bool isXNegativeOccupiedBounded = false;
      bool isYPositiveOccupiedBounded = false;
      bool isYNegativeOccupiedBounded = false;
      bool isZPositiveOccupiedBounded = false;
      bool isZNegativeOccupiedBounded = false;

      // Find through + and - x-axis, if there is occupied voxel next to the frontier cell
      Eigen::Vector3i idx_x = idx;
      while (idx_x[0] < bbox_max_idx[0] &&
             expanded_addrs.find(toadr(idx_x)) != expanded_addrs.end()) {
        idx_x[0]++;
        if (map_server_->getOccupancy(idx_x) == voxel_mapping::OccupancyType::OCCUPIED) {
          isXPositiveOccupiedBounded = true;
          break;
        }
      }

      idx_x = idx;
      while (idx_x[0] > bbox_min_idx[0] &&
             expanded_addrs.find(toadr(idx_x)) != expanded_addrs.end()) {
        idx_x[0]--;
        if (map_server_->getOccupancy(idx_x) == voxel_mapping::OccupancyType::OCCUPIED) {
          isXNegativeOccupiedBounded = true;
          break;
        }
      }

      if (isXPositiveOccupiedBounded && isXNegativeOccupiedBounded) {
        return true;
      }

      // Find through + and - y-axis, if there is occupied voxel next to the frontier cell
      Eigen::Vector3i idx_y = idx;
      while (idx_y[1] < bbox_max_idx[1] &&
             expanded_addrs.find(toadr(idx_y)) != expanded_addrs.end()) {
        idx_y[1]++;
        if (map_server_->getOccupancy(idx_y) == voxel_mapping::OccupancyType::OCCUPIED) {
          isYPositiveOccupiedBounded = true;
          break;
        }
      }

      idx_y = idx;
      while (idx_y[1] > bbox_min_idx[1] &&
             expanded_addrs.find(toadr(idx_y)) != expanded_addrs.end()) {
        idx_y[1]--;
        if (map_server_->getOccupancy(idx_y) == voxel_mapping::OccupancyType::OCCUPIED) {
          isYNegativeOccupiedBounded = true;
          break;
        }
      }

      if (isYPositiveOccupiedBounded && isYNegativeOccupiedBounded) {
        return true;
      }

      // Find through + and - z-axis, if there is occupied voxel next to the frontier cell
      Eigen::Vector3i idx_z = idx;
      while (idx_z[2] < bbox_max_idx[2] &&
             expanded_addrs.find(toadr(idx_z)) != expanded_addrs.end()) {
        idx_z[2]++;
        if (map_server_->getOccupancy(idx_z) == voxel_mapping::OccupancyType::OCCUPIED) {
          isZPositiveOccupiedBounded = true;
          break;
        }
      }

      idx_z = idx;
      while (idx_z[2] > bbox_min_idx[2] &&
             expanded_addrs.find(toadr(idx_z)) != expanded_addrs.end()) {
        idx_z[2]--;
        if (map_server_->getOccupancy(idx_z) == voxel_mapping::OccupancyType::OCCUPIED) {
          isZNegativeOccupiedBounded = true;
          break;
        }
      }

      if (isZPositiveOccupiedBounded && isZNegativeOccupiedBounded) {
        return true;
      }

      return false;
    };

    // if voxels in expanded is bounded by occupied voxels in x-axis or y-axis or z-axis, then it is
    // a tiny frontier
    for (auto voxel : expanded) {
      if (!map_server_->isInBox(voxel)) {
        continue;
      }
      if (isOccupiedBoundedVoxel(voxel))
        tiny_frontier.expended_cells_.push_back(voxel);
    }

    if (tiny_frontier.cells_.size() > 0) {
      tiny_frontiers_.push_back(tiny_frontier);
    }

    // Remove small clusters
    // for (auto cell : expanded) {
    //   Eigen::Vector3i idx;
    //   map_server_->getTSDF()->positionToIndex(cell, idx);
    //   frontier_flag_[toadr(idx)] = false;
    // }
  }
}

void FrontierFinder::splitLargeFrontiers(list<Frontier> &frontiers) {
  list<Frontier> splits, tmps;
  for (auto it = frontiers.begin(); it != frontiers.end(); ++it) {
    // Check if each frontier needs to be split horizontally
    if (splitHorizontally(*it, splits)) {
      tmps.insert(tmps.end(), splits.begin(), splits.end());
      splits.clear();
    } else
      tmps.push_back(*it);
  }
  frontiers = tmps;
}

bool FrontierFinder::splitHorizontally(Frontier &frontier, list<Frontier> &splits) {
  // Split a frontier into small piece if it is too large
  auto mean = frontier.average_.head<2>();
  bool need_split = false;
  for (auto cell : frontier.filtered_cells_) {
    if ((cell.head<2>() - mean).norm() > cluster_size_xy_) {
      need_split = true;
      break;
    }
  }

  // Compute principal component (PC)
  // Covariance matrix of cells
  Eigen::Matrix2d cov;
  cov.setZero();
  for (auto cell : frontier.filtered_cells_) {
    Eigen::Vector2d diff = cell.head<2>() - mean;
    cov += diff * diff.transpose();
  }
  cov /= double(frontier.filtered_cells_.size());

  // Find eigenvector corresponds to maximal eigenvector
  Eigen::EigenSolver<Eigen::Matrix2d> es(cov);
  auto values = es.eigenvalues().real();
  auto vectors = es.eigenvectors().real();
  int max_idx;
  double max_eigenvalue = -1000000;
  for (int i = 0; i < values.rows(); ++i) {
    if (values[i] > max_eigenvalue) {
      max_idx = i;
      max_eigenvalue = values[i];
    }
  }
  Eigen::Vector2d first_pc = vectors.col(max_idx);
  // std::cout << "max idx: " << max_idx << std::endl;
  // std::cout << "mean: " << mean.transpose() << ", first pc: " << first_pc.transpose() <<
  // std::endl;

  if (!need_split) {
    frontier.first_pc_ = first_pc;
    return false;
  }

  // Split the frontier into two groups along the first PC
  Frontier ftr1, ftr2;
  for (auto cell : frontier.cells_) {
    if ((cell.head<2>() - mean).dot(first_pc) >= 0)
      ftr1.cells_.push_back(cell);
    else
      ftr2.cells_.push_back(cell);
  }
  computeFrontierInfo(ftr1);
  computeFrontierInfo(ftr2);

  // Recursive call to split frontier that is still too large
  list<Frontier> splits2;
  if (splitHorizontally(ftr1, splits2)) {
    splits.insert(splits.end(), splits2.begin(), splits2.end());
    splits2.clear();
  } else
    splits.push_back(ftr1);

  if (splitHorizontally(ftr2, splits2))
    splits.insert(splits.end(), splits2.begin(), splits2.end());
  else
    splits.push_back(ftr2);

  return true;
}

bool FrontierFinder::haveOverlap(const Vector3d &min1, const Vector3d &max1, const Vector3d &min2,
                                 const Vector3d &max2) {
  // Check if two box have overlap part
  Vector3d bmin, bmax;
  for (int i = 0; i < 3; ++i) {
    bmin[i] = max(min1[i], min2[i]);
    bmax[i] = min(max1[i], max2[i]);
    if (bmin[i] > bmax[i] + 1e-3)
      return false;
  }
  return true;
}

bool FrontierFinder::isFrontierChanged(const Frontier &ft) {
  for (auto cell : ft.cells_) {
    Eigen::Vector3i idx;
    map_server_->getTSDF()->positionToIndex(cell, idx);
    if (!(knownfree(idx) && isNeighborUnknown(idx)))
      return true;
  }
  return false;
}

void FrontierFinder::computeFrontierInfo(Frontier &ftr) {
  // Compute average position and bounding box of cluster
  ftr.average_.setZero();
  ftr.box_max_ = ftr.cells_.front();
  ftr.box_min_ = ftr.cells_.front();
  for (auto cell : ftr.cells_) {
    ftr.average_ += cell;
    for (int i = 0; i < 3; ++i) {
      ftr.box_min_[i] = min(ftr.box_min_[i], cell[i]);
      ftr.box_max_[i] = max(ftr.box_max_[i], cell[i]);
    }

  }
  ftr.average_ /= double(ftr.cells_.size());

  // Compute downsampled cluster
  downsample(ftr.cells_, ftr.filtered_cells_);
}

void FrontierFinder::refreshFrontierUnknownSupport(Frontier &frontier) {
  frontier.unknown_support_points_.clear();
  std::unordered_set<int> unknown_addresses;
  for (const auto &cell : frontier.cells_) {
    Eigen::Vector3i frontier_index;
    map_server_->getTSDF()->positionToIndex(cell, frontier_index);
    for (const auto &neighbor : sixNeighbors(frontier_index)) {
      if (!map_server_->getOccupancyGrid()->isInMap(neighbor) ||
          map_server_->getOccupancy(neighbor) != voxel_mapping::OccupancyType::UNKNOWN)
        continue;
      const int address = toadr(neighbor);
      if (!unknown_addresses.insert(address).second) continue;
      frontier.unknown_support_points_.push_back(
          map_server_->getTSDF()->indexToPosition(neighbor));
    }
  }
}

void FrontierFinder::computeFrontiersToVisit() {
  first_new_ftr_ = frontiers_.end();
  int new_num = 0;
  int new_dormant_num = 0;
  // Try find viewpoints for each cluster and categorize them according to
  // viewpoint number
  for (auto &tmp_ftr : tmp_frontiers_) {
    // Search viewpoints around frontier
    sampleViewpoints(tmp_ftr);
    // sampleViewpoints3D(tmp_ftr);
    if (!tmp_ftr.viewpoints_.empty()) {
      ++new_num;
      tmp_ftr.refresh_age_ = refresh_keep_cycles_; // Refresh: 本轮新/重构 frontier 是新的 refresh event，直接获得完整 N 轮剩余周期。
      tmp_ftr.refreshed_this_cycle_ = (tmp_ftr.refresh_age_ > 0); // Refresh: bool 只由 age 是否大于 0 决定，避免状态含义分叉。
      list<Frontier>::iterator inserted = frontiers_.insert(frontiers_.end(), tmp_ftr); // Refresh: 整个 Frontier 对象拷贝进入 frontiers_，refresh_age_ 与 bool 会一起传递。
      // Sort the viewpoints by coverage fraction, best view in front
      sort(inserted->viewpoints_.begin(), inserted->viewpoints_.end(),
           [](const Viewpoint &v1, const Viewpoint &v2) { return v1.visib_num_ > v2.visib_num_; });
      if (first_new_ftr_ == frontiers_.end())
        first_new_ftr_ = inserted;
    } else {
      CHECK_LE(tmp_ftr.visib_num_, min_visib_num_) << "Frontier with valid viewpoint but dormant";
      // Find no viewpoint, move cluster to dormant list
      dormant_frontiers_.push_back(tmp_ftr);
      ++new_dormant_num;

      // remove dormant frontiers, set flag to 0
      for (auto &cell : tmp_ftr.cells_) {
        Eigen::Vector3i idx;
        map_server_->getTSDF()->positionToIndex(cell, idx);
        frontier_flag_[toadr(idx)] = false;
      }
    }
  }

  // Bad implementation, need to be changed to unique id
  // Reset indices of frontiers
  int idx = 0;
  for (auto &ft : frontiers_) {
    ft.id_ = idx++;
    // std::cout << ft.id_ << ", ";
  }
  // std::cout << "\nnew num: " << new_num << ", new dormant: " << new_dormant_num
  //           << std::endl;
  // std::cout << "to visit: " << frontiers_.size()
  //           << ", dormant: " << dormant_frontiers_.size() << std::endl;
}

void FrontierFinder::computeFrontiersToVisitRegionAware(const Vector3d &cur_pos,
                                                        const double &cur_yaw) {
  first_new_ftr_ = frontiers_.end(); // 记录本轮第一个新插入有效 frontier，沿用原始接口习惯。
  int new_num = 0;                   // 本轮新加入 frontiers_ 的有效 frontier 数。
  int new_dormant_num = 0;           // 本轮因为没有有效 viewpoint 而进入 dormant 的 frontier 数。

  for (auto &tmp_ftr : tmp_frontiers_) { // 遍历 searchFrontiers() 在当前 update bbox 内新找到的 frontier。
    sampleViewpoints(tmp_ftr);           // 为当前 frontier 生成候选 viewpoints；这里仍复用原始采样/FOV/raycast 逻辑。

    if (!tmp_ftr.viewpoints_.empty()) {  // 有候选 viewpoint 才能作为可访问 frontier。
      ++new_num;                         // 统计本轮新增有效 frontier。
      tmp_ftr.refresh_age_ = refresh_keep_cycles_; // Refresh: changed old frontier 已被删除；重新 region-grow 的 tmp frontier 作为新 refresh event 从 N 开始。
      tmp_ftr.refreshed_this_cycle_ = (tmp_ftr.refresh_age_ > 0); // Refresh: refresh bool 与 age 统一，N>0 时本轮必为 true。
      list<Frontier>::iterator inserted = frontiers_.insert(frontiers_.end(), tmp_ftr); // Refresh: 整体复制 Frontier，内部 refresh 字段不会因 id 重新编号而丢失。

      std::sort(inserted->viewpoints_.begin(), inserted->viewpoints_.end(),             // 先按原始可见数量排序，作为大区域默认顺序。
                [](const Viewpoint &v1, const Viewpoint &v2) {                          // 原始比较器：可见 frontier cells 越多越靠前。
                  return v1.visib_num_ > v2.visib_num_;                                 // 大区域仍然依赖该排序。
                });                                                                      // 原始排序结束。

      if (first_new_ftr_ == frontiers_.end()) first_new_ftr_ = inserted;                 // 保存第一个新 frontier 迭代器。
    } else {                                      // 没有候选 viewpoint，说明当前 frontier 暂时不可访问。
      CHECK_LE(tmp_ftr.visib_num_, min_visib_num_) << "Frontier with valid viewpoint but dormant"; // 保留原始一致性检查。
      computeFrontierRegionAttributes(tmp_ftr);  // 即使进入 dormant，也补充区域属性，方便后续日志/调试扩展。
      tmp_ftr.region_type_ = Frontier::REGION_TYPE::DORMANT; // 标记为 dormant 区域。
      dormant_frontiers_.push_back(tmp_ftr);      // 将当前 frontier 放入 dormant 列表。
      ++new_dormant_num;                         // 统计本轮新增 dormant 数。

      for (auto &cell : tmp_ftr.cells_) {         // 遍历 dormant frontier 的每个 cell。
        Eigen::Vector3i idx;                      // 创建 TSDF 栅格索引。
        map_server_->getTSDF()->positionToIndex(cell, idx); // 将 cell 坐标转为索引。
        frontier_flag_[toadr(idx)] = false;       // 清除 frontier flag，允许后续地图更新后重新发现。
      }                                           // dormant flag 清理结束。
    }                                             // 有效/休眠分支结束。
  }                                               // tmp_frontiers_ 遍历结束。

  int idx = 0;                                    // 当前帧 frontier id 从 0 重新编号。
  for (auto &ft : frontiers_) {                   // 遍历所有有效 frontier，包括旧保留和新加入。
    ft.id_ = idx++;                               // 注意：该 id 只是当前帧列表下标，不是跨帧稳定身份。
    refreshFrontierUnknownSupport(ft);            // FU-OR: 当前真实 update 只刷新一次 seed；规划重试不扫描。
  }                                               // id 重置结束。

  for (auto &ft : frontiers_) {                   // 遍历所有有效 frontier。
    computeFrontierRegionAttributes(ft);          // 根据点数和 bbox 判别 large/small 基础类型。
  }                                               // 区域基础分类结束。

  buildSmallFrontierGroups();                     // 根据 small frontier 的距离、bbox 和共同 FOV 覆盖建立集中探索 group。

  sortViewpointsByRegionType(cur_pos, cur_yaw);   // 根据 large/small/small_group 的不同评分标准排序候选 viewpoints。

  ROS_INFO("[RegionViewpoint] update valid=%lu new=%d dormant_new=%d enable=%d",
           frontiers_.size(), new_num, new_dormant_num, enable_region_aware_viewpoint_ ? 1 : 0); // 输出本轮区域感知 viewpoint 摘要。
}

void FrontierFinder::initRegionAwareViewpointCsv() {
  if (!region_viewpoint_enable_csv_) return; // 用户关闭 CSV 时直接返回，避免无意义文件 IO。

  const char *home_env = std::getenv("HOME"); // 读取 HOME，兼容不同机器用户名。
  const std::string home_dir = (home_env == nullptr) ? std::string("/home/xiaogu") : std::string(home_env); // HOME 不存在时使用项目常见路径。
  const std::string log_dir = home_dir + "/myproject/falcon_ws/log"; // 日志目录与现有 FALCON 日志保持一致。
  const std::string mkdir_cmd = std::string("mkdir -p ") + log_dir;  // 创建日志目录命令。
  std::system(mkdir_cmd.c_str());                                    // 创建目录；失败也不影响规划。
  region_viewpoint_csv_path_ = log_dir + "/falcon_furh_region_viewpoints.csv"; // FU-RH: 辅助 viewpoint 日志使用当前方法名，避免与旧版本实验文件混淆。

  std::ofstream ofs(region_viewpoint_csv_path_, std::ios::out); // 覆盖写入表头，保证每次运行日志干净。
  if (!ofs.is_open()) {                                         // 文件打开失败时。
    ROS_WARN("[RegionViewpoint] failed to open CSV: %s", region_viewpoint_csv_path_.c_str()); // 输出警告。
    return;                                                     // 不启用 CSV，但规划继续。
  }                                                             // 文件打开检查结束。

  ofs << "ros_time,refresh_update_cycle,refresh_keep_cycles,frontier_id,refresh_age,refresh_active," // Refresh: 每个 frontier 行先记录 refresh 周期状态。
      << "region_type,point_num,bbox_diag,group_id,group_size," // Refresh: 保留原区域分类字段，和 refresh 状态同一行对齐。
      << "viewpoint_num,max_visib,selected_index,selected_score,selected_group_gain,"
      << "selected_visib,selected_x,selected_y,selected_z,selected_yaw,"
      << "virtual_enable,virtual_A_x,virtual_A_y,virtual_A_z,virtual_desired_yaw,"
      << "selected_virtual_angle_error,selected_virtual_range_error,selected_virtual_range,"
      << "selected_virtual_visibility_ratio,selected_virtual_visible_enough,"
      << "virtual_preferred_view_dist,virtual_visible_keep_ratio,"
      << "best_visib,best_visib_x,best_visib_y,best_visib_z,best_visib_yaw,"
      << "cur_x,cur_y,cur_z,cur_yaw,dist_to_selected,yaw_to_selected,move_yaw_to_selected\n"; // CSV 表头。
  ofs.close();                                                  // 关闭文件，后续按 append 写行。
  region_viewpoint_csv_initialized_ = true;                     // 标记 CSV 初始化成功。
  ROS_INFO("[RegionViewpoint] logging to %s", region_viewpoint_csv_path_.c_str()); // 告知日志路径。
}

void FrontierFinder::writeRegionAwareViewpointCsvRow(const Frontier &frontier,
                                                     const Viewpoint &selected_view,
                                                     const int &selected_index,
                                                     const Vector3d &cur_pos,
                                                     const double &cur_yaw) {
  if (!region_viewpoint_enable_csv_) return;                    // CSV 关闭时直接返回。
  if (!region_viewpoint_csv_initialized_) return;                // CSV 未成功初始化时直接返回。
  if (region_viewpoint_csv_path_.empty()) return;                // 路径为空时直接返回。

  std::ofstream ofs(region_viewpoint_csv_path_, std::ios::app);  // 追加写入一行 frontier 代表点选择信息。
  if (!ofs.is_open()) return;                                    // 打不开文件时不影响规划。

  int max_visib = 0;                                             // 记录候选 viewpoint 中最大 frontier 可见数。
  Viewpoint best_visib_view = selected_view;                     // 记录原始 visibility 最优 viewpoint，默认用 selected 兜底。
  for (const auto &view : frontier.viewpoints_) {                // 遍历该 frontier 所有候选 viewpoints。
    if (view.visib_num_ > max_visib) {                           // 找到更高可见数。
      max_visib = view.visib_num_;                               // 更新最大可见数。
      best_visib_view = view;                                    // 保存原始可见性最优 viewpoint。
    }                                                            // 最大可见数更新结束。
  }                                                              // 候选 viewpoint 遍历结束。

  const Vector3d diff = selected_view.pos_ - cur_pos;             // 当前无人机到最终代表 viewpoint 的位移。
  const double dist = diff.norm();                                // 当前无人机到代表 viewpoint 的三维距离。
  const double move_yaw = diff.head<2>().norm() > 1e-3 ?          // 如果平面位移足够大。
                              std::atan2(diff.y(), diff.x()) :    // 计算 current->viewpoint 的运动方向。
                              cur_yaw;                            // 否则沿用当前 yaw，避免 atan2(0,0)。
  const double yaw_to_selected = yawDiffLocal(selected_view.yaw_, cur_yaw); // 当前 yaw 到观测 yaw 的角差。
  const double move_yaw_to_selected = yawDiffLocal(move_yaw, cur_yaw);      // 当前 yaw 到运动方向的角差。
  const bool virtual_enabled = isVirtualAttractionEnabledForFrontier(frontier); // 判断该 frontier 是否实际启用虚拟引力点排序。
  const Vector3d virtual_A = buildVirtualAttractionPoint(frontier, cur_pos, cur_yaw); // 构造日志用虚拟点；不参与额外路径计算。
  const double virtual_preferred = virtualPreferredViewDistance();          // 记录推荐观测半径，便于离线分析 range_error。
  const double virtual_keep_ratio = virtualVisibleKeepRatio(frontier);      // 记录当前区域类型使用的可见性比例门槛。

  ofs << std::fixed << std::setprecision(6)                       // 固定小数格式，便于 pandas 读入。
      << ros::Time::now().toSec() << ","                          // 当前 ROS 时间。
      << refresh_update_cycle_ << ","                              // Refresh: 当前 frontier update cycle，便于离线追踪 3->2->1->0。
      << refresh_keep_cycles_ << ","                               // Refresh: 本次运行真正生效的 refresh 生命周期 N。
      << frontier.id_ << ","                                      // 当前帧 frontier id。
      << frontier.refresh_age_ << ","                              // Refresh: 当前 frontier 剩余 refresh 周期。
      << (frontier.refreshed_this_cycle_ ? 1 : 0) << ","           // Refresh: 记录 refresh_age_>0 的短期时序状态；FU-RH 只用于 tie-break/诊断。
      << regionTypeToString(frontier.region_type_) << ","         // 区域类型字符串。
      << frontier.point_num_ << ","                               // frontier 点数。
      << frontier.bbox_diag_ << ","                               // bbox 对角线。
      << frontier.small_group_id_ << ","                          // 小区域 group id。
      << frontier.small_group_size_ << ","                        // group size。
      << frontier.viewpoints_.size() << ","                       // 候选 viewpoint 数量。
      << max_visib << ","                                         // 最大可见数。
      << selected_index << ","                                    // 选中 viewpoint 下标。
      << selected_view.region_score_ << ","                       // 选中 viewpoint 区域感知评分。
      << selected_view.group_gain_ << ","                         // 选中 viewpoint group gain。
      << selected_view.visib_num_ << ","                          // 选中 viewpoint 可见 frontier cells 数。
      << selected_view.pos_.x() << ","                            // 选中 viewpoint x。
      << selected_view.pos_.y() << ","                            // 选中 viewpoint y。
      << selected_view.pos_.z() << ","                            // 选中 viewpoint z。
      << selected_view.yaw_ << ","                                // 选中 viewpoint yaw。
      << (virtual_enabled ? 1 : 0) << ","                          // 是否对该 frontier 启用了虚拟引力点排序。
      << virtual_A.x() << ","                                      // 虚拟引力点 A 的 x；第一版与原始水平 yaw 采样保持一致。
      << virtual_A.y() << ","                                      // 虚拟引力点 A 的 y。
      << virtual_A.z() << ","                                      // 虚拟引力点 A 的 z；使用 frontier.average_.z() 投影到原始候选采样平面。
      << selected_view.virtual_desired_yaw_ << ","                 // 从虚拟点 A 看向 frontier.average_ 的期望 yaw。
      << selected_view.virtual_angle_error_ << ","                 // 选中候选的虚拟角度误差，越小越符合引力方向。
      << selected_view.virtual_range_error_ << ","                 // 选中候选的观测半径误差，越小越接近推荐观测距离。
      << selected_view.virtual_range_ << ","                       // 选中候选到 frontier.average_ 的三维距离。
      << selected_view.virtual_visibility_ratio_ << ","            // 选中候选可见数占最大可见数比例。
      << (selected_view.virtual_visible_enough_ ? 1 : 0) << ","    // 选中候选是否满足可见性比例门槛。
      << virtual_preferred << ","                                  // 推荐观测半径。
      << virtual_keep_ratio << ","                                 // 当前 frontier 使用的可见性比例门槛。
      << best_visib_view.visib_num_ << ","                        // 原始可见性最优 viewpoint 可见数。
      << best_visib_view.pos_.x() << ","                          // 原始最优 viewpoint x。
      << best_visib_view.pos_.y() << ","                          // 原始最优 viewpoint y。
      << best_visib_view.pos_.z() << ","                          // 原始最优 viewpoint z。
      << best_visib_view.yaw_ << ","                              // 原始最优 viewpoint yaw。
      << cur_pos.x() << ","                                       // 当前无人机 x。
      << cur_pos.y() << ","                                       // 当前无人机 y。
      << cur_pos.z() << ","                                       // 当前无人机 z。
      << cur_yaw << ","                                           // 当前无人机 yaw。
      << dist << ","                                              // current->selected 距离。
      << yaw_to_selected << ","                                   // 当前 yaw 到观测 yaw 的角差。
      << move_yaw_to_selected << "\n";                             // 当前 yaw 到运动方向的角差。
}

void FrontierFinder::computeFrontierRegionAttributes(Frontier &frontier) {
  frontier.point_num_ = static_cast<int>(frontier.cells_.size());          // 使用原始 frontier cells 数作为区域大小的点数依据。
  frontier.bbox_diag_ = (frontier.box_max_ - frontier.box_min_).norm();    // 使用 bbox 对角线作为区域空间尺度依据。
  frontier.small_group_id_ = -1;                                           // 每轮重新分类，因此先清空 group id。
  frontier.small_group_size_ = 1;                                          // 默认单独成组。
  frontier.is_groupable_small_ = false;                                    // 默认不认为可以集中探索。
  frontier.selected_viewpoint_index_ = -1;                                 // 清空上一轮选择下标。
  frontier.selected_viewpoint_score_ = 0.0;                                // 清空上一轮选择评分。
  frontier.selected_group_gain_ = 0;                                       // 清空上一轮 group gain。

  const bool small_by_points = frontier.point_num_ <= small_frontier_point_thresh_;       // 点数少说明区域可能小于 FOV。
  const bool small_by_bbox = frontier.bbox_diag_ <= small_frontier_bbox_diag_thresh_;     // bbox 小说明空间范围有限。
  frontier.region_type_ = (small_by_points || small_by_bbox) ?                            // 满足任一小区域条件。
                              Frontier::REGION_TYPE::SMALL :                              // 标记为小区域。
                              Frontier::REGION_TYPE::LARGE;                               // 否则保持大区域。
}

double FrontierFinder::bboxDistance(const Frontier &frontier_a, const Frontier &frontier_b) const {
  double sq_dist = 0.0;                                                   // 保存两个 bbox 的间隔平方和。
  for (int axis = 0; axis < 3; ++axis) {                                  // 分别处理 x/y/z 三个轴。
    double gap = 0.0;                                                     // 当前轴上的间隔。
    if (frontier_a.box_max_(axis) < frontier_b.box_min_(axis)) {          // a 在 b 的负方向且不重叠。
      gap = frontier_b.box_min_(axis) - frontier_a.box_max_(axis);        // 计算 a.max 到 b.min 的间隔。
    } else if (frontier_b.box_max_(axis) < frontier_a.box_min_(axis)) {   // b 在 a 的负方向且不重叠。
      gap = frontier_a.box_min_(axis) - frontier_b.box_max_(axis);        // 计算 b.max 到 a.min 的间隔。
    }                                                                     // 轴向重叠时 gap 保持 0。
    sq_dist += gap * gap;                                                 // 累加平方间隔。
  }                                                                       // 三轴遍历结束。
  return std::sqrt(sq_dist);                                              // 返回三维 bbox 最小距离。
}

bool FrontierFinder::canViewpointCoverFrontierAverage(const Viewpoint &view,
                                                      const Vector3d &frontier_average) const {
  const Vector3d diff = frontier_average - view.pos_;                    // 从 viewpoint 指向 frontier average 的向量。
  const double planar_dist = diff.head<2>().norm();                      // 使用 XY 距离判断是否在传感器水平覆盖范围。
  if (planar_dist < 1e-3) return true;                                   // viewpoint 几乎在 average 上时认为可覆盖。
  if (planar_dist > small_group_view_range_) return false;               // 超过 group 视距则认为不能一起看。

  const double target_yaw = std::atan2(diff.y(), diff.x());              // viewpoint 指向该 frontier average 的方向。
  const double yaw_error = yawDiffLocal(target_yaw, view.yaw_);          // 该方向与 viewpoint 观测 yaw 的夹角。
  return yaw_error <= small_group_yaw_thresh_;                           // 夹角足够小则认为该 viewpoint 可覆盖该 frontier。
}

bool FrontierFinder::canSmallFrontiersBeGrouped(const Frontier &frontier_a,
                                                const Frontier &frontier_b) const {
  if (frontier_a.region_type_ != Frontier::REGION_TYPE::SMALL) return false; // 只有 small frontier 才允许 group。
  if (frontier_b.region_type_ != Frontier::REGION_TYPE::SMALL) return false; // 只有 small frontier 才允许 group。

  const double avg_dist = (frontier_a.average_ - frontier_b.average_).norm(); // 两个 frontier average 的空间距离。
  if (avg_dist > small_group_avg_dist_) return false;                        // average 太远，不适合集中探索。

  const double box_dist = bboxDistance(frontier_a, frontier_b);              // 两个 frontier bbox 的间隔。
  if (box_dist > small_group_bbox_dist_) return false;                       // bbox 间隔太大，不适合集中探索。

  const int check_a = std::min(static_cast<int>(frontier_a.viewpoints_.size()), small_group_max_view_check_); // A 中最多检查的 viewpoint 数。
  const int check_b = std::min(static_cast<int>(frontier_b.viewpoints_.size()), small_group_max_view_check_); // B 中最多检查的 viewpoint 数。

  for (int i = 0; i < check_a; ++i) {                                        // 遍历 A 的前若干候选 viewpoint。
    if (canViewpointCoverFrontierAverage(frontier_a.viewpoints_[i], frontier_b.average_)) return true; // A 的某个 viewpoint 能顺便看 B。
  }                                                                          // A viewpoint 检查结束。

  for (int i = 0; i < check_b; ++i) {                                        // 遍历 B 的前若干候选 viewpoint。
    if (canViewpointCoverFrontierAverage(frontier_b.viewpoints_[i], frontier_a.average_)) return true; // B 的某个 viewpoint 能顺便看 A。
  }                                                                          // B viewpoint 检查结束。

  return false;                                                              // 没有共同可覆盖视角，不合并。
}

void FrontierFinder::buildSmallFrontierGroups() {
  std::vector<Frontier *> items;                                             // 保存 list 中 frontier 的指针，便于按下标做并查集。
  for (auto &frontier : frontiers_) items.push_back(&frontier);              // 收集当前帧所有有效 frontier。

  const int n = static_cast<int>(items.size());                              // 当前有效 frontier 数量。
  if (n == 0) return;                                                        // 没有 frontier 时直接返回。

  std::vector<int> parent(n);                                                // 并查集 parent。
  for (int i = 0; i < n; ++i) parent[i] = i;                                 // 初始化每个 frontier 自成一组。

  std::function<int(int)> find_root = [&](int x) -> int {                    // 并查集 find，带路径压缩。
    if (parent[x] == x) return x;                                            // 根节点返回自身。
    parent[x] = find_root(parent[x]);                                        // 路径压缩。
    return parent[x];                                                        // 返回根。
  };                                                                         // find_root 定义结束。

  auto unite = [&](int a, int b) {                                           // 并查集合并函数。
    int ra = find_root(a);                                                   // 找 a 的根。
    int rb = find_root(b);                                                   // 找 b 的根。
    if (ra != rb) parent[rb] = ra;                                           // 根不同则合并。
  };                                                                         // unite 定义结束。

  for (int i = 0; i < n; ++i) {                                              // 外层遍历 frontier i。
    for (int j = i + 1; j < n; ++j) {                                        // 内层遍历 frontier j。
      if (canSmallFrontiersBeGrouped(*items[i], *items[j])) unite(i, j);     // 满足集中探索条件则合并。
    }                                                                        // j 遍历结束。
  }                                                                          // i 遍历结束。

  std::unordered_map<int, int> root_to_group_id;                             // 根节点到连续 group id 的映射。
  std::unordered_map<int, int> root_to_group_size;                           // 根节点到 group size 的映射。
  int next_group_id = 0;                                                     // 下一个 group id。
  for (int i = 0; i < n; ++i) {                                              // 统计每个根的 group size。
    if (items[i]->region_type_ != Frontier::REGION_TYPE::SMALL) continue;    // 只统计 small frontier。
    const int root = find_root(i);                                           // 找当前 frontier 根。
    root_to_group_size[root]++;                                              // 当前根的组大小加 1。
    if (root_to_group_id.find(root) == root_to_group_id.end()) {             // 如果该根还没有 group id。
      root_to_group_id[root] = next_group_id++;                              // 分配新的 group id。
    }                                                                        // group id 分配结束。
  }                                                                          // group size 统计结束。

  for (int i = 0; i < n; ++i) {                                              // 遍历所有 frontier 指针。
    Frontier &frontier = *items[i];                                          // 当前 frontier 引用。
    if (frontier.region_type_ != Frontier::REGION_TYPE::SMALL) continue;     // 大区域不参与 small group。
    const int root = find_root(i);                                           // 找当前 small frontier 所在根。
    const int group_size = root_to_group_size[root];                         // 获取该 group 的大小。
    frontier.small_group_id_ = root_to_group_id[root];                       // 写入 group id。
    frontier.small_group_size_ = group_size;                                 // 写入 group size。
    frontier.is_groupable_small_ = group_size >= 2;                          // 至少 2 个 small frontier 才算集中区域。
    if (frontier.is_groupable_small_) {                                      // 如果可集中探索。
      frontier.region_type_ = Frontier::REGION_TYPE::SMALL_GROUP;            // 升级为 SMALL_GROUP 区域。
    }                                                                        // 类型升级结束。
  }                                                                          // group 写回结束。
}

int FrontierFinder::maxVisibleNum(const Frontier &frontier) const {
  int max_visib = 0;                                                         // 初始化最大可见数。
  for (const auto &view : frontier.viewpoints_) {                            // 遍历候选 viewpoints。
    max_visib = std::max(max_visib, view.visib_num_);                        // 取最大 visib_num。
  }                                                                          // 遍历结束。
  return max_visib;                                                          // 返回最大可见数。
}

int FrontierFinder::viewpointGroupCoverageGain(const Frontier &frontier,
                                               const Viewpoint &view) const {
  if (frontier.small_group_id_ < 0) return 0;                                // 没有 group 时没有集中覆盖收益。

  int gain = 0;                                                              // 初始化 group 覆盖数量。
  for (const auto &other : frontiers_) {                                     // 遍历当前帧所有 frontier。
    if (other.id_ == frontier.id_) continue;                                 // 不统计自身。
    if (other.small_group_id_ != frontier.small_group_id_) continue;         // 只统计同组 small frontier。
    if (canViewpointCoverFrontierAverage(view, other.average_)) ++gain;      // 当前 viewpoint 能覆盖该同组 frontier 则加 1。
  }                                                                          // 同组 frontier 遍历结束。
  return gain;                                                               // 返回可顺带覆盖的小 frontier 数。
}

Vector3d FrontierFinder::buildVirtualAttractionPoint(const Frontier &frontier,
                                                const Vector3d &cur_pos,
                                                const double &cur_yaw) const {
  // 原始项目的 sampleViewpoints() 在 frontier.average_ 的水平圆环上采样 viewpoint。
  // 也就是说，候选 viewpoint 的 z 默认等于 frontier.average_.z()，姿态只使用 yaw，不使用 pitch/roll。
  // 当前实现不引入三维姿态，也不把虚拟点做成真正 3D 力场，只把虚拟点投影到原始候选采样平面。
  Vector3d attraction = cur_pos;                                             // 先复制当前无人机位置，保留 x/y 的真实参考。
  attraction.x() += virtual_attraction_dist_ * std::cos(cur_yaw);             // 沿当前 yaw 正前方移动 L 米，得到虚拟点 x。
  attraction.y() += virtual_attraction_dist_ * std::sin(cur_yaw);             // 沿当前 yaw 正前方移动 L 米，得到虚拟点 y。
  attraction.z() = frontier.average_.z();                                     // z 回归原始水平环采样方法，放到 frontier average 所在高度。
  return attraction;                                                          // 返回虚拟引力点 A；该点只用于排序，不作为飞行目标。
}

double FrontierFinder::virtualPreferredViewDistance() const {
  // virtual_preferred_view_dist_ > 0 时使用用户指定观测半径。
  if (virtual_preferred_view_dist_ > 1e-3) return virtual_preferred_view_dist_;
  // 默认回归原始采样参数：取 candidate_rmin_ 和 candidate_rmax_ 的中间值作为推荐观测距离。
  return 0.5 * (candidate_rmin_ + candidate_rmax_);
}

double FrontierFinder::virtualVisibleKeepRatio(const Frontier &frontier) const {
  // small_group 允许比 large 更低的可见性比例，因为它可能用一个 viewpoint 顺带覆盖多个小 frontier。
  if (frontier.region_type_ == Frontier::REGION_TYPE::SMALL_GROUP) return virtual_visible_keep_ratio_group_;
  // small 允许比 large 更低的可见性比例，用来换取更顺路的观察位置。
  if (frontier.region_type_ == Frontier::REGION_TYPE::SMALL) return virtual_visible_keep_ratio_small_;
  // large 仍保持较高可见性比例，避免牺牲主探索区域收益。
  return virtual_visible_keep_ratio_large_;
}

bool FrontierFinder::isVirtualAttractionEnabledForFrontier(const Frontier &frontier) const {
  // 总开关关闭时，完全回到原区域感知排序。
  if (!enable_virtual_attraction_viewpoint_) return false;
  // large 是否启用由 virtual_apply_large_ 控制。
  if (frontier.region_type_ == Frontier::REGION_TYPE::LARGE) return virtual_apply_large_;
  // small 是否启用由 virtual_apply_small_ 控制。
  if (frontier.region_type_ == Frontier::REGION_TYPE::SMALL) return virtual_apply_small_;
  // small_group 是否启用由 virtual_apply_small_group_ 控制。
  if (frontier.region_type_ == Frontier::REGION_TYPE::SMALL_GROUP) return virtual_apply_small_group_;
  // dormant 不参与有效 viewpoint 排序。
  return false;
}

void FrontierFinder::updateVirtualAttractionMetrics(const Frontier &frontier,
                                                    Viewpoint &view,
                                                    const Vector3d &cur_pos,
                                                    const double &cur_yaw) const {
  // 该函数只填充轻量排序指标，不修改 view.pos_、view.yaw_、view.visib_num_。
  // 原因：view.yaw_ 与 view.visib_num_ 是 sampleViewpoints() 中一起通过 FOV/raycast 计算出的配套结果。
  // 如果在这里重算 yaw 或重算可见性，就会破坏原始项目的一致性并增加实时开销。
  const Vector3d attraction = buildVirtualAttractionPoint(frontier, cur_pos, cur_yaw); // 构造当前 frontier 的虚拟点 A。
  const Vector3d target = frontier.average_;                                  // 使用 frontier.average_ 作为稳定观察目标 F，不选单个 frontier cell。
  const Vector3d target_from_attraction = target - attraction;                 // 从虚拟点 A 指向 frontier average F 的向量。
  const double desired_yaw = target_from_attraction.head<2>().norm() > 1e-3 ?   // 如果 A 和 F 在平面上不是同一点。
                                 std::atan2(target_from_attraction.y(),        // 计算 A->F 的期望 yaw。
                                            target_from_attraction.x()) :
                                 view.yaw_;                                    // 极端重合时沿用候选 yaw，避免 atan2(0,0)。
  const int max_visib = std::max(1, frontier.visib_num_);                      // 复用 sampleViewpoints() 已经维护的最大可见数。
  const double keep_ratio = virtualVisibleKeepRatio(frontier);                 // 获取当前区域类型可见性保留比例。
  const double preferred_dist = virtualPreferredViewDistance();                 // 获取推荐观测半径。

  view.virtual_desired_yaw_ = desired_yaw;                                      // 记录 A->F 期望 yaw，仅用于排序和日志。
  view.virtual_angle_error_ = yawDiffLocal(view.yaw_, desired_yaw);             // 角度误差：候选真实 yaw 与虚拟点期望 yaw 的差。
  view.virtual_range_ = (view.pos_ - target).norm();                            // 三维观测距离：使用原始 Vector3d 位置，但不引入三维姿态。
  view.virtual_range_error_ = std::fabs(view.virtual_range_ - preferred_dist);  // 观测半径误差：避免候选过近或过远。
  view.virtual_visibility_ratio_ = static_cast<double>(view.visib_num_) /       // 可见性比例：只用已有 visib_num_，不重复 raycast。
                                    static_cast<double>(max_visib);
  view.virtual_visible_enough_ = view.virtual_visibility_ratio_ + 1e-6 >= keep_ratio; // 是否达到区域类型对应的可见性门槛。
}

double FrontierFinder::scoreViewpointByRegionType(const Frontier &frontier,
                                                  const Viewpoint &view,
                                                  const Vector3d &cur_pos,
                                                  const double &cur_yaw,
                                                  int &group_gain) const {
  group_gain = 0;                                                            // 默认没有 group 覆盖收益。

  if (!enable_region_aware_viewpoint_ ||                                     // 如果关闭区域感知排序。
      frontier.region_type_ == Frontier::REGION_TYPE::LARGE) {              // 或当前 frontier 是大区域。
    return -static_cast<double>(view.visib_num_);                            // 完全保持原始“可见数越大越好”的评分含义。
  }                                                                          // 大区域/关闭分支结束。

  const int max_visib = std::max(1, frontier.visib_num_);                    // 复用 sampleViewpoints() 已经维护的最大可见数。
  const double target_visib = small_view_min_vis_ratio_ * max_visib;         // 小区域 visibility 达标门槛。
  const double visibility_loss =                                            // 只惩罚明显低于门槛的 viewpoint。
      std::max(0.0, target_visib - static_cast<double>(view.visib_num_)) /
      static_cast<double>(max_visib);                                        // 归一化 visibility loss。

  const Vector3d diff = view.pos_ - cur_pos;                                 // 当前无人机到候选 viewpoint 的三维位移。
  const double dist_cost = diff.norm() / std::max(1e-3, candidate_rmax_);    // 保留旧评分：距离越远，小区域越不适合快速处理。

  double move_yaw = cur_yaw;                                                 // 默认运动方向等于当前 yaw。
  if (diff.head<2>().norm() > 1e-3) {                                        // 平面位移足够大时。
    move_yaw = std::atan2(diff.y(), diff.x());                               // 计算 current->viewpoint 运动方向。
  }                                                                          // 运动方向计算结束。

  const double yaw_cost = yawDiffLocal(view.yaw_, cur_yaw) / M_PI;           // 保留旧评分：观测 yaw 与当前 yaw 的归一化角差。
  const double move_cost = yawDiffLocal(move_yaw, cur_yaw) / M_PI;           // 保留旧评分：运动方向与当前 yaw 的归一化角差。

  group_gain = viewpointGroupCoverageGain(frontier, view);                  // 估计该 viewpoint 可顺带覆盖的同组小 frontier 数。
  const double group_norm = frontier.small_group_size_ > 1 ?                 // 如果确实属于 group。
                                static_cast<double>(group_gain) /
                                    static_cast<double>(frontier.small_group_size_ - 1) : // 归一化 group gain。
                                0.0;                                         // 单独小区域没有 group 奖励。

  return small_view_vis_weight_ * visibility_loss +                          // visibility 达标是基础门槛。
         small_view_dist_weight_ * dist_cost +                               // 旧评分保留在 region_score_ 中，用于关闭虚拟排序时回退。
         small_view_yaw_weight_ * yaw_cost +                                 // 旧评分保留 yaw 项，避免丢失原始区域感知含义。
         small_view_move_weight_ * move_cost -                               // 旧评分保留运动方向项。
         small_view_group_weight_ * group_norm;                              // 能顺便覆盖更多同组 frontier 则奖励。
}

void FrontierFinder::sortViewpointsByRegionType(const Vector3d &cur_pos,
                                                const double &cur_yaw) {
  for (auto &frontier : frontiers_) {                                        // 遍历当前所有有效 frontier。
    if (frontier.viewpoints_.empty()) continue;                              // 没有候选 viewpoint 时跳过，正常不会发生。

    const bool use_virtual = isVirtualAttractionEnabledForFrontier(frontier); // 判断该 frontier 是否启用虚拟引力点排序。

    for (auto &view : frontier.viewpoints_) {                                // 遍历该 frontier 的每个候选 viewpoint。
      int group_gain = 0;                                                    // 当前候选 viewpoint 的 group 覆盖收益。
      view.region_score_ = scoreViewpointByRegionType(frontier, view, cur_pos, cur_yaw, group_gain); // 保留旧区域感知评分，作为回退/日志。
      view.group_gain_ = group_gain;                                         // 写入 group gain，供排序和日志使用。
      updateVirtualAttractionMetrics(frontier, view, cur_pos, cur_yaw);      // 只计算虚拟排序轻量指标，不重复 FOV/raycast/A*。
    }                                                                        // 候选 viewpoint 评分结束。

    if (!use_virtual) {                                                      // 如果该 frontier 不启用虚拟引力点排序。
      std::sort(frontier.viewpoints_.begin(), frontier.viewpoints_.end(),     // 使用旧区域感知排序，保持关闭开关后的行为可回退。
                [&cur_pos](const Viewpoint &a, const Viewpoint &b) {          // 旧比较器。
                  if (std::fabs(a.region_score_ - b.region_score_) > 1e-6) { // 旧区域分数差异明显时。
                    return a.region_score_ < b.region_score_;                // 分数越小越优。
                  }                                                          // 分数接近时。
                  if (a.group_gain_ != b.group_gain_) return a.group_gain_ > b.group_gain_; // group gain 大者优先。
                  if (a.visib_num_ != b.visib_num_) return a.visib_num_ > b.visib_num_;     // 可见数大者优先。
                  return (a.pos_ - cur_pos).norm() < (b.pos_ - cur_pos).norm();              // 关闭虚拟排序时保留旧距离 tie-break。
                });                                                          // 旧排序结束。
      continue;                                                              // 当前 frontier 排序完成。
    }                                                                        // 虚拟排序开关分支结束。

    std::sort(frontier.viewpoints_.begin(), frontier.viewpoints_.end(),       // 对该 frontier 的候选 viewpoints 做虚拟引力点排序。
              [this](const Viewpoint &a, const Viewpoint &b) {               // 新比较器：角度优先，不使用 current 距离作为越近越好。
                if (a.virtual_visible_enough_ != b.virtual_visible_enough_) { // 先保证可见性比例门槛。
                  return a.virtual_visible_enough_ > b.virtual_visible_enough_; // 可见性达标者优先。
                }                                                            // 可见性 gate 比较结束。

                const double angle_gap = std::fabs(a.virtual_angle_error_ - b.virtual_angle_error_); // 两候选虚拟角度误差差距。
                if (angle_gap > virtual_angle_tie_thresh_) {                 // 角度差超过 tie 阈值时。
                  return a.virtual_angle_error_ < b.virtual_angle_error_;     // 虚拟角度误差越小越优。
                }                                                            // 角度近似相同则看下一项。

                const double range_gap = std::fabs(a.virtual_range_error_ - b.virtual_range_error_); // 两候选观测半径误差差距。
                if (range_gap > virtual_range_tie_thresh_) {                 // 观测距离差超过 tie 阈值时。
                  return a.virtual_range_error_ < b.virtual_range_error_;     // 观测距离越接近推荐半径越优，避免选最近或最远。
                }                                                            // 观测距离近似相同则看下一项。

                if (a.group_gain_ != b.group_gain_) {                        // 如果小区域 group 覆盖收益不同。
                  return a.group_gain_ > b.group_gain_;                      // 能顺带覆盖更多同组 small frontier 的优先。
                }                                                            // group gain 比较结束。

                if (a.visib_num_ != b.visib_num_) {                          // 如果可见数不同。
                  return a.visib_num_ > b.visib_num_;                        // 可见 frontier cell 数更多者优先。
                }                                                            // 可见数比较结束。

                if (std::fabs(a.region_score_ - b.region_score_) > 1e-6) {   // 最后才使用旧区域感知评分做稳定回退。
                  return a.region_score_ < b.region_score_;                  // 旧分数越小越优。
                }                                                            // 回退评分比较结束。

                if (std::fabs(a.pos_.z() - b.pos_.z()) > 1e-6) {             // 完全并列时，用 z 作为确定性 tie-break。
                  return a.pos_.z() < b.pos_.z();                            // z 小者在前，仅保证排序稳定，不表达距离当前更近。
                }                                                            // z tie-break 结束。
                if (std::fabs(a.pos_.x() - b.pos_.x()) > 1e-6) {             // x 不同则用 x 确定顺序。
                  return a.pos_.x() < b.pos_.x();                            // x 小者在前，仅保证 deterministic。
                }                                                            // x tie-break 结束。
                return a.pos_.y() < b.pos_.y();                              // y 作为最后 deterministic tie-break。
              });                                                            // 虚拟排序结束。
  }                                                                          // frontier 遍历结束。
}

double FrontierFinder::normalizeYawLocal(double yaw) {
  while (yaw > M_PI) yaw -= 2.0 * M_PI;                                      // 大于 pi 时向负方向规整。
  while (yaw < -M_PI) yaw += 2.0 * M_PI;                                     // 小于 -pi 时向正方向规整。
  return yaw;                                                                // 返回 [-pi, pi] 内 yaw。
}

double FrontierFinder::yawDiffLocal(double yaw1, double yaw2) {
  return std::fabs(normalizeYawLocal(yaw1 - yaw2));                          // 返回两个 yaw 的最小绝对角差。
}

std::string FrontierFinder::regionTypeToString(const Frontier::REGION_TYPE &type) {
  if (type == Frontier::REGION_TYPE::LARGE) return "large";                  // 大区域。
  if (type == Frontier::REGION_TYPE::SMALL) return "small";                  // 单独小区域。
  if (type == Frontier::REGION_TYPE::SMALL_GROUP) return "small_group";      // 可集中探索小区域。
  return "dormant";                                                          // 暂时不可访问区域。
}

void FrontierFinder::getFrontierRegionTypes(vector<int> &region_types) {
  region_types.clear();                                                      // 清空输出，避免残留上一帧。
  for (const auto &frontier : frontiers_) {                                  // 遍历当前有效 frontier。
    region_types.push_back(static_cast<int>(frontier.region_type_));         // 输出区域类型枚举值。
  }                                                                          // 遍历结束。
}

void FrontierFinder::getFrontierRegionScalars(vector<int> &point_nums,
                                              vector<double> &bbox_diags) {
  point_nums.clear();                                                        // 清空点数输出。
  bbox_diags.clear();                                                        // 清空 bbox 对角线输出。
  for (const auto &frontier : frontiers_) {                                  // 遍历当前有效 frontier。
    point_nums.push_back(frontier.point_num_);                               // 输出 frontier 点数。
    bbox_diags.push_back(frontier.bbox_diag_);                               // 输出 frontier bbox 对角线。
  }                                                                          // 遍历结束。
}

void FrontierFinder::getFrontierSmallGroupInfo(vector<int> &group_ids,
                                               vector<int> &group_sizes) {
  group_ids.clear();                                                         // 清空 group id 输出。
  group_sizes.clear();                                                       // 清空 group size 输出。
  for (const auto &frontier : frontiers_) {                                  // 遍历当前有效 frontier。
    group_ids.push_back(frontier.small_group_id_);                           // 输出小区域 group id。
    group_sizes.push_back(frontier.small_group_size_);                       // 输出小区域 group size。
  }                                                                          // 遍历结束。
}



void FrontierFinder::getTopViewpointsInfo(const Vector3d &cur_pos, vector<Eigen::Vector3d> &points,
                                          vector<double> &yaws, vector<Eigen::Vector3d> &averages) {
  getTopViewpointsInfoRegionAware(cur_pos, 0.0, points, yaws, averages); // 兼容旧接口；没有 yaw 输入时只使用位置和已排序候选。
}

void FrontierFinder::getTopViewpointsInfoRegionAware(const Vector3d &cur_pos, const double &cur_yaw,
                                                     vector<Eigen::Vector3d> &points,
                                                     vector<double> &yaws,
                                                     vector<Eigen::Vector3d> &averages) {
  points.clear();                                    // 清空输出代表 viewpoint 坐标，避免上一帧结果残留。
  yaws.clear();                                      // 清空输出代表 viewpoint yaw，保证与 points 一一对应。
  averages.clear();                                  // 清空输出 frontier average，保证与 points 一一对应。

  for (auto &frontier : frontiers_) {                // 遍历当前帧所有有效 frontier，使用引用以便写入日志字段。
    if (frontier.viewpoints_.empty()) continue;      // 极端保护：没有候选 viewpoint 时跳过，正常有效 frontier 不会为空。

    const bool is_small_like =                       // 判断是否使用小区域代表点距离门槛。
        enable_region_aware_viewpoint_ &&            // 必须启用区域感知 viewpoint。
        (frontier.region_type_ == Frontier::REGION_TYPE::SMALL ||
         frontier.region_type_ == Frontier::REGION_TYPE::SMALL_GROUP); // small/group 都不再使用大区域硬距离门槛。

    const double min_dist = is_small_like ?           // 根据区域类型选择不同的最小 candidate 距离。
                                small_view_min_candidate_dist_ : // 小区域允许更近 viewpoint，避免为了小残留绕远。
                                min_candidate_dist_;             // 大区域保持原始 min_candidate_dist_ 逻辑。

    bool selected = false;                            // 标记是否找到满足距离条件的代表 viewpoint。
    int selected_index = -1;                          // 记录选中 viewpoint 在排序后 viewpoints_ 中的下标。
    Viewpoint selected_view = frontier.viewpoints_.front(); // 默认兜底使用排序第一的候选 viewpoint。

    for (int i = 0; i < static_cast<int>(frontier.viewpoints_.size()); ++i) { // 从排序后的候选 viewpoints 依次检查。
      const Viewpoint &view = frontier.viewpoints_[i]; // 当前候选 viewpoint。
      if ((view.pos_ - cur_pos).norm() < min_dist) {   // 如果 viewpoint 离当前无人机小于该区域对应距离门槛。
        continue;                                      // 跳过该候选，防止无意义贴近点；小区域门槛已经更低。
      }                                                // 距离检查结束。
      selected_view = view;                            // 保存第一个满足距离门槛的候选。
      selected_index = i;                              // 保存候选下标。
      selected = true;                                 // 标记已经选中。
      break;                                           // 只输出一个代表 viewpoint，与原始接口一致。
    }                                                  // 候选 viewpoint 遍历结束。

    if (!selected) {                                   // 如果所有候选都太近。
      selected_view = frontier.viewpoints_.front();    // 回退到排序第一的候选；大区域等价原始最高覆盖，小区域等价最优小区域评分。
      selected_index = 0;                              // 回退候选下标为 0。
    }                                                  // 回退结束。

    points.push_back(selected_view.pos_);              // 输出该 frontier 的代表 viewpoint 坐标。
    yaws.push_back(selected_view.yaw_);                // 输出该代表 viewpoint 的 yaw。
    averages.push_back(frontier.average_);             // 输出该 frontier 的 average，供后续模块使用。

    frontier.selected_viewpoint_index_ = selected_index;      // 记录选中 viewpoint 下标，供日志/调试使用。
    frontier.selected_viewpoint_score_ = selected_view.region_score_; // 记录区域感知评分。
    frontier.selected_group_gain_ = selected_view.group_gain_;        // 记录 group 覆盖收益。

    writeRegionAwareViewpointCsvRow(frontier, selected_view, selected_index, cur_pos, cur_yaw); // 写 CSV，记录真实当前 yaw。
  }                                                    // frontier 遍历结束。
}

void FrontierFinder::getViewpointsInfo(const Vector3d &cur_pos, const vector<int> &ids,
                                       const int &view_num, const double &max_decay,
                                       vector<vector<Eigen::Vector3d>> &points,
                                       vector<vector<double>> &yaws) {
  points.clear();                                    // 清空输出多候选 viewpoint 坐标。
  yaws.clear();                                      // 清空输出多候选 viewpoint yaw。

  for (auto id : ids) {                              // 遍历外部请求 refine 的 frontier id。
    for (auto frontier : frontiers_) {               // 扫描当前帧有效 frontier，id 只在当前帧有效。
      if (frontier.id_ != id) continue;              // id 不匹配则跳过。
      if (frontier.viewpoints_.empty()) continue;    // 没有候选 viewpoint 时跳过，正常不会发生。

      const bool is_small_like =                     // 判断该 frontier 是否使用小区域多候选筛选规则。
          enable_region_aware_viewpoint_ &&          // 必须启用区域感知 viewpoint。
          (frontier.region_type_ == Frontier::REGION_TYPE::SMALL ||
           frontier.region_type_ == Frontier::REGION_TYPE::SMALL_GROUP); // small/group 使用更低距离门槛。

      const double min_dist = is_small_like ?        // 根据区域类型设置 candidate 距离门槛。
                                  small_view_min_candidate_dist_ : // 小区域允许更近 viewpoint，便于快速处理残留。
                                  min_candidate_dist_;             // 大区域保持原始距离门槛。

      const int max_visib = std::max(1, maxVisibleNum(frontier));  // 计算候选最大可见数，至少为 1。
      const int visib_thresh = static_cast<int>(static_cast<double>(max_visib) * max_decay); // 保留原始 max_decay 语义。

      vector<Eigen::Vector3d> pts;                   // 当前 frontier 输出的多个候选 viewpoint 坐标。
      vector<double> ys;                              // 当前 frontier 输出的多个候选 viewpoint yaw。

      for (auto view : frontier.viewpoints_) {        // 遍历已经按区域类型排序的候选 viewpoints。
        if (static_cast<int>(pts.size()) >= view_num) break; // 达到请求数量后停止。
        if (view.visib_num_ <= visib_thresh) continue;       // 可见数低于 decay 阈值时跳过；不 break，因为小区域不按 visib 单调排序。
        if ((view.pos_ - cur_pos).norm() < min_dist) continue; // 距离当前无人机过近时跳过；小区域门槛更低。
        pts.push_back(view.pos_);                    // 保存候选 viewpoint 坐标。
        ys.push_back(view.yaw_);                      // 保存候选 viewpoint yaw。
      }                                               // 严格距离筛选结束。

      if (pts.empty()) {                              // 如果所有候选都因距离过近被过滤。
        for (auto view : frontier.viewpoints_) {      // 重新遍历排序后的候选 viewpoints。
          if (static_cast<int>(pts.size()) >= view_num) break; // 达到数量后停止。
          if (view.visib_num_ <= visib_thresh) continue;       // 仍然保留 visibility decay 门槛。
          pts.push_back(view.pos_);                  // 忽略距离门槛后保存候选坐标。
          ys.push_back(view.yaw_);                    // 忽略距离门槛后保存候选 yaw。
        }                                             // 回退遍历结束。
      }                                               // 回退结束。

      if (pts.empty()) {                              // 如果 visibility decay 也导致没有候选。
        const Viewpoint &view = frontier.viewpoints_.front(); // 使用排序第一候选兜底。
        pts.push_back(view.pos_);                    // 保存兜底坐标。
        ys.push_back(view.yaw_);                      // 保存兜底 yaw。
      }                                               // 兜底结束。

      points.push_back(pts);                          // 输出当前 frontier 的候选 viewpoint 列表。
      yaws.push_back(ys);                             // 输出当前 frontier 的候选 yaw 列表。
    }                                                 // 当前 id 对应 frontier 扫描结束。
  }                                                   // ids 遍历结束。
}

void FrontierFinder::getFrontiers(vector<vector<Eigen::Vector3d>> &clusters) {
  clusters.clear();
  for (auto frontier : frontiers_)
    clusters.push_back(frontier.cells_);
  // clusters.push_back(frontier.filtered_cells_);
}

void FrontierFinder::getFrontierRefreshStates(vector<uint8_t> &states) {
  states.clear();
  states.reserve(frontiers_.size());
  for (const auto &frontier : frontiers_) {
    states.push_back(frontier.refreshed_this_cycle_ ? 1 : 0);
  }
}

// Refresh: 导出每个当前 frontier 的剩余 refresh 周期；RViz/CSV 应直接使用该整数而不是 bool 状态。
void FrontierFinder::getFrontierRefreshAges(vector<int> &ages)
{
  ages.clear(); // Refresh: 每次按当前 frontiers_ 重新生成，避免残留上一轮数量。
  ages.reserve(frontiers_.size()); // Refresh: 预留当前 frontier 数量，保证输出与 frontiers_ 一一对应。
  for (const auto &frontier : frontiers_)
  {
    ages.push_back(frontier.refresh_age_); // Refresh: 输出真实 0..N 剩余次数，N=3/5 时 RViz 可直接看到对应数字。
  }
}

// FU-OR: 导出当前有效 Frontier 在本次真实 update 中缓存的 UNKNOWN seed。
// seed 严格复用 sixNeighbors()，但 getter 本身不再扫描 cells_ 或 voxel map。
void FrontierFinder::getFrontierUnknownSupportPoints(
    vector<vector<Vector3d>> &support_points,
    vector<int> &support_voxel_counts) {
  support_points.clear(); // 仅重建输出数组，不重新计算 seed。
  support_voxel_counts.clear(); // 与 support_points 一一对应。
  support_points.reserve(frontiers_.size()); // FU-RH: 按当前有效 frontier 数量预分配，避免循环内反复扩容。
  support_voxel_counts.reserve(frontiers_.size()); // FU-RH: 与当前 frontier 数量保持完全一致。

  for (const auto &frontier : frontiers_) { // FU-RH v1.5: 只读取 Frontier refresh 时已经生成的 seed 缓存。
    support_voxel_counts.push_back(
        static_cast<int>(frontier.unknown_support_points_.size()));
    support_points.push_back(frontier.unknown_support_points_);
  }
}

// FU-RH: 导出当前代表 viewpoint 的原始候选下标及其既有可见 frontier cells 数。
// FU-RH: 这些值用于解释目标选择，不改变 Region-aware / Virtual-attraction viewpoint 模块本身。
void FrontierFinder::getFrontierSelectedViewpointInfo(
    vector<int> &selected_indices,
    vector<int> &visible_frontier_cells) {
  selected_indices.clear(); // FU-RH: 清空上一轮结果，保证当前周期数据对齐。
  visible_frontier_cells.clear(); // FU-RH: 清空上一轮结果，保证当前周期数据对齐。
  selected_indices.reserve(frontiers_.size()); // FU-RH: 输出长度严格对应当前有效 frontier 数量。
  visible_frontier_cells.reserve(frontiers_.size()); // FU-RH: 输出长度严格对应当前有效 frontier 数量。

  for (const auto &frontier : frontiers_) { // FU-RH: 当前周期逐 frontier 输出代表 viewpoint 信息。
    const int selected_index = frontier.selected_viewpoint_index_; // FU-RH: 读取 getTopViewpointsInfoRegionAware() 已记录的代表 viewpoint 下标。
    selected_indices.push_back(selected_index); // FU-RH: 保存下标；-1 表示当前没有合法代表 viewpoint 记录。

    int visible_cells = -1; // FU-RH: -1 明确表示无法从当前代表 viewpoint 读取 visib_num_。
    if (selected_index >= 0 && selected_index < static_cast<int>(frontier.viewpoints_.size())) { // FU-RH: 只有下标合法时读取已有可见性。
      visible_cells = frontier.viewpoints_[selected_index].visib_num_; // FU-RH: 复用现有“可见 frontier cells 数”，不把它误写成 unknown 可见量。
    }
    visible_frontier_cells.push_back(visible_cells); // FU-RH: 保存诊断值，与 frontier 顺序一一对应。
  }
}

int FrontierFinder::getRefreshKeepCycles() const { // Refresh: 提供只读运行参数给 ExplorationManager CSV。
  return refresh_keep_cycles_; // Refresh: 返回代码内真正生效的 N，不依赖 ROS parameter server。
}

int FrontierFinder::getRefreshUpdateCycle() const { // Refresh: 提供统一 update cycle 编号给 RViz/CSV 分析。
  return refresh_update_cycle_; // Refresh: 该值每次 searchFrontiers() 自增一次。
}


void FrontierFinder::getDormantFrontiers(vector<vector<Vector3d>> &clusters) {
  clusters.clear();
  for (auto ft : dormant_frontiers_)
    clusters.push_back(ft.cells_);
}

void FrontierFinder::getTinyFrontiers(vector<vector<Eigen::Vector3d>> &clusters) {
  clusters.clear();
  for (auto frontier : tiny_frontiers_)
    clusters.push_back(frontier.expended_cells_);
  // clusters.push_back(frontier.filtered_cells_);
}

void FrontierFinder::getFrontiersVisibleNums(vector<int> &visib_nums) {
  visib_nums.clear();
  for (auto frontier : frontiers_)
    visib_nums.push_back(frontier.visib_num_);
}

void FrontierFinder::getDormantFrontiersVisibleNums(vector<int> &visib_nums) {
  visib_nums.clear();
  for (auto frontier : dormant_frontiers_)
    visib_nums.push_back(frontier.visib_num_);
}

void FrontierFinder::getFrontierBoxes(vector<pair<Eigen::Vector3d, Eigen::Vector3d>> &boxes) {
  boxes.clear();
  for (auto frontier : frontiers_) {
    Vector3d center = (frontier.box_max_ + frontier.box_min_) * 0.5;
    Vector3d scale = frontier.box_max_ - frontier.box_min_;
    boxes.push_back(std::make_pair(center, scale));
  }
}

void FrontierFinder::getFrontierFirstPCs(vector<Eigen::Vector2d> &pcs) {
  pcs.clear();
  for (auto ftr : frontiers_)
    pcs.push_back(ftr.first_pc_);
}

void FrontierFinder::getUpdateBBox(Vector3d &min, Vector3d &max) {
  min = update_bbox_min_;
  max = update_bbox_max_;
}

// Sample viewpoints around frontier's average position, check coverage to the
// frontier cells
void FrontierFinder::sampleViewpoints(Frontier &frontier) {
  CHECK_EQ(frontier.viewpoints_.size(), 0) << "Frontier already has viewpoints";
  frontier.visib_num_ = 0;

  std::vector<fast_planner::Viewpoint> viewpoints, viewpoints_near_occupied;
  // Evaluate sample viewpoints on circles, find ones that cover most cells
  for (double rc = candidate_rmin_, dr = (candidate_rmax_ - candidate_rmin_) / candidate_rnum_;
       rc <= candidate_rmax_ + 1e-3; rc += dr) {
    double candidate_dphi = candidate_dphi_;
    if (rc < 1.0)
      candidate_dphi = candidate_dphi_ * 2.0;
    for (double phi = -M_PI; phi < M_PI; phi += candidate_dphi) {
      const Vector3d sample_pos = frontier.average_ + rc * Vector3d(cos(phi), sin(phi), 0);

      // Qualified viewpoint is in bounding box and in safe region
      if (!map_server_->isInBox(sample_pos) ||
          map_server_->getOccupancy(sample_pos) == voxel_mapping::OccupancyType::OCCUPIED ||
          map_server_->getOccupancy(sample_pos) == voxel_mapping::OccupancyType::UNKNOWN ||
          isNearUnknown(sample_pos))
        continue;

      // Compute average yaw
      auto &cells = frontier.filtered_cells_;
      Eigen::Vector3d ref_dir = (cells.front() - sample_pos).normalized();
      double avg_yaw = 0.0;
      for (int i = 1; i < cells.size(); ++i) {
        Eigen::Vector3d dir = (cells[i] - sample_pos).normalized();
        double yaw = acos(dir.dot(ref_dir));
        if (ref_dir.cross(dir)[2] < 0)
          yaw = -yaw;
        avg_yaw += yaw;
      }
      avg_yaw = avg_yaw / cells.size() + atan2(ref_dir[1], ref_dir[0]);
      wrapYaw(avg_yaw);

      // Compute the fraction of covered and visible cells
      int visib_num = countVisibleCells(sample_pos, avg_yaw, cells);
      if (visib_num > frontier.visib_num_)
        frontier.visib_num_ = visib_num;

      if (visib_num > min_visib_num_) {
        Viewpoint vp = {sample_pos, avg_yaw, visib_num};

        // Check angle with first principal component within [60, 120] (DEPRECATED)
        // frontier first pc does not always follow the alignment of the frontier
        // Eigen::Vector3d dir = vp.pos_ - frontier.average_;
        // double angle =
        //     acos(dir.normalized().dot(Vector3d(frontier.first_pc_[0], frontier.first_pc_[1],
        //     0)));
        // if (angle < M_PI_2 - 0.4 * M_PI || angle > M_PI_2 + 0.4 * M_PI)
        //   continue;

        if (isNearOccupied(sample_pos))
          viewpoints_near_occupied.push_back(vp);
        else
          viewpoints.push_back(vp);

        // int gain = findMaxGainYaw(sample_pos, frontier, sample_yaw);
      }
      // }
    }
  }

  if (viewpoints.empty()) {
    // No qualified viewpoint, use the ones near occupied cells
    for (auto vp : viewpoints_near_occupied)
      viewpoints.push_back(vp);
  }

  if (viewpoints.size() <= 1) {
    frontier.viewpoints_ = viewpoints;
    return;
  }

  // hack code to bypass the viewpoint selection
  // for (int i = 0; i < viewpoints.size(); ++i) {
  //   frontier.viewpoints_.push_back(viewpoints[i]);
  // }
  // return;

  // Check each viewpoint if it covers enough unknown voxels
  vector<int> visib_nums;
  visib_nums.resize(viewpoints.size(), 0);
  for (int i = 0; i < viewpoints.size(); ++i) {
    const Viewpoint &vp = viewpoints[i];
    // cout << "vp: " << vp.pos_.transpose() << ", " << vp.yaw_ << ", " << vp.visib_num_ << endl;
    if (!map_server_->getTSDF()->isInMap(vp.pos_)) {
      continue;
    }

    const vector<Position> &voxels_cam = percep_utils_->cam_fov_voxels_;
    Eigen::Matrix3d R_wb;
    R_wb << cos(vp.yaw_), -sin(vp.yaw_), 0.0, sin(vp.yaw_), cos(vp.yaw_), 0.0, 0.0, 0.0, 1.0;

    // cout << "voxels_cam: " << voxels_cam.size() << endl;
    vector<Vector3d> voxels_world_unknown;
    for (const Position &p : voxels_cam) {

      Position p_w = R_wb * p + vp.pos_;
      if (!map_server_->getTSDF()->isInMap(p_w)) {
        // Find nearest point in box
        p_w = map_server_->getTSDF()->closestPointInMap(p_w, vp.pos_);
      }

      raycaster_->input(vp.pos_, p_w);
      VoxelIndex idx;
      bool blocked = false;
      while (raycaster_->nextId(idx)) {
        if (map_server_->getOccupancyGrid()->isInMap(idx) == false) {
          break;
        }

        if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
            voxel_mapping::OccupancyType::OCCUPIED) {
          blocked = true;
          break;
        }

        if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
            voxel_mapping::OccupancyType::UNKNOWN) {
          voxels_world_unknown.push_back(map_server_->getTSDF()->indexToPosition(idx));
        }
      }
      if (blocked)
        continue;
    }

    visib_nums[i] = voxels_world_unknown.size();
    // cout << "voxels_world_unknown: " << voxels_world_unknown.size() << endl;
    //  frontier.viewpoints_.push_back(vp);
  }

  // Calculate normal distribution of visib_nums
  double mean = 0.0;
  for (int i = 0; i < visib_nums.size(); ++i) {
    mean += visib_nums[i];
  }
  mean /= visib_nums.size();
  double sd = 0.0;
  for (int i = 0; i < visib_nums.size(); ++i)
    sd += (visib_nums[i] - mean) * (visib_nums[i] - mean);
  sd = sqrt(sd / visib_nums.size());

  // cout << "mean: " << mean << ", std: " << std << endl;
  // select viewpoints with visib_num > mean
  for (int i = 0; i < visib_nums.size(); ++i) {
    if (visib_nums[i] > mean + viewpoint_z_score_cutoff_ * sd) {
      frontier.viewpoints_.push_back(viewpoints[i]);
    }
  }

  if (viewpoints.size() > 0 && frontier.viewpoints_.size() == 0) {
    frontier.viewpoints_ = viewpoints;
  }
}

void FrontierFinder::sampleViewpoints3D(Frontier &frontier) {
  CHECK_EQ(frontier.viewpoints_.size(), 0) << "Frontier already has viewpoints";

  std::vector<fast_planner::Viewpoint> viewpoints, viewpoints_near_occupied;
  // Evaluate sample viewpoints on cylinders, find ones that cover most cells
  for (double viewpoint_height = frontier.average_.z() - 0.5;
       viewpoint_height <= frontier.average_.z() + 0.51; viewpoint_height += 0.5) {
    for (double rc = candidate_rmin_, dr = (candidate_rmax_ - candidate_rmin_) / candidate_rnum_;
         rc <= candidate_rmax_ + 1e-3; rc += dr) {
      double candidate_dphi = candidate_dphi_;
      if (rc < 1.0)
        candidate_dphi = candidate_dphi_ * 2.0;
      for (double phi = -M_PI; phi < M_PI; phi += candidate_dphi) {
        Vector3d sample_pos = frontier.average_ + rc * Vector3d(cos(phi), sin(phi), 0);
        sample_pos.z() = viewpoint_height;

        // Qualified viewpoint is in bounding box and in safe region
        if (!map_server_->isInBox(sample_pos) ||
            map_server_->getOccupancy(sample_pos) == voxel_mapping::OccupancyType::OCCUPIED ||
            map_server_->getOccupancy(sample_pos) == voxel_mapping::OccupancyType::UNKNOWN ||
            isNearUnknown(sample_pos))
          continue;

        // Compute average yaw
        auto &cells = frontier.filtered_cells_;
        Eigen::Vector3d ref_dir = (cells.front() - sample_pos).normalized();
        double avg_yaw = 0.0;
        for (int i = 1; i < cells.size(); ++i) {
          Eigen::Vector3d dir = (cells[i] - sample_pos).normalized();
          double yaw = acos(dir.dot(ref_dir));
          if (ref_dir.cross(dir)[2] < 0)
            yaw = -yaw;
          avg_yaw += yaw;
        }
        avg_yaw = avg_yaw / cells.size() + atan2(ref_dir[1], ref_dir[0]);
        wrapYaw(avg_yaw);

        // Compute the fraction of covered and visible cells
        int visib_num = countVisibleCells(sample_pos, avg_yaw, cells);
        if (visib_num > frontier.visib_num_)
          frontier.visib_num_ = visib_num;

        if (visib_num > min_visib_num_) {
          Viewpoint vp = {sample_pos, avg_yaw, visib_num};

          // Check angle with first principal component within [60, 120] (DEPRECATED)
          // frontier first pc does not always follow the alignment of the frontier
          // Eigen::Vector3d dir = vp.pos_ - frontier.average_;
          // double angle =
          //     acos(dir.normalized().dot(Vector3d(frontier.first_pc_[0], frontier.first_pc_[1],
          //     0)));
          // if (angle < M_PI_2 - 0.4 * M_PI || angle > M_PI_2 + 0.4 * M_PI)
          //   continue;

          if (isNearOccupied(sample_pos))
            viewpoints_near_occupied.push_back(vp);
          else
            viewpoints.push_back(vp);
          // frontier.viewpoints_.push_back(vp);

          // int gain = findMaxGainYaw(sample_pos, frontier, sample_yaw);
        }
        // }
      }
    }
  }
  if (viewpoints.empty()) {
    // No qualified viewpoint, use the ones near occupied cells
    for (auto vp : viewpoints_near_occupied)
      viewpoints.push_back(vp);
  }

  // // hack code to bypass the viewpoint selection
  // for (int i = 0; i < viewpoints.size(); ++i) {
  //   frontier.viewpoints_.push_back(viewpoints[i]);
  // }
  // return;

  // Check each viewpoint if it covers enough unknown voxels
  vector<int> visib_nums;
  visib_nums.resize(viewpoints.size(), 0);
  for (int i = 0; i < viewpoints.size(); ++i) {
    const Viewpoint &vp = viewpoints[i];
    // cout << "vp: " << vp.pos_.transpose() << ", " << vp.yaw_ << ", " << vp.visib_num_ << endl;
    if (!map_server_->getTSDF()->isInMap(vp.pos_)) {
      continue;
    }

    const vector<Position> &voxels_cam = percep_utils_->cam_fov_voxels_;
    Eigen::Matrix3d R_wb;
    R_wb << cos(vp.yaw_), -sin(vp.yaw_), 0.0, sin(vp.yaw_), cos(vp.yaw_), 0.0, 0.0, 0.0, 1.0;

    // cout << "voxels_cam: " << voxels_cam.size() << endl;
    vector<Vector3d> voxels_world_unknown;
    for (const Position &p : voxels_cam) {

      Position p_w = R_wb * p + vp.pos_;
      if (!map_server_->getTSDF()->isInMap(p_w)) {
        // Find nearest point in box
        p_w = map_server_->getTSDF()->closestPointInMap(p_w, vp.pos_);
      }

      raycaster_->input(vp.pos_, p_w);
      VoxelIndex idx;
      bool blocked = false;
      while (raycaster_->nextId(idx)) {
        if (map_server_->getOccupancyGrid()->isInMap(idx) == false) {
          // cout << "vp.pos_: " << vp.pos_.transpose() << endl;
          // cout << "p_w: " << p_w.transpose() << endl;
          // cout << "idx pos: " <<
          // map_server_->getTSDF()->indexToPosition(idx).transpose()
          //      << endl;
          // //  raycaster start and end
          // cout << "caster start pos: " << PathCostEvaluator::caster_->getStartPos().transpose()
          // << endl; cout << "caster start idx: " <<
          // PathCostEvaluator::caster_->getStartIndex().transpose() << endl; cout << "caster end
          // pos: " << PathCostEvaluator::caster_->getEndPos().transpose() << endl; cout << "caster
          // end idx: " << PathCostEvaluator::caster_->getEndIndex().transpose() << endl;
          // CHECK(false) << "idx: " << idx.transpose() << endl;
          break;
        }

        if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
            voxel_mapping::OccupancyType::OCCUPIED) {
          blocked = true;
          break;
        }

        if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
            voxel_mapping::OccupancyType::UNKNOWN) {
          voxels_world_unknown.push_back(map_server_->getTSDF()->indexToPosition(idx));
        }
      }
      if (blocked)
        continue;
    }

    visib_nums[i] = voxels_world_unknown.size();
    // cout << "voxels_world_unknown: " << voxels_world_unknown.size() << endl;
    //  frontier.viewpoints_.push_back(vp);
  }

  // Calculate normal distribution of visib_nums
  double mean = 0.0;
  for (int i = 0; i < visib_nums.size(); ++i) {
    mean += visib_nums[i];
  }
  mean /= visib_nums.size();
  double sd = 0.0;
  for (int i = 0; i < visib_nums.size(); ++i)
    sd += (visib_nums[i] - mean) * (visib_nums[i] - mean);
  sd = sqrt(sd / visib_nums.size());

  // cout << "mean: " << mean << ", std: " << std << endl;
  // select viewpoints with visib_num > mean
  for (int i = 0; i < visib_nums.size(); ++i) {
    if (visib_nums[i] > mean + viewpoint_z_score_cutoff_ * sd) {
      frontier.viewpoints_.push_back(viewpoints[i]);
    }
  }

  // cout << "viewpoints before: " << viewpoints.size() << endl;
  // cout << "viewpoints after: " << frontier.viewpoints_.size() << endl;
}

bool FrontierFinder::isFrontierCovered() {
  Vector3d update_min, update_max;
  map_server_->getTSDF()->getUpdatedBox(update_min, update_max);

  auto checkChanges = [&](const list<Frontier> &frontiers) {
    for (auto &ftr : frontiers) {
      if (!haveOverlap(ftr.box_min_, ftr.box_max_, update_min, update_max))
        continue;
      const int change_thresh = min_view_finish_fraction_ * ftr.cells_.size();
      int change_num = 0;
      for (auto cell : ftr.cells_) {
        Eigen::Vector3i idx;
        map_server_->getTSDF()->positionToIndex(cell, idx);
        if (!(knownfree(idx) && isNeighborUnknown(idx)) && ++change_num >= change_thresh)
          return true;
      }
    }
    return false;
  };

  if (checkChanges(frontiers_) || checkChanges(dormant_frontiers_))
    return true;

  return false;
}

bool FrontierFinder::isNearUnknown(const Eigen::Vector3d &pos) {
  const int vox_num = floor(min_candidate_clearance_ / resolution_);
  for (int x = -vox_num; x <= vox_num; ++x)
    for (int y = -vox_num; y <= vox_num; ++y)
      for (int z = -1; z <= 1; ++z) {
        Eigen::Vector3d vox;
        vox << pos[0] + x * resolution_, pos[1] + y * resolution_, pos[2] + z * resolution_;
        if (map_server_->getOccupancy(vox) == voxel_mapping::OccupancyType::UNKNOWN)
          return true;
      }
  return false;
}

bool FrontierFinder::isNearOccupied(const Eigen::Vector3d &pos) {
  const int vox_num = floor(min_candidate_occupied_clearance_ / resolution_);
  for (int x = -vox_num; x <= vox_num; ++x)
    for (int y = -vox_num; y <= vox_num; ++y)
      for (int z = -vox_num; z <= vox_num; ++z) {
        Eigen::Vector3d vox;
        vox << pos[0] + x * resolution_, pos[1] + y * resolution_, pos[2] + z * resolution_;
        if (map_server_->getOccupancy(vox) == voxel_mapping::OccupancyType::OCCUPIED)
          return true;
      }
  return false;
}

int FrontierFinder::countVisibleCells(const Eigen::Vector3d &pos, const double &yaw,
                                      const vector<Eigen::Vector3d> &cluster) {
  percep_utils_->setPose(pos, yaw);
  int visib_num = 0;
  Eigen::Vector3i idx;
  for (auto cell : cluster) {
    // Check if frontier cell is inside FOV
    if (!percep_utils_->insideFOV(cell))
      continue;

    // Check if frontier cell is visible (not occulded by obstacles)
    raycaster_->input(cell, pos);
    bool visib = true;
    while (raycaster_->nextId(idx)) {
      if (map_server_->getOccupancy(idx) == voxel_mapping::OccupancyType::OCCUPIED ||
          map_server_->getOccupancy(idx) == voxel_mapping::OccupancyType::UNKNOWN) {
        visib = false;
        break;
      }
    }
    if (visib)
      visib_num += 1;
  }
  return visib_num;
}

void FrontierFinder::downsample(const vector<Eigen::Vector3d> &cluster_in,
                                vector<Eigen::Vector3d> &cluster_out) {
  // downsamping cluster
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloudf(new pcl::PointCloud<pcl::PointXYZ>);
  for (auto cell : cluster_in)
    cloud->points.emplace_back(cell[0], cell[1], cell[2]);

  const double leaf_size = map_server_->getResolution() * down_sample_;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  sor.setInputCloud(cloud);
  sor.setLeafSize(leaf_size, leaf_size, leaf_size);
  sor.filter(*cloudf);

  // find the nearest voxel in the downsampled cluster
  for (auto &pt : cloudf->points) {
    VoxelIndex idx;
    Eigen::Vector3d pos(pt.x, pt.y, pt.z);
    map_server_->getTSDF()->positionToIndex(pos, idx);
    Position pos_out;
    map_server_->getTSDF()->indexToPosition(idx, pos_out);
    pt.x = pos_out[0];
    pt.y = pos_out[1];
    pt.z = pos_out[2];
  }

  cluster_out.clear();
  for (auto pt : cloudf->points)
    cluster_out.emplace_back(pt.x, pt.y, pt.z);
}

void FrontierFinder::wrapYaw(double &yaw) {
  while (yaw < -M_PI)
    yaw += 2 * M_PI;
  while (yaw > M_PI)
    yaw -= 2 * M_PI;
}

inline vector<Eigen::Vector3i> FrontierFinder::sixNeighbors(const Eigen::Vector3i &voxel) {
  vector<Eigen::Vector3i> neighbors(6);
  Eigen::Vector3i tmp;

  tmp = voxel - Eigen::Vector3i(1, 0, 0);
  neighbors[0] = tmp;
  tmp = voxel + Eigen::Vector3i(1, 0, 0);
  neighbors[1] = tmp;
  tmp = voxel - Eigen::Vector3i(0, 1, 0);
  neighbors[2] = tmp;
  tmp = voxel + Eigen::Vector3i(0, 1, 0);
  neighbors[3] = tmp;
  tmp = voxel - Eigen::Vector3i(0, 0, 1);
  neighbors[4] = tmp;
  tmp = voxel + Eigen::Vector3i(0, 0, 1);
  neighbors[5] = tmp;

  return neighbors;
}

inline vector<Eigen::Vector3i> FrontierFinder::tenNeighbors(const Eigen::Vector3i &voxel) {
  vector<Eigen::Vector3i> neighbors(10);
  Eigen::Vector3i tmp;
  int count = 0;

  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      if (x == 0 && y == 0)
        continue;
      tmp = voxel + Eigen::Vector3i(x, y, 0);
      neighbors[count++] = tmp;
    }
  }
  neighbors[count++] = tmp - Eigen::Vector3i(0, 0, 1);
  neighbors[count++] = tmp + Eigen::Vector3i(0, 0, 1);
  return neighbors;
}

inline vector<Eigen::Vector3i> FrontierFinder::allNeighbors(const Eigen::Vector3i &voxel) {
  vector<Eigen::Vector3i> neighbors(26);
  Eigen::Vector3i tmp;
  int count = 0;
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      for (int z = -1; z <= 1; ++z) {
        if (x == 0 && y == 0 && z == 0)
          continue;
        tmp = voxel + Eigen::Vector3i(x, y, z);
        neighbors[count++] = tmp;
      }
  return neighbors;
}

inline bool FrontierFinder::isNeighborUnknown(const Eigen::Vector3i &voxel) {
  // At least one neighbor is unknown
  auto nbrs = sixNeighbors(voxel);
  for (auto nbr : nbrs) {
    if (map_server_->getOccupancy(nbr) == voxel_mapping::OccupancyType::UNKNOWN)
      return true;
  }
  return false;
}

inline int FrontierFinder::toadr(const Eigen::Vector3i &idx) {
  return map_server_->getTSDF()->indexToAddress(idx);
}

inline bool FrontierFinder::knownfree(const Eigen::Vector3i &idx) {
  return map_server_->getOccupancy(idx) == voxel_mapping::OccupancyType::FREE;
}

void FrontierFinder::setCellHeights(const vector<double> &cell_heights) {
  cell_heights_ = cell_heights;
}

} // namespace fast_planner
