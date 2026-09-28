#ifndef _FRONTIER_FINDER_H_
#define _FRONTIER_FINDER_H_

#include <cstdint>
#include <list>
#include <memory>     // std::shared_ptr / std::unique_ptr，用于保持原始模块接口。
#include <string>     // std::string，用于区域类型字符串和 CSV 日志路径。
#include <utility>    // std::pair，用于 frontier bbox 输出。
#include <vector>     // std::vector，用于 frontier 点集、候选 viewpoint 和日志输出。

#include <Eigen/Eigen>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/ros.h>

#include "perception_utils/perception_utils.h"
#include "raycast/raycast.h"
#include "voxel_mapping/map_server.h"

using Eigen::Vector3d;
using std::list;
using std::pair;
using std::shared_ptr;
using std::unique_ptr;
using std::vector;
using std::string;

using namespace fast_planner;
using namespace voxel_mapping;

namespace fast_planner {
// Viewpoint to cover a frontier cluster
struct Viewpoint {
  Viewpoint()
      : pos_(Vector3d::Zero()),             // 默认位置为零向量，防止未初始化点被日志或排序读取。
        yaw_(0.0),                          // 默认 yaw 为 0，保持原始 FALCON 的 yaw-only viewpoint 表达方式。
        visib_num_(0),                      // 默认可见 frontier cell 数为 0。
        region_score_(0.0),                 // 默认区域感知评分为 0，后续 sortViewpointsByRegionType() 会覆盖。
        group_gain_(0),                     // 默认 group gain 为 0，只有 small_group 才可能更新。
        virtual_angle_error_(0.0),          // 默认虚拟引力点角度误差为 0，禁用虚拟排序时不影响原逻辑。
        virtual_range_error_(0.0),          // 默认观测距离误差为 0，禁用虚拟排序时不影响原逻辑。
        virtual_range_(0.0),                // 默认 viewpoint-frontier 距离为 0，仅用于日志。
        virtual_visibility_ratio_(0.0),     // 默认可见性比例为 0，后续由已有 visib_num_ 归一化得到。
        virtual_desired_yaw_(0.0),          // 默认虚拟点看向 frontier 的 yaw 为 0，仅用于日志。
        virtual_visible_enough_(true) {}    // 默认通过 visibility gate，避免禁用虚拟排序时误伤候选。

  Viewpoint(const Vector3d &pos, const double &yaw, const int &visib_num)
      : pos_(pos),                          // 候选 viewpoint 的三维位置，直接来自 sampleViewpoints()/sampleViewpoints3D()。
        yaw_(yaw),                          // 候选 viewpoint 的观测 yaw，已经和 visib_num_ 对应，后续不能随意改。
        visib_num_(visib_num),              // 该 yaw 下通过 FOV/raycast 检查得到的可见 frontier cell 数。
        region_score_(0.0),                 // 区域感知评分初始化为 0，后续统一计算。
        group_gain_(0),                     // group gain 初始化为 0，后续统一计算。
        virtual_angle_error_(0.0),          // 虚拟引力点角度误差初始化为 0。
        virtual_range_error_(0.0),          // 观测距离误差初始化为 0。
        virtual_range_(0.0),                // viewpoint-frontier 距离初始化为 0。
        virtual_visibility_ratio_(0.0),     // 可见性比例初始化为 0。
        virtual_desired_yaw_(0.0),          // 虚拟期望 yaw 初始化为 0。
        virtual_visible_enough_(true) {}    // 默认通过 visibility gate，后续由 updateVirtualAttractionMetrics() 覆盖。

  Vector3d pos_;                  // 候选 viewpoint 的三维空间位置；原始项目虽然用 yaw-only 相机，但位置仍是 Vector3d。
  double yaw_;                    // 候选 viewpoint 的观测朝向；由采样函数基于 frontier.filtered_cells_ 计算，不能在排序阶段重算。

  int visib_num_;                 // 候选 viewpoint 可见 frontier cells 数量；已经通过 insideFOV + raycast 得到，排序阶段只复用。

  double region_score_;           // 原区域感知评分；保留用于回退和日志，不作为虚拟引力点重复路径/FOV计算。
  int group_gain_;                // 该 viewpoint 能顺便覆盖的同组小 frontier 数量；只对 small_group 有实际意义。

  double virtual_angle_error_;      // 虚拟引力点排序主指标：候选 yaw 与“虚拟点看 frontier yaw”的差，越小越符合引力方向。
  double virtual_range_error_;      // 虚拟引力点排序次指标：候选距离 frontier 的观测半径与推荐半径的差，避免选太近或太远。
  double virtual_range_;            // 候选 viewpoint 到 frontier.average_ 的三维距离，仅用于日志解释。
  double virtual_visibility_ratio_; // 候选 visib_num_ / frontier.visib_num_，完全复用采样阶段已有可见性结果。
  double virtual_desired_yaw_;      // 虚拟引力点 A 看向 frontier.average_ 的 yaw，仅用于日志和调试。
  bool virtual_visible_enough_;     // true 表示该候选保留了足够可见性；false 只在所有更优项缺失时作为后备。
};

// A frontier cluster, the viewpoints to cover it
struct Frontier {
  enum class REGION_TYPE { LARGE = 0, SMALL = 1, SMALL_GROUP = 2, DORMANT = 3 }; // 当前帧 frontier 的区域类型；只用于本帧评价，不作为跨帧 ID。

  // TODO: Unique ID of the frontier: timestamp + average position + size
  unsigned int unqiue_id_;
  // Idx of cluster
  int id_;

  // Refresh: Frontier Refresh State；true 表示 refresh_age_ 仍大于 0，因此该 frontier 仍处在短期 refresh 记忆窗口内。
  bool refreshed_this_cycle_ = false; // Refresh: 等价于 refresh_age_ > 0；FU-RH 仅将它作为 tie-break/诊断信息。

  // Refresh: refresh_age_ 表示“还剩多少个 frontier update cycle 有效”，而不是已经过去了多少轮。
  int refresh_age_ = 0; // Refresh: 新/重构 frontier 从 refresh_keep_cycles_ 开始，未变化旧 frontier 每次 searchFrontiers() 递减 1。


  // Complete voxels belonging to the cluster
  vector<Vector3d> cells_;
  // FU-RH v1.5: UNKNOWN six-neighbor seeds captured once while the Frontier
  // geometry is created/refreshed.  The planner reads this cache directly and
  // never rescans every Frontier cell during each planning call.
  vector<Vector3d> unknown_support_points_;
  vector<Vector3d> expended_cells_;
  // down-sampled voxels filtered by voxel grid filter
  vector<Vector3d> filtered_cells_;
  // Average position of all voxels
  Vector3d average_;
  // Viewpoints that can cover the cluster
  vector<Viewpoint> viewpoints_;
  // Bounding box of cluster, center & 1/2 side length
  Vector3d box_min_, box_max_;
  // Path and cost from this cluster to other clusters
  list<vector<Vector3d>> paths_;
  list<double> costs_;

  Eigen::Vector2d first_pc_;
  int visib_num_;

  REGION_TYPE region_type_ = REGION_TYPE::LARGE; // 区域类型；默认按大区域处理，避免未分类时误触发小区域策略。
  int point_num_ = 0;                             // frontier 原始 cells 数量；用于小区域判别和日志。
  double bbox_diag_ = 0.0;                        // frontier bbox 对角线长度；用于判断是否小于 FOV 可一次覆盖。
  int small_group_id_ = -1;                       // 小区域集中探索 group id；-1 表示没有归入 group。
  int small_group_size_ = 1;                      // 当前 group 中 frontier 数；单独小区域为 1。
  bool is_groupable_small_ = false;               // true 表示该 small frontier 可以和至少一个附近 small frontier 一起探索。
  int selected_viewpoint_index_ = -1;             // getTopViewpointsInfo 最终输出的代表 viewpoint 在 viewpoints_ 中的下标。
  double selected_viewpoint_score_ = 0.0;         // 最终代表 viewpoint 的区域感知评分；用于 CSV 日志分析。
  int selected_group_gain_ = 0;                   // 最终代表 viewpoint 的 group 覆盖收益；用于判断集中探索是否生效。
};

class FrontierFinder {
public:
  typedef shared_ptr<FrontierFinder> Ptr;
  typedef shared_ptr<const FrontierFinder> ConstPtr;

  FrontierFinder(ros::NodeHandle &nh, const shared_ptr<MapServer> &map_server);
  ~FrontierFinder();

  void searchFrontiers();
  void computeFrontiersToVisit();

  // computeFrontiersToVisitRegionAware：区域感知版 frontier viewpoint 更新入口。
  // cur_pos：当前无人机位置，用于小区域 viewpoint 的到达距离、运动方向和 group 评分。
  // cur_yaw：当前无人机 yaw，用于小区域 viewpoint 的少转头评分；大区域仍保持原始可见性排序。
  void computeFrontiersToVisitRegionAware(const Vector3d &cur_pos, const double &cur_yaw);

  void getFrontiers(vector<vector<Vector3d>> &clusters);

  // Refresh: 按当前 frontiers_ 顺序导出 refresh bool；当前轮 id 只用于本轮候选索引，不承担跨轮身份。
  void getFrontierRefreshStates(vector<uint8_t> &states); // Refresh: 每项等于 (refresh_age_ > 0)，供当前可视化/诊断读取。
  // Refresh: 按当前 frontiers_ 顺序导出剩余 refresh 周期，供 RViz 与 CSV 直接显示真实计数。
  void getFrontierRefreshAges(vector<int> &ages); // Refresh: 输出 0..refresh_keep_cycles_，不是 bool 0/1。
  // FU-RH v1.5: 直接导出 Frontier 构建/刷新时已经保存的 UNKNOWN seed；
  // 不在规划调用内重新遍历 cells_。输出顺序与当前 frontiers_ 一致。
  void getFrontierUnknownSupportPoints(vector<vector<Vector3d>> &support_points,
                                       vector<int> &support_voxel_counts);

  // FU-RH: 导出当前代表 viewpoint 在 frontier.viewpoints_ 中的下标，以及其 visib_num_。
  // FU-RH: visib_num_ 的现有语义是“可见 frontier cells 数”，不是 unknown voxel 数；这里只用于 CSV 诊断。
  void getFrontierSelectedViewpointInfo(vector<int> &selected_indices,
                                        vector<int> &visible_frontier_cells);
  int getRefreshKeepCycles() const; // Refresh: 返回代码内配置的 refresh 生命周期，用于日志核对运行值。
  int getRefreshUpdateCycle() const; // Refresh: 返回 searchFrontiers() 已执行次数，用于 CSV 对齐更新轮次。
  void getDormantFrontiers(vector<vector<Vector3d>> &clusters);
  void getTinyFrontiers(vector<vector<Vector3d>> &clusters);
  void getFrontiersVisibleNums(vector<int> &visib_nums);
  void getDormantFrontiersVisibleNums(vector<int> &visib_nums);
  void getFrontierBoxes(vector<pair<Vector3d, Vector3d>> &boxes);

  // getFrontierRegionTypes：输出每个当前有效 frontier 的区域类型，0=large，1=small，2=small_group，3=dormant。
  void getFrontierRegionTypes(vector<int> &region_types);

  // getFrontierRegionScalars：输出每个当前有效 frontier 的点数和 bbox 对角线，供 ExplorationData、CSV 与区域消融分析使用。
  void getFrontierRegionScalars(vector<int> &point_nums, vector<double> &bbox_diags);

  // getFrontierSmallGroupInfo：输出每个当前有效 frontier 的小区域 group id 和 group size，供区域感知 viewpoint 与日志分析使用。
  void getFrontierSmallGroupInfo(vector<int> &group_ids, vector<int> &group_sizes);

  // Get viewpoint with highest coverage for each frontier
  void getTopViewpointsInfo(const Vector3d &cur_pos, vector<Vector3d> &points, vector<double> &yaws,
                            vector<Vector3d> &averages);

  // getTopViewpointsInfoRegionAware：区域感知版代表 viewpoint 输出；接口仍输出 points/yaws/averages。
  // cur_pos：当前无人机位置；cur_yaw：当前无人机 yaw，用于小区域少转头日志和距离门槛。
  void getTopViewpointsInfoRegionAware(const Vector3d &cur_pos, const double &cur_yaw,
                                       vector<Vector3d> &points, vector<double> &yaws,
                                       vector<Vector3d> &averages);
  // Get several viewpoints for a subset of frontiers
  void getViewpointsInfo(const Vector3d &cur_pos, const vector<int> &ids, const int &view_num,
                         const double &max_decay, vector<vector<Vector3d>> &points,
                         vector<vector<double>> &yaws);
  void getFrontierFirstPCs(vector<Eigen::Vector2d> &pcs);
  void getUpdateBBox(Vector3d &min, Vector3d &max);

  void setCellHeights(const vector<double> &cell_heights);
  bool isFrontierCovered();
  void wrapYaw(double &yaw);

  shared_ptr<PerceptionUtils> percep_utils_;
  unique_ptr<RayCaster> raycaster_;

private:
  void splitLargeFrontiers(list<Frontier> &frontiers);
  bool splitHorizontally(Frontier &frontier, list<Frontier> &splits);
  bool isFrontierChanged(const Frontier &ft);
  bool haveOverlap(const Vector3d &min1, const Vector3d &max1, const Vector3d &min2,
                   const Vector3d &max2);
  void computeFrontierInfo(Frontier &frontier);
  // FU-OR v1.5: 每个真实 Frontier update 周期刷新一次六邻域 UNKNOWN seed。
  // 规划重试只读取缓存，既避免高频 voxel 扫描，也避免保留已探索的陈旧 seed。
  void refreshFrontierUnknownSupport(Frontier &frontier);
  void downsample(const vector<Vector3d> &cluster_in, vector<Vector3d> &cluster_out);
  void sampleViewpoints(Frontier &frontier);
  void sampleViewpoints3D(Frontier &frontier);

  // initRegionAwareViewpointCsv：初始化小区域/集中区域 viewpoint 选择日志文件；失败不影响主规划。
  void initRegionAwareViewpointCsv();

  // writeRegionAwareViewpointCsvRow：每个有效 frontier 输出一行代表 viewpoint 选择日志。
  // frontier：当前帧已经分类和排序后的 frontier；selected_view：最终输出到 ed_->points_ 的代表 viewpoint。
  // selected_index：selected_view 在 frontier.viewpoints_ 中的下标；cur_pos/cur_yaw 用于记录当前状态。
  void writeRegionAwareViewpointCsvRow(const Frontier &frontier, const Viewpoint &selected_view,
                                       const int &selected_index, const Vector3d &cur_pos,
                                       const double &cur_yaw);

  // computeFrontierRegionAttributes：根据 frontier 点数和 bbox 尺寸判别 large/small 基础类型。
  void computeFrontierRegionAttributes(Frontier &frontier);

  // buildSmallFrontierGroups：在当前有效 frontier 集合内建立小区域集中探索 group。
  void buildSmallFrontierGroups();

  // sortViewpointsByRegionType：根据 large/small/small_group 使用不同标准重新排序候选 viewpoints。
  void sortViewpointsByRegionType(const Vector3d &cur_pos, const double &cur_yaw);

  // scoreViewpointByRegionType：计算原区域感知评分，返回值越小越优；虚拟引力点排序只复用该分数作为回退日志，不重复 FOV/raycast。
  double scoreViewpointByRegionType(const Frontier &frontier, const Viewpoint &view,
                                    const Vector3d &cur_pos, const double &cur_yaw,
                                    int &group_gain) const;

  // buildVirtualAttractionPoint：构造当前 frontier 对应的虚拟引力点 A；第一版严格跟随原始项目 yaw-only/水平环采样习惯。
  Vector3d buildVirtualAttractionPoint(const Frontier &frontier, const Vector3d &cur_pos,
                                       const double &cur_yaw) const;

  // virtualPreferredViewDistance：返回虚拟排序推荐观测半径；默认使用原始 candidate_rmin/candidate_rmax 的中值。
  double virtualPreferredViewDistance() const;

  // virtualVisibleKeepRatio：返回当前 frontier 类型对应的可见性保留比例；只使用已有 visib_num_，不重算可见性。
  double virtualVisibleKeepRatio(const Frontier &frontier) const;

  // isVirtualAttractionEnabledForFrontier：判断当前 frontier 是否启用虚拟引力点排序。
  bool isVirtualAttractionEnabledForFrontier(const Frontier &frontier) const;

  // updateVirtualAttractionMetrics：给单个候选填充虚拟引力点排序指标；不改 yaw，不改 visib_num，不跑 A*/raycast。
  void updateVirtualAttractionMetrics(const Frontier &frontier, Viewpoint &view,
                                      const Vector3d &cur_pos, const double &cur_yaw) const;

  // viewpointGroupCoverageGain：估计一个小区域 viewpoint 可顺便覆盖多少同组 small frontier。
  int viewpointGroupCoverageGain(const Frontier &frontier, const Viewpoint &view) const;

  // canViewpointCoverFrontierAverage：轻量判断 viewpoint 的 yaw/FOV/距离是否能覆盖某个 frontier average。
  bool canViewpointCoverFrontierAverage(const Viewpoint &view, const Vector3d &frontier_average) const;

  // canSmallFrontiersBeGrouped：判断两个 small frontier 是否适合集中探索，第一版只用几何/FOV，不额外跑 A*。
  bool canSmallFrontiersBeGrouped(const Frontier &frontier_a, const Frontier &frontier_b) const;

  // bboxDistance：计算两个 frontier bbox 的最小间隔距离；重叠时为 0。
  double bboxDistance(const Frontier &frontier_a, const Frontier &frontier_b) const;

  // maxVisibleNum：返回当前 frontier 候选 viewpoints 中的最大 visib_num，用于 visibility 门槛归一化。
  int maxVisibleNum(const Frontier &frontier) const;

  // normalizeYawLocal：把 yaw 规整到 [-pi, pi]，避免 yaw 差比较时跨越 pi 产生跳变。
  static double normalizeYawLocal(double yaw);

  // yawDiffLocal：计算两个 yaw 的最小绝对角差，范围 [0, pi]。
  static double yawDiffLocal(double yaw1, double yaw2);

  // regionTypeToString：把区域类型转成日志字符串。
  static std::string regionTypeToString(const Frontier::REGION_TYPE &type);

  bool isNearUnknown(const Vector3d &pos);
  bool isNearOccupied(const Vector3d &pos);
  int countVisibleCells(const Vector3d &pos, const double &yaw, const vector<Vector3d> &cluster);
  vector<Eigen::Vector3i> sixNeighbors(const Eigen::Vector3i &voxel);
  vector<Eigen::Vector3i> tenNeighbors(const Eigen::Vector3i &voxel);
  vector<Eigen::Vector3i> allNeighbors(const Eigen::Vector3i &voxel);
  bool isNeighborUnknown(const Eigen::Vector3i &voxel);
  void expandFrontier(const Eigen::Vector3i &first /* , const int& depth, const int& parent_id */);

  // Wrapper of sdf map
  int toadr(const Eigen::Vector3i &idx);
  bool knownfree(const Eigen::Vector3i &idx);

  // Data
  vector<bool> frontier_flag_;
  list<Frontier> frontiers_, dormant_frontiers_, tmp_frontiers_;
  list<Frontier> tiny_frontiers_;
  vector<int> removed_ids_;
  list<Frontier>::iterator first_new_ftr_;
  Frontier next_frontier_;
  Position update_bbox_min_, update_bbox_max_;

  // Params
  int cluster_min_;
  double cluster_size_xy_, cluster_size_z_;
  double candidate_rmax_, candidate_rmin_, candidate_dphi_, min_candidate_dist_,
      min_candidate_clearance_, min_candidate_occupied_clearance_;
  int down_sample_;
  double min_view_finish_fraction_, resolution_;
  int min_visib_num_, candidate_rnum_;
  double ground_height_, ground_offset_;
  double viewpoint_z_score_cutoff_;
  double cell_height_clearance_;
  vector<double> cell_heights_;

  // ========================== 小区域 / 集中区域 viewpoint 评价参数 ==========================
  bool enable_region_aware_viewpoint_ = true;          // true：启用大小区域分类和小区域 motion-aware viewpoint 排序。
  bool region_viewpoint_enable_csv_ = true;            // true：输出每帧每个 frontier 的区域类型和代表 viewpoint 选择日志。
  int small_frontier_point_thresh_ = 25;               // frontier cells 数量小于等于该值时，可判为小区域。
  double small_frontier_bbox_diag_thresh_ = 1.5;       // frontier bbox 对角线小于等于该值时，可判为小区域。
  double small_view_min_candidate_dist_ = 0.20;        // 小区域代表 viewpoint 的最小距离门槛，低于原始 min_candidate_dist_。
  double small_view_min_vis_ratio_ = 0.75;             // 小区域候选 viewpoint 至少保留最大可见数的该比例，否则 visibility_loss 增大。
  double small_view_dist_weight_ = 0.35;               // 小区域 viewpoint 到当前无人机距离代价权重。
  double small_view_yaw_weight_ = 0.35;                // 小区域 viewpoint 观测 yaw 与当前 yaw 差值权重。
  double small_view_move_weight_ = 0.25;               // 小区域 current->viewpoint 运动方向与当前 yaw 差值权重。
  double small_view_vis_weight_ = 0.20;                // 小区域 visibility 不达标惩罚权重。
  double small_view_group_weight_ = 0.50;              // 小区域能顺带覆盖同组 frontier 的奖励权重。
  double small_group_avg_dist_ = 2.5;                  // 两个 small frontier average 距离低于该值时允许进入 group 候选。
  double small_group_bbox_dist_ = 1.0;                 // 两个 small frontier bbox 间隔低于该值时允许进入 group 候选。
  double small_group_yaw_thresh_ = 0.8;                // viewpoint 看向另一个 small frontier average 的最大 yaw 偏差。
  double small_group_view_range_ = 4.5;                // 集中探索 viewpoint 允许覆盖同组 frontier average 的最大距离。
  int small_group_max_view_check_ = 8;                 // pairwise group 判断最多检查每个 frontier 前多少个候选 viewpoint，控制计算量。

  // ========================== Virtual-Attraction Guided Viewpoint Selection 参数 ==========================
  bool enable_virtual_attraction_viewpoint_ = true;      // true：启用虚拟引力点排序；false：完全回到原区域感知排序。
  bool virtual_apply_large_ = true;                      // true：large frontier 也受虚拟引力点排序影响，但仍受可见性比例约束。
  bool virtual_apply_small_ = true;                      // true：small frontier 受虚拟引力点排序影响。
  bool virtual_apply_small_group_ = true;                // true：small_group frontier 受虚拟引力点排序影响，并保留 group_gain tie-break。
  double virtual_attraction_dist_ = 0.3;                 // 虚拟引力点 A 距离当前无人机的水平距离，单位 m。
  double virtual_visible_keep_ratio_large_ = 0.75;       // large 候选至少保留最大可见数的比例，避免角度好但看不清。
  double virtual_visible_keep_ratio_small_ = 0.60;       // small 候选的可见性保留比例，允许小残留为顺路牺牲少量可见性。
  double virtual_visible_keep_ratio_group_ = 0.55;       // small_group 候选的可见性保留比例，给 group_gain 留出空间。
  double virtual_angle_tie_thresh_ = 0.174533;           // 角度差小于该值时认为几乎一样；默认 10 度。
  double virtual_range_tie_thresh_ = 0.30;               // 观测半径误差小于该值时认为几乎一样，单位 m。
  double virtual_preferred_view_dist_ = -1.0;            // 推荐观测半径；<=0 时使用 (candidate_rmin_+candidate_rmax_)/2。

  std::string region_viewpoint_csv_path_;              // viewpoint CSV 日志路径；记录虚拟引力点排序与当前 refresh 状态。
  bool region_viewpoint_csv_initialized_ = false;      // CSV 是否成功初始化；失败时只关闭日志，不影响规划。


  // Refresh: 直接在代码中设置 refresh 生命周期；当前不从 ROS/YAML 覆盖，修改此值即可做 N=1/3/5 实验。
  int refresh_keep_cycles_ = 3; // Refresh: N=3 时新/重构 frontier 在产生轮、后续第1轮、后续第2轮保持 true，第3轮变 false。
  int refresh_update_cycle_ = 0; // Refresh: 每调用一次 searchFrontiers() 加 1，明确记录 frontier update cycle。

  // Utils
  MapServer::Ptr map_server_;
};

} // namespace fast_planner
#endif
