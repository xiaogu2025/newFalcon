#ifndef _ELLIPSE_OPPORTUNITY_WAYPOINT_INSERTER_H_  // 头文件保护：防止该头文件被重复包含。
#define _ELLIPSE_OPPORTUNITY_WAYPOINT_INSERTER_H_  // 定义头文件保护宏。

#include <Eigen/Eigen>  // Eigen::Vector3d 等线性代数类型。
#include <cmath>        // M_PI、std::fabs、std::atan2 等数学函数。
#include <map>          // std::map，用于记录拒绝原因统计。
#include <memory>       // std::shared_ptr / std::unique_ptr。
#include <string>       // std::string，用于调试摘要和拒绝原因。
#include <vector>       // std::vector，用于路径、frontier cluster、候选列表。

#include <ros/ros.h>  // ROS 基础头文件，保持和原始 FALCON 工程风格一致。

#include "pathfinding/astar.h"         // Astar：直接复用原始 FALCON 的 A* 搜索器。
#include "raycast/raycast.h"           // RayCaster：用于 viewpoint 到 frontier cell 的可见性检查。
#include "voxel_mapping/map_server.h"  // MapServer：用于查询 FREE/OCCUPIED/UNKNOWN 和地图边界。

namespace fast_planner {  // 使用原始 FALCON/FAST-Planner 的统一命名空间。

/**
 * @brief EOWI：Elliptic Opportunity Waypoint Insertion，椭圆机会 waypoint 插入模块。
 *
 * 这个类只做“机会点选择”，不做轨迹发布，也不直接修改 planner_manager_->local_data_。
 * 它接收 ExplorationManager 已经准备好的 base_local_path，避免重复搜索 current_pos->goal_pos 的 A*。
 * 它只复用原始 FrontierFinder 已经生成的 frontier viewpoint，不再自己额外采样 viewpoint。
 * 它把候选分成两类：
 *   1) position insert：需要改变位置，输出 inserted_waypoints 和 merged_astar_path；
 *   2) yaw-only：base path 已经贴近 viewpoint，只增加 yaw 约束，不改变 position path。
 */
class EllipseOpportunityWaypointInserter {
public:  // 对外类型和接口。
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW  // Eigen 对齐宏：类中含 Eigen::Vector3d，动态分配时必须对齐。

  using Vector3d = Eigen::Vector3d;                    // 简写：空间点统一使用 Eigen::Vector3d。
  using MapServerPtr = voxel_mapping::MapServer::Ptr;  // 简写：地图服务器指针类型。

  /**
   * @brief EOWI 参数集合。
   *
   * 这版参数只保留正式接入需要的内容，删除了 callback、直线 fallback、备用 viewpoint 采样等冗余逻辑。
   */
  struct Params {
    int max_input_clusters = 80;                     // 每轮最多处理多少个 frontier cluster，防止极端情况下计算过大。
    double ellipse_ratio = 1.40;                     // 椭圆机会范围：|x-p0|+|x-pg| <= ellipse_ratio*|pg-p0|。
    double corridor_width_ratio = 0.25;              // 路径走廊半宽比例，越大允许越偏的机会点。
    double corridor_min_width = 1.50;                // 路径走廊最小半宽，避免短路径时过窄。
    double corridor_max_width = 5.00;                // 路径走廊最大半宽，避免长路径时过宽。
    double min_cluster_inside_ellipse_ratio = 0.35;  // cluster 内至少多少比例点要落入椭圆，避免只因中心落入而误选长条区域。
    double min_progress_on_main_line = 0.03;         // cluster 在主路径投影太靠近起点时跳过，减少重规划后追旧点。
    double max_progress_on_main_line = 0.97;         // cluster 在主路径投影太靠近终点时跳过，避免和主目标重复。
    double min_base_path_length = 2.0;               // base path 太短时不做 EOWI，避免短轨迹抖动。

    int min_cluster_cells = 6;                       // cluster 太小视为噪声。
    int max_cluster_cells = 2500;                    // cluster 太大说明是主探索区域，不适合作为机会插点。
    double max_major_span = 5.0;                     // PCA 主轴最大跨度，用于过滤过长区域。
    double max_minor_span = 2.2;                     // PCA 短轴最大跨度，用于替代不稳定的 sensor_width 判断。
    double max_z_span = 1.2;                         // z 方向跨度上限，避免把高度变化大的区域塞入局部路径。
    double min_dist_to_start = 0.80;                 // cluster 中心距离起点太近时跳过。
    double min_dist_to_goal = 0.80;                  // cluster 中心距离终点太近时跳过。
    double single_detour_ratio = 1.45;               // 单个 viewpoint 的欧氏绕路粗筛上限。

    double occupied_clearance = 0.35;                // viewpoint 周围障碍物安全距离。
    double sensor_max_range = 4.5;                   // 简化可见性检查的最大感知距离。
    double sensor_min_range = 0.35;                  // 简化可见性检查的最小感知距离。
    double horizontal_fov = 1.57079632679;           // 简化水平 FOV，默认 90 度。
    int max_visibility_eval_cells = 180;             // 可见性最多评估多少个 cluster cell，控制 raycast 开销。
    int min_visible_cells = 4;                       // 至少可见多少个 cell 才接受该 viewpoint。
    double min_visible_ratio = 0.08;                 // 至少可见多少比例才接受该 viewpoint。

    double max_vel = 2.0;                            // 近似原始 FALCON 时间分配的最大线速度。
    double max_acc = 2.0;                            // 近似原始 FALCON 时间分配的最大线加速度。
    double max_yaw_rate = 1.57;                      // yaw 速度上限，建议接 PathCostEvaluator::yd_。
    double time_budget_ratio = 1.25;                 // EOWI 后估计时间不得超过 base_time 的比例，第一版保守用 1.25。
    double waypoint_time_penalty = 0.0;              // 中间 position waypoint 额外惩罚，默认 0，尽量贴近原始逻辑。
    double min_waypoint_separation = 0.80;           // 起点、插点、终点之间最小间距。
    double max_turn_angle = M_PI / 3.0;              // 最大转向角 60 度，等价于路径内角至少 120 度。

    bool enable_yaw_only = true;                     // true：允许“只增加 yaw 约束，不改变 position path”。
    double yaw_only_distance = 0.55;                 // viewpoint 距 base path 小于该值时，优先做 yaw-only。
    double max_position_insert_distance = 2.50;      // viewpoint 距 base path 超过该值时，认为太偏，拒绝机会插点。

    double w_visible = 1.0;                          // 可见性收益权重。
    double w_detour = 2.0;                           // 时间绕路惩罚权重。
    double w_base_distance = 0.7;                    // viewpoint 偏离 base path 的惩罚权重。
    double w_yaw = 0.2;                              // yaw 转动惩罚权重。
    int max_visualization_region_points = 3000;        // RViz 中最多显示多少个被保留区域 cell，防止 marker 过大拖慢显示。
  };

  /** @brief cluster 的几何统计结果，用于 Step2 筛选。 */
  struct ClusterStats {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int id = -1;                                      // cluster 在输入 boundary_clusters 中的下标。
    int cell_count = 0;                               // cluster 中 cell 数量。
    Vector3d center = Vector3d::Zero();               // cluster 几何中心；注意它不是飞行点，只是观测对象中心。
    Vector3d bbox_min = Vector3d::Zero();             // cluster 包围盒最小坐标。
    Vector3d bbox_max = Vector3d::Zero();             // cluster 包围盒最大坐标。
    double major_span = 0.0;                          // XY 平面 PCA 主轴跨度。
    double minor_span = 0.0;                          // XY 平面 PCA 短轴跨度。
    double z_span = 0.0;                              // z 方向跨度。
    double inside_ellipse_ratio = 0.0;                // cluster cell 落入椭圆机会区域的比例。
    double lateral_distance = 0.0;                    // cluster center 到 current_pos->goal_pos 线段的横向距离。
    double progress_on_main_line = 0.0;               // cluster center 在 current_pos->goal_pos 上的投影进度。
    double euclidean_detour_ratio = 0.0;              // cluster center 的欧氏绕路比例。
  };

  /** @brief 单个 frontier viewpoint 候选的完整评估结果。 */
  struct Candidate {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int cluster_id = -1;                              // 该候选属于哪个 frontier cluster。
    bool yaw_only = false;                            // true 表示只插 yaw，不插 position waypoint。
    Vector3d unknown_center = Vector3d::Zero();       // 该 viewpoint 要观察的 cluster center。
    Vector3d viewpoint = Vector3d::Zero();            // 原始 FrontierFinder 给出的可飞行 viewpoint。
    double yaw = 0.0;                                 // viewpoint 处应该使用的 yaw。
    int visible_cells = 0;                            // 该 viewpoint 按 yaw 可见的 cluster cell 数。
    double visible_ratio = 0.0;                       // 可见 cell 比例。
    double distance_to_base_path = 0.0;               // viewpoint 到 base_local_path 的最小距离。
    double progress_on_base_path = 0.0;               // viewpoint 投影到 base_local_path 的路径进度。
    double predicted_length = 0.0;                    // 使用该候选后的路径长度估计。
    double predicted_time = 0.0;                      // 使用该候选后的轨迹时间估计。
    double detour_time = 0.0;                         // 相对 base_time 的额外时间。
    double yaw_cost = 0.0;                            // 当前 yaw 到候选 yaw 的转动时间代价。
    double score = 0.0;                               // 综合评分，越大越优先。
    std::vector<Vector3d> merged_path;                // position insert 时缓存 current->viewpoint->goal 的合并 A* path。
    ClusterStats stats;                               // 该候选对应的 cluster 统计结果。
  };

  /** @brief EOWI 输出结果，ExplorationManager 根据它生成 B-spline。 */
  struct Result {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    bool success = false;                             // true 表示本轮至少产生 position insert 或 yaw-only 约束。
    bool has_position_insert = false;                 // true 表示改变 position path。
    bool has_yaw_only = false;                        // true 表示不改变 path，只增加 yaw 约束。
    double base_path_length = 0.0;                    // 传入 base_local_path 的长度。
    double base_time = 0.0;                           // 传入 base_local_path 的估计时间。
    double inserted_path_length = 0.0;                // EOWI 采用后的路径长度；yaw-only 时等于 base_path_length。
    double inserted_time = 0.0;                       // EOWI 采用后的估计时间。
    std::vector<Vector3d> inserted_waypoints;         // position insert 的 waypoint，不含起点和终点。
    std::vector<double> inserted_yaws;                // position insert waypoint 对应 yaw。
    std::vector<double> inserted_yaw_progress;        // position insert yaw 在 merged_astar_path 上的进度。
    std::vector<int> inserted_cluster_ids;            // position insert 对应 cluster id。
    std::vector<double> yaw_only_yaws;                // yaw-only 约束 yaw。
    std::vector<double> yaw_only_progress;            // yaw-only 约束在 base path 上的进度。
    std::vector<int> yaw_only_cluster_ids;            // yaw-only 对应 cluster id。
    std::vector<Vector3d> merged_astar_path;          // 最终 position path；position insert 用候选 merged_path，yaw-only 用 base_local_path。
    std::vector<Vector3d> ellipse_boundary_points;     // RViz 可视化用：当前 EOWI 椭圆机会范围边界采样点。
    std::vector<Vector3d> kept_region_points;          // RViz 可视化用：通过 Step2 几何筛选后保留下来的 frontier cell 采样点。
    std::vector<Vector3d> kept_region_centers;         // RViz 可视化用：通过 Step2 几何筛选后保留下来的 cluster center。
    std::vector<Vector3d> candidate_viewpoints;        // RViz 可视化用：通过完整 viewpoint 评估的候选 viewpoint。
    std::vector<Candidate> accepted_candidates;       // 通过筛选的候选，用于日志调试。
    std::vector<Candidate> final_candidates;          // 最终被采用的候选，最多 1 个。
    std::map<std::string, int> reject_counter;        // 每类拒绝原因的次数。
    std::string debug_summary;                        // 一行简洁调试摘要。
  };

public:
  explicit EllipseOpportunityWaypointInserter(const MapServerPtr& map_server);  // 单参数构造函数：使用 Params 的默认字段值；避免在类声明内部写 Params() 默认实参导致 GCC 报错。
  EllipseOpportunityWaypointInserter(const MapServerPtr& map_server,
                                     const Params& params);                   // 双参数构造函数：外部显式传入 EOWI 参数。

  void setAstar(const Astar::Ptr& astar) { astar_ = astar; }  // 设置原始 FALCON 的 A* 指针；本模块必须使用它搜索附加段。
  const Params& params() const { return params_; }            // 返回只读参数，便于外部查看实际配置。

  Result planWithPreparedBasePath(const Vector3d& current_pos,
                                  const Vector3d& current_vel,
                                  const Vector3d& current_acc,
                                  double current_yaw,
                                  double current_yaw_vel,
                                  const Vector3d& local_goal,
                                  double goal_yaw,
                                  const std::vector<std::vector<Vector3d>>& boundary_clusters,
                                  const std::vector<Vector3d>& frontier_viewpoints,
                                  const std::vector<double>& frontier_yaws,
                                  const std::vector<Vector3d>& base_local_path,
                                  double base_local_path_length);  // 正式入口：复用 ExplorationManager 准备好的 base_local_path，不重复 base A*。

private:
  bool computeClusterStats(const std::vector<Vector3d>& cluster,
                           int cluster_id,
                           const Vector3d& current_pos,
                           const Vector3d& goal_pos,
                           double base_dist,
                           ClusterStats* stats,
                           std::string* reject_reason) const;  // 计算并筛选 cluster 几何统计。

  bool evaluateOriginalViewpoint(const std::vector<Vector3d>& cluster,
                                 const Vector3d& original_viewpoint,
                                 double original_yaw,
                                 bool has_original_yaw,
                                 const ClusterStats& stats,
                                 const Vector3d& current_pos,
                                 const Vector3d& current_vel,
                                 const Vector3d& current_acc,
                                 double current_yaw,
                                 const Vector3d& goal_pos,
                                 double goal_yaw,
                                 const std::vector<Vector3d>& base_path,
                                 double base_time,
                                 double base_dist,
                                 Candidate* cand,
                                 std::string* reject_reason) const;  // 评估原始 FrontierFinder viewpoint，决定 position insert 或 yaw-only。

  bool buildPositionInsertPath(const Vector3d& current_pos,
                               const Vector3d& viewpoint,
                               const Vector3d& goal_pos,
                               std::vector<Vector3d>* merged_path,
                               double* merged_length) const;  // 对 current->viewpoint 和 viewpoint->goal 分别 A*，并合并 path。

  double estimateFalconPositionDuration(const std::vector<Vector3d>& tour,
                                        const Vector3d& cur_vel,
                                        const Vector3d& cur_acc,
                                        double time_lb) const;  // 近似复用原始 planExplorationPositionTraj 的时间分配思想。

  bool queryPath(const Vector3d& from,
                 const Vector3d& to,
                 std::vector<Vector3d>* path_out,
                 double* length_out) const;  // 统一 A* 查询附加段；不允许直线 fallback。

  bool isPointSafeFree(const Vector3d& p) const;  // 检查点是否在地图内、FREE、且远离障碍。
  bool isNearOccupied(const Vector3d& p, double clearance) const;  // 检查点周围 clearance 内是否靠近 OCCUPIED。
  int countVisibleCells(const Vector3d& view_pos, double yaw, const std::vector<Vector3d>& cluster,
                        int* eval_count = nullptr) const;  // 用 raycast 简化评估 viewpoint 对 cluster 的可见性。
  bool checkTurnAngles(const std::vector<Vector3d>& points) const;  // 检查 current->waypoint->goal 的转角是否过大。
  bool checkMinSeparation(const std::vector<Vector3d>& points) const;  // 检查 anchor 之间是否过近。

  static double normalizeYaw(double yaw);  // 把 yaw 规整到 [-pi, pi)。
  static double yawDiff(double a, double b);  // 计算两个 yaw 的最小角差。
  static double clamp(double v, double lo, double hi);  // 数值截断工具。
  static double distancePointToSegment2D(const Vector3d& p, const Vector3d& a, const Vector3d& b);  // 点到线段距离。
  static double pointSegmentProgress2D(const Vector3d& p, const Vector3d& a, const Vector3d& b);  // 点在线段上的投影进度。
  static double distancePointToPolyline(const std::vector<Vector3d>& path, const Vector3d& p,
                                        double* progress = nullptr);  // 点到折线路径的最小距离和路径进度。
  static double pointProgressOnPolyline(const std::vector<Vector3d>& path, const Vector3d& p);  // 点在折线路径上的最近进度。
  static std::vector<Vector3d> buildEllipseBoundary2D(const Vector3d& start, const Vector3d& goal,
                                                      double ellipse_ratio, int sample_num);  // 生成椭圆边界采样点，用于 RViz 显示 EOWI 范围。
  static void appendPathSkippingDuplicate(const std::vector<Vector3d>& src,
                                          std::vector<Vector3d>* dst);  // 合并 A* path 时跳过重复连接点。
  void addReject(std::map<std::string, int>* counter, const std::string& reason) const;  // 记录拒绝原因。

private:
  MapServerPtr map_server_;               // 地图服务器：用于 occupancy、box、resolution 查询。
  Params params_;                         // 模块参数。
  Astar::Ptr astar_;                      // 原始 FALCON 的 A* 搜索器；必须由 ExplorationManager 传入。
  std::unique_ptr<RayCaster> raycaster_;  // raycast 工具：只用于可见性，不用于路径替代。
};

}  // namespace fast_planner

#endif  // _ELLIPSE_OPPORTUNITY_WAYPOINT_INSERTER_H_