#include "exploration_manager/ellipse_opportunity_waypoint_inserter.h"  // 本模块对应头文件。

#include <algorithm>    // std::sort、std::min、std::max。
#include <limits>       // std::numeric_limits。
#include <sstream>      // std::stringstream，用于 debug_summary。

namespace fast_planner {  // 使用原始 FALCON/FAST-Planner 命名空间。

EllipseOpportunityWaypointInserter::EllipseOpportunityWaypointInserter(
    const MapServerPtr& map_server)
    : EllipseOpportunityWaypointInserter(map_server, Params()) {               // 单参数构造函数：委托到双参数构造函数，并使用 Params 结构体内部的默认值。
}                                                                              // 单参数构造函数结束。

EllipseOpportunityWaypointInserter::EllipseOpportunityWaypointInserter(
    const MapServerPtr& map_server,
    const Params& params)
    : map_server_(map_server), params_(params) {                         // 保存地图指针和参数。
  if (map_server_) {                                                      // 地图存在时才初始化 raycaster。
    Eigen::Vector3d origin;                                                // 地图原点。
    Eigen::Vector3d size;                                                  // 地图尺寸。
    map_server_->getRegion(origin, size);                                  // 从 MapServer 读取 raycaster 所需地图区域。
    raycaster_.reset(new RayCaster);                                       // 创建 raycaster。
    raycaster_->setParams(map_server_->getResolution(), origin);           // 设置 raycaster 分辨率和原点。
  }                                                                        // 地图为空时保留空 raycaster，后续会返回失败。
}                                                                          // 构造函数结束。

EllipseOpportunityWaypointInserter::Result EllipseOpportunityWaypointInserter::planWithPreparedBasePath(
    const Vector3d& current_pos,
    const Vector3d& current_vel,
    const Vector3d& current_acc,
    double current_yaw,
    double /*current_yaw_vel*/,
    const Vector3d& local_goal,
    double goal_yaw,
    const std::vector<std::vector<Vector3d>>& boundary_clusters,
    const std::vector<Vector3d>& frontier_viewpoints,
    const std::vector<double>& frontier_yaws,
    const std::vector<Vector3d>& base_local_path,
    double base_local_path_length) {
  Result result;                                                           // 创建默认失败的输出结果。
  result.merged_astar_path = base_local_path;                              // 默认最终 path 等于 base path，确保 yaw-only/fallback 有路径。

  if (!map_server_) {                                                       // 没有地图，无法判断 FREE/OCCUPIED/UNKNOWN。
    result.debug_summary = "EOWI skipped: map_server is null.";            // 写出清晰失败原因。
    return result;                                                          // 返回失败，ExplorationManager 会走 base path。
  }                                                                         // 地图检查结束。

  if (!astar_) {                                                            // 没有 A*，无法验证 position insert 的附加路径。
    result.debug_summary = "EOWI skipped: astar is null. Call setAstar(planner_manager_->path_finder_)."; // 提示接入动作。
    return result;                                                          // 返回失败，避免用欧氏距离误判可达。
  }                                                                         // A* 检查结束。

  if (base_local_path.size() < 2) {                                         // base path 必须至少包含起点和终点。
    result.debug_summary = "EOWI skipped: base_local_path has fewer than two points."; // 写出原因。
    return result;                                                          // 返回失败。
  }                                                                         // base path 数量检查结束。

  const double base_dist = (local_goal - current_pos).head<2>().norm();      // current_pos 到本轮 local_goal 的 XY 直线距离。
  result.ellipse_boundary_points = buildEllipseBoundary2D(                   // 先生成椭圆边界，哪怕后续没有候选也能在 RViz 看到本轮搜索范围。
      current_pos, local_goal, params_.ellipse_ratio, 96);                   // 96 个采样点足够平滑，同时 marker 开销很低。
  if (base_dist < params_.min_base_path_length) {                           // 路径太短时不值得插机会点。
    result.debug_summary = "EOWI skipped: base path is too short.";         // 写出原因。
    return result;                                                          // 返回失败/跳过。
  }                                                                         // 短路径检查结束。

  result.base_path_length = base_local_path_length > 1e-6 ?                 // 如果外部传入了有效路径长度。
                                base_local_path_length :                    // 优先使用外部长度，避免重复计算。
                                Astar::pathLength(base_local_path);         // 否则用原始 pathLength 补算。
  const double base_yaw_lb = yawDiff(goal_yaw, current_yaw) /               // 当前 yaw 到终点 yaw 的最小转角时间。
                             std::max(1e-3, params_.max_yaw_rate);          // 防止 yaw_rate 为 0。
  result.base_time = estimateFalconPositionDuration(base_local_path,        // 用原始 FALCON 时间分配思想估计 base path duration。
                                                    current_vel,
                                                    current_acc,
                                                    base_yaw_lb);
  result.inserted_path_length = result.base_path_length;                       // 默认不插点时，最终路径长度等于 base path 长度。
  result.inserted_time = result.base_time;                                      // 默认不插点时，最终时间等于 base duration。

  std::vector<Candidate> candidates;                                        // 保存所有通过筛选的候选。
  candidates.reserve(std::min<int>(boundary_clusters.size(), params_.max_input_clusters)); // 预分配，减少扩容。

  const int cluster_num = std::min<int>(boundary_clusters.size(),            // 本轮最多处理的 cluster 数。
                                        params_.max_input_clusters);         // 限制计算量，保证实时性。
  for (int i = 0; i < cluster_num; ++i) {                                    // 遍历每个 frontier cluster。
    const auto& cluster = boundary_clusters[i];                              // 当前 cluster 的 frontier cells。
    ClusterStats stats;                                                      // 当前 cluster 的几何统计。
    std::string reason;                                                      // 当前 cluster 或 viewpoint 被拒绝的原因。

    if (!computeClusterStats(cluster, i, current_pos, local_goal, base_dist, // Step2：椭圆、走廊、PCA、进度筛选。
                             &stats, &reason)) {
      addReject(&result.reject_counter, reason);                             // 记录拒绝原因。
      continue;                                                              // 当前 cluster 不再处理。
    }                                                                        // cluster 筛选结束。

    result.kept_region_centers.push_back(stats.center);                      // 记录通过 Step2 的 cluster center，用于 RViz 显示“被保留区域”。
    if (params_.max_visualization_region_points > 0 &&                       // 如果允许显示保留区域 cell。
        static_cast<int>(result.kept_region_points.size()) < params_.max_visualization_region_points) { // 且还没超过显示点数上限。
      const int remaining = params_.max_visualization_region_points -         // 计算还能追加多少个点。
                            static_cast<int>(result.kept_region_points.size());
      const int step = std::max(1, static_cast<int>(cluster.size()) /         // 对大 cluster 做均匀抽样，避免 RViz marker 过大。
                                     std::max(1, std::min(remaining, 80)));
      for (size_t k = 0; k < cluster.size() &&                                // 遍历当前 cluster 的 frontier cells。
                         static_cast<int>(result.kept_region_points.size()) < params_.max_visualization_region_points;
           k += static_cast<size_t>(step)) {
        result.kept_region_points.push_back(cluster[k]);                      // 保存抽样 cell，用于 Marker::POINTS。
      }                                                                       // 当前 cluster 可视化点采样结束。
    }                                                                         // Step2 保留区域可视化点记录结束。

    if (i >= static_cast<int>(frontier_viewpoints.size())) {                 // 原始项目没有给该 cluster 对齐的 viewpoint。
      addReject(&result.reject_counter, "missing_original_viewpoint");       // 记录原因；本版不再自己额外采样。
      continue;                                                              // 跳过该 cluster。
    }                                                                        // viewpoint 数量检查结束。

    const bool has_yaw = i < static_cast<int>(frontier_yaws.size());          // 判断原始 yaw 是否存在。
    Candidate cand;                                                          // 当前 cluster 的候选评估结果。
    if (!evaluateOriginalViewpoint(cluster,                                  // 只评估原始 FrontierFinder 给出的 viewpoint。
                                   frontier_viewpoints[i],
                                   has_yaw ? frontier_yaws[i] : 0.0,
                                   has_yaw,
                                   stats,
                                   current_pos,
                                   current_vel,
                                   current_acc,
                                   current_yaw,
                                   local_goal,
                                   goal_yaw,
                                   base_local_path,
                                   result.base_time,
                                   base_dist,
                                   &cand,
                                   &reason)) {
      addReject(&result.reject_counter, reason);                             // 记录 viewpoint 阶段拒绝原因。
      continue;                                                              // 当前 cluster 没有有效机会点。
    }                                                                        // viewpoint 评估结束。

    candidates.push_back(cand);                                              // 保存候选。
    result.candidate_viewpoints.push_back(cand.viewpoint);                   // 保存通过完整评估的 viewpoint，方便 RViz 显示最终候选位置。
  }                                                                          // cluster 遍历结束。

  std::sort(candidates.begin(), candidates.end(),                            // 对候选排序。
            [](const Candidate& a, const Candidate& b) {                     // 排序规则 lambda。
              if (std::fabs(a.detour_time - b.detour_time) > 1e-3) {         // 时间差明显时。
                return a.detour_time < b.detour_time;                        // 优先选择额外时间更小的候选。
              }                                                              // 时间接近时。
              return a.score > b.score;                                      // 优先综合分数更高的候选。
            });                                                              // 排序结束。

  result.accepted_candidates = candidates;                                   // 输出候选列表，方便日志和离线分析。

  if (!candidates.empty()) {                                                 // 有候选时才尝试采用。
    const Candidate& best = candidates.front();                              // 第一版只采用最优 1 个候选，避免多点贪心重复 A* 和轨迹弯折。
    result.final_candidates.push_back(best);                                 // 保存最终候选。
    result.inserted_path_length = best.predicted_length;                     // 保存采用后的路径长度。
    result.inserted_time = best.predicted_time;                              // 保存采用后的估计时间。
    result.merged_astar_path = best.merged_path.empty() ?                    // 如果 candidate 是 yaw-only。
                                   base_local_path :                         // yaw-only 不改变 position path。
                                   best.merged_path;                         // position insert 使用缓存好的合并 A* path。

    if (best.yaw_only) {                                                     // 如果最优候选是 yaw-only。
      result.has_yaw_only = true;                                            // 标记存在 yaw-only 约束。
      result.yaw_only_yaws.push_back(best.yaw);                              // 输出 yaw-only yaw。
      result.yaw_only_progress.push_back(best.progress_on_base_path);         // 输出 yaw-only 在 base path 上的进度。
      result.yaw_only_cluster_ids.push_back(best.cluster_id);                 // 输出 yaw-only 对应 cluster id。
    } else {                                                                 // 如果最优候选是 position insert。
      result.has_position_insert = true;                                     // 标记改变 position path。
      result.inserted_waypoints.push_back(best.viewpoint);                   // 输出中间 waypoint。
      result.inserted_yaws.push_back(best.yaw);                              // 输出中间 waypoint yaw。
      result.inserted_yaw_progress.push_back(                                // 在最终 merged path 上重新计算 yaw 约束进度。
          pointProgressOnPolyline(result.merged_astar_path, best.viewpoint)); // 这样 yaw idx 与真实路径位置对齐。
      result.inserted_cluster_ids.push_back(best.cluster_id);                 // 输出对应 cluster id。
    }                                                                        // 候选类型分支结束。
  }                                                                          // 候选采用结束。

  result.success = result.has_position_insert || result.has_yaw_only;        // position insert 或 yaw-only 任一生效都算 EOWI 成功。

  std::stringstream ss;                                                      // 创建调试摘要流。
  ss << "EOWI-clean: clusters=" << boundary_clusters.size()                  // 输入 cluster 总数。
     << ", processed=" << cluster_num                                        // 实际处理 cluster 数。
     << ", candidates=" << candidates.size()                                 // 有效候选数。
     << ", pos_insert=" << (result.has_position_insert ? 1 : 0)              // 是否插入 position waypoint。
     << ", yaw_only=" << (result.has_yaw_only ? 1 : 0)                       // 是否添加 yaw-only 约束。
     << ", base_time=" << result.base_time                                   // base duration。
     << ", final_time=" << result.inserted_time                              // EOWI 后 duration。
     << ", base_len=" << result.base_path_length                             // base path length。
     << ", final_len=" << result.inserted_path_length;                       // final path length。
  result.debug_summary = ss.str();                                           // 写入 debug_summary。
  return result;                                                             // 返回结果。
}                                                                            // planWithPreparedBasePath 结束。

bool EllipseOpportunityWaypointInserter::computeClusterStats(
    const std::vector<Vector3d>& cluster,
    int cluster_id,
    const Vector3d& current_pos,
    const Vector3d& goal_pos,
    double base_dist,
    ClusterStats* stats,
    std::string* reject_reason) const {
  if (!stats) return false;                                                  // 输出指针为空时无法写结果。

  const int n = static_cast<int>(cluster.size());                             // cluster 点数。
  if (n < params_.min_cluster_cells) {                                        // 点数太少，通常是噪声。
    if (reject_reason) *reject_reason = "too_few_cells";                     // 写拒绝原因。
    return false;                                                             // 拒绝该 cluster。
  }                                                                           // 点数下限检查结束。
  if (n > params_.max_cluster_cells) {                                        // 点数太多，说明是大区域。
    if (reject_reason) *reject_reason = "too_many_cells";                    // 写拒绝原因。
    return false;                                                             // 交给主目标选择，不做机会插点。
  }                                                                           // 点数上限检查结束。

  ClusterStats s;                                                             // 创建临时统计结构。
  s.id = cluster_id;                                                          // 保存 cluster id。
  s.cell_count = n;                                                           // 保存 cell 数。
  s.center.setZero();                                                         // 初始化中心。
  s.bbox_min = Vector3d(std::numeric_limits<double>::max(),                   // 初始化 bbox_min.x。
                        std::numeric_limits<double>::max(),                   // 初始化 bbox_min.y。
                        std::numeric_limits<double>::max());                  // 初始化 bbox_min.z。
  s.bbox_max = Vector3d(-std::numeric_limits<double>::max(),                  // 初始化 bbox_max.x。
                        -std::numeric_limits<double>::max(),                  // 初始化 bbox_max.y。
                        -std::numeric_limits<double>::max());                 // 初始化 bbox_max.z。

  int inside_count = 0;                                                       // 统计落在椭圆机会区域内的 cell 数。
  for (const auto& p : cluster) {                                             // 遍历 cluster 中每个 cell。
    s.center += p;                                                            // 累加坐标用于求中心。
    s.bbox_min = s.bbox_min.cwiseMin(p);                                      // 更新包围盒最小值。
    s.bbox_max = s.bbox_max.cwiseMax(p);                                      // 更新包围盒最大值。
    const double ellipse_sum = (p - current_pos).head<2>().norm() +           // p 到当前点的 XY 距离。
                               (p - goal_pos).head<2>().norm();              // p 到局部目标点的 XY 距离。
    if (ellipse_sum <= params_.ellipse_ratio * base_dist) ++inside_count;     // 满足椭圆条件则计数。
  }                                                                           // cell 遍历结束。

  s.center /= static_cast<double>(n);                                         // 求 cluster 几何中心。
  s.z_span = s.bbox_max.z() - s.bbox_min.z();                                 // 计算 z 方向跨度。
  s.inside_ellipse_ratio = static_cast<double>(inside_count) /                // 计算椭圆内 cell 比例。
                           static_cast<double>(n);
  s.lateral_distance = distancePointToSegment2D(s.center, current_pos,        // 计算中心到主线段的横向距离。
                                                goal_pos);
  s.progress_on_main_line = pointSegmentProgress2D(s.center, current_pos,     // 计算中心在主线段上的投影进度。
                                                   goal_pos);
  const double center_ellipse_sum = (s.center - current_pos).head<2>().norm() + // 中心到当前点距离。
                                    (s.center - goal_pos).head<2>().norm();     // 中心到局部目标距离。
  s.euclidean_detour_ratio = center_ellipse_sum / std::max(1e-3, base_dist);    // 中心欧氏绕路比例。

  if (s.euclidean_detour_ratio > params_.ellipse_ratio) {                    // 中心不在椭圆机会区域。
    if (reject_reason) *reject_reason = "center_outside_ellipse";            // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 中心椭圆检查结束。
  if (s.inside_ellipse_ratio < params_.min_cluster_inside_ellipse_ratio) {    // cluster 大部分点不在椭圆内。
    if (reject_reason) *reject_reason = "low_inside_ellipse_ratio";           // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 椭圆比例检查结束。
  if (s.progress_on_main_line < params_.min_progress_on_main_line) {          // 太靠近起点或在后方。
    if (reject_reason) *reject_reason = "too_close_to_start_progress";        // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 起点进度检查结束。
  if (s.progress_on_main_line > params_.max_progress_on_main_line) {          // 太靠近局部目标。
    if (reject_reason) *reject_reason = "too_close_to_goal_progress";         // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 终点进度检查结束。

  const double corridor_half_width = clamp(params_.corridor_width_ratio *     // 根据路径长度计算自适应走廊宽度。
                                           base_dist,
                                           params_.corridor_min_width,
                                           params_.corridor_max_width);
  if (s.lateral_distance > corridor_half_width) {                             // cluster 中心离主路径太远。
    if (reject_reason) *reject_reason = "outside_corridor";                  // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 走廊检查结束。
  if (s.z_span > params_.max_z_span) {                                        // 高度跨度过大。
    if (reject_reason) *reject_reason = "z_span_too_large";                  // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // z 跨度检查结束。
  if ((s.center - current_pos).head<2>().norm() < params_.min_dist_to_start) { // 中心离当前点太近。
    if (reject_reason) *reject_reason = "too_close_to_start";                // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 起点距离检查结束。
  if ((s.center - goal_pos).head<2>().norm() < params_.min_dist_to_goal) {    // 中心离目标点太近。
    if (reject_reason) *reject_reason = "too_close_to_goal";                 // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 目标距离检查结束。

  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();                              // 初始化 XY 协方差矩阵。
  for (const auto& p : cluster) {                                             // 遍历 cluster cell。
    Eigen::Vector2d d(p.x() - s.center.x(), p.y() - s.center.y());            // cell 相对中心的 XY 偏差。
    cov += d * d.transpose();                                                 // 累加外积。
  }                                                                           // 协方差累加结束。
  cov /= static_cast<double>(std::max(1, n));                                 // 求平均协方差。
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);                 // 对称矩阵特征分解。
  if (solver.info() == Eigen::Success) {                                      // 特征分解成功。
    const Eigen::Vector2d eig = solver.eigenvalues();                         // 取两个特征值。
    s.minor_span = 2.0 * std::sqrt(std::max(0.0, eig(0)));                    // 小特征值对应短轴近似跨度。
    s.major_span = 2.0 * std::sqrt(std::max(0.0, eig(1)));                    // 大特征值对应长轴近似跨度。
  } else {                                                                    // 特征分解失败。
    const Vector3d box = s.bbox_max - s.bbox_min;                             // 使用包围盒兜底。
    s.major_span = std::max(box.x(), box.y());                                // 长轴近似为 bbox XY 最大边。
    s.minor_span = std::min(box.x(), box.y());                                // 短轴近似为 bbox XY 最小边。
  }                                                                           // PCA 分支结束。
  if (s.major_span > params_.max_major_span) {                                // cluster 过长。
    if (reject_reason) *reject_reason = "major_span_too_large";              // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 主轴检查结束。
  if (s.minor_span > params_.max_minor_span) {                                // cluster 横向太宽。
    if (reject_reason) *reject_reason = "minor_span_too_large";              // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 短轴检查结束。

  *stats = s;                                                                 // 输出统计结果。
  return true;                                                                // cluster 通过筛选。
}                                                                              // computeClusterStats 结束。

bool EllipseOpportunityWaypointInserter::evaluateOriginalViewpoint(
    const std::vector<Vector3d>& cluster,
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
    std::string* reject_reason) const {
  if (!cand) return false;                                                   // 输出指针不能为空。
  if (!isPointSafeFree(original_viewpoint)) {                                 // viewpoint 必须是安全 FREE 点。
    if (reject_reason) *reject_reason = "original_viewpoint_not_safe_free";   // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 安全 FREE 检查结束。

  const double euclidean_ratio = ((original_viewpoint - current_pos).head<2>().norm() + // viewpoint 到起点距离。
                                  (original_viewpoint - goal_pos).head<2>().norm()) /   // viewpoint 到目标距离。
                                 std::max(1e-3, base_dist);                  // 除以原始起终点距离。
  if (euclidean_ratio > params_.single_detour_ratio) {                        // 欧氏绕路明显太大。
    if (reject_reason) *reject_reason = "viewpoint_euclidean_detour_too_large"; // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 欧氏绕路粗筛结束。

  const double look_yaw = std::atan2(stats.center.y() - original_viewpoint.y(), // 从 viewpoint 看向 cluster center 的 yaw。
                                     stats.center.x() - original_viewpoint.x());
  const double yaw = normalizeYaw(has_original_yaw ? original_yaw : look_yaw); // 优先使用原始 FrontierFinder yaw；没有则看向中心。

  int eval_count = 0;                                                          // 实际可见性评估 cell 数。
  const int visible = countVisibleCells(original_viewpoint, yaw, cluster,      // 统计该 viewpoint/yaw 能看到多少 cluster cell。
                                        &eval_count);
  const double visible_ratio = eval_count > 0 ?                                // 如果有评估 cell。
                                   static_cast<double>(visible) / eval_count : // 可见比例 = 可见数/评估数。
                                   0.0;                                        // 没评估到 cell 时比例为 0。
  if (visible < params_.min_visible_cells || visible_ratio < params_.min_visible_ratio) { // 可见性不足。
    if (reject_reason) *reject_reason = "visibility_too_low";                 // 写拒绝原因。
    return false;                                                             // 拒绝。
  }                                                                           // 可见性检查结束。

  double base_progress = 0.0;                                                  // viewpoint 在 base_path 上的最近进度。
  const double d_to_base = distancePointToPolyline(base_path, original_viewpoint, &base_progress); // 计算 viewpoint 到 base path 的最小距离。
  if (d_to_base > params_.max_position_insert_distance) {                      // viewpoint 离本轮实际路径太远。
    if (reject_reason) *reject_reason = "viewpoint_too_far_from_base_path";    // 写拒绝原因。
    return false;                                                             // 拒绝，避免绕远。
  }                                                                           // base path 贴近性检查结束。

  Candidate out;                                                               // 构造输出候选。
  out.cluster_id = stats.id;                                                   // 保存 cluster id。
  out.unknown_center = stats.center;                                           // 保存观察目标中心。
  out.viewpoint = original_viewpoint;                                          // 保存原始 viewpoint。
  out.yaw = yaw;                                                               // 保存 yaw。
  out.visible_cells = visible;                                                 // 保存可见 cell 数。
  out.visible_ratio = visible_ratio;                                           // 保存可见比例。
  out.distance_to_base_path = d_to_base;                                       // 保存 viewpoint 到 base path 的距离。
  out.progress_on_base_path = base_progress;                                   // 保存 viewpoint 在 base path 上的进度。
  out.yaw_cost = yawDiff(yaw, current_yaw) / std::max(1e-3, params_.max_yaw_rate); // 保存 yaw 代价。
  out.stats = stats;                                                           // 保存 cluster 统计。

  const bool prefer_yaw_only = params_.enable_yaw_only &&                      // 如果启用 yaw-only。
                               d_to_base <= params_.yaw_only_distance;         // 且 viewpoint 已经贴近 base path。
  if (prefer_yaw_only) {                                                       // yaw-only 分支：不改变 position path。
    const double yaw_time_lb = (yawDiff(yaw, current_yaw) + yawDiff(goal_yaw, yaw)) / // 起点->机会 yaw->目标 yaw 的总 yaw 下界。
                               std::max(1e-3, params_.max_yaw_rate);           // 防止除零。
    const double predicted_time = estimateFalconPositionDuration(base_path,    // 用 base path 和新增 yaw 约束估计 duration。
                                                                 current_vel,
                                                                 current_acc,
                                                                 yaw_time_lb);
    if (predicted_time > params_.time_budget_ratio * base_time) {              // yaw-only 也可能因为 yaw 转动太大而超预算。
      if (reject_reason) *reject_reason = "yaw_only_time_budget_exceeded";     // 写拒绝原因。
      return false;                                                           // 拒绝。
    }                                                                         // yaw-only 时间预算检查结束。
    out.yaw_only = true;                                                       // 标记 yaw-only。
    out.predicted_length = Astar::pathLength(base_path);                       // yaw-only 不改变路径长度。
    out.predicted_time = predicted_time;                                       // 保存估计时间。
    out.detour_time = std::max(0.0, predicted_time - base_time);               // 保存额外时间。
    out.merged_path = base_path;                                               // yaw-only path 等于 base path。
  } else {                                                                     // position insert 分支：改变 position path。
    std::vector<Vector3d> merged_path;                                         // current->viewpoint->goal 合并 A* path。
    double merged_length = 0.0;                                                // 合并 path 长度。
    if (!buildPositionInsertPath(current_pos, original_viewpoint, goal_pos,    // 对两段分别 A* 并合并。
                                 &merged_path, &merged_length)) {
      if (reject_reason) *reject_reason = "position_insert_astar_failed";      // 写拒绝原因。
      return false;                                                           // 附加路径不可达，拒绝。
    }                                                                         // position path 生成结束。
    const std::vector<Vector3d> anchors = {current_pos, original_viewpoint, goal_pos}; // 用三点检查几何转角和间距。
    if (!checkMinSeparation(anchors)) {                                        // 起点/插点/终点过近。
      if (reject_reason) *reject_reason = "waypoint_separation_too_small";     // 写拒绝原因。
      return false;                                                           // 拒绝。
    }                                                                         // 间距检查结束。
    if (!checkTurnAngles(anchors)) {                                           // 转角过大。
      if (reject_reason) *reject_reason = "turn_angle_too_large";             // 写拒绝原因。
      return false;                                                           // 拒绝。
    }                                                                         // 转角检查结束。
    const double yaw_time_lb = (yawDiff(yaw, current_yaw) + yawDiff(goal_yaw, yaw)) / // 插入 yaw 的时间下界。
                               std::max(1e-3, params_.max_yaw_rate);           // 防止除零。
    const double predicted_time = estimateFalconPositionDuration(merged_path,  // 用合并 A* path 估计 duration。
                                                                 current_vel,
                                                                 current_acc,
                                                                 yaw_time_lb) +
                                  params_.waypoint_time_penalty;               // 可选 waypoint 惩罚，默认 0。
    if (predicted_time > params_.time_budget_ratio * base_time) {              // 超出时间预算。
      if (reject_reason) *reject_reason = "position_insert_time_budget_exceeded"; // 写拒绝原因。
      return false;                                                           // 拒绝。
    }                                                                         // 时间预算检查结束。
    out.yaw_only = false;                                                      // 标记 position insert。
    out.predicted_length = merged_length;                                      // 保存插入后路径长度。
    out.predicted_time = predicted_time;                                       // 保存插入后时间。
    out.detour_time = std::max(0.0, predicted_time - base_time);               // 保存额外时间。
    out.merged_path = merged_path;                                             // 缓存合并 A* path，避免后续重复 A*。
  }                                                                           // 候选类型分支结束。

  const double gain_score = params_.w_visible * out.visible_ratio;             // 可见性收益。
  const double detour_score = params_.w_detour * out.detour_time;              // 时间绕路惩罚。
  const double base_dist_score = params_.w_base_distance * out.distance_to_base_path; // 偏离 base path 惩罚。
  const double yaw_score = params_.w_yaw * out.yaw_cost;                       // yaw 转动惩罚。
  out.score = gain_score - detour_score - base_dist_score - yaw_score;         // 综合评分。

  *cand = out;                                                                 // 输出候选。
  return true;                                                                // viewpoint 评估成功。
}                                                                              // evaluateOriginalViewpoint 结束。

bool EllipseOpportunityWaypointInserter::buildPositionInsertPath(
    const Vector3d& current_pos,
    const Vector3d& viewpoint,
    const Vector3d& goal_pos,
    std::vector<Vector3d>* merged_path,
    double* merged_length) const {
  if (!merged_path || !merged_length) return false;                            // 输出指针不能为空。
  merged_path->clear();                                                        // 清空输出路径。
  *merged_length = 0.0;                                                        // 清空输出长度。

  std::vector<Vector3d> path1;                                                 // current_pos -> viewpoint 的 A* path。
  std::vector<Vector3d> path2;                                                 // viewpoint -> goal_pos 的 A* path。
  double len1 = 0.0;                                                           // 第一段长度。
  double len2 = 0.0;                                                           // 第二段长度。

  if (!queryPath(current_pos, viewpoint, &path1, &len1)) return false;         // 第一段不可达则失败。
  if (!queryPath(viewpoint, goal_pos, &path2, &len2)) return false;            // 第二段不可达则失败。

  appendPathSkippingDuplicate(path1, merged_path);                             // 合并第一段。
  appendPathSkippingDuplicate(path2, merged_path);                             // 合并第二段，自动跳过重复连接点。
  *merged_length = len1 + len2;                                                // 输出总长度。
  return merged_path->size() >= 2;                                             // 合并后至少两点才有效。
}                                                                              // buildPositionInsertPath 结束。

bool EllipseOpportunityWaypointInserter::queryPath(
    const Vector3d& from,
    const Vector3d& to,
    std::vector<Vector3d>* path_out,
    double* length_out) const {
  if (!astar_) return false;                                                   // 没有 A* 不能搜索。

  astar_->reset();                                                             // 清理上一轮搜索状态。
  astar_->setProfile(Astar::PROFILE::DEFAULT);                                 // 先使用 DEFAULT profile。
  int status = astar_->search(from, to);                                       // 调用原始 A*。

  if (status != Astar::REACH_END) {                                            // DEFAULT 没到达终点。
    astar_->reset();                                                           // 清理搜索状态。
    astar_->setProfile(Astar::PROFILE::MEDIUM);                                // 再试 MEDIUM profile，沿用原始 planTrajToView 的思路。
    status = astar_->search(from, to);                                         // 第二次搜索。
  }                                                                            // fallback 搜索结束。

  astar_->setProfile(Astar::PROFILE::DEFAULT);                                 // 恢复 DEFAULT，避免影响外部模块。
  if (status != Astar::REACH_END) return false;                                // 两次都失败则返回 false。

  std::vector<Vector3d> path = astar_->getPath();                              // 读取 A* 回溯路径。
  if (path.empty()) return false;                                              // 路径为空则失败。
  astar_->shortenPath(path);                                                   // 复用原始 shortenPath，删除冗余折点。
  if (path.empty()) return false;                                              // shorten 后为空则失败。

  const double len = Astar::pathLength(path);                                  // 计算 shorten 后路径长度。
  if (len < 1e-6 && (to - from).norm() > 1e-3) return false;                   // 长距离却长度近零，认为异常。
  if (path_out) *path_out = path;                                              // 输出路径。
  if (length_out) *length_out = len;                                           // 输出长度。
  return true;                                                                // 搜索成功。
}                                                                              // queryPath 结束。

bool EllipseOpportunityWaypointInserter::isPointSafeFree(const Vector3d& p) const {
  if (!map_server_) return false;                                              // 没地图时保守失败。
  if (!map_server_->isInBox(p)) return false;                                  // viewpoint 必须在地图边界内。
  if (map_server_->getOccupancy(p) != OccupancyType::FREE) return false;       // viewpoint 必须处于 FREE 空间。
  if (isNearOccupied(p, params_.occupied_clearance)) return false;             // viewpoint 周围不能靠近障碍。
  return true;                                                                // 所有安全检查通过。
}                                                                              // isPointSafeFree 结束。

bool EllipseOpportunityWaypointInserter::isNearOccupied(const Vector3d& p,
                                                        double clearance) const {
  if (!map_server_) return true;                                               // 没地图时保守认为靠近障碍。
  const double res = std::max(1e-3, map_server_->getResolution());             // 地图分辨率。
  const int vox_num = std::max(1, static_cast<int>(std::ceil(clearance / res))); // clearance 对应 voxel 半径。

  for (int ix = -vox_num; ix <= vox_num; ++ix) {                               // 遍历 x 邻域。
    for (int iy = -vox_num; iy <= vox_num; ++iy) {                             // 遍历 y 邻域。
      for (int iz = -1; iz <= 1; ++iz) {                                       // 遍历 z 邻域，上下各一层。
        const Vector3d q = p + Vector3d(ix * res, iy * res, iz * res);         // 生成邻域查询点。
        if (!map_server_->isInBox(q)) return true;                             // 越界点保守认为不安全。
        if (map_server_->getOccupancy(q) == OccupancyType::OCCUPIED) return true; // 邻域有障碍则不安全。
      }                                                                        // z 邻域结束。
    }                                                                          // y 邻域结束。
  }                                                                            // x 邻域结束。
  return false;                                                               // clearance 内没有障碍。
}                                                                              // isNearOccupied 结束。

int EllipseOpportunityWaypointInserter::countVisibleCells(
    const Vector3d& view_pos,
    double yaw,
    const std::vector<Vector3d>& cluster,
    int* eval_count) const {
  if (!map_server_ || !raycaster_ || cluster.empty()) {                        // 缺少必要对象或 cluster 为空。
    if (eval_count) *eval_count = 0;                                           // 输出评估数量 0。
    return 0;                                                                 // 可见数量 0。
  }                                                                            // 输入检查结束。

  const int stride = std::max(1, static_cast<int>(cluster.size()) /            // 根据 cluster 大小计算降采样步长。
                                  std::max(1, params_.max_visibility_eval_cells));
  int eval = 0;                                                                // 实际 raycast 评估的点数。
  int visible = 0;                                                             // 可见点数。

  for (int i = 0; i < static_cast<int>(cluster.size()); i += stride) {         // 按 stride 遍历 cluster cell。
    const Vector3d& cell = cluster[i];                                         // 当前 cell。
    const Vector3d diff = cell - view_pos;                                     // viewpoint 指向 cell 的向量。
    const double dist = diff.norm();                                           // 计算距离。
    if (dist < params_.sensor_min_range || dist > params_.sensor_max_range) {  // 距离不在传感器范围。
      continue;                                                               // 跳过该 cell。
    }                                                                          // 距离筛选结束。

    const double bearing = std::atan2(diff.y(), diff.x());                     // cell 相对 viewpoint 的方位角。
    if (yawDiff(bearing, yaw) > 0.5 * params_.horizontal_fov) {                // 超出水平 FOV。
      continue;                                                               // 跳过该 cell。
    }                                                                          // FOV 筛选结束。

    ++eval;                                                                    // 该 cell 进入 raycast 可见性评估。
    bool blocked = false;                                                      // 射线是否被遮挡。
    raycaster_->input(view_pos, cell);                                         // 设置 raycaster 起点和终点。
    VoxelIndex idx;                                                            // 当前 raycast voxel index。

    while (raycaster_->nextId(idx)) {                                          // 沿射线逐 voxel 遍历。
      if (!map_server_->getOccupancyGrid()->isInMap(idx)) {                    // 射线走出地图。
        blocked = true;                                                        // 认为被遮挡或不可用。
        break;                                                                // 结束当前射线。
      }                                                                        // 地图范围检查结束。
      const auto occ = map_server_->getOccupancy(idx);                         // 查询当前 voxel 占据状态。
      if (occ == OccupancyType::OCCUPIED) {                                    // 遇到障碍。
        blocked = true;                                                        // 射线遮挡。
        break;                                                                // 结束当前射线。
      }                                                                        // OCCUPIED 检查结束。
      if (occ == OccupancyType::UNKNOWN) {                                     // 遇到 unknown。
        const Vector3d idx_pos = map_server_->getTSDF()->indexToPosition(idx); // index 转世界坐标。
        if ((idx_pos - cell).norm() > 1.5 * map_server_->getResolution()) {    // unknown 不靠近目标 frontier cell。
          blocked = true;                                                      // 中途 unknown 保守认为遮挡。
          break;                                                              // 结束当前射线。
        }                                                                      // near target unknown 允许通过。
      }                                                                        // UNKNOWN 检查结束。
    }                                                                          // raycast while 结束。
    if (!blocked) ++visible;                                                   // 没遮挡则该 cell 可见。
  }                                                                            // cluster cell 遍历结束。

  if (eval_count) *eval_count = eval;                                          // 输出实际评估点数。
  return visible;                                                             // 返回可见点数。
}                                                                              // countVisibleCells 结束。

bool EllipseOpportunityWaypointInserter::checkTurnAngles(
    const std::vector<Vector3d>& points) const {
  if (points.size() < 3) return true;                                          // 少于 3 点没有转角约束。
  for (size_t i = 1; i + 1 < points.size(); ++i) {                             // 遍历每个中间 anchor。
    Eigen::Vector2d v1(points[i].x() - points[i - 1].x(),                      // 前一段 x。
                       points[i].y() - points[i - 1].y());                     // 前一段 y。
    Eigen::Vector2d v2(points[i + 1].x() - points[i].x(),                      // 后一段 x。
                       points[i + 1].y() - points[i].y());                     // 后一段 y。
    if (v1.norm() < 1e-6 || v2.norm() < 1e-6) return false;                    // 零长度段会导致轨迹抖动，拒绝。
    const double cosang = clamp(v1.normalized().dot(v2.normalized()), -1.0, 1.0); // 数值保护，避免 acos 越界。
    const double turn_angle = std::acos(cosang);                               // 转向角，0 表示直行，pi 表示掉头。
    if (turn_angle > params_.max_turn_angle) return false;                     // 转角过大则拒绝。
  }                                                                            // 中间点遍历结束。
  return true;                                                                // 所有转角都通过。
}                                                                              // checkTurnAngles 结束。

bool EllipseOpportunityWaypointInserter::checkMinSeparation(
    const std::vector<Vector3d>& points) const {
  for (size_t i = 1; i < points.size(); ++i) {                                 // 遍历相邻 anchor。
    if ((points[i] - points[i - 1]).head<2>().norm() < params_.min_waypoint_separation) { // XY 间距过小。
      return false;                                                           // 拒绝。
    }                                                                          // 当前间距检查结束。
  }                                                                            // 所有相邻点检查结束。
  return true;                                                                // 间距全部合格。
}                                                                              // checkMinSeparation 结束。

double EllipseOpportunityWaypointInserter::estimateFalconPositionDuration(
    const std::vector<Vector3d>& tour,
    const Vector3d& cur_vel,
    const Vector3d& cur_acc,
    double time_lb) const {
  if (tour.size() < 2) return 0.0;                                             // 没有路径段时 duration 为 0。

  const double max_vel = std::max(1e-3, params_.max_vel);                      // 最大速度，避免除零。
  const double max_acc = std::max(1e-3, params_.max_acc);                      // 最大加速度，避免除零。

  Vector3d cur_vel_bound = cur_vel;                                            // 当前速度副本。
  for (int i = 0; i < 3; ++i) cur_vel_bound(i) = clamp(cur_vel(i), -max_vel, max_vel); // 对齐原始项目：当前速度限幅。
  Vector3d cur_acc_bound = cur_acc;                                            // 当前加速度副本。
  for (int i = 0; i < 3; ++i) cur_acc_bound(i) = clamp(cur_acc(i), -max_acc, max_acc); // 对齐原始项目：当前加速度限幅。
  (void)cur_acc_bound;                                                         // 当前简化估计主要使用速度，保留变量说明对齐逻辑。

  const int pt_num = static_cast<int>(tour.size());                            // 路径点数量。
  std::vector<double> times(std::max(0, pt_num - 1), 0.0);                     // 每个路径段的估计时间。
  Vector3d first_seg_vel = Vector3d::Zero();                                   // 第一段末速度粗估。

  for (int i = 0; i < pt_num - 1; ++i) {                                       // 遍历每个路径段。
    Vector3d time_xyz = Vector3d::Zero();                                      // x/y/z 三轴时间估计。
    const Vector3d diff = tour[i + 1] - tour[i];                               // 当前段位移。
    const double seg_norm = diff.norm();                                       // 当前段长度。
    Vector3d dir = Vector3d::Zero();                                           // 当前段方向。
    if (seg_norm > 1e-6) dir = diff / seg_norm;                                // 非退化段计算单位方向。

    for (int j = 0; j < 3; ++j) {                                              // 对 x/y/z 三轴分别估计。
      const double len = std::fabs(diff(j));                                   // 当前轴位移长度。
      if (len < 1e-6) {                                                        // 该轴几乎不移动。
        time_xyz(j) = 0.0;                                                     // 该轴时间为 0。
        continue;                                                             // 处理下一轴。
      }                                                                        // 小位移处理结束。
      const double vc0 = cur_vel_bound(j);                                     // 当前轴起始速度。
      const double len_threshold = (max_vel * max_vel - vc0 * vc0) /           // 加速到最大速度所需距离近似。
                                   (2.0 * max_acc);
      if (i == 0) {                                                            // 第一段考虑当前速度影响。
        if (len < len_threshold) {                                             // 短距离情况下可能到不了最大速度。
          double t = (std::sqrt(std::max(0.0, vc0 * vc0 + 2.0 * max_acc * 0.5 * len)) - std::fabs(vc0)) / // 短段时间近似。
                     (max_acc * 0.5);
          if (vc0 * dir(j) < 0.0) t += 2.0 * std::fabs(vc0) / (max_acc * 0.5);  // 起始速度反向时增加刹车时间。
          time_xyz(j) = std::max(0.0, t);                                      // 保存非负时间。
        } else {                                                               // 长距离按最大速度巡航估计。
          double t = std::pow(max_vel - std::fabs(vc0), 2) /                   // 加速修正项。
                     (2.0 * max_vel * max_acc);
          if (vc0 * dir(j) < 0.0) t += 2.0 * std::fabs(vc0) / max_acc;          // 速度反向修正。
          time_xyz(j) = len / max_vel + std::max(0.0, t);                      // 巡航时间 + 修正。
        }                                                                      // 长短段分支结束。
        first_seg_vel(j) = diff(j) < 0.0 ? vc0 - max_acc * time_xyz(j) :        // 粗估第一段末速度。
                                           vc0 + max_acc * time_xyz(j);
        first_seg_vel(j) = clamp(first_seg_vel(j), -max_vel, max_vel);         // 第一段末速度限幅。
      } else {                                                                 // 非第一段。
        time_xyz(j) = len / max_vel;                                           // 简化按最大速度估计。
      }                                                                        // 第一段/后续段分支结束。

      if (i == pt_num - 2) {                                                   // 最后一段需要考虑末速度归零。
        double vc = 0.0;                                                       // 最后一段起始速度估计。
        if (pt_num == 3) vc = first_seg_vel(j);                                // 三点路径时用第一段末速度。
        else vc = diff(j) < 0.0 ? -max_vel : max_vel;                          // 多段路径时假设接近最大速度。
        double t = std::pow(std::fabs(vc), 2) / (2.0 * max_vel * max_acc);      // 减速到 0 的时间修正。
        if (vc * dir(j) < 0.0) t += 2.0 * std::fabs(vc) / max_acc;              // 方向不一致修正。
        time_xyz(j) += std::max(0.0, t);                                       // 加入最后段时间。
      }                                                                        // 最后一段处理结束。
    }                                                                          // 三轴循环结束。
    times[i] = time_xyz.maxCoeff();                                            // 该段时间取三轴最大值。
  }                                                                            // 路径段循环结束。

  double sum = 0.0;                                                            // 总时间累计。
  for (double t : times) sum += t;                                             // 累加所有 segment 时间。
  if (sum < 1e-6) sum = 1e-6;                                                  // 防止返回 0。
  if (sum < time_lb) sum = time_lb;                                            // 对齐原始逻辑：轨迹时长至少满足 yaw 下界。
  return sum;                                                                 // 返回估计 duration。
}                                                                              // estimateFalconPositionDuration 结束。

double EllipseOpportunityWaypointInserter::normalizeYaw(double yaw) {
  while (yaw >= M_PI) yaw -= 2.0 * M_PI;                                       // 大于等于 pi 时减一圈。
  while (yaw < -M_PI) yaw += 2.0 * M_PI;                                       // 小于 -pi 时加一圈。
  return yaw;                                                                 // 返回 [-pi, pi) 范围 yaw。
}                                                                              // normalizeYaw 结束。

double EllipseOpportunityWaypointInserter::yawDiff(double a, double b) {
  return std::fabs(normalizeYaw(a - b));                                       // 两个 yaw 的最小角差。
}                                                                              // yawDiff 结束。

double EllipseOpportunityWaypointInserter::clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));                                        // 把 v 截断到 [lo, hi]。
}                                                                              // clamp 结束。

double EllipseOpportunityWaypointInserter::distancePointToSegment2D(
    const Vector3d& p,
    const Vector3d& a,
    const Vector3d& b) {
  Eigen::Vector2d pp(p.x(), p.y());                                            // p 的 XY 坐标。
  Eigen::Vector2d aa(a.x(), a.y());                                            // a 的 XY 坐标。
  Eigen::Vector2d bb(b.x(), b.y());                                            // b 的 XY 坐标。
  Eigen::Vector2d ab = bb - aa;                                                // 线段方向。
  const double denom = ab.squaredNorm();                                       // 线段长度平方。
  if (denom < 1e-8) return (pp - aa).norm();                                  // 退化线段按点距离处理。
  double t = (pp - aa).dot(ab) / denom;                                        // 投影比例。
  t = clamp(t, 0.0, 1.0);                                                      // 限制到线段范围。
  return (pp - (aa + t * ab)).norm();                                          // 返回点到线段最近点距离。
}                                                                              // distancePointToSegment2D 结束。

double EllipseOpportunityWaypointInserter::pointSegmentProgress2D(
    const Vector3d& p,
    const Vector3d& a,
    const Vector3d& b) {
  Eigen::Vector2d pp(p.x(), p.y());                                            // p 的 XY 坐标。
  Eigen::Vector2d aa(a.x(), a.y());                                            // a 的 XY 坐标。
  Eigen::Vector2d bb(b.x(), b.y());                                            // b 的 XY 坐标。
  Eigen::Vector2d ab = bb - aa;                                                // 线段向量。
  const double denom = ab.squaredNorm();                                       // 线段长度平方。
  if (denom < 1e-8) return 0.0;                                                // 退化线段进度为 0。
  return clamp((pp - aa).dot(ab) / denom, 0.0, 1.0);                           // 返回 [0,1] 投影进度。
}                                                                              // pointSegmentProgress2D 结束。

double EllipseOpportunityWaypointInserter::distancePointToPolyline(
    const std::vector<Vector3d>& path,
    const Vector3d& p,
    double* progress) {
  if (progress) *progress = 0.0;                                               // 默认 progress 为 0。
  if (path.size() < 2) return std::numeric_limits<double>::max();              // 折线无效时返回大距离。

  double total_len = 0.0;                                                      // 路径总长度。
  for (size_t i = 1; i < path.size(); ++i) total_len += (path[i] - path[i - 1]).norm(); // 累加路径长度。
  if (total_len < 1e-6) return (p - path.front()).norm();                      // 路径退化时返回点到起点距离。

  double best_dist = std::numeric_limits<double>::max();                       // 当前最小距离。
  double best_s = 0.0;                                                         // 最小距离对应路径弧长。
  double acc_len = 0.0;                                                        // 当前 segment 前的累计弧长。

  for (size_t i = 1; i < path.size(); ++i) {                                   // 遍历每个折线段。
    const Vector3d a = path[i - 1];                                            // 当前段起点。
    const Vector3d b = path[i];                                                // 当前段终点。
    const Vector3d ab = b - a;                                                 // 当前段向量。
    const double seg_len2 = ab.squaredNorm();                                  // 当前段长度平方。
    const double seg_len = std::sqrt(std::max(0.0, seg_len2));                 // 当前段长度。
    if (seg_len < 1e-6) continue;                                              // 跳过退化段。
    double t = (p - a).dot(ab) / seg_len2;                                     // p 到当前段的投影比例。
    t = clamp(t, 0.0, 1.0);                                                    // 限制到段内。
    const Vector3d proj = a + t * ab;                                          // 投影点。
    const double dist = (p - proj).norm();                                     // p 到投影点距离。
    if (dist < best_dist) {                                                    // 找到更近段。
      best_dist = dist;                                                        // 更新最小距离。
      best_s = acc_len + t * seg_len;                                          // 更新累计弧长。
    }                                                                          // 最小距离更新结束。
    acc_len += seg_len;                                                        // 累计当前段长度。
  }                                                                            // 折线段遍历结束。

  if (progress) *progress = clamp(best_s / total_len, 0.0, 1.0);               // 输出归一化进度。
  return best_dist;                                                           // 返回最小距离。
}                                                                              // distancePointToPolyline 结束。

double EllipseOpportunityWaypointInserter::pointProgressOnPolyline(
    const std::vector<Vector3d>& path,
    const Vector3d& p) {
  double progress = 0.0;                                                       // 接收路径进度。
  distancePointToPolyline(path, p, &progress);                                 // 复用距离函数计算进度。
  return progress;                                                            // 返回进度。
}                                                                              // pointProgressOnPolyline 结束。

std::vector<EllipseOpportunityWaypointInserter::Vector3d>
EllipseOpportunityWaypointInserter::buildEllipseBoundary2D(
    const Vector3d& start,
    const Vector3d& goal,
    double ellipse_ratio,
    int sample_num) {
  std::vector<Vector3d> boundary;                                             // 输出椭圆边界采样点。
  const int n = std::max(12, sample_num);                                     // 至少采样 12 个点，避免显示成过粗多边形。
  const Eigen::Vector2d s(start.x(), start.y());                              // 起点焦点的 XY 坐标。
  const Eigen::Vector2d g(goal.x(), goal.y());                                // 终点焦点的 XY 坐标。
  const Eigen::Vector2d diff = g - s;                                         // 两个焦点之间的向量。
  const double focal_dist = diff.norm();                                      // 两焦点距离，也就是 |goal-start|。
  if (focal_dist < 1e-6) return boundary;                                     // 起点和终点几乎重合时无法构造椭圆。
  const double ratio = std::max(1.001, ellipse_ratio);                        // 椭圆长轴必须略大于焦距，防止 b=0。
  const double a = 0.5 * ratio * focal_dist;                                  // 椭圆半长轴 a，满足 2a = ratio * focal_dist。
  const double c = 0.5 * focal_dist;                                          // 椭圆半焦距 c。
  const double b = std::sqrt(std::max(1e-9, a * a - c * c));                  // 椭圆半短轴 b=sqrt(a^2-c^2)。
  const Eigen::Vector2d axis = diff / focal_dist;                             // 椭圆长轴单位方向。
  const Eigen::Vector2d normal(-axis.y(), axis.x());                          // 椭圆短轴单位方向。
  const Eigen::Vector2d center = 0.5 * (s + g);                               // 椭圆中心。
  const double z = 0.5 * (start.z() + goal.z());                              // 显示高度取起点和终点平均高度。
  boundary.reserve(n + 1);                                                    // 预分配 n+1，因为最后要闭合。
  for (int i = 0; i <= n; ++i) {                                              // i=n 时重复第一个点，用 LINE_STRIP 闭合椭圆。
    const double theta = 2.0 * M_PI * static_cast<double>(i) /                // 当前采样角。
                         static_cast<double>(n);
    const Eigen::Vector2d p2 = center + a * std::cos(theta) * axis +           // 椭圆参数方程的长轴部分。
                               b * std::sin(theta) * normal;                 // 椭圆参数方程的短轴部分。
    boundary.push_back(Vector3d(p2.x(), p2.y(), z));                          // 转回 3D 点并保存。
  }                                                                           // 椭圆采样结束。
  return boundary;                                                            // 返回椭圆边界点。
}                                                                             // buildEllipseBoundary2D 结束。

void EllipseOpportunityWaypointInserter::appendPathSkippingDuplicate(
    const std::vector<Vector3d>& src,
    std::vector<Vector3d>* dst) {
  if (!dst || src.empty()) return;                                             // 输出为空或输入为空时直接返回。
  if (dst->empty()) {                                                          // 目标路径为空。
    dst->insert(dst->end(), src.begin(), src.end());                           // 直接插入全部 src。
    return;                                                                   // 返回。
  }                                                                            // 空目标分支结束。
  size_t start = 0;                                                            // 默认从 src[0] 开始插。
  if ((dst->back() - src.front()).norm() < 1e-6) start = 1;                    // 如果连接点重复，则跳过 src[0]。
  dst->insert(dst->end(), src.begin() + start, src.end());                     // 插入剩余点。
}                                                                              // appendPathSkippingDuplicate 结束。

void EllipseOpportunityWaypointInserter::addReject(std::map<std::string, int>* counter,
                                                   const std::string& reason) const {
  if (!counter) return;                                                        // counter 为空时不记录。
  (*counter)[reason] += 1;                                                     // 对该拒绝原因计数加一。
}                                                                              // addReject 结束。

}  // namespace fast_planner
