#ifndef _EXPLORATION_FSM_H_
#define _EXPLORATION_FSM_H_

#include <algorithm>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/PoseStamped.h>
#include <glog/logging.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Float32.h>
#include <visualization_msgs/Marker.h>

using Eigen::Vector3d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class FastPlannerManager;
class ExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;

enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, PUB_TRAJ, EXEC_TRAJ, FINISH, RTB};

class ExplorationFSM {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
public:
  ExplorationFSM(/* args */) {}
  ~ExplorationFSM();

  void init(ros::NodeHandle &nh);

private:
  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<ExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  /* ROS utils */
  ros::NodeHandle node_;
  ros::Timer exec_timer_, safety_timer_, vis_timer_, frontier_timer_;
  ros::Subscriber trigger_sub_, odom_sub_;
  ros::Publisher replan_pub_, bspline_pub_, grid_tour_pub_, uncertainty_pub_;

  bool frontier_ready_;
  int plan_fail_streak_;                         // FU-RH v1.2-light: 连续 PLAN_TRAJ 失败次数。
  ros::Time next_plan_retry_time_;               // FU-RH v1.2-light: 下一次允许重试的 ROS 时间。
  double plan_fail_retry_delay_;                 // FU-RH v1.2-light: 固定 0.5s，防止 100Hz 空转。

  bool finish_cleanup_done_;                     // FINISH 后是否已经完成日志关闭和 timer 停止，防止重复清理。
  bool runtime_log_open_;                        // FU-RH: runtime_state.csv 是否成功打开；每次运行使用独立时间戳目录。
  std::string runtime_log_path_;                 // FU-RH: 运行状态日志路径；FU-RH、Refresh 与 EOWI 共用唯一 runtime_state.csv。
  std::ofstream runtime_log_file_;               // FU-RH: runtime_state.csv 文件流，同时记录单目标决策、RUC、USS、Refresh 与 EOWI。
  ros::Time last_runtime_log_time_;               // FU-OR: 常规里程计行最多 10 Hz，降低长 CSV 对控制循环的干扰。
  double last_runtime_plan_ros_time_;             // FU-OR: 新规划快照不受 10 Hz 限制，保证对象决策不丢行。
  int last_runtime_log_state_;                    // FU-OR: FSM 状态变化立即记录。

  // FU-OR v1.5.1 speed diagnostics：只增加诊断，不修改任何速度约束、轨迹或目标排序。
  bool speed_log_open_;
  std::string speed_log_path_;
  std::ofstream speed_log_file_;
  ros::Time last_speed_log_time_;
  double configured_max_linear_velocity_;        // /uav_model/.../max_linear_velocity，论文对应逐轴约束。
  double configured_max_linear_acceleration_;
  double configured_max_yaw_velocity_;
  int speed_diag_traj_id_;
  bool speed_diag_rescaled_;
  double speed_diag_rescale_ratio_;
  double speed_diag_duration_before_;
  double speed_diag_duration_after_;
  double speed_diag_avg_before_;
  double speed_diag_avg_after_;
  double speed_diag_peak_axis_before_;
  double speed_diag_peak_axis_after_;
  double speed_diag_peak_norm_before_;
  double speed_diag_peak_norm_after_;

  ros::Time trajectory_start_time_;

  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call);

  /* ROS functions */
  void FSMCallback(const ros::TimerEvent &e);
  void safetyCallback(const ros::TimerEvent &e);
  void frontierCallback(const ros::TimerEvent &e);
  void triggerCallback(const geometry_msgs::PoseStampedPtr &msg);
  void odometryCallback(const nav_msgs::OdometryConstPtr &msg);
  void visualize();
  void clearVisMarker();
  void initRuntimeLog();                         // FU-RH: 初始化唯一 runtime_state.csv，并写入 FU-RH/RUC/USS 可分析字段。
  void writeRuntimeLog(const ros::Time &stamp);  // FU-RH: 按原 odometry 时序写一行，并附加最近一次 FU-RH/RUC 诊断快照。
  void initSpeedLog();                           // FU-OR v1.5.1：初始化独立 speed_diagnostics.csv。
  void capturePublishedTrajectorySpeedDiagnostics(bool rescaled, double rescale_ratio);
  void writeSpeedLog(const ros::Time &stamp, const char *event, bool force);
  void closeRuntimeLogAndStopTimers();           // FINISH 后关闭日志并停止 timer，避免程序结束后继续输出。
};

} // namespace fast_planner

#endif
