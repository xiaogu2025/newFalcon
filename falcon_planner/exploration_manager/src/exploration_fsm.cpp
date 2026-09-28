
#include "exploration_manager/exploration_fsm.h"
#include "exploration_manager/exploration_manager.h"
#include "exploration_manager/exploration_data.h"
#include "fast_planner/planner_manager.h"
#include "tic_toc.h"
#include "traj_utils/planning_visualization.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <sys/types.h>

using Eigen::Vector4d;

namespace {

// 判断目录是否已经存在。
bool directoryExists(const std::string& path) {
  struct stat st;
  return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

// 创建单层目录；如果目录已经存在，认为创建成功。
bool makeDirectoryIfNeeded(const std::string& path) {
  if (path.empty()) return false;
  if (directoryExists(path)) return true;
  if (::mkdir(path.c_str(), 0755) == 0) return true;
  return errno == EEXIST && directoryExists(path);
}

// 通过编译期 __FILE__ 找到工作空间根目录。
// 典型路径：/home/xiaogu/myproject/falcon_ws/src/FALCON-ros1-noetic/.../exploration_fsm.cpp
// 第一个 /src/ 前面的部分就是 catkin workspace 根目录：/home/xiaogu/myproject/falcon_ws。
std::string workspaceRootFromSourceFile() {
  const std::string file_path = __FILE__;
  const std::string token = "/src/";
  const std::size_t pos = file_path.find(token);
  if (pos == std::string::npos) {
    return "/tmp";
  }
  return file_path.substr(0, pos);
}

// 生成时间戳字符串，用于每次运行建立独立日志目录，避免覆盖上次实验结果。
std::string timestampString() {
  std::time_t raw_time = std::time(nullptr);
  std::tm tm_time;
#if defined(_WIN32)
  localtime_s(&tm_time, &raw_time);
#else
  localtime_r(&raw_time, &tm_time);
#endif
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &tm_time);
  return std::string(buffer);
}

}  // namespace

namespace fast_planner {

ExplorationFSM::~ExplorationFSM() {
  // 析构时兜底关闭日志文件。正常 FINISH 时 closeRuntimeLogAndStopTimers() 会先关闭；这里防止程序被外部结束时文件未刷盘。
  if (runtime_log_file_.is_open()) {
    runtime_log_file_.flush();
    runtime_log_file_.close();
  }
}

void ExplorationFSM::init(ros::NodeHandle &nh) {
  fp_.reset(new FSMParam);
  fd_.reset(new FSMData);

  /*  Fsm param  */
  nh.param("/exploration_manager/fsm/replan_thresh1", fp_->replan_thresh1_, -1.0);
  nh.param("/exploration_manager/fsm/replan_thresh2", fp_->replan_thresh2_, -1.0);
  nh.param("/exploration_manager/fsm/replan_thresh3", fp_->replan_thresh3_, -1.0);
  nh.param("/exploration_manager/fsm/replan_duration_fast", fp_->replan_duration_fast_, -1.0);
  nh.param("/exploration_manager/fsm/replan_duration_default", fp_->replan_duration_default_, -1.0);
  nh.param("/exploration_manager/fsm/replan_duration_slow", fp_->replan_duration_slow_, -1.0);
  fp_->replan_duration_ = fp_->replan_duration_default_;

  /* Initialize main modules */
  expl_manager_.reset(new ExplorationManager);
  expl_manager_->initialize(nh);
  expl_manager_->ep_->replan_duration_ = fp_->replan_duration_;
  visualization_.reset(new PlanningVisualization(nh));

  planner_manager_ = expl_manager_->planner_manager_;
  expl_manager_->visualization_ = visualization_;
  state_ = EXPL_STATE::INIT;
  fd_->have_odom_ = false;
  fd_->state_str_ = {"INIT", "WAIT_TRIGGER", "PLAN_TRAJ", "PUB_TRAJ", "EXEC_TRAJ", "FINISH", "RTB"};
  fd_->static_state_ = true;
  fd_->triggered_ = false;

  frontier_ready_ = false;
  plan_fail_streak_ = 0;
  next_plan_retry_time_ = ros::Time(0);
  plan_fail_retry_delay_ = 0.5;
  finish_cleanup_done_ = false;
  runtime_log_open_ = false;
  runtime_log_path_.clear();
  last_runtime_log_time_ = ros::Time(0);
  last_runtime_plan_ros_time_ = -1.0;
  last_runtime_log_state_ = -1;
  initRuntimeLog();

  /* Ros sub, pub and timer */
  exec_timer_ =
      nh.createTimer(ros::Duration(0.01), &ExplorationFSM::FSMCallback, this); // 100Hz
  safety_timer_ = nh.createTimer(ros::Duration(0.05), &ExplorationFSM::safetyCallback, this);
  frontier_timer_ =
      nh.createTimer(ros::Duration(0.5), &ExplorationFSM::frontierCallback, this);

  trigger_sub_ =
      nh.subscribe("/move_base_simple/goal", 1, &ExplorationFSM::triggerCallback, this);
  odom_sub_ = nh.subscribe("/odom_world", 1, &ExplorationFSM::odometryCallback, this);

  replan_pub_ = nh.advertise<std_msgs::Int32>("/planning/replan", 10);
  bspline_pub_ = nh.advertise<trajectory::Bspline>("/planning/bspline", 10);
  uncertainty_pub_ = nh.advertise<std_msgs::Float32>("/planning/uncertainty", 10);
}

void ExplorationFSM::FSMCallback(const ros::TimerEvent &e) {
  if (state_ == FINISH && finish_cleanup_done_) {
    return;
  }
  LOG(INFO) << "--------------------START OF CALLBACK--------------------";

  // Current time in sec
  // ROS_INFO_THROTTLE(1.0, "[FSM] Current time: %.2lf", ros::Time::now().toSec());

  // if (state_ == INIT || state_ == WAIT_TRIGGER || state_ == FINISH)
  //   ROS_INFO("[FSM] Current state: %s", fd_->state_str_[int(state_)].c_str());
  // else
  //   ROS_INFO_THROTTLE(1.0, "[FSM] Current state: %s", fd_->state_str_[int(state_)].c_str());

  // Log current state and calculate avg callback rate
  static int cnt_callback = 0;
  static ros::Time start_time = ros::Time::now();
  static ros::Time last_time = ros::Time::now();
  double dt = (ros::Time::now() - start_time).toSec();
  LOG(INFO) << "[FSM] Current state: " << fd_->state_str_[int(state_)]
            << ", callback rate: " << cnt_callback / dt << "Hz";
  if (dt > 1.0) {
    start_time = ros::Time::now();
    cnt_callback = 0;
  }
  cnt_callback++;

  switch (state_) {
  case INIT: {
    // Wait for odometry ready
    if (!fd_->have_odom_) {
      ROS_INFO_THROTTLE(1.0, "[FSM] No odom");
      return;
    }
    if ((ros::Time::now() - fd_->fsm_init_time_).toSec() < 2.0) {
      ROS_INFO_THROTTLE(1.0, "[FSM] Initializing");
      return;
    }
    // Go to wait trigger when odom is ok
    ROS_WARN("[FSM] Receive odom from topic %s", odom_sub_.getTopic().c_str());
    LOG(WARNING) << "[FSM] Receive odom from topic " << odom_sub_.getTopic().c_str();
    transitState(WAIT_TRIGGER, "FSM");
    break;
  }

  case WAIT_TRIGGER: {
    // Update frontiers(in callback) and hgrid when waiting for trigger
    if (frontier_ready_)
      expl_manager_->initializeHierarchicalGrid(fd_->odom_pos_, fd_->odom_vel_);

    visualize();

    break;
  }

  case FINISH: {
    ROS_INFO_ONCE("[FSM] Exploration finished");

    std_msgs::Int32 replan_msg;
    replan_msg.data = 2;
    replan_pub_.publish(replan_msg);

    static bool clear_vis = false;
    if (!clear_vis) {
      auto ed_ = expl_manager_->ed_;
      ed_->n_points_.clear();
      ed_->refined_ids_.clear();
      ed_->unrefined_points_.clear();
      ed_->refined_points_.clear();
      ed_->refined_views_.clear();
      ed_->refined_views1_.clear();
      ed_->refined_views2_.clear();
      ed_->refined_tour_.clear();
      ed_->grid_tour_.clear();
      ed_->grid_tour2_.clear();
      ed_->grid_tour3_.clear();
      visualize();
      clear_vis = true;

      double map_coverage = planner_manager_->map_server_->getMapCoverage();
      expl_manager_->ed_->finish_time_ = ros::Time::now();
      ROS_INFO("[FSM] Exploration finished. Start time: %.2lf, End time: %.2lf, Duration: %.2lf, "
               "Coverage: %.2lf",
               expl_manager_->ed_->start_time_.toSec(), expl_manager_->ed_->finish_time_.toSec(),
               (expl_manager_->ed_->finish_time_ - expl_manager_->ed_->start_time_).toSec(),
               map_coverage);

      if (false) {
        // Save times to /home/eason/workspace/exploration_ws/times.csv
        string output_file = "/home/eason/workspace/exploration_ws/times.csv";
        ofstream fout(output_file, ios::app);
        if (!fout.is_open()) {
          ROS_ERROR("[FSM] Cannot open file %s", output_file.c_str());
          return;
        }

        // std::vector<double> frontier_times_;
        // std::vector<double> space_decomp_times_;
        // std::vector<double> connectivity_graph_times_;
        // std::vector<std::pair<double, double>> cp_times_;
        // std::vector<std::pair<double, double>> sop_times_;

        for (int i = 0; i < expl_manager_->ee_->frontier_times_.size(); ++i) {
          fout << expl_manager_->ee_->frontier_times_[i] << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->total_times_.size(); ++i) {
          fout << expl_manager_->ee_->total_times_[i] << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->space_decomp_times_.size(); ++i) {
          fout << expl_manager_->ee_->space_decomp_times_[i] << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->connectivity_graph_times_.size(); ++i) {
          fout << expl_manager_->ee_->connectivity_graph_times_[i] << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->cp_times_.size(); ++i) {
          fout << expl_manager_->ee_->cp_times_[i].first << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->cp_times_.size(); ++i) {
          fout << expl_manager_->ee_->cp_times_[i].second << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->sop_times_.size(); ++i) {
          fout << expl_manager_->ee_->sop_times_[i].first << ", ";
        }
        fout << endl;
        for (int i = 0; i < expl_manager_->ee_->sop_times_.size(); ++i) {
          fout << expl_manager_->ee_->sop_times_[i].second << ", ";
        }
        fout << endl;
        fout.close();

        // calculate mean and std and max and min for each times vector
        auto calc_mean_std = [](const std::vector<double> &vec, double &mean, double &std,
                                double &max, double &min) {
          mean = 0.0;
          std = 0.0;
          max = -1e10;
          min = 1e10;
          for (auto v : vec) {
            mean += v;
            max = std::max(max, v);
            min = std::min(min, v);
          }
          mean /= vec.size();
          for (auto v : vec) {
            std += (v - mean) * (v - mean);
          }
          std = std::sqrt(std / vec.size());
        };

        double mean, std, max, min;
        calc_mean_std(expl_manager_->ee_->frontier_times_, mean, std, max, min);
        ROS_INFO("[FSM] Frontier times: mean %.6lf, std %.6lf, max %.6lf, min %.6lf", mean, std, max,
                min);
        calc_mean_std(expl_manager_->ee_->total_times_, mean, std, max, min);
        ROS_INFO("[FSM] Total times: mean %.6lf, std %.6lf, max %.6lf, min %.6lf", mean, std, max,
                min);
        calc_mean_std(expl_manager_->ee_->space_decomp_times_, mean, std, max, min);
        ROS_INFO("[FSM] Space decomp times: mean %.6lf, std %.6lf, max %.6lf, min %.6lf", mean, std,
                max, min);
        calc_mean_std(expl_manager_->ee_->connectivity_graph_times_, mean, std, max, min);
        ROS_INFO("[FSM] Connectivity graph times: mean %.6lf, std %.6lf, max %.6lf, min %.6lf", mean,
                std, max, min);
      }
    }

    closeRuntimeLogAndStopTimers();

    // if (ros::Time::now() - expl_manager_->ed_->finish_time_ > ros::Duration(5.0))
    //   transitState(RTB, "FSM");

    break;
  }

  case RTB: {
    // TODO
    ROS_INFO_ONCE("[FSM] Return to base");
    break;
  }

  case PLAN_TRAJ: {
    const ros::Time plan_now = ros::Time::now();
    if (!next_plan_retry_time_.isZero() && plan_now < next_plan_retry_time_) {
      ROS_WARN_THROTTLE(0.5, "[FSM] Plan retry throttled after failure streak=%d",
                        plan_fail_streak_);
      break;
    }
    int cur_cell_id, cur_center_id;
    expl_manager_->hierarchical_grid_->getLayerPositionCellCenterId(0, fd_->odom_pos_, cur_cell_id,
                                                                    cur_center_id);
    ROS_INFO("[FSM] Current cell id: %d, center id: %d", cur_cell_id, cur_center_id);

    // if (cur_cell_id == -1 || cur_center_id == -1) {
    //   CHECK(false) << "Invalid current cell id or center id";
    // }

    double map_coverage = planner_manager_->map_server_->getMapCoverage();
    ROS_BLUE_STREAM("[FSM] Exploration planning. Start time: "
                    << expl_manager_->ed_->start_time_ << ", Current time: " << ros::Time::now()
                    << ", Duration: " << (ros::Time::now() - expl_manager_->ed_->start_time_)
                    << ", Coverage: " << map_coverage);

    if (fd_->static_state_) {
      // Plan from static state (hover)
      fd_->start_pos_ = fd_->odom_pos_;
      fd_->start_vel_ = fd_->odom_vel_;
      fd_->start_acc_.setZero();
      fd_->start_yaw_ << fd_->odom_yaw_, 0, 0;
      trajectory_start_time_ = ros::Time::now() + ros::Duration(fp_->replan_duration_);
    } else {
      // Replan from non-static state, starting from 'replan_time' seconds later
      LocalTrajData *info = &planner_manager_->local_data_;
      ros::Time time_now = ros::Time::now();
      double t_r = (time_now - info->start_time_).toSec() + fp_->replan_duration_;
      if (t_r > info->duration_) {
        t_r = info->duration_;
      }
      trajectory_start_time_ = time_now + ros::Duration(fp_->replan_duration_);
      fd_->start_pos_ = info->position_traj_.evaluateDeBoorT(t_r);
      fd_->start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_r);
      fd_->start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_r);
      fd_->start_yaw_(0) = info->yaw_traj_.evaluateDeBoorT(t_r)[0];
      fd_->start_yaw_(1) = info->yawdot_traj_.evaluateDeBoorT(t_r)[0];
      fd_->start_yaw_(2) = info->yawdotdot_traj_.evaluateDeBoorT(t_r)[0];
    }

    if (false) {
      // Print current states
      ROS_INFO("[FSM] Current pos: %.2lf, %.2lf, %.2lf", fd_->odom_pos_[0], fd_->odom_pos_[1],
               fd_->odom_pos_[2]);
      ROS_INFO("[FSM] Current vel: %.2lf, %.2lf, %.2lf", fd_->odom_vel_[0], fd_->odom_vel_[1],
               fd_->odom_vel_[2]);
      ROS_INFO("[FSM] Current yaw: %.2lf", fd_->odom_yaw_);

      LOG(INFO) << "[FSM] Current pos: " << fd_->odom_pos_.transpose()
                << ", vel: " << fd_->odom_vel_.transpose() << ", yaw: " << fd_->odom_yaw_;

      // Print start states
      ROS_INFO("[FSM] Start pos: %.2lf, %.2lf, %.2lf", fd_->start_pos_[0], fd_->start_pos_[1],
               fd_->start_pos_[2]);
      ROS_INFO("[FSM] Start vel: %.2lf, %.2lf, %.2lf", fd_->start_vel_[0], fd_->start_vel_[1],
               fd_->start_vel_[2]);
      ROS_INFO("[FSM] Start acc: %.2lf, %.2lf, %.2lf", fd_->start_acc_[0], fd_->start_acc_[1],
               fd_->start_acc_[2]);
      ROS_INFO("[FSM] Start yaw: %.2lf, %.2lf, %.2lf", fd_->start_yaw_[0], fd_->start_yaw_[1],
               fd_->start_yaw_[2]);

      LOG(INFO) << "[FSM] Start pos: " << fd_->start_pos_.transpose()
                << ", vel: " << fd_->start_vel_.transpose()
                << ", acc: " << fd_->start_acc_.transpose()
                << ", yaw: " << fd_->start_yaw_.transpose();

      for (int i = 0; i < 3; ++i) {
        if (abs(fd_->start_vel_[i]) > planner_manager_->pp_.max_vel_) {
          ROS_WARN("[FSM] Start vel too high: %.2lf", fd_->start_vel_[i]);
        }

        if (abs(fd_->start_acc_[i]) > planner_manager_->pp_.max_acc_) {
          ROS_WARN("[FSM] Start acc too high: %.2lf", fd_->start_acc_[i]);
        }
      }
    }

    // Inform traj_server the replanning
    std_msgs::Int32 replan_msg;
    replan_msg.data = 0;
    replan_pub_.publish(replan_msg);

    // Exploration plannner main function
    int res = callExplorationPlanner();
    if (res == SUCCEED) {
      plan_fail_streak_ = 0;
      next_plan_retry_time_ = ros::Time(0);
      transitState(PUB_TRAJ, "FSM");
    } else if (res == FAIL) { // Keep trying to replan
      expl_manager_->discardPendingFURHTarget();
      ++plan_fail_streak_;
      fd_->static_state_ = true;
      next_plan_retry_time_ = ros::Time::now() + ros::Duration(plan_fail_retry_delay_);
      const int refreshed_frontier_count =
          expl_manager_->updateFrontierStruct(fd_->odom_pos_, fd_->odom_yaw_);
      if (refreshed_frontier_count == 0) {
        ROS_WARN("[FSM] Finish exploration after plan failure: refreshed frontier set is empty");
        transitState(FINISH, "FSM");
      } else {
        ROS_WARN("[FSM] Plan fail streak=%d, force-refreshed frontiers=%d, retry after %.2fs",
                 plan_fail_streak_, refreshed_frontier_count, plan_fail_retry_delay_);
      }
    } else if (res == NO_GRID) {
      plan_fail_streak_ = 0;
      next_plan_retry_time_ = ros::Time(0);
      fd_->static_state_ = true;
      ROS_WARN("[FSM] Finish exploration: No grid");

      CHECK_EQ(expl_manager_->ed_->frontiers_.size(), 0)
          << "Frontier size: " << expl_manager_->ed_->frontiers_.size() << ", but no grid";

      transitState(FINISH, "FSM");
    }

    thread vis_thread(&ExplorationFSM::visualize, this);
    vis_thread.detach();

    break;
  }

  case PUB_TRAJ: {
    bool safe = planner_manager_->checkTrajCollision(); // FU-RH: 只有当前新轨迹通过发布前安全检查，pending target 才允许后续提交为 RUC。
    bool replaced_with_safe_initial = false; // FU-RH: 标记本轮是否把 FU-RH 新轨迹替换成旧的安全 initial trajectory。
    // if (!safe) {
    //   ROS_ERROR("[FSM] Replan: collision detected on the trajectory before publishing");
    //   fd_->static_state_ = true;
    //   transitState(PLAN_TRAJ, "FSM");
    //   break;
    // }

    if (!safe) {
      ROS_ERROR("[FSM] Collision detected on the trajectory before publishing");
      replaced_with_safe_initial = true; // FU-RH: 当前准备发布的轨迹已经不再代表本轮 Frontier target。
      expl_manager_->discardPendingFURHTarget(); // FU-RH: 安全 fallback 不能更新 RUC，因此立即丢弃本轮 pending USS。

      planner_manager_->local_data_.position_traj_ =
          planner_manager_->local_data_.init_traj_bspline_;
      planner_manager_->local_data_.velocity_traj_ =
          planner_manager_->local_data_.position_traj_.getDerivative();
      planner_manager_->local_data_.acceleration_traj_ =
          planner_manager_->local_data_.velocity_traj_.getDerivative();
      planner_manager_->local_data_.duration_ =
          planner_manager_->local_data_.position_traj_.getTimeSum();
      planner_manager_->local_data_.start_pos_ =
          planner_manager_->local_data_.position_traj_.evaluateDeBoorT(0.0);
      planner_manager_->local_data_.end_pos_ =
          planner_manager_->local_data_.position_traj_.evaluateDeBoorT(
              planner_manager_->local_data_.duration_);
      planner_manager_->local_data_.start_yaw_ =
          planner_manager_->local_data_.yaw_traj_.evaluateDeBoorT(0.0)[0];
      planner_manager_->local_data_.end_yaw_ =
          planner_manager_->local_data_.yaw_traj_.evaluateDeBoorT(
              planner_manager_->local_data_.duration_)[0];

      bool safe_init_path = planner_manager_->checkTrajCollision();

      if (!safe_init_path) {
        ROS_ERROR("[FSM] Replan: collision also detected on the initial trajectory");

        fd_->static_state_ = true;
        transitState(PLAN_TRAJ, "FSM");
        break;
      }

      ROS_WARN("[FSM] Replacing the trajectory with the safe initial trajectory");
    }

    // Check traj avg vel
    double pos_traj_length = planner_manager_->local_data_.position_traj_.getLength();
    double pos_traj_duration = planner_manager_->local_data_.position_traj_.getTimeSum();
    double avg_pos_vel = pos_traj_length / pos_traj_duration;
    double yaw_traj_length = planner_manager_->local_data_.yaw_traj_.getLength();
    double yaw_traj_duration = planner_manager_->local_data_.yaw_traj_.getTimeSum();
    double avg_yaw_vel = yaw_traj_length / yaw_traj_duration;
    // ROS_WARN_COND(avg_vel < 0.1, "[FSM] Average velocity too low: %.2lf", avg_vel);

    // static bool traj_lengthened = false;
    // if (avg_pos_vel < 0.5 && avg_yaw_vel < 0.5 && !traj_lengthened) {
    if (avg_pos_vel < 0.5 && avg_yaw_vel < 0.5) {
      ROS_WARN("[FSM] Slow trajectory detected, duration: %.2lf, length: %.2lf", pos_traj_duration,
               pos_traj_length);
      // traj_lengthened = true;
      double yaw_ratio = 1.57 / avg_yaw_vel;
      double pos_ratio = 2.0 / avg_pos_vel;
      double ratio = 1.0 / std::min(yaw_ratio, pos_ratio);
      planner_manager_->local_data_.position_traj_.lengthenTime(ratio);
      planner_manager_->local_data_.yaw_traj_.lengthenTime(ratio);
      ROS_WARN("[FSM] Avg position velocity: %.2lf, avg yaw velocity: %.2lf, lengthen ratio: %.2lf",
               avg_pos_vel, avg_yaw_vel, ratio);

      double init_traj_duration = planner_manager_->local_data_.init_traj_bspline_.getTimeSum();
      ROS_WARN("[FSM] Initial traj duration: %.2lf", init_traj_duration);
    }

    trajectory::Bspline bspline;
    auto info = &planner_manager_->local_data_;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;
    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    for (int i = 0; i < pos_pts.rows(); ++i) {
      geometry_msgs::Point pt;
      pt.x = pos_pts(i, 0);
      pt.y = pos_pts(i, 1);
      pt.z = pos_pts(i, 2);
      bspline.pos_pts.push_back(pt);
    }
    Eigen::VectorXd knots = info->position_traj_.getKnot();
    for (int i = 0; i < knots.rows(); ++i) {
      bspline.knots.push_back(knots(i));
    }
    Eigen::MatrixXd yaw_pts = info->yaw_traj_.getControlPoint();
    for (int i = 0; i < yaw_pts.rows(); ++i) {
      double yaw = yaw_pts(i, 0);
      bspline.yaw_pts.push_back(yaw);
    }
    bspline.yaw_dt = info->yaw_traj_.getKnotSpan();
    fd_->newest_traj_ = bspline;

    double dt = (ros::Time::now() - fd_->newest_traj_.start_time).toSec();
    // ROS_BLUE_STREAM("[FSM] Traj dt: " << dt);
    if (dt > 0.0) {
      bspline_pub_.publish(fd_->newest_traj_); // FU-RH: 真实下发轨迹；只有这一时刻才满足 RUC 的“已执行目标”语义。
      if (!replaced_with_safe_initial) { // FU-RH: 只有发布的仍是本轮 FU-RH 新轨迹时才能提交 pending USS。
        expl_manager_->confirmFURHTargetPublished(); // FU-RH: 两阶段提交第二阶段，RUC=最近一次真实 publish Frontier 的 USS。
      }
      fd_->static_state_ = false;
      transitState(EXEC_TRAJ, "FSM");

      // traj_lengthened = false;

      // thread vis_thread(&ExplorationFSM::visualize, this);
      // vis_thread.detach();
    }
    break;
  }

  case EXEC_TRAJ: {
    auto tn = ros::Time::now();
    // Check whether replan is needed
    LocalTrajData *info = &planner_manager_->local_data_;
    double t_cur = (tn - info->start_time_).toSec();

    // if (!fd_->go_back_) {
    bool need_replan = false;
    int replan_type = 0;
    if (t_cur > fp_->replan_thresh2_ && expl_manager_->frontier_finder_->isFrontierCovered()) {
      // Replan if frontier cluster is covered with some percentage
      ROS_WARN("[FSM] Replan: cluster covered");
      need_replan = true;
      replan_type = 1;
    } else if (info->duration_ - t_cur < fp_->replan_thresh1_) {
      // Replan if traj is almost fully executed
      ROS_WARN("[FSM] Replan: traj fully executed");
      need_replan = true;
      replan_type = 2;
    } else if (t_cur > fp_->replan_thresh3_) {
      // Replan after some time
      ROS_WARN("[FSM] Replan: periodic call");
      need_replan = true;
      replan_type = 3;
    }

    if (need_replan) {
      {
        // Log replan type
        string replan_type_str;
        switch (replan_type) {
        case 0: {
          replan_type_str = "no replan";
          break;
        }
        case 1: {
          replan_type_str = "cluster covered";
          break;
        }
        case 2: {
          replan_type_str = "traj fully executed";
          break;
        }
        case 3: {
          replan_type_str = "periodic call";
          break;
        }
        }
        LOG(INFO) << "[FSM] Replan type: " << replan_type_str;

        // Visualize replan type in Rviz
        visualization_->drawText(Eigen::Vector3d(12, 0, 0), replan_type_str, 1,
                                 PlanningVisualization::Color::Black(), "replan_type", 0,
                                 PlanningVisualization::PUBLISHER::DEBUG);
      }

      if (expl_manager_->updateFrontierStruct(fd_->odom_pos_, fd_->odom_yaw_) != 0) {
        // Update frontier and plan new motion
        thread vis_thread(&ExplorationFSM::visualize, this);
        vis_thread.detach();

        transitState(PLAN_TRAJ, "FSM");

        // Use following code can debug the planner step by step
        // transitState(WAIT_TRIGGER, "FSM");
        // fd_->static_state_ = true;

      } else {
        // No frontier detected, finish exploration
        transitState(FINISH, "FSM");
        ROS_WARN("[FSM] Finish exploration: No frontier detected");
        // clearVisMarker();
        // visualize();
      }
    }

    break;
  }
  }

  LOG(INFO) << "[FSM] Callback time: " << (ros::Time::now() - last_time).toSec() << "s";
  LOG(INFO) << "--------------------END OF CALLBACK--------------------";
  LOG(INFO) << "";

  last_time = ros::Time::now();
}

int ExplorationFSM::callExplorationPlanner() {
  ros::Time time_r = ros::Time::now() + ros::Duration(fp_->replan_duration_);

  ros::Time plan_start_time = ros::Time::now();
  int res = expl_manager_->planExploreMotionHGrid(fd_->start_pos_, fd_->start_vel_, fd_->start_acc_,
                                                  fd_->start_yaw_);
  ros::Time plan_end_time = ros::Time::now();
  double plan_total_time = (ros::Time::now() - plan_start_time).toSec();
  ROS_BLUE_STREAM("[FSM] Exploration planner total time: "
                  << std::setprecision(4) << plan_total_time * 1000.0
                  << "ms, replan duration: " << fp_->replan_duration_ * 1000.0 << "ms");
  ROS_ERROR_COND(plan_total_time > fp_->replan_duration_, "[FSM] Total time too long!");

  // Dynamic replan duration
  if (plan_total_time > fp_->replan_duration_slow_) {
    fp_->replan_duration_ = fp_->replan_duration_slow_;
  } else if (plan_total_time < fp_->replan_duration_fast_) {
    fp_->replan_duration_ = fp_->replan_duration_fast_;
  } else {
    fp_->replan_duration_ = fp_->replan_duration_default_;
  }
  expl_manager_->ep_->replan_duration_ = fp_->replan_duration_;

  if (res == SUCCEED) {
    auto info = &planner_manager_->local_data_;
    // ROS_ERROR_COND((ros::Time::now() - time_r).toSec() < -0.1,
    //                "[FSM] replan_time set too large, please decrease it. diff: %lf",
    //                (ros::Time::now() - time_r).toSec());
    // ROS_ERROR_COND((ros::Time::now() - time_r).toSec() > 0.1,
    //                "[FSM] replan_time set too small, please increase it. diff: %lf",
    //                (ros::Time::now() - time_r).toSec());
    // info->start_time_ = (ros::Time::now() - time_r).toSec() > 0 ? ros::Time::now() : time_r;
    info->start_time_ = trajectory_start_time_;
  }

  return res;
}

void ExplorationFSM::visualize() {
  auto info = &planner_manager_->local_data_;
  auto ed_ptr = expl_manager_->ed_;

  // Draw updated box
  // Vector3d bmin, bmax;
  // planner_manager_->map_server_->getUpdatedBox(bmin, bmax);
  // visualization_->drawBox((bmin + bmax) / 2.0, bmax - bmin, Vector4d(0, 1, 0, 0.3),
  // "updated_box", 0, 4);

  // New frontier visualization, using pointcloud instead of marker
  double map_resolution = planner_manager_->map_server_->getResolution();
  if (map_resolution > 0.1) {
    visualization_->drawFrontierPointcloudHighResolution(ed_ptr->frontiers_, map_resolution);
    visualization_->drawDormantFrontierPointcloudHighResolution(ed_ptr->dormant_frontiers_,
                                                                map_resolution);
    visualization_->drawTinyFrontierPointcloudHighResolution(ed_ptr->tiny_frontiers_,
                                                             map_resolution);
  } else {
    visualization_->drawFrontierPointcloud(ed_ptr->frontiers_);
    visualization_->drawDormantFrontierPointcloud(ed_ptr->dormant_frontiers_);
    visualization_->drawTinyFrontierPointcloud(ed_ptr->tiny_frontiers_);
  }

  vector<int> visib_nums;
  expl_manager_->frontier_finder_->getDormantFrontiersVisibleNums(visib_nums);

  static std::vector<int> last_frontier_ids;
  // cout << "Clear previous frontier ids" << endl;
  for (auto i : last_frontier_ids) {
    visualization_->drawText(Eigen::Vector3d::Zero(), "", 0.5, PlanningVisualization::Color::Red(),
                             "frontier_id", i, PlanningVisualization::PUBLISHER::FRONTIER);
  }
  last_frontier_ids.clear();
  for (int i = 0; i < ed_ptr->frontiers_.size(); ++i) {
    visualization_->drawText(ed_ptr->averages_[i], to_string(i), 0.5,
                             PlanningVisualization::Color::Red(), "frontier_id", i,
                             PlanningVisualization::PUBLISHER::FRONTIER);
    last_frontier_ids.push_back(i);
  }

  static std::vector<int> last_dormant_frontier_ids;
  // cout << "Clear previous dormant frontier ids" << endl;
  for (auto i : last_dormant_frontier_ids) {
    visualization_->drawText(Eigen::Vector3d::Zero(), "", 0.5, PlanningVisualization::Color::Red(),
                             "frontier_visble_num", i, PlanningVisualization::PUBLISHER::FRONTIER);
  }
  last_dormant_frontier_ids.clear();
  for (int i = 0; i < ed_ptr->dormant_frontiers_.size(); ++i) {
    visualization_->drawText(ed_ptr->dormant_frontiers_[i][0], to_string(visib_nums[i]), 1.0,
                             PlanningVisualization::Color::Red(), "frontier_visble_num", i,
                             PlanningVisualization::PUBLISHER::FRONTIER);
    last_dormant_frontier_ids.push_back(i);
  }

  // FU-OR: 仿照 mid 版全局 tour 的画法，蓝色折线表示当前快照的完整对象顺序：
  // UAV -> 第1对象实际目标 -> 第2对象代表 -> ...。该图只用于解释 LKH 输出。
  visualization_->drawLines(ed_ptr->frontier_tour_, 0.1,
                            PlanningVisualization::Color::Blue2(),
                            "fuor_object_tour", 0,
                            PlanningVisualization::PUBLISHER::HGRID);

  // 在每个对象代表旁标出 1-based 访问次序；已有 id 直接覆盖，只清理对象数
  // 减少后多出来的旧编号，避免每次可视化都额外发布一轮 DELETE marker。
  static int last_fuor_order_label_count = 0;
  const int current_fuor_order_label_count =
      std::max(0, static_cast<int>(ed_ptr->frontier_tour_.size()) - 1);
  for (int order = current_fuor_order_label_count + 1;
       order <= last_fuor_order_label_count; ++order) {
    visualization_->drawText(Eigen::Vector3d::Zero(), "", 0.45,
                             PlanningVisualization::Color::Blue2(),
                             "fuor_object_order", order,
                             PlanningVisualization::PUBLISHER::HGRID);
  }
  for (int order = 1; order < static_cast<int>(ed_ptr->frontier_tour_.size()); ++order) {
    visualization_->drawText(ed_ptr->frontier_tour_[order], std::to_string(order), 0.45,
                             PlanningVisualization::Color::Blue2(),
                             "fuor_object_order", order,
                             PlanningVisualization::PUBLISHER::HGRID);
  }
  last_fuor_order_label_count = current_fuor_order_label_count;

  // Draw global top viewpoints info
  visualization_->drawSpheres(ed_ptr->points_, 0.2, PlanningVisualization::Color::DeepGreen(),
                              "points", 0, PlanningVisualization::PUBLISHER::VIEWPOINT);

  visualization_->drawLines(ed_ptr->views1_, ed_ptr->views2_, 0.02,
                            PlanningVisualization::Color::Black(), "view_fov", 0,
                            PlanningVisualization::PUBLISHER::VIEWPOINT);

  // Draw a line from frontier top view point with its view direction
  visualization_->drawLines(ed_ptr->points_, ed_ptr->views_, 0.05,
                            PlanningVisualization::Color::Yellow(), "frontier_view", 0,
                            PlanningVisualization::PUBLISHER::VIEWPOINT);
  // Draw a line from frontier top view point to frontier average center
  // visualization_->drawLines(ed_ptr->points_, ed_ptr->averages_, 0.03,
  //                           PlanningVisualization::Color::DeepGreen(), "point_average", 0,
  //                           PlanningVisualization::PUBLISHER::VIEWPOINT);

  // Draw local refined viewpoints info
  visualization_->drawSpheres(ed_ptr->refined_points_, 0.2, PlanningVisualization::Color::Blue(),
                              "refined_pts", 0, 6);

  visualization_->drawLines(ed_ptr->refined_points_, ed_ptr->refined_views_, 0.05,
                            PlanningVisualization::Color::LightBlue(), "refined_view", 0,
                            PlanningVisualization::PUBLISHER::VIEWPOINT);
  visualization_->drawLines(ed_ptr->refined_tour_, 0.07, PlanningVisualization::Color::DeepBlue(),
                            "refined_tour", 0, 6);

  visualization_->drawLines(ed_ptr->path_next_goal_, 0.07, PlanningVisualization::Color::DeepBlue(),
                            "path_next_goal", 0, 6);

  // Draw refined view FOV
  visualization_->drawLines(ed_ptr->refined_views1_, ed_ptr->refined_views2_, 0.02,
                            PlanningVisualization::Color::Black(), "refined_view_fov", 0,
                            PlanningVisualization::PUBLISHER::VIEWPOINT);

  // Draw a line to show the pair of the original view point and refined view point
  visualization_->drawLines(ed_ptr->refined_points_, ed_ptr->unrefined_points_, 0.02,
                            PlanningVisualization::Color::Yellow(), "refine_pair", 0,
                            PlanningVisualization::PUBLISHER::VIEWPOINT);

  // visualization_->drawLines(ed_ptr->n_views1_, ed_ptr->n_views2_, 0.02,
  //                           PlanningVisualization::Color::Black(), "n_views_fov", 0,
  //                           PlanningVisualization::PUBLISHER::VIEWPOINT);

  // Draw sampled viewpoints
  for (int i = 0; i < ed_ptr->n_points_.size(); ++i)
    visualization_->drawSpheres(
        ed_ptr->n_points_[i], 0.2,
        visualization_->getColor(double(ed_ptr->refined_ids_[i]) / ed_ptr->frontiers_.size()),
        "n_points", i, PlanningVisualization::PUBLISHER::VIEWPOINT);
  // Remove markers if this time has less #frontiers than previous time
  for (int i = ed_ptr->n_points_.size(); i < 20; ++i)
    visualization_->drawSpheres({}, 0.1, Vector4d(0, 0, 0, 1), "n_points", i,
                                PlanningVisualization::PUBLISHER::VIEWPOINT);

  // Draw next goal position
  Eigen::Quaterniond next_q;
  next_q = Eigen::AngleAxisd(ed_ptr->next_yaw_, Eigen::Vector3d::UnitZ());
  visualization_->drawPose(ed_ptr->next_goal_, next_q, "next_goal", 0);
  // visualization_->drawSpheres({ed_ptr->next_goal_}, 1.0,
  //                             PlanningVisualization::Color::TealTransparent(), "next_goal", 0,
  //                             PlanningVisualization::PUBLISHER::VIEWPOINT);

  // Draw trajectory
  // visualization_->drawPolynomialTraj(info->init_traj_poly_, 0.1,
  // PlanningVisualization::Color::Red(), 0); visualization_->drawPolynomialTraj(info->init_traj2_,
  // 0.1, PlanningVisualization::Color::Red(), 1);
  if (info->position_traj_.getKnot().size() > 0) {
    visualization_->drawBspline(planner_manager_->local_data_.init_traj_bspline_, 0.05,
                                PlanningVisualization::Color::DeepGreen(), true, 0.1,
                                PlanningVisualization::Color::DeepGreen(), 0);
    visualization_->drawBspline(planner_manager_->local_data_.position_traj_, 0.05,
                                PlanningVisualization::Color::DeepBlue(), true, 0.1,
                                PlanningVisualization::Color::DeepBlue(), 1);
    // visualization_->drawBsplineWithVelocity(info->position_traj_, info->velocity_traj_);
  }

  // visualization_->drawLines(ed_ptr->path_next_goal_, 0.05, Vector4d(0, 1, 1, 1), "next_goal", 1,
  // 6);

  // expl_manager_->hierarchical_grid_->publishGridsLayer();
  // expl_manager_->hierarchical_grid_->publishGridsConnectivityLayer();

  // Draw frontier first pc
  // vector<Vector2d> first_pcs;
  // vector<Position> first_pcs_3d;
  // expl_manager_->frontier_finder_->getFrontierFirstPCs(first_pcs);

  // first_pcs_3d.resize(first_pcs.size());
  // for (int i = 0; i < first_pcs.size(); ++i) {
  //   first_pcs_3d[i] = ed_ptr->averages_[i] + Vector3d(first_pcs[i](0), first_pcs[i](1), 0);
  // }

  // visualization_->drawLines(ed_ptr->averages_, first_pcs_3d, 0.02,
  //                           PlanningVisualization::Color::White(), "frontier_first_pc", 0,
  //                           PlanningVisualization::PUBLISHER::FRONTIER);
}

void ExplorationFSM::clearVisMarker() {
  visualization_->drawSpheres({}, 0.2, Vector4d(0, 0.5, 0, 1), "points", 0, 6);
  visualization_->drawLines({}, 0.07, Vector4d(0, 0.5, 0, 1), "global_tour", 0, 6);
  visualization_->drawSpheres({}, 0.2, Vector4d(0, 0, 1, 1), "refined_pts", 0, 6);
  visualization_->drawLines({}, {}, 0.05, Vector4d(0.5, 0, 1, 1), "refined_view", 0, 6);
  visualization_->drawLines({}, 0.07, Vector4d(0, 0, 1, 1), "refined_tour", 0, 6);
  visualization_->drawLines({}, 0.1, PlanningVisualization::Color::Blue2(),
                            "fuor_object_tour", 0,
                            PlanningVisualization::PUBLISHER::HGRID);
  visualization_->drawSpheres({}, 0.1, Vector4d(0, 0, 1, 1), "B-Spline", 0, 0);
  visualization_->drawLines({}, {}, 0.03, Vector4d(1, 0, 0, 1), "current_pose", 0, 6);
}

void ExplorationFSM::frontierCallback(const ros::TimerEvent &e) {
  if (state_ == FINISH || finish_cleanup_done_) {
    return;
  }
  static int delay = 0;
  if (++delay < 5)
    return;

  if (state_ == WAIT_TRIGGER || state_ == FINISH) {
    auto ft = expl_manager_->frontier_finder_;
    auto ed = expl_manager_->ed_;
    ft->searchFrontiers();
    ft->computeFrontiersToVisitRegionAware(fd_->odom_pos_, fd_->odom_yaw_); // 使用区域感知 viewpoint 更新；传入当前 yaw 以支持小区域少转头评分。

    Position update_bbox_min, update_bbox_max;
    ft->getUpdateBBox(update_bbox_min, update_bbox_max);
    ed->update_bbox_min_ = update_bbox_min;
    ed->update_bbox_max_ = update_bbox_max;

    ft->getFrontiers(ed->frontiers_);
    ft->getDormantFrontiers(ed->dormant_frontiers_);
    ft->getTinyFrontiers(ed->tiny_frontiers_);
    ft->getFrontierBoxes(ed->frontier_boxes_);
    ft->getFrontierRegionTypes(ed->frontier_region_types_); // 保存每个 frontier 的 large/small/small_group 类型。
    ft->getFrontierRegionScalars(ed->frontier_point_nums_, ed->frontier_bbox_diags_); // 保存点数和 bbox 尺寸，供区域感知日志与 FU-RH 消融分析。
    ft->getFrontierSmallGroupInfo(ed->frontier_small_group_ids_, ed->frontier_small_group_sizes_); // 保存小区域集中探索 group 信息。
    ft->getTopViewpointsInfoRegionAware(fd_->odom_pos_, fd_->odom_yaw_,
                                        ed->points_, ed->yaws_, ed->averages_); // 输出区域感知排序后的代表 viewpoint，接口仍保持 points/yaws/averages。

    double map_resolution = planner_manager_->map_server_->getResolution();
    if (map_resolution > 0.1) {
      visualization_->drawFrontierPointcloudHighResolution(ed->frontiers_, map_resolution);
      visualization_->drawDormantFrontierPointcloudHighResolution(ed->dormant_frontiers_,
                                                                  map_resolution);
      visualization_->drawTinyFrontierPointcloudHighResolution(ed->tiny_frontiers_, map_resolution);
    } else {
      visualization_->drawFrontierPointcloud(ed->frontiers_);
      visualization_->drawDormantFrontierPointcloud(ed->dormant_frontiers_);
      visualization_->drawTinyFrontierPointcloud(ed->tiny_frontiers_);
    }

    for (int i = 0; i < ed->frontiers_.size(); ++i) {
      visualization_->drawText(ed->averages_[i], to_string(i), 0.5,
                               PlanningVisualization::Color::Red(), "frontier_id", i,
                               PlanningVisualization::PUBLISHER::FRONTIER);
      visualization_->drawSpheres(ed->points_, 0.2, PlanningVisualization::Color::DeepGreen(),
                                  "points", 0, PlanningVisualization::PUBLISHER::VIEWPOINT);
    }

    if (ed->frontiers_.size() > 0) {
      frontier_ready_ = true;
    }
  }

  if (expl_manager_->ep_->auto_start_ && frontier_ready_ && state_ == WAIT_TRIGGER) {
    fd_->triggered_ = true;
    transitState(PLAN_TRAJ, "frontierCallback");

    expl_manager_->ed_->start_time_ = ros::Time::now();
    ROS_INFO("[FSM] Exploration start time: %lf", expl_manager_->ed_->start_time_.toSec());
  }
}

void ExplorationFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg) {
  if (state_ != WAIT_TRIGGER)
    return;

  // Can be only triggered after frontier is generated
  if (!frontier_ready_)
    return;

  fd_->triggered_ = true;
  transitState(PLAN_TRAJ, "triggerCallback");

  expl_manager_->ed_->start_time_ = ros::Time::now();
  ROS_INFO("[FSM] Exploration start time: %lf", expl_manager_->ed_->start_time_.toSec());
}

void ExplorationFSM::safetyCallback(const ros::TimerEvent &e) {
  if (state_ == FINISH || finish_cleanup_done_) {
    return;
  }
  // Check if current pos is in occupied area
  // CHECK(planner_manager_->map_server_->getOccupancy(fd_->odom_pos_) !=
  //       voxel_mapping::OccupancyType::OCCUPIED)
  //     << "Exploration failed as current pos is in occupied area. Please restart the program.";

  if (state_ == EXPL_STATE::EXEC_TRAJ) {
    // Check safety and trigger replan if necessary
    bool safe = planner_manager_->checkTrajCollision();
    if (!safe) {
      ROS_ERROR("[FSM] Collision detected on the trajectory! Replanning...");
      std_msgs::Int32 replan_msg;
      replan_msg.data = 1;
      replan_pub_.publish(replan_msg);
      transitState(PLAN_TRAJ, "safetyCallback");
    }
  }
}

void ExplorationFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg) {
  fd_->odom_pos_(0) = msg->pose.pose.position.x;
  fd_->odom_pos_(1) = msg->pose.pose.position.y;
  fd_->odom_pos_(2) = msg->pose.pose.position.z;

  fd_->odom_vel_(0) = msg->twist.twist.linear.x;
  fd_->odom_vel_(1) = msg->twist.twist.linear.y;
  fd_->odom_vel_(2) = msg->twist.twist.linear.z;

  fd_->odom_orient_.w() = msg->pose.pose.orientation.w;
  fd_->odom_orient_.x() = msg->pose.pose.orientation.x;
  fd_->odom_orient_.y() = msg->pose.pose.orientation.y;
  fd_->odom_orient_.z() = msg->pose.pose.orientation.z;

  Eigen::Vector3d rot_x = fd_->odom_orient_.toRotationMatrix().block<3, 1>(0, 0);
  fd_->odom_yaw_ = atan2(rot_x(1), rot_x(0));

  if (!fd_->have_odom_) {
    fd_->have_odom_ = true;
    fd_->fsm_init_time_ = ros::Time::now();
  }

  writeRuntimeLog(msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp);

  if (state_ == INIT || state_ == WAIT_TRIGGER)
    return;

  static int delay = 0;
  static double accum_dist = 0;
  if (++delay < 10)
    return;
  else {
    delay = 0;
    if (expl_manager_->ed_->trajecotry_.size() > 0)
      accum_dist += (fd_->odom_pos_ - expl_manager_->ed_->trajecotry_.back()).norm();
    expl_manager_->ed_->trajecotry_.push_back(fd_->odom_pos_);
  }
}

void ExplorationFSM::initRuntimeLog() {
  // 日志根目录放在 catkin workspace 的 log 文件夹中。
  // 例如源码在 ~/myproject/falcon_ws/src/... 时，日志根目录为 ~/myproject/falcon_ws/log。
  const std::string workspace_root = workspaceRootFromSourceFile();
  const std::string log_root = workspace_root + "/log";

  // 每次运行创建一个带时间戳的独立子目录，避免 runtime_state.csv 被下一次运行覆盖。
  const std::string run_dir = log_root + "/furh_" + timestampString(); // FU-RH: 每次实验单独目录，名称直接对应当前方法。

  // 先创建 workspace/log，再创建 workspace/log/eowi_YYYYMMDD_HHMMSS。
  if (!makeDirectoryIfNeeded(log_root) || !makeDirectoryIfNeeded(run_dir)) {
    ROS_ERROR("[FSM] Failed to create runtime log directory: %s", run_dir.c_str());
    runtime_log_open_ = false;
    return;
  }

  // FU-RH: 最终日志文件：~/myproject/falcon_ws/log/furh_YYYYMMDD_HHMMSS/runtime_state.csv。
  runtime_log_path_ = run_dir + "/runtime_state.csv";
  runtime_log_file_.open(runtime_log_path_, std::ios::out);
  if (!runtime_log_file_.is_open()) {
    ROS_ERROR("[FSM] Failed to open runtime log file: %s", runtime_log_path_.c_str());
    runtime_log_open_ = false;
    return;
  }
  runtime_log_open_ = true;
runtime_log_file_ << "ros_time,state," // FU-RH: 基础时间与 FSM 状态。
                  << "pos_x,pos_y,pos_z," // FU-RH: UAV 当前实际位置。
                  << "vel_x,vel_y,vel_z,speed,yaw," // FU-RH: UAV 当前速度与 yaw。
                  << "next_pos_x,next_pos_y,next_pos_z," // FU-RH: 本轮唯一 Frontier target viewpoint。
                  << "next_goal_x,next_goal_y,next_goal_z,next_yaw," // FU-RH: 局部轨迹真实终点与目标 yaw。
                  << "eowi_used,eowi_base_time,eowi_inserted_time," // FU-RH: EOWI 仍作为目标确定后的末端小优化。
                  << "eowi_pos_insert_count,eowi_yaw_only_count,frontier_count," // FU-RH: EOWI 插入量与当前 frontier 数。
                  << "furh_plan_ros_time,furh_refresh_cycle,furh_refresh_keep," // FU-RH: 规划快照与 Refresh 时序信息。
                  << "furh_total_frontiers,furh_refresh_active_frontiers,furh_max_refresh_age,furh_current_cell," // FU-RH: 当前 Frontier/HGrid 概况。
                  << "furh_mode,furh_reachable_count,furh_supportful_count,furh_supportless_count," // FU-RH: 单目标模式与 Frontier 可执行/USS 质量。
	                  << "furh_local_candidate_count,furh_global_candidate_count,furh_local_to_global_fallback,furh_local_retry_count,furh_failed_local_count," // FU-RH v1.1: LOCAL失败统计。
	                  << "furh_topology_cache_hit,furh_territory_count,fuor_object_count,fuor_connected_object_count,fuor_singleton_object_count,fuor_max_object_frontier_count," // FU-OR v1.5.2: 保留原对象数量字段。
	                  << "fuor_reachability_admission_enabled,fuor_terminal_return_enabled,fuor_routing_object_count,fuor_admission_excluded_object_count,fuor_unreachable_representative_object_count," // FU-OR v1.5.2: 记录两个开关与实际矩阵对象集合。
	                  << "furh_mapping_exact_count,furh_mapping_nearby_count,furh_mapping_filtered_count,furh_filtered_residual_count,furh_subgrid_residual_count," // FU-OR v1.5.2: 映射诊断继续保持原顺序和原语义。
	                  << "furh_residual_candidate_count,furh_residual_ledger_size,furh_residual_blocked_count,"
	                  << "furh_collector_state,furh_collector_exit_trigger,furh_collector_candidate_count,furh_collector_waiting_refresh,"
	                  << "furh_baseline_frontier,furh_baseline_motion_cost,furh_all_unreachable_refresh_streak,"
	                  << "furh_representative_recovery_attempted,furh_representative_recovery_selected,fsm_plan_fail_streak,fsm_retry_remaining,"
                  << "furh_commit_active_before,furh_commit_generation,furh_commit_size,furh_commit_cells," // FU-RH: 本轮规划开始前已确认 RUC。
                  << "furh_commit_expanded_size,furh_commit_expanded_cells," // FU-RH: 固定一跳 Expanded RUC。
                  << "furh_target_frontier,fuor_target_object_id,fuor_target_object_frontier_count,fuor_target_object_singleton,furh_target_owner_cell,furh_target_rank,furh_target_motion_cost," // FU-OR: 最终对象及其 Frontier 代表。
                  << "furh_target_support_cell_count,furh_target_support_voxel_count,furh_target_support_cells,furh_target_local_overlap,furh_target_score," // FU-RH: USS、LOCAL overlap 与实际评分。
	                  << "furh_target_refresh_age,furh_target_region_type,furh_target_viewpoint_index,furh_target_visible_frontier_cells," // FU-RH: 目标 Refresh/区域/代表 viewpoint 诊断；visibility 是可见 frontier cells 数。
	                  << "furh_target_territory_index,furh_target_unknown_node_count,furh_target_portal_group_count,"
	                  << "furh_target_adjacent_territory_count,furh_target_same_active_region,furh_target_mapping_status,"
	                  << "furh_target_filtered_component_count,furh_target_filtered_sample_count,furh_target_filtered_residual,"
	                  << "furh_target_residual_type,furh_target_topology_tail,furh_target_in_spatial_neighborhood,"
	                  << "furh_target_residual_ledger_match,furh_target_touches_map_boundary,furh_target_residual_no_progress,furh_target_residual_signature_cells,"
                  << "furh_target_x,furh_target_y,furh_target_z,furh_target_yaw," // FU-RH: 最终实际 viewpoint。
                  << "fuor_target_object_W,fuor_target_object_H,fuor_target_object_raw_return,fuor_target_object_weighted_return," // FU-OR v1.5.2: 目标对象的排序权重与回程矩阵项，不替代实际 target motion cost。
                  << "furh_pending_valid,furh_commit_confirmed,furh_commit_active_after,furh_commit_cells_after," // FU-RH: 两阶段提交与真实执行后的 RUC。
                  << "furh_trajectory_attempts,furh_trajectory_failures," // FU-RH: 候选排序到实际轨迹成功之间的工程行为。
	                  << "furh_support_ms,furh_cost_ms,furh_decision_ms,fuor_object_matrix_ms,fuor_object_tsp_ms," // FU-OR v1.5.2: 保留已有阶段耗时。
	                  << "fuor_terminal_object_id,fuor_route_start_cost,fuor_route_raw_transition_cost,fuor_route_transition_cost,fuor_route_raw_return_cost,fuor_route_return_cost,fuor_route_total_cost,fuor_route_edge_summary," // FU-OR v1.5.2: 同时记录 J(pi) 的基础边、加权边、末端回程和逐边明细。
	                  << "furh_topology_ms,furh_trajectory_ms,furh_total_plan_ms," // FU-OR v1.5.2: 拓扑、真实轨迹和完整规划耗时仍使用原定义。
                  << "furh_candidate_summary,fuor_object_summary,fuor_object_order,furh_support_summary,furh_commit_transition" // FU-OR: 可离线复盘 Frontier→对象→代表→顺序。
                  << std::endl;
  runtime_log_file_.flush();
  ROS_INFO("[FSM] Runtime state log opened: %s", runtime_log_path_.c_str());
}


void ExplorationFSM::writeRuntimeLog(const ros::Time &stamp) {
  // FU-RH: 只在探索开始且已有 odometry 时记录；PlanningRuntimeStats 始终来自最近一次 FU-RH 规划/提交快照。
  if (!runtime_log_open_ || !runtime_log_file_.is_open()) return;
  if (!fd_ || !fd_->have_odom_) return;
  if (state_ == INIT || state_ == WAIT_TRIGGER || state_ == FINISH || finish_cleanup_done_) return;
  if (!expl_manager_ || !expl_manager_->ed_) return;

  auto ed = expl_manager_->ed_; // FU-RH: 基础 next_pos/next_goal/EOWI 字段继续来自现有 ExplorationData。
  const auto &s = expl_manager_->getPlanningRuntimeStats(); // FU-RH: 只读最近一次单目标决策和 RUC 两阶段提交快照。
  const bool new_plan_snapshot =
      std::fabs(s.plan_ros_time - last_runtime_plan_ros_time_) > 1e-9;
  const bool state_changed = static_cast<int>(state_) != last_runtime_log_state_;
  if (!new_plan_snapshot && !state_changed && !last_runtime_log_time_.isZero() &&
      stamp >= last_runtime_log_time_ &&
      (stamp - last_runtime_log_time_).toSec() < 0.1) {
    return; // FU-OR: 高频 odometry 复用同一规划快照时不重复拼接 100+ 列长字符串。
  }
  last_runtime_log_time_ = stamp;
  last_runtime_plan_ros_time_ = s.plan_ros_time;
  last_runtime_log_state_ = static_cast<int>(state_);
  const double speed = fd_->odom_vel_.norm(); // FU-RH: 保留原 UAV 实际速度模长。
  const double retry_remaining = next_plan_retry_time_.isZero()
                                     ? 0.0
                                     : std::max(0.0, (next_plan_retry_time_ - stamp).toSec());

  runtime_log_file_ << std::fixed << std::setprecision(6)
                    << stamp.toSec() << ","
                    << fd_->state_str_[int(state_)] << ","
                    << fd_->odom_pos_.x() << "," << fd_->odom_pos_.y() << "," << fd_->odom_pos_.z() << ","
                    << fd_->odom_vel_.x() << "," << fd_->odom_vel_.y() << "," << fd_->odom_vel_.z() << ","
                    << speed << "," << fd_->odom_yaw_ << ","
                    << ed->next_pos_.x() << "," << ed->next_pos_.y() << "," << ed->next_pos_.z() << ","
                    << ed->next_goal_.x() << "," << ed->next_goal_.y() << "," << ed->next_goal_.z() << ","
                    << ed->next_yaw_ << ","
                    << (ed->eowi_used_ ? 1 : 0) << ","
                    << ed->eowi_base_time_ << "," << ed->eowi_inserted_time_ << ","
                    << ed->eowi_inserted_waypoints_.size() << ","
                    << ed->eowi_yaw_only_yaws_.size() << ","
                    << ed->frontiers_.size() << ","
                    << s.plan_ros_time << "," << s.refresh_update_cycle << "," << s.refresh_keep_cycles << ","
                    << s.total_frontier_count << "," << s.refresh_active_frontier_count << "," << s.max_refresh_age << "," << s.current_cell_id << ","
                    << s.mode << "," << s.reachable_count << "," << s.supportful_count << "," << s.supportless_count << ","
                    << s.local_candidate_count << "," << s.global_candidate_count << "," << s.local_to_global_fallback << ","
                    << s.local_retry_count << "," << s.failed_local_count << ","
                    << s.topology_cache_hit << "," << s.territory_count << ","
                    << s.object_count << "," << s.connected_object_count << ","
                    << s.singleton_object_count << "," << s.max_object_frontier_count << ","
                    << s.reachability_admission_enabled << "," // FU-OR v1.5.2: 当前规划快照使用的可达准入开关。
                    << s.terminal_return_enabled << "," // FU-OR v1.5.2: 当前规划快照使用的末端回程开关。
                    << s.routing_object_count << "," // FU-OR v1.5.2: 实际进入当前对象矩阵的对象数。
                    << s.admission_excluded_object_count << "," // FU-OR v1.5.2: 准入开启时被排除的对象数。
                    << s.unreachable_representative_object_count << "," // FU-OR v1.5.2: 已进入矩阵但 current 边为高代价的对象数。
                    << s.mapping_exact_count << "," << s.mapping_nearby_count << ","
                    << s.mapping_filtered_count << "," << s.filtered_residual_count << ","
                    << s.subgrid_residual_count << "," << s.residual_candidate_count << ","
                    << s.residual_ledger_size << "," << s.residual_blocked_count << ","
                    << s.collector_state << "," << s.collector_exit_trigger << ","
                    << s.collector_candidate_count << "," << s.collector_waiting_refresh << ","
                    << s.baseline_frontier_id << "," << s.baseline_motion_cost << ","
                    << s.all_unreachable_refresh_streak << ","
                    << s.representative_recovery_attempted << "," << s.representative_recovery_selected << ","
                    << plan_fail_streak_ << "," << retry_remaining << ","
                    << s.commit_active_before << "," << s.commit_generation << "," << s.commit_size << "," << s.commit_cells << ","
                    << s.commit_expanded_size << "," << s.commit_expanded_cells << ","
                    << s.target_frontier_id << "," << s.target_object_id << ","
                    << s.target_object_frontier_count << "," << s.target_object_singleton << ","
                    << s.target_owner_cell_id << "," << s.target_rank << "," << s.target_motion_cost << ","
                    << s.target_support_cell_count << "," << s.target_support_voxel_count << "," << s.target_support_cells << "," << s.target_local_overlap << "," << s.target_score << ","
                    << s.target_refresh_age << "," << s.target_region_type << "," << s.target_viewpoint_index << "," << s.target_visible_frontier_cells << ","
                    << s.target_territory_index << "," << s.target_unknown_node_count << ","
                    << s.target_portal_group_count << "," << s.target_adjacent_territory_count << ","
                    << s.target_same_active_region << "," << s.target_mapping_status << ","
                    << s.target_filtered_component_count << ","
                    << s.target_filtered_sample_count << ","
                    << s.target_filtered_residual << ","
                    << s.target_residual_type << "," << s.target_topology_tail << ","
                    << s.target_in_spatial_neighborhood << "," << s.target_residual_ledger_match << ","
                    << s.target_touches_map_boundary << "," << s.target_residual_no_progress << ","
                    << s.target_residual_signature_cells << ","
                    << s.target_x << "," << s.target_y << "," << s.target_z << "," << s.target_yaw << ","
                    << s.target_object_uncertainty_weight << "," // FU-OR v1.5.2: 目标对象离开边的 W；真实 target_motion_cost 保持原值。
                    << s.target_object_return_weight << "," // FU-OR v1.5.2: 目标对象末端回程系数 H。
                    << s.target_object_raw_return_cost << "," // FU-OR v1.5.2: 目标对象代表到规划起点的基础回程估计。
                    << s.target_object_weighted_return_cost << "," // FU-OR v1.5.2: 目标对象的 W×H×return 排序矩阵项。
                    << s.pending_valid << "," << s.commit_confirmed << "," << s.commit_active_after << "," << s.commit_cells_after << ","
                    << s.trajectory_attempts << "," << s.trajectory_failures << ","
                    << s.support_time_ms << "," << s.cost_time_ms << "," << s.decision_time_ms << ","
                    << s.object_matrix_time_ms << "," << s.object_tsp_time_ms << ","
                    << s.terminal_object_id << "," // FU-OR v1.5.2: 当前最终对象顺序的末对象编号。
                    << s.route_start_cost << "," // FU-OR v1.5.2: J(pi) 的 current->first 未加权起始项。
                    << s.route_raw_transition_cost << "," // FU-OR v1.5.2: 相同对象顺序下所有未加权 object->object 基础边之和。
                    << s.route_transition_cost << "," // FU-OR v1.5.2: J(pi) 的所有 W_source×object-edge 之和。
                    << s.route_raw_return_cost << "," // FU-OR v1.5.2: 末对象代表到本轮规划起点的未加权回程边。
                    << s.route_return_cost << "," // FU-OR v1.5.2: J(pi) 的 W_last×H_last×return 末端项。
                    << s.route_total_cost << "," // FU-OR v1.5.2: 起始项、过渡项和回程项之和。
                    << s.route_edge_summary << "," // FU-OR v1.5.2: 每条最终排序边的 raw/W/H/weighted 细节；内部不含逗号。
                    << s.topology_time_ms << "," << s.trajectory_time_ms << "," << s.total_plan_time_ms << ","
                    << s.candidate_summary << "," << s.object_summary << "," << s.object_order << ","
                    << s.support_summary << "," << s.commit_transition
                    << '\n';
}


void ExplorationFSM::closeRuntimeLogAndStopTimers() {
  // FINISH 状态只允许清理一次。否则 exec_timer_ 100Hz 会重复进入 FINISH 并持续输出。
  if (finish_cleanup_done_) return;
  finish_cleanup_done_ = true;

  if (runtime_log_file_.is_open()) {
    runtime_log_file_.flush();
    runtime_log_file_.close();
    runtime_log_open_ = false;
    ROS_INFO("[FSM] Runtime state log closed: %s", runtime_log_path_.c_str());
  }

  frontier_timer_.stop();
  safety_timer_.stop();
  exec_timer_.stop();
}


void ExplorationFSM::transitState(EXPL_STATE new_state, string pos_call) {
  int pre_s = int(state_);
  state_ = new_state;
  ROS_WARN_STREAM("[FSM] "
                  << "Transit state from " + fd_->state_str_[pre_s] + " to " +
                         fd_->state_str_[int(new_state)] + " by " + pos_call);
  LOG(WARNING) << "[FSM] "
               << "ROS Time: " << ros::Time::now()
               << " Transit state from " + fd_->state_str_[pre_s] + " to " +
                      fd_->state_str_[int(new_state)] + " by " + pos_call;
}
} // namespace fast_planner
