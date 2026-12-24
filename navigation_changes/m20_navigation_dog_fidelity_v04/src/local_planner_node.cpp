#include "m20_local_planner_ros2_dog_v03/local_planner_node.hpp"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <ament_index_cpp/get_package_share_directory.hpp>
namespace m20_local_planner_ros2
{
namespace
{
template<typename T> T dp(rclcpp::Node * n, const std::string & name, const T & v) {return n->declare_parameter<T>(name, v);}
std::chrono::nanoseconds period(double hz) {return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0/std::max(0.1,hz)));}
}

LocalPlannerNode::LocalPlannerNode(const rclcpp::NodeOptions & options)
: Node("m20_dog_local_planner_v04", options), config_(loadConfig())
{
  library_ = std::make_shared<PathLibrary>(); std::string err;
  if (!library_->load(config_.path_folder, config_.path_count, config_.path_sample_count,
      config_.grid_voxel_count_x * config_.grid_voxel_count_y, &err)) {throw std::runtime_error(err);}
  grid_ = std::make_unique<PointCloudGrid>(config_);
  debug_grid_ = std::make_unique<GridMap2D>();
  dwa_ = std::make_unique<DwaPlanner>(config_, library_);
  line_ = std::make_unique<LinePlanner>(config_, *dwa_);

  const auto odom_t = dp<std::string>(this,"odom_topic","/ODOM");
  const auto cloud_t = dp<std::string>(this,"cloud_topic","/NAV_POINTS");
  const auto path_t = dp<std::string>(this,"global_path_topic","/path_Astar");
  const auto local_t = dp<std::string>(this,"local_goal_topic","/local_goal");
  const auto goal_t = dp<std::string>(this,"goal_topic","/goal_pose");
  const auto internal_goal_t = dp<std::string>(
    this, "navigation_goal_topic", "/m20/navigation_goal");
  const auto cancel_t = dp<std::string>(this, "navigation_cancel_topic", "/m20/navigation_cancel");
  const auto action_name = dp<std::string>(this, "navigation_action_name", "/navigate_to_pose");
  const auto motion_t = dp<std::string>(this,"motion_info_topic","/MOTION_INFO");
  const auto cmd_t = dp<std::string>(this,"command_topic","/NAV_CMD");
  const auto nav_cmd_t = dp<std::string>(this,"nav_cmd_topic","/NAV_CMD");
  auto command_output_mode = dp<std::string>(this,"command_output_mode","cmd_vel");
  std::transform(command_output_mode.begin(), command_output_mode.end(),
    command_output_mode.begin(), [](unsigned char c) {return static_cast<char>(std::tolower(c));});

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_t, rclcpp::SensorDataQoS(), std::bind(&LocalPlannerNode::odometryHandler,this,std::placeholders::_1));
  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(cloud_t, rclcpp::SensorDataQoS(), std::bind(&LocalPlannerNode::laserCloudHandler,this,std::placeholders::_1));
  path_sub_ = create_subscription<nav_msgs::msg::Path>(path_t, rclcpp::QoS(5).reliable(), std::bind(&LocalPlannerNode::globalPathHandler,this,std::placeholders::_1));
  local_goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(local_t, rclcpp::QoS(5).reliable(), std::bind(&LocalPlannerNode::localGoalHandler,this,std::placeholders::_1));
  goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(goal_t, rclcpp::QoS(5).reliable(), std::bind(&LocalPlannerNode::goalHandler,this,std::placeholders::_1));
  motion_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    motion_t, rclcpp::SensorDataQoS(),
    std::bind(&LocalPlannerNode::motionOdomHandler, this, std::placeholders::_1));
  if (command_output_mode == "cmd_vel") {
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_t, 10);
  } else if (command_output_mode == "nav_cmd") {
#ifdef M20_DOG_V04_HAS_DRDDS
    nav_cmd_pub_ = create_publisher<drdds::msg::NavCmd>(nav_cmd_t, 10);
    publish_nav_cmd_ = true;
#else
    throw std::runtime_error(
            "command_output_mode=nav_cmd 需要狗上 drdds 接口；当前构建环境未找到 drdds。");
#endif
  } else {
    throw std::runtime_error(
            "command_output_mode 仅支持 cmd_vel 或 nav_cmd，当前值: " + command_output_mode);
  }
  status_pub_ = create_publisher<std_msgs::msg::Int32>("/PLANNER_STATUS",10); warning_pub_ = create_publisher<std_msgs::msg::Int32>("/PLANNER_WARNING",10);
  internal_goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(internal_goal_t, 10);
  cancel_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(cancel_t, 10);
  local_path_pub_ = create_publisher<nav_msgs::msg::Path>("/local_path",2); track_path_pub_ = create_publisher<nav_msgs::msg::Path>("/track_path_baselink",2);
  free_paths_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/free_paths",2); local_goal_base_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/local_goal_baselink",2);
  lookahead_point_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    config_.lookahead_point_topic, 2);
  mode_pub_ = create_publisher<std_msgs::msg::Bool>("/planner_mode",2);
  if (config_.publish_occupancy_grid) {
    occupancy_grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      config_.occupancy_grid_topic, 2);
  }
  RCLCPP_INFO(
    get_logger(), "速度输出模式: %s", publish_nav_cmd_ ? "nav_cmd (/NAV_CMD)" : "cmd_vel");

  navigation_action_server_ = rclcpp_action::create_server<NavigateToPose>(
    this, action_name,
    std::bind(&LocalPlannerNode::handleNavigationGoal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(&LocalPlannerNode::handleNavigationCancel, this, std::placeholders::_1),
    std::bind(&LocalPlannerNode::handleNavigationAccepted, this, std::placeholders::_1));
  navigation_action_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name);

  cancel_srv_ = create_service<std_srvs::srv::Trigger>(
    "/CANCEL_NAV_PLANNER",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
      bool have_active_goal = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        have_active_goal = current_goal_handle_ && current_goal_handle_->is_active();
      }
      if (!have_active_goal) {
        response->success = true;
        response->message = "no active navigation goal";
        return;
      }
      if (!navigation_action_client_->action_server_is_ready()) {
        response->success = false;
        response->message = "navigation action server is not ready";
        return;
      }
      navigation_action_client_->async_cancel_all_goals();
      response->success = true;
      response->message = "cancel request accepted";
    });
  mode_srv_ = create_service<std_srvs::srv::SetBool>(
    "/set_direct_line_mode",
    [this](
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      config_.direct_line_mode = request->data;
      line_->resetVelocity();
      response->success = true;
      response->message = request->data ? "direct line" : "DWA";
    });

  planner_timer_ = create_wall_timer(period(config_.planner_frequency), std::bind(&LocalPlannerNode::PlannerLoop,this));
  monitor_timer_ = create_wall_timer(period(config_.monitor_loop_frequency), std::bind(&LocalPlannerNode::MonitorLoop,this));
  action_timer_ = create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&LocalPlannerNode::actionLoop, this));
}

PlannerConfig LocalPlannerNode::loadConfig()
{
  PlannerConfig c;
#define D(NAME,MEMBER) c.MEMBER=dp(this,NAME,c.MEMBER)
  D("lookAheadDis",look_ahead_distance); D("maxSpeedX",max_speed_x); D("maxSpeedY",max_speed_y); D("maxTheta",max_theta);
  D("max_lateral_speed_track",max_lateral_speed_track);
  D("barking_deceleration",braking_deceleration); D("stop_distance",stop_distance); D("max_v_threshold",max_v_threshold);
  D("robotLength",robot_length); D("robotWidth",robot_width); D("sensorOffsetX",sensor_offset_x); D("sensorOffsetY",sensor_offset_y);
  D("obstacleHeightThre",obstacle_height_threshold); D("goal_in_ob_dis",goal_in_obstacle_distance); D("goal_in_ob_z",goal_in_obstacle_z); D("enable_goal_in_obstacle_check",enable_goal_in_obstacle_check); D("pointPerPathThre",point_per_path_threshold);
  D("grid_size_",grid_size); D("grid_occu_num_",grid_occupancy_count); D("grid_z_min",grid_z_min); D("grid_z_max",grid_z_max); D("enable_cloud_stacking",enable_cloud_stacking); D("cloud_stack_size",cloud_stack_size);
  D("enable_cloud_filter",enable_cloud_filter); D("cloud_filter_z_min",cloud_filter_z_min); D("cloud_filter_z_max",cloud_filter_z_max);
  D("cloud_filter_outer_min_x",cloud_filter_outer_min_x); D("cloud_filter_outer_max_x",cloud_filter_outer_max_x);
  D("cloud_filter_outer_min_y",cloud_filter_outer_min_y); D("cloud_filter_outer_max_y",cloud_filter_outer_max_y);
  D("cloud_filter_body_min_x",cloud_filter_body_min_x); D("cloud_filter_body_max_x",cloud_filter_body_max_x);
  D("cloud_filter_body_min_y",cloud_filter_body_min_y); D("cloud_filter_body_max_y",cloud_filter_body_max_y);
  D("directLine_mode",direct_line_mode); D("judge_close",judge_close); D("change_close",change_close); D("backward_mode",backward_mode); D("judge_turn",judge_turn);
  D("xy_tolerance",xy_tolerance); D("yaw_tolerance",yaw_tolerance); D("block_number",block_number); D("dwa_fine_tune_distance",dwa_fine_tune_distance);
  D("weight_goal",weight_goal); D("weight_yaw",weight_yaw); D("weight_spdy",weight_speed_y); D("weight_ob1",weight_obstacle_1); D("weight_ob2",weight_obstacle_2); D("weight_ob3",weight_obstacle_3);
  D("local_point_dis",local_point_distance); D("local_point_dis_v_max",local_point_distance_v_max); D("local_try",local_try); D("strict_external_local_goal",strict_external_local_goal);
  D("dog_local_goal_max_trajectory_range",dog_local_goal_max_trajectory_range);
  D("dog_local_goal_local_point_dis",dog_local_goal_local_point_distance);
  D("dog_local_goal_local_point_dis_v_max",dog_local_goal_local_point_distance_v_max);
  D("dog_local_goal_max_speed_x",dog_local_goal_max_speed_x);
  D("dog_local_goal_step_size",dog_local_goal_step_size);
  D("dog_local_goal_sharp_turn_angle",dog_local_goal_sharp_turn_angle_deg);
  D("dog_local_goal_search_window",dog_local_goal_search_window);
  D("dog_local_goal_path_epsilon",dog_local_goal_path_epsilon);
  D("global_plan_prune_distance",global_plan_prune_distance); D("global_plan_local_map_ratio",global_plan_local_map_ratio);
  D("path_num",path_count); D("path_sample_num",path_sample_count); D("grid_voxel_size",grid_voxel_size); D("grid_voxel_offset_x",grid_voxel_offset_x); D("grid_voxel_offset_y",grid_voxel_offset_y); D("grid_voxel_num_x",grid_voxel_count_x); D("grid_voxel_num_y",grid_voxel_count_y);
  D("turn_yaw_kp",turn_yaw_kp); D("angleThreshold",angle_threshold_deg); D("sumAngleThreshold",sum_angle_threshold_deg); D("minSegmentLength",min_segment_length); D("trackDis",track_distance); D("speed_ratio",speed_ratio); D("speed_ratio_yaw",speed_ratio_yaw);
  D("dl_min_yaw",direct_min_yaw); D("dl_min_x",direct_min_x); D("dl_min_y",direct_min_y); D("pl_min_yaw",planner_min_yaw); D("pl_min_x",planner_min_x); D("pl_min_y",planner_min_y); D("dl_line_yaw_min",direct_line_yaw_min);
  D("fine_tune_min_x",fine_tune_min_x); D("fine_tune_min_y",fine_tune_min_y); D("fine_tune_fallback_without_path",fine_tune_fallback_without_path);
  D("close_deceleration",close_deceleration); D("proximity_distance",proximity_distance); D("warning_threshold",warning_threshold); D("vel_acc_threshold",velocity_acceleration_threshold); D("x_acc_increment",x_acc_increment);
  D("count_num",count_num); D("only_rotate_yaw",only_rotate_yaw); D("adjust_yaw_min_",adjust_yaw_min_deg); D("rotate_detect_dis",rotate_detect_distance); D("turn_approach_threshold",turn_approach_threshold); D("monitor_loop_frequency",monitor_loop_frequency); D("planner_frequency",planner_frequency); D("sharp_turn_angle",sharp_turn_angle_deg);
  D("strict_binary_path_hysteresis",strict_binary_path_hysteresis);
  D("enable_path_hysteresis",enable_path_hysteresis);
#undef D
  c.base_frame=dp<std::string>(this,"base_frame",c.base_frame); c.global_frame=dp<std::string>(this,"global_frame",c.global_frame);
  c.publish_debug=dp(this,"publish_debug",c.publish_debug);
  c.performance_log=dp(this,"performance_log",c.performance_log);
  c.performance_log_interval_ms=dp(this,"performance_log_interval_ms",c.performance_log_interval_ms);
  c.use_dog_global_local_goal=dp(this,"use_dog_global_local_goal",c.use_dog_global_local_goal);
  c.publish_occupancy_grid=dp(this,"publish_occupancy_grid",c.publish_occupancy_grid);
  c.occupancy_grid_topic=dp<std::string>(this,"occupancy_grid_topic",c.occupancy_grid_topic);
  c.lookahead_point_topic=dp<std::string>(this,"lookahead_point_topic",c.lookahead_point_topic);
  c.local_goal_timeout=dp(this,"local_goal_timeout",c.local_goal_timeout); c.enforce_cloud_frame=dp(this,"enforce_cloud_frame",c.enforce_cloud_frame);
  c.motion_feedback_timeout=dp(this,"motion_feedback_timeout",c.motion_feedback_timeout);
  c.motion_stall_command_linear_threshold=dp(this,"motion_stall_command_linear_threshold",c.motion_stall_command_linear_threshold);
  c.motion_stall_command_yaw_threshold=dp(this,"motion_stall_command_yaw_threshold",c.motion_stall_command_yaw_threshold);
  c.motion_stall_actual_linear_threshold=dp(this,"motion_stall_actual_linear_threshold",c.motion_stall_actual_linear_threshold);
  c.motion_stall_actual_yaw_threshold=dp(this,"motion_stall_actual_yaw_threshold",c.motion_stall_actual_yaw_threshold);
  c.motion_stall_duration=dp(this,"motion_stall_duration",c.motion_stall_duration);
  const std::string def =
    ament_index_cpp::get_package_share_directory("m20_navigation_dog_fidelity_v04") +
    "/paths/first";
  c.path_folder = dp<std::string>(this, "path_folder", def);
  return c;
}

Pose2D LocalPlannerNode::pose2D(const geometry_msgs::msg::Pose & p)
{
  const auto & q=p.orientation; return Pose2D{p.position.x,p.position.y,std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};
}
Pose2D LocalPlannerNode::globalToBase(const Pose2D & g) const
{
  const double dx=g.x-robot_pose_.x,dy=g.y-robot_pose_.y,c=std::cos(robot_pose_.yaw),s=std::sin(robot_pose_.yaw);
  return Pose2D{c*dx+s*dy,-s*dx+c*dy,normalizeAngle(g.yaw-robot_pose_.yaw)};
}
void LocalPlannerNode::odometryHandler(nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> l(mutex_); Pose2D raw=pose2D(msg->pose.pose); const double c=std::cos(raw.yaw),s=std::sin(raw.yaw);
  robot_pose_.x=raw.x-c*config_.sensor_offset_x+s*config_.sensor_offset_y; robot_pose_.y=raw.y-s*config_.sensor_offset_x-c*config_.sensor_offset_y; robot_pose_.yaw=raw.yaw;
  have_odom_=true; dwa_->updateOdom(robot_pose_.x,robot_pose_.y,robot_pose_.yaw);
  // Deliberately ignore msg->twist: recovered binary uses ODOM pose only.
}
void LocalPlannerNode::laserCloudHandler(sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  const auto total_begin = std::chrono::steady_clock::now();
  if (config_.enforce_cloud_frame && !msg->header.frame_id.empty() && msg->header.frame_id != config_.base_frame) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Reject cloud frame '%s'; expected '%s'",msg->header.frame_id.c_str(),config_.base_frame.c_str()); return;}
  PointCloudFilterStats stats;
  std::string err; if (!grid_->update(*msg,&err,&stats)) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"cloud: %s",err.c_str());return;}
  const auto snapshot = grid_->snapshot();
  const auto grid_ready = std::chrono::steady_clock::now();
  if (config_.publish_occupancy_grid && occupancy_grid_pub_ && snapshot) {
    debug_grid_->update(*snapshot);
    publishOccupancyGrid(*debug_grid_);
  }
  const auto callback_end = std::chrono::steady_clock::now();
  if (config_.performance_log) {
    const auto interval = std::chrono::milliseconds(std::max(1, config_.performance_log_interval_ms));
    if (last_cloud_performance_log_.time_since_epoch().count() == 0 || callback_end - last_cloud_performance_log_ >= interval) {
      RCLCPP_INFO(get_logger(),
        "[性能][栅格] 输入=%zu 接受=%zu 地图点=%zu 占据投影=%zu 更新=%.3fms 调试栅格/发布=%.3fms 总计=%.3fms",
        stats.input_points, stats.accepted_points, snapshot ? snapshot->points.size() : 0U,
        snapshot ? snapshot->occupied_ids.size() : 0U,
        std::chrono::duration<double, std::milli>(grid_ready - total_begin).count(),
        std::chrono::duration<double, std::milli>(callback_end - grid_ready).count(),
        std::chrono::duration<double, std::milli>(callback_end - total_begin).count());
      last_cloud_performance_log_ = callback_end;
    }
  }
  std::lock_guard<std::mutex> l(mutex_); have_cloud_=true; dwa_->updateMap(snapshot);
}
void LocalPlannerNode::globalPathHandler(nav_msgs::msg::Path::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_ || !sameStamp(msg->header.stamp, current_action_goal_.header.stamp)) {
    return;
  }
  if (msg->poses.empty()) {
    dwa_->pathHandler(nullptr);
    return;
  }
  dwa_->pathHandler(msg.get());
}
void LocalPlannerNode::localGoalHandler(geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_ || !sameStamp(msg->header.stamp, current_action_goal_.header.stamp)) {
    return;
  }
  dwa_->updateLocalGoal(msg.get());
  local_goal_rx_ = now();
}
void LocalPlannerNode::goalHandler(geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!navigation_action_client_->action_server_is_ready()) {
    RCLCPP_ERROR(get_logger(), "收到 /goal_pose，但 /navigate_to_pose Action Server 尚未就绪");
    return;
  }
  NavigateToPose::Goal action_goal;
  action_goal.pose = *msg;
  if (action_goal.pose.header.frame_id.empty()) {
    action_goal.pose.header.frame_id = config_.global_frame;
  }
  action_goal.pose.header.stamp = now();
  navigation_action_client_->async_send_goal(action_goal);
}
void LocalPlannerNode::motionOdomHandler(nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> l(mutex_);
  // /odom_fangzhen 是 nav_msgs/Odometry；twist 的 child-frame 速度用于比对 cmd_vel 与实际运动。
  motion_velocity_ = {
    msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.angular.z};
  motion_odom_rx_ = now();
  have_motion_odom_ = true;
}

void LocalPlannerNode::publishStop(int status)
{
  previous_command_=geometry_msgs::msg::Twist{}; publishCommand(previous_command_); std_msgs::msg::Int32 s;s.data=status;status_pub_->publish(s);
}

void LocalPlannerNode::publishCommand(const geometry_msgs::msg::Twist & command)
{
#ifdef M20_DOG_V04_HAS_DRDDS
  if (publish_nav_cmd_) {
    drdds::msg::NavCmd nav_cmd;
    // 狗上 drdds 的 NavCmd 使用公开 data 字段，不是 data() 访问器。
    auto & data = nav_cmd.data;
    data.x_vel = static_cast<float>(command.linear.x);
    data.y_vel = static_cast<float>(command.linear.y);
    data.yaw_vel = static_cast<float>(command.angular.z);
    nav_cmd_pub_->publish(nav_cmd);
    return;
  }
#endif
  if (cmd_pub_) {cmd_pub_->publish(command);}
}

void LocalPlannerNode::publishOccupancyGrid(const GridMap2D & grid)
{
  nav_msgs::msg::OccupancyGrid message;
  message.header.stamp = now();
  message.header.frame_id = config_.base_frame;
  message.info.resolution = static_cast<float>(grid.resolution());
  message.info.width = static_cast<uint32_t>(grid.countX());
  message.info.height = static_cast<uint32_t>(grid.countY());
  message.info.origin.position.x = grid.offsetX();
  message.info.origin.position.y = grid.offsetY();
  message.info.origin.orientation.w = 1.0;
  message.data.assign(
    static_cast<std::size_t>(grid.countX() * grid.countY()), static_cast<int8_t>(0));
  for (int ix = 0; ix < grid.countX(); ++ix) {
    for (int iy = 0; iy < grid.countY(); ++iy) {
      const std::size_t destination = static_cast<std::size_t>(iy * grid.countX() + ix);
      message.data[destination] = grid.occupied(ix, iy) ? 100 : 0;
    }
  }
  occupancy_grid_pub_->publish(message);
}

void LocalPlannerNode::reportMotionStall(
  const geometry_msgs::msg::Twist &, int)
{
  // 保留调用接口，关闭点云和运动诊断日志。
}

void LocalPlannerNode::PlannerLoop()
{
  std::lock_guard<std::mutex> l(mutex_); if(!active_||!have_odom_||!have_cloud_){return;}
  std_msgs::msg::Bool m;m.data=config_.direct_line_mode;mode_pub_->publish(m);
  if(config_.direct_line_mode && have_direct_goal_){
    const Pose2D g=globalToBase(pose2D(direct_goal_.pose)); const auto snap=grid_->snapshot(); if(!snap){return;}
    const auto r=line_->runLine(g,*snap,previous_command_,now()); previous_command_=r.command;publishCommand(r.command);track_path_pub_->publish(r.track_path);
    std_msgs::msg::Int32 s;s.data=r.goal_reached?PlannerStatus::kIdleOrReached:(r.blocked?PlannerStatus::kObstacleBlocked:PlannerStatus::kRunning);status_pub_->publish(s); reportMotionStall(r.command,s.data); if(r.goal_reached){markGoalSucceededLocked();} return;
  }
  const bool fresh=local_goal_rx_.nanoseconds()!=0 && (now()-local_goal_rx_).seconds()<=config_.local_goal_timeout; dwa_->setLocalGoalFresh(fresh);dwa_->setCycleStamp(now());
  auto r=dwa_->runDWA(0); previous_command_=r.command;publishCommand(r.command); std_msgs::msg::Int32 s;s.data=r.status;status_pub_->publish(s); reportMotionStall(r.command, r.status);
  if (r.status == PlannerStatus::kGoalInObstacle || r.status == PlannerStatus::kNoFeasiblePath) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "规划器状态=%d（1102=终点在障碍内, 1101=无可行轨迹），cmd零输出；检查终点/地图或等待人工接管", r.status);
  }
  if (config_.performance_log) {
    const auto log_now = std::chrono::steady_clock::now();
    const auto interval = std::chrono::milliseconds(std::max(1, config_.performance_log_interval_ms));
    if (last_dwa_performance_log_.time_since_epoch().count() == 0 || log_now - last_dwa_performance_log_ >= interval) {
      RCLCPP_INFO(get_logger(),
        "[性能][DWA] 总=%.3fms 目标=%.3fms 候选=%.3fms 罚分=%.3fms 选轨/精检=%.3fms 指令=%.3fms 可视化=%.3fms 地图点=%zu 占据=%zu 路径=%zu 重试=%zu",
        r.total_ms, r.goal_ms, r.candidate_filter_ms, r.path_penalty_ms,
        r.selection_ms, r.command_ms, r.visualization_ms, r.map_points,
        r.occupied_cells, r.trajectory_count, r.judge_path_rejected);
      last_dwa_performance_log_ = log_now;
    }
  }
  if (r.local_path.poses.size()) {
    local_path_pub_->publish(r.local_path);
  }
  if (config_.publish_debug && r.free_paths.width) {
    free_paths_pub_->publish(r.free_paths);
  }
  local_goal_base_pub_->publish(r.local_goal_base);
  double lookahead_x = 0.0, lookahead_y = 0.0, lookahead_yaw = 0.0;
  if (dwa_->getLocalGoal(lookahead_x, lookahead_y, lookahead_yaw)) {
    geometry_msgs::msg::PoseStamped lookahead;
    lookahead.header.stamp = now();
    lookahead.header.frame_id = config_.global_frame;
    lookahead.pose.position.x = lookahead_x;
    lookahead.pose.position.y = lookahead_y;
    lookahead.pose.orientation.z = std::sin(lookahead_yaw * 0.5);
    lookahead.pose.orientation.w = std::cos(lookahead_yaw * 0.5);
    lookahead_point_pub_->publish(lookahead);
  }
  if(r.goal_reached){markGoalSucceededLocked();}
}
void LocalPlannerNode::MonitorLoop()
{
  std::lock_guard<std::mutex> l(mutex_);
  if (
    previous_command_.linear.x == 0.0 && previous_command_.linear.y == 0.0 &&
    previous_command_.angular.z == 0.0)
  {
    return;
  }
  RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,
    "pose[%.3f %.3f %.3f] cmd[%.3f %.3f %.3f]",
    robot_pose_.x,robot_pose_.y,robot_pose_.yaw,
    previous_command_.linear.x,previous_command_.linear.y,previous_command_.angular.z);
}
}  // namespace m20_local_planner_ros2
