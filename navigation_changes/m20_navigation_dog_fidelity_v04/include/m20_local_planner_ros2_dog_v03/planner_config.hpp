#pragma once
#include <string>

namespace m20_local_planner_ros2
{
struct PlannerConfig
{
  // Names intentionally mirror the recovered YAML/binary parameters.
  double look_ahead_distance{1.5};
  double max_speed_x{1.5};
  double max_speed_y{0.6};
  // V5.1: far-stage DWA only selects templates with |vy| <= this cap, so
  // normal path following does not crab sideways. Near-goal fine tuning
  // (within dwa_fine_tune_distance) still uses max_speed_y.
  double max_lateral_speed_track{0.15};
  double max_theta{1.0};
  double braking_deceleration{1.0};
  double stop_distance{0.7};
  double max_v_threshold{1.2};

  double robot_length{0.84};
  double robot_width{0.5};
  double sensor_offset_x{0.0};
  double sensor_offset_y{0.0};
  double obstacle_height_threshold{0.10};
  double goal_in_obstacle_distance{0.25};
  double goal_in_obstacle_z{0.5};
  // V5.3: 终点常贴近电梯按钮墙/门框，原 0.25 m 点云否决会让狗在终点前原地不动。
  // 关闭后仍保留局部轨迹碰撞检查和可达性约束，仅不再用点云否决终点。
  bool enable_goal_in_obstacle_check{true};
  int point_per_path_threshold{1};

  double grid_size{0.05};
  int grid_occupancy_count{2};
  double grid_z_min{-0.30};
  double grid_z_max{0.60};
  bool enable_cloud_stacking{false};
  int cloud_stack_size{1};

  // 点云在进入规划栅格前的统一过滤参数。调试占据图与碰撞判断均使用过滤后的点。
  bool enable_cloud_filter{true};
  double cloud_filter_z_min{0.10};
  double cloud_filter_z_max{0.60};
  double cloud_filter_outer_min_x{-4.0};
  double cloud_filter_outer_max_x{4.0};
  double cloud_filter_outer_min_y{-4.0};
  double cloud_filter_outer_max_y{4.0};
  double cloud_filter_body_min_x{-0.45};
  double cloud_filter_body_max_x{0.45};
  double cloud_filter_body_min_y{-0.25};
  double cloud_filter_body_max_y{0.25};

  bool direct_line_mode{true};
  bool judge_close{false};
  bool change_close{true};
  bool backward_mode{false};
  bool judge_turn{false};

  double xy_tolerance{0.1};
  double yaw_tolerance{0.1};
  int block_number{1};
  double dwa_fine_tune_distance{0.5};

  double weight_goal{1.0};
  double weight_yaw{0.5};
  double weight_speed_y{0.2};
  double weight_obstacle_1{0.6};
  double weight_obstacle_2{0.8};
  double weight_obstacle_3{1.0};

  double local_point_distance{3.0};
  double local_point_distance_v_max{5.0};
  bool local_try{true};
  bool strict_external_local_goal{true};
  // global_planner v1.0.10 calculateGlobalPoint compatibility mode.  These
  // parameters are intentionally separate from the legacy ROS2 fallback.
  bool use_dog_global_local_goal{true};
  double dog_local_goal_max_trajectory_range{2.0};
  double dog_local_goal_local_point_distance{0.0};
  double dog_local_goal_local_point_distance_v_max{0.0};
  double dog_local_goal_max_speed_x{1.0};
  double dog_local_goal_step_size{0.4};
  double dog_local_goal_sharp_turn_angle_deg{45.0};
  int dog_local_goal_search_window{10};
  double dog_local_goal_path_epsilon{1e-6};
  // 参考 TEB：裁剪已走路径，并只在局部栅格有效半径内截取前方全局路径段。
  double global_plan_prune_distance{0.5};
  double global_plan_local_map_ratio{0.85};

  int path_count{4641};
  int path_sample_count{10};
  double grid_voxel_size{0.05};
  double grid_voxel_offset_x{-1.475};
  double grid_voxel_offset_y{-1.975};
  int grid_voxel_count_x{90};
  int grid_voxel_count_y{80};

  double turn_yaw_kp{1.5};
  double angle_threshold_deg{30.0};
  double sum_angle_threshold_deg{75.0};
  double min_segment_length{0.02};
  double track_distance{1.5};
  double speed_ratio{1.0};
  double speed_ratio_yaw{1.0};

  double direct_min_yaw{0.7};
  double direct_min_x{0.25};
  double direct_min_y{0.25};
  // V5.4: 终点微调最小速度回退至与原版 dl_min_x/y 一致，避免 0.08 m/s 掉进 Go2 起步死区。
  double fine_tune_min_x{0.25};
  double fine_tune_min_y{0.30};
  // V5.3: 终点微调阶段若全部候选轨迹都因贴近墙面被判碰撞，仍允许直接微调收敛。
  bool fine_tune_fallback_without_path{true};
  double planner_min_yaw{0.25};
  double planner_min_x{0.25};
  double planner_min_y{0.25};
  double direct_line_yaw_min{0.2};
  double close_deceleration{1.0};
  double proximity_distance{0.5};
  double warning_threshold{10.0};
  double velocity_acceleration_threshold{1.0};
  double x_acc_increment{0.05};

  int count_num{10};
  double only_rotate_yaw{0.35};
  double adjust_yaw_min_deg{1.0};
  double rotate_detect_distance{0.0};
  double turn_approach_threshold{0.2};
  double monitor_loop_frequency{10.0};
  double planner_frequency{10.0};
  double sharp_turn_angle_deg{60.0};
  bool strict_binary_path_hysteresis{false};
  bool enable_path_hysteresis{false};

  // ROS2-only interface knobs. These are not planner-algorithm extensions.
  std::string base_frame{"base_link"};
  std::string global_frame{"odom"};
  std::string path_folder;
  bool publish_debug{true};
  // 性能统计默认关闭；启用后仅记录耗时，不改变规划结果。
  bool performance_log{false};
  int performance_log_interval_ms{1000};
  // 仅发布规划器实际使用的二维占据栅格，不参与 DWA 与直线模式的任何判断。
  bool publish_occupancy_grid{true};
  std::string occupancy_grid_topic{"/m20_dog_v03/local_occupancy"};
  // DWA 从全局路径选择的当前前视点，使用 global_frame 发布，供 RViz 调试。
  std::string lookahead_point_topic{"/m20_dog_v03/lookahead_point"};
  double local_goal_timeout{1.0};
  bool enforce_cloud_frame{true};
  // 仅用于诊断：指令非零而实际里程计持续静止时输出疑似碰撞/受阻日志，不改变控制。
  double motion_feedback_timeout{0.5};
  double motion_stall_command_linear_threshold{0.05};
  double motion_stall_command_yaw_threshold{0.05};
  double motion_stall_actual_linear_threshold{0.03};
  double motion_stall_actual_yaw_threshold{0.03};
  double motion_stall_duration{0.5};
};
}  // namespace m20_local_planner_ros2
