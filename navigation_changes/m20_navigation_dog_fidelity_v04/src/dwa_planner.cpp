#include "m20_local_planner_ros2_dog_v03/dwa_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <queue>

#include <sensor_msgs/msg/point_field.hpp>

#include "m20_local_planner_ros2_dog_v03/binary_selection_policy.hpp"

namespace m20_local_planner_ros2
{
namespace
{
void setFloat(uint8_t * dst, float value) {std::memcpy(dst, &value, sizeof(float));}

double elapsedMilliseconds(
  const std::chrono::steady_clock::time_point & begin,
  const std::chrono::steady_clock::time_point & end)
{
  return std::chrono::duration<double, std::milli>(end - begin).count();
}

DogLocalGoalConfig dogLocalGoalConfig(const PlannerConfig & config)
{
  DogLocalGoalConfig dog;
  dog.max_trajectory_range = config.dog_local_goal_max_trajectory_range;
  dog.local_point_distance = config.dog_local_goal_local_point_distance;
  dog.local_point_distance_v_max = config.dog_local_goal_local_point_distance_v_max;
  dog.max_speed_x = config.dog_local_goal_max_speed_x;
  dog.step_size = config.dog_local_goal_step_size;
  dog.sharp_turn_angle_deg = config.dog_local_goal_sharp_turn_angle_deg;
  dog.search_window = config.dog_local_goal_search_window;
  return dog;
}
}

DwaPlanner::DwaPlanner(const PlannerConfig & config, std::shared_ptr<const PathLibrary> library)
: config_(config), library_(std::move(library)), dog_local_goal_selector_(dogLocalGoalConfig(config))
{
  const std::size_t n = library_->trajectories().size();
  path_data_.path_penalty.resize(n, 0);
  path_data_.path_penalty_1.resize(n, 0U);
  path_data_.path_penalty_2.resize(n, 0U);
  path_data_.path_penalty_3.resize(n, 0U);
}

void DwaPlanner::updateGoal(double x, double y, double yaw)
{
  final_goal_global_ = Pose2D{x, y, yaw};
  have_final_goal_ = true;
  have_explicit_final_goal_ = true;
}

void DwaPlanner::updateOdom(double x, double y, double yaw)
{
  odom_ = Pose2D{x, y, yaw}; have_odom_ = true;
}

void DwaPlanner::pathHandler(const nav_msgs::msg::Path * path)
{
  if (path == nullptr) {
    have_global_path_ = false;
    global_path_.poses.clear();
    dog_local_goal_selector_.clear();
    have_local_goal_ = false;
    return;
  }
  const bool path_changed = !have_global_path_ || !sameGlobalPath(global_path_, *path);
  global_path_ = *path; have_global_path_ = !global_path_.poses.empty();
  if (!have_global_path_) {
    dog_local_goal_selector_.clear();
    have_local_goal_ = false;
    return;
  }

  const Pose2D path_end = poseFromStamped(global_path_.poses.back());
  const double endpoint_delta = std::hypot(
    path_end.x - final_goal_global_.x, path_end.y - final_goal_global_.y);
  // Preserve an explicit /goal_pose yaw when Nav2's path terminates at the same
  // task goal.  A path to a genuinely different endpoint starts a new task and
  // falls back to the path-end orientation.
  const double endpoint_match_tolerance = std::max(0.05, config_.xy_tolerance);
  if (!have_explicit_final_goal_ || !have_final_goal_ ||
    endpoint_delta > endpoint_match_tolerance)
  {
    final_goal_global_ = path_end;
    have_final_goal_ = true;
    have_explicit_final_goal_ = false;
  }
  if (path_changed) {
    resetDogLocalGoalPath();
    have_local_goal_ = false;
  }
}

bool DwaPlanner::sameGlobalPath(
  const nav_msgs::msg::Path & lhs, const nav_msgs::msg::Path & rhs) const
{
  if (lhs.header.frame_id != rhs.header.frame_id) {return false;}
  if (lhs.poses.size() != rhs.poses.size()) {return false;}
  const double epsilon = std::max(0.0, config_.dog_local_goal_path_epsilon);
  for (std::size_t i = 0U; i < lhs.poses.size(); ++i) {
    const Pose2D a = poseFromStamped(lhs.poses[i]);
    const Pose2D b = poseFromStamped(rhs.poses[i]);
    if (std::abs(a.x - b.x) > epsilon || std::abs(a.y - b.y) > epsilon ||
      std::abs(normalizeAngle(a.yaw - b.yaw)) > epsilon)
    {
      return false;
    }
  }
  return true;
}

void DwaPlanner::resetDogLocalGoalPath()
{
  std::vector<Pose2D> ordered_path;
  ordered_path.reserve(global_path_.poses.size());
  for (const auto & pose : global_path_.poses) {
    ordered_path.push_back(poseFromStamped(pose));
  }
  dog_local_goal_selector_.reset(ordered_path);
}

void DwaPlanner::updateLocalGoal(const geometry_msgs::msg::PoseStamped * goal)
{
  if (goal == nullptr) {have_local_goal_ = false; return;}
  local_goal_global_ = poseFromStamped(*goal); have_local_goal_ = true;
}

void DwaPlanner::resetNavigation()
{
  final_goal_global_ = Pose2D{};
  local_goal_global_ = Pose2D{};
  have_final_goal_ = false;
  have_explicit_final_goal_ = false;
  have_local_goal_ = false;
  local_goal_fresh_ = false;
  global_path_ = nav_msgs::msg::Path{};
  have_global_path_ = false;
  dog_local_goal_selector_.clear();
  selected_path_ = -1;
  previous_selected_path_ = -1;
  selected_score_ = 0.0;
  judge_path_rejected_ = 0U;
  resetPathPenalties(&path_data_);
}

void DwaPlanner::updateMap(std::shared_ptr<const GridMapSnapshot> snapshot) {map_ = std::move(snapshot);}

Pose2D DwaPlanner::poseFromStamped(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & q = pose.pose.orientation;
  const double sy = 2.0 * (q.w * q.z + q.x * q.y);
  const double cy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return Pose2D{pose.pose.position.x, pose.pose.position.y, std::atan2(sy, cy)};
}

Pose2D DwaPlanner::globalToBase(const Pose2D & global) const
{
  const double dx = global.x - odom_.x;
  const double dy = global.y - odom_.y;
  const double c = std::cos(odom_.yaw), s = std::sin(odom_.yaw);
  return Pose2D{c * dx + s * dy, -s * dx + c * dy, normalizeAngle(global.yaw - odom_.yaw)};
}

void DwaPlanner::resetPathPenalties(PathData * data) const
{
  std::fill(data->path_penalty.begin(), data->path_penalty.end(), 0);
  std::fill(data->path_penalty_1.begin(), data->path_penalty_1.end(), 0U);
  std::fill(data->path_penalty_2.begin(), data->path_penalty_2.end(), 0U);
  std::fill(data->path_penalty_3.begin(), data->path_penalty_3.end(), 0U);
}

bool DwaPlanner::velocityFeasible(const Trajectory & trajectory) const
{
  const double vx = trajectory.velocity.x;
  const double vy = trajectory.velocity.y;
  const double wz = trajectory.velocity.yaw;
  if (vx > config_.max_speed_x) {return false;}
  if (std::abs(vx) > kVelocityZeroThreshold && std::abs(vx) < config_.planner_min_x) {return false;}
  if (std::abs(vy) > kVelocityZeroThreshold && std::abs(vy) < config_.planner_min_y) {return false;}
  if (std::abs(wz) > kVelocityZeroThreshold && std::abs(wz) < config_.planner_min_yaw) {return false;}
  return true;
}

void DwaPlanner::updatePathPenalty(PathData * data)
{
  if (!map_) {return;}
  const auto update_count = [&](const CorrespondenceTable & table, int grid_id) {
      const int32_t * b = table.begin(static_cast<std::size_t>(grid_id));
      const int32_t * e = table.end(static_cast<std::size_t>(grid_id));
      if (!b || !e) {return;}
      for (auto it = b; it != e; ++it) {
        const int id = *it;
        if (id >= 0 && static_cast<std::size_t>(id) < data->path_penalty.size()) {
          ++data->path_penalty[static_cast<std::size_t>(id)];  // duplicates intentionally count
        }
      }
    };
  const auto update_flag = [](const CorrespondenceTable & table, int grid_id, std::vector<uint8_t> * flags) {
      const int32_t * b = table.begin(static_cast<std::size_t>(grid_id));
      const int32_t * e = table.end(static_cast<std::size_t>(grid_id));
      if (!b || !e) {return;}
      for (auto it = b; it != e; ++it) {
        const int id = *it;
        if (id >= 0 && static_cast<std::size_t>(id) < flags->size()) {
          (*flags)[static_cast<std::size_t>(id)] = 1U;
        }
      }
    };

  for (const int grid_id : map_->occupied_ids) {
    update_count(library_->collisionTable(), grid_id);
    update_flag(library_->penalty1Table(), grid_id, &data->path_penalty_1);
    update_flag(library_->penalty2Table(), grid_id, &data->path_penalty_2);
    update_flag(library_->penalty3Table(), grid_id, &data->path_penalty_3);
  }
}

bool DwaPlanner::judgePath(
  int path_id, const std::vector<int> &, const std::vector<int> &) const
{
  if (!map_ || path_id < 0 || static_cast<std::size_t>(path_id) >= library_->trajectories().size()) {
    return false;
  }
  const auto & trajectory = library_->trajectories()[static_cast<std::size_t>(path_id)];
  const double half_l = config_.robot_length * 0.5;
  const double half_w = config_.robot_width * 0.5;
  int blocked = 0;
  const double wz = trajectory.velocity.yaw;

  for (std::size_t i = 0; i < trajectory.samples.size(); ++i) {
    const auto & sample = trajectory.samples[i];
    // Binary computes (i+1)*wz*0.1; path files are generated with the same horizon.
    const double yaw = static_cast<double>(i + 1U) * wz * 0.1;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (const auto & obstacle : map_->points) {
      const double dx = static_cast<double>(obstacle.x) - sample.x;
      const double dy = static_cast<double>(obstacle.y) - sample.y;
      if (dx * dx + dy * dy > 4.0) {continue;}  // recovered 2 m pre-check
      const double longitudinal = dx * c + dy * s;
      const double lateral = -dx * s + dy * c;
      if (std::abs(longitudinal) <= half_l && std::abs(lateral) <= half_w) {
        ++blocked;
        if (blocked >= std::max(1, config_.block_number)) {return false;}
      }
    }
  }
  return true;
}

double DwaPlanner::pathScore(
  const Trajectory & trajectory, std::size_t path_id, const PathData & data,
  const Pose2D & goal_base) const
{
  // Bag-verified V3.0.14 formula: the direction term is the bearing from the
  // robot origin to local_goal minus the candidate endpoint yaw.  Using the
  // bearing from candidate endpoint to local_goal changes vy/wz selection.
  const double dx = goal_base.x - config_.speed_ratio * trajectory.endpoint.x;
  const double dy = goal_base.y - config_.speed_ratio * trajectory.endpoint.y;
  const double distance = std::hypot(dx, dy);
  const double residual_heading = normalizeAngle(
    std::atan2(goal_base.y, goal_base.x) -
    config_.speed_ratio_yaw * trajectory.endpoint.yaw);
  const double forward_penalty = trajectory.velocity.x <= kVelocityZeroThreshold ? 1.0 : 0.0;
  return config_.weight_goal * distance +
    config_.weight_yaw * std::abs(residual_heading) +
    config_.weight_obstacle_3 * data.path_penalty_3[path_id] +
    config_.weight_obstacle_2 * data.path_penalty_2[path_id] +
    config_.weight_obstacle_1 * data.path_penalty_1[path_id] +
    config_.weight_speed_y * std::abs(trajectory.velocity.y) +
    forward_penalty;
}

int DwaPlanner::pathScoreAndSelect(PathData * data, int)
{
  if (!have_odom_ || !have_local_goal_) {return -1;}
  const Pose2D goal_base = globalToBase(local_goal_global_);
  const std::size_t n = library_->trajectories().size();

  // V5.4 两级选轨：
  // Pass 1 仍优先限制 |vy| <= max_lateral_speed_track（保持直道不蟹行）；
  // 仅当 Pass 1 在窄拐角下全部不可行（原版会退化为 1101 kNoFeasiblePath 零速卡死）时，
  // Pass 2 自动放开 |vy| 限制至完整轨迹库（同时保留 Pass 1 已判定碰撞的标记，避免重复检查）。
  const bool allow_lateral_fallback = config_.max_lateral_speed_track + 1e-6 < config_.max_speed_y;
  const int max_passes = allow_lateral_fallback ? 2 : 1;

  for (int pass = 0; pass < max_passes; ++pass) {
    const bool enforce_lateral_cap = (pass == 0);
    // The binary performs the initial selection plus at most 100 re-selections.
    for (int retry = 0; retry <= 100; ++retry) {
      int best_id = -1;
      double best_score = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < n; ++i) {
        if (data->path_penalty[i] >= config_.point_per_path_threshold) {continue;}
        // V5.1/V5.4: Pass 1 限制横向速度避免直行蟹行；Pass 2 仅在窄拐角无可行轨时兜底启用。
        if (enforce_lateral_cap &&
          std::abs(library_->trajectories()[i].velocity.y) > config_.max_lateral_speed_track + 1e-6)
        {
          continue;
        }
        const double score = pathScore(library_->trajectories()[i], i, *data, goal_base);
        if (score < best_score) {best_score = score; best_id = static_cast<int>(i);}
      }
      if (best_id < 0) {break;}

      if (!config_.enable_path_hysteresis) {
        if (judgePath(best_id)) {
          selected_score_ = best_score;
          previous_selected_path_ = best_id;
          return best_id;
        }
      } else if (config_.strict_binary_path_hysteresis) {
        // Experimental persistent interpretation of the comparison block found
        // in V3.0.14.  The shipped dog binary resets its saved id/score at every
        // pathScoreAndSelect() entry, so this branch is not active dog runtime
        // behavior and remains disabled by default.
        if (judgePath(best_id)) {
          if (previous_selected_path_ >= 0 &&
            static_cast<std::size_t>(previous_selected_path_) < n &&
            shouldRestorePreviousPathBinary(
              retry, best_id, best_score, previous_selected_path_, selected_score_))
          {
            return previous_selected_path_;
          }
          selected_score_ = best_score;
          previous_selected_path_ = best_id;
          return best_id;
        }
      } else {
        // Safer optional behavior: rescore the old path against the current goal
        // and map, then validate the final selection in this cycle.
        if (previous_selected_path_ >= 0 &&
          static_cast<std::size_t>(previous_selected_path_) < n &&
          data->path_penalty[static_cast<std::size_t>(previous_selected_path_)] < config_.point_per_path_threshold)
        {
          const std::size_t pi = static_cast<std::size_t>(previous_selected_path_);
          const double old_score = pathScore(library_->trajectories()[pi], pi, *data, goal_base);
          if (old_score <= best_score + 0.3) {best_id = previous_selected_path_; best_score = old_score;}
        }
        if (judgePath(best_id)) {
          selected_score_ = best_score;
          previous_selected_path_ = best_id;
          return best_id;
        }
      }
      // Recovered retry behavior marks failed selected path with 10 then reselects.
      ++judge_path_rejected_;
      data->path_penalty[static_cast<std::size_t>(best_id)] = 10;
    }
  }
  return -1;
}

bool DwaPlanner::judgeGoalInObstacle(double goal_x, double goal_y, double goal_z) const
{
  (void)goal_z;
  if (!map_) {return false;}
  const double r2 = config_.goal_in_obstacle_distance * config_.goal_in_obstacle_distance;
  for (const auto & p : map_->points) {
    if (static_cast<double>(p.z) > config_.goal_in_obstacle_z) {continue;}
    const double dx = p.x - goal_x, dy = p.y - goal_y;
    if (dx * dx + dy * dy <= r2) {return true;}
  }
  return false;
}

bool DwaPlanner::judgeRotate(double rotate_yaw) const
{
  if (!map_ || std::abs(rotate_yaw) < 1e-6) {return true;}
  const double inflate = std::max(0.0, config_.rotate_detect_distance);
  const double half_l = config_.robot_length * 0.5 + inflate;
  const double half_w = config_.robot_width * 0.5 + inflate;
  const double outer_radius = std::hypot(half_l, half_w);
  const double step = std::copysign(0.05, rotate_yaw);
  for (const auto & p : map_->points) {
    if (std::hypot(p.x, p.y) > outer_radius) {continue;}
    for (double yaw = 0.0;
      (step > 0.0) ? yaw <= rotate_yaw : yaw >= rotate_yaw;
      yaw += step)
    {
      const double c = std::cos(yaw), s = std::sin(yaw);
      const double bx = p.x * c + p.y * s;
      const double by = -p.x * s + p.y * c;
      if (std::abs(bx) <= half_l && std::abs(by) <= half_w) {return false;}
    }
    const double c = std::cos(rotate_yaw), s = std::sin(rotate_yaw);
    const double bx = p.x * c + p.y * s;
    const double by = -p.x * s + p.y * c;
    if (std::abs(bx) <= half_l && std::abs(by) <= half_w) {return false;}
  }
  return true;
}

bool DwaPlanner::curvature_check(
  std::pair<double, double> p0, std::pair<double, double> p1,
  std::pair<double, double> p2) const
{
  const double ax = p1.first - p0.first, ay = p1.second - p0.second;
  const double bx = p2.first - p1.first, by = p2.second - p1.second;
  const double la = std::hypot(ax, ay), lb = std::hypot(bx, by);
  if (!std::isfinite(la) || !std::isfinite(lb) || la < 1e-6 || lb < 1e-6) {return false;}
  const double cosine = clampValue((ax * bx + ay * by) / (la * lb), -1.0, 1.0);
  const double angle = std::acos(cosine);
  return angle > config_.sharp_turn_angle_deg * kPi / 180.0;
}

bool DwaPlanner::calculateGlobalPoint(
  const nav_msgs::msg::Path & path, double robot_x, double robot_y, double robot_yaw,
  double final_goal_yaw, double)
{
  if (path.poses.empty()) {return false;}
  const double max_plan_length = config_.max_speed_x > config_.max_v_threshold ?
    config_.local_point_distance_v_max : config_.local_point_distance;

  // 参考 TEB transformGlobalPlan：从裁剪后的路径中找最近离散点。0.05m 内找到局部
  // 极小值后距离重新增大即停止，避免回环或自交路径跳到错误的后续分支。
  std::size_t closest = 0U;
  double closest_distance_sq = std::numeric_limits<double>::infinity();
  bool reached_local_minimum = false;
  for (std::size_t i = 0U; i < path.poses.size(); ++i) {
    const double dx = robot_x - path.poses[i].pose.position.x;
    const double dy = robot_y - path.poses[i].pose.position.y;
    const double distance_sq = dx * dx + dy * dy;
    if (reached_local_minimum && distance_sq > closest_distance_sq) {break;}
    if (distance_sq < closest_distance_sq) {
      closest_distance_sq = distance_sq;
      closest = i;
      if (closest_distance_sq < 0.05 * 0.05) {reached_local_minimum = true;}
    }
  }

  // 与 TEB 在 local costmap 中截取局部路径相同，这里使用 DWA 实际 body 栅格的有效半径。
  const double grid_half_x = 0.5 * config_.grid_voxel_count_x * config_.grid_voxel_size;
  const double grid_half_y = 0.5 * config_.grid_voxel_count_y * config_.grid_voxel_size;
  const double local_map_radius = std::max(0.0, config_.global_plan_local_map_ratio) *
    std::max(grid_half_x, grid_half_y);
  if (local_map_radius <= 0.0 || closest_distance_sq > local_map_radius * local_map_radius) {
    have_local_goal_ = false;
    return false;
  }

  std::size_t selected = closest;
  double plan_length = 0.0;
  for (std::size_t i = closest; i < path.poses.size(); ++i) {
    const double dx = robot_x - path.poses[i].pose.position.x;
    const double dy = robot_y - path.poses[i].pose.position.y;
    if (dx * dx + dy * dy > local_map_radius * local_map_radius) {break;}

    if (i > closest) {
      const auto & previous = path.poses[i - 1U].pose.position;
      const auto & current = path.poses[i].pose.position;
      const double segment_length = std::hypot(current.x - previous.x, current.y - previous.y);
      if (max_plan_length > 0.0 && plan_length + segment_length > max_plan_length) {break;}
      plan_length += segment_length;
    }
    selected = i;
    if (config_.judge_turn && i > closest && i + 1U < path.poses.size()) {
      const auto & a = path.poses[i - 1U].pose.position;
      const auto & b = path.poses[i].pose.position;
      const auto & c = path.poses[i + 1U].pose.position;
      if (curvature_check({a.x, a.y}, {b.x, b.y}, {c.x, c.y})) {
        break;
      }
    }
  }

  Pose2D goal;
  goal.x = path.poses[selected].pose.position.x;
  goal.y = path.poses[selected].pose.position.y;
  if (selected + 1U < path.poses.size()) {
    const auto & next = path.poses[selected + 1U].pose.position;
    if (std::hypot(next.x - goal.x, next.y - goal.y) > 1e-6) {
      goal.yaw = std::atan2(next.y - goal.y, next.x - goal.x);
    } else {goal.yaw = final_goal_yaw;}
  } else {goal.yaw = final_goal_yaw;}
  (void)robot_yaw;
  local_goal_global_ = goal; have_local_goal_ = true;
  return true;
}

void DwaPlanner::pruneGlobalPlan(double robot_x, double robot_y)
{
  if (global_path_.poses.empty()) {return;}
  const double threshold_sq = config_.global_plan_prune_distance * config_.global_plan_prune_distance;
  for (std::size_t i = 0U; i < global_path_.poses.size(); ++i) {
    const double dx = robot_x - global_path_.poses[i].pose.position.x;
    const double dy = robot_y - global_path_.poses[i].pose.position.y;
    if (dx * dx + dy * dy < threshold_sq) {
      if (i > 0U) {
        global_path_.poses.erase(global_path_.poses.begin(), global_path_.poses.begin() + i);
      }
      return;
    }
  }
}

PathData * DwaPlanner::selectCurrentPathData(double) {return &path_data_;}

bool DwaPlanner::getLocalGoal(double & x, double & y, double & yaw) const
{
  if (!have_local_goal_) {return false;}
  x = local_goal_global_.x; y = local_goal_global_.y; yaw = local_goal_global_.yaw; return true;
}

std::vector<std::vector<PointXYZ>> DwaPlanner::clusterObstacle(const std::vector<PointXYZ> & points) const
{
  // Symbol exists in the binary but no active call site was found in the recovered main DWA path.
  // Keep a lightweight implementation for parity/debugging without changing runDWA behavior.
  std::vector<std::vector<PointXYZ>> clusters;
  if (points.empty()) {return clusters;}
  const double threshold2 = 0.20 * 0.20;
  std::vector<uint8_t> used(points.size(), 0U);
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (used[i]) {continue;}
    clusters.emplace_back();
    std::queue<std::size_t> q; q.push(i); used[i] = 1U;
    while (!q.empty()) {
      const auto a = q.front(); q.pop(); clusters.back().push_back(points[a]);
      for (std::size_t j = 0; j < points.size(); ++j) {
        if (used[j]) {continue;}
        const double dx = points[a].x - points[j].x, dy = points[a].y - points[j].y;
        if (dx * dx + dy * dy <= threshold2) {used[j] = 1U; q.push(j);}
      }
    }
  }
  return clusters;
}

void DwaPlanner::cmdVelLimit(geometry_msgs::msg::Twist & cmd, int) const
{
  // Recovered binary behavior: this function clamps only maximum magnitudes.
  // Minimum executable speeds are enforced in runDWA's trajectory pre-filter and
  // explicitly inside the near-goal CmdCalculate branches. No acceleration smoothing here.
  cmd.linear.x = clampValue(cmd.linear.x, -config_.max_speed_x, config_.max_speed_x);
  cmd.linear.y = clampValue(cmd.linear.y, -config_.max_speed_y, config_.max_speed_y);
  cmd.angular.z = clampValue(cmd.angular.z, -config_.max_theta, config_.max_theta);
}

geometry_msgs::msg::Twist DwaPlanner::CmdCalculate(
  PathData *, double goal_x, double goal_y, double goal_yaw, int path_id, int mode,
  DwaRunResult * result)
{
  geometry_msgs::msg::Twist cmd;
  if (path_id < 0 || static_cast<std::size_t>(path_id) >= library_->trajectories().size()) {return cmd;}
  const Pose2D goal_base = globalToBase(Pose2D{goal_x, goal_y, goal_yaw});
  const double distance = std::hypot(goal_base.x, goal_base.y);

  if (distance > config_.dwa_fine_tune_distance) {
    // Recovered directly from the binary: far stage sends the selected template velocity.
    const auto & v = library_->trajectories()[static_cast<std::size_t>(path_id)].velocity;
    cmd.linear.x = v.x; cmd.linear.y = v.y; cmd.angular.z = v.yaw;
  } else if (distance > config_.xy_tolerance) {
    // Recovered fine-tune position branch:
    //   vx = close_deceleration * goal_base.x
    //   vy = close_deceleration * goal_base.y
    //   wz = 0
    // If both components are below dl_min_x/dl_min_y, the binary scales goal x/y
    // with a gain beginning at 0.5 and increasing by 0.05 until either component
    // reaches its corresponding direct-line minimum.
    cmd.linear.x = config_.close_deceleration * goal_base.x;
    cmd.linear.y = config_.close_deceleration * goal_base.y;
    cmd.angular.z = 0.0;
    if (std::abs(cmd.linear.x) < config_.fine_tune_min_x &&
      std::abs(cmd.linear.y) < config_.fine_tune_min_y)
    {
      double gain = 0.5;
      for (int i = 0; i < 100; ++i) {
        gain += 0.05;
        cmd.linear.x = goal_base.x * gain;
        cmd.linear.y = goal_base.y * gain;
        if (std::abs(cmd.linear.x) >= config_.fine_tune_min_x ||
          std::abs(cmd.linear.y) >= config_.fine_tune_min_y) {break;}
      }
    }
  } else {
    // Position reached: zero translation, then align final yaw.
    const double yaw_error = normalizeAngle(goal_base.yaw);
    if (std::abs(yaw_error) <= config_.yaw_tolerance) {
      if (result) {result->goal_reached = true; result->status = PlannerStatus::kIdleOrReached;}
      return cmd;
    }
    double yaw_cmd = 0.0;
    if (std::abs(yaw_error) < config_.direct_min_yaw) {
      yaw_cmd = std::copysign(config_.direct_min_yaw, yaw_error);
    } else {
      yaw_cmd = config_.turn_yaw_kp * yaw_error;  // shipped value 1.5; binary multiplies by 1.5
    }
    if (!judgeRotate(yaw_cmd)) {
      if (result) {result->rotation_blocked = true; result->status = PlannerStatus::kRotationUnsafe;}
      return geometry_msgs::msg::Twist{};
    }
    cmd.angular.z = yaw_cmd;
  }
  cmdVelLimit(cmd, mode);
  return cmd;
}

geometry_msgs::msg::PoseStamped DwaPlanner::poseStampedBase(const Pose2D & pose) const
{
  geometry_msgs::msg::PoseStamped out; out.header.stamp = cycle_stamp_; out.header.frame_id = config_.base_frame;
  out.pose.position.x = pose.x; out.pose.position.y = pose.y;
  out.pose.orientation.z = std::sin(pose.yaw * 0.5); out.pose.orientation.w = std::cos(pose.yaw * 0.5);
  return out;
}

nav_msgs::msg::Path DwaPlanner::calculateVizPath(int path_id) const
{
  nav_msgs::msg::Path path; path.header.stamp = cycle_stamp_; path.header.frame_id = config_.base_frame;
  if (path_id < 0 || static_cast<std::size_t>(path_id) >= library_->trajectories().size()) {return path;}
  const auto & t = library_->trajectories()[static_cast<std::size_t>(path_id)];
  for (const auto & sample : t.samples) {
    geometry_msgs::msg::PoseStamped p; p.header = path.header; p.pose.position.x = sample.x;
    p.pose.position.y = sample.y; p.pose.orientation.z = std::sin(sample.yaw * 0.5);
    p.pose.orientation.w = std::cos(sample.yaw * 0.5); path.poses.push_back(p);
  }
  return path;
}

sensor_msgs::msg::PointCloud2 DwaPlanner::dataVisualization(const PathData & data) const
{
  sensor_msgs::msg::PointCloud2 cloud; cloud.header.stamp = cycle_stamp_; cloud.header.frame_id = config_.base_frame;
  cloud.height = 1U; cloud.is_bigendian = false; cloud.is_dense = true;
  cloud.fields.resize(4);
  const char * names[4] = {"x", "y", "z", "intensity"};
  for (int i = 0; i < 4; ++i) {
    cloud.fields[static_cast<std::size_t>(i)].name = names[i];
    cloud.fields[static_cast<std::size_t>(i)].offset = static_cast<uint32_t>(i * 4);
    cloud.fields[static_cast<std::size_t>(i)].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[static_cast<std::size_t>(i)].count = 1U;
  }
  cloud.point_step = 16U;
  std::size_t point_count = 0U;
  for (std::size_t i = 0; i < library_->trajectories().size(); ++i) {
    if (data.path_penalty[i] < config_.point_per_path_threshold) {point_count += library_->trajectories()[i].samples.size();}
  }
  cloud.width = static_cast<uint32_t>(point_count); cloud.row_step = cloud.width * cloud.point_step;
  cloud.data.resize(static_cast<std::size_t>(cloud.row_step));
  std::size_t index = 0U;
  for (std::size_t i = 0; i < library_->trajectories().size(); ++i) {
    if (data.path_penalty[i] >= config_.point_per_path_threshold) {continue;}
    for (const auto & p : library_->trajectories()[i].samples) {
      uint8_t * dst = cloud.data.data() + index * cloud.point_step;
      setFloat(dst + 0, p.x); setFloat(dst + 4, p.y); setFloat(dst + 8, 0.0F);
      setFloat(dst + 12, static_cast<float>(i)); ++index;
    }
  }
  return cloud;
}

DwaRunResult DwaPlanner::runDWA(int mode)
{
  const auto total_begin = std::chrono::steady_clock::now();
  DwaRunResult result; result.status = PlannerStatus::kRunning;
  if (!have_odom_ || !map_) {
    result.status = PlannerStatus::kIdleOrReached;
    result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
    return result;
  }
  result.map_points = map_->points.size();
  result.occupied_cells = map_->occupied_ids.size();

  const auto goal_begin = std::chrono::steady_clock::now();
  // V3.0.14 consumes the global planner's independently published local goal.
  // After its continuity/timeout budget expires it stops planning rather than
  // silently replacing that input with a different internal lookahead point.
  if (config_.local_try && config_.strict_external_local_goal &&
    (!have_local_goal_ || !local_goal_fresh_))
  {
    have_local_goal_ = false;
    result.status = PlannerStatus::kIdleOrReached;
    result.goal_ms = elapsedMilliseconds(goal_begin, std::chrono::steady_clock::now());
    result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
    return result;
  }
  if (!(config_.local_try && have_local_goal_ && local_goal_fresh_)) {
    if (have_global_path_) {
      if (config_.use_dog_global_local_goal) {
        const Pose2D final_goal = have_final_goal_ ? final_goal_global_ :
          poseFromStamped(global_path_.poses.back());
        have_local_goal_ = dog_local_goal_selector_.select(
          odom_, final_goal, &local_goal_global_);
      } else {
        const double final_yaw = have_final_goal_ ? final_goal_global_.yaw : 0.0;
        pruneGlobalPlan(odom_.x, odom_.y);
        (void)calculateGlobalPoint(
          global_path_, odom_.x, odom_.y, odom_.yaw, final_yaw, 0.0);
      }
    }
  }
  if (!have_local_goal_) {
    result.status = PlannerStatus::kIdleOrReached;
    result.goal_ms = elapsedMilliseconds(goal_begin, std::chrono::steady_clock::now());
    result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
    return result;
  }

  const Pose2D goal_base = globalToBase(local_goal_global_);
  result.local_goal_base = poseStampedBase(goal_base);

  // The dog binary does not veto an intermediate /local_goal that happens to
  // lie on a dynamic obstacle.  Such an obstacle must reach the normal DWA
  // candidate rejection/scoring stages so a lateral trajectory can be chosen.
  // It checks the final task goal only when that goal is already close.
  if (config_.enable_goal_in_obstacle_check && have_final_goal_) {
    const Pose2D final_goal_base = globalToBase(final_goal_global_);
    if (shouldCheckFinalGoalObstacle(
        have_final_goal_, config_.look_ahead_distance, final_goal_base) &&
      judgeGoalInObstacle(final_goal_base.x, final_goal_base.y, 0.0))
    {
      result.goal_in_obstacle = true; result.status = PlannerStatus::kGoalInObstacle;
      result.goal_ms = elapsedMilliseconds(goal_begin, std::chrono::steady_clock::now());
      result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
      return result;
    }
  }
  result.goal_ms = elapsedMilliseconds(goal_begin, std::chrono::steady_clock::now());

  const auto candidate_filter_begin = std::chrono::steady_clock::now();
  PathData * data = selectCurrentPathData(0.0);  // binary ignores the speed argument
  resetPathPenalties(data);
  const auto & trajectories = library_->trajectories();
  result.trajectory_count = trajectories.size();
  for (std::size_t i = 0; i < trajectories.size(); ++i) {
    if (!velocityFeasible(trajectories[i])) {
      data->path_penalty[i] = 100;
      ++result.speed_rejected;
    }
  }
  result.candidate_filter_ms = elapsedMilliseconds(candidate_filter_begin, std::chrono::steady_clock::now());

  const auto path_penalty_begin = std::chrono::steady_clock::now();
  updatePathPenalty(data);
  result.path_penalty_ms = elapsedMilliseconds(path_penalty_begin, std::chrono::steady_clock::now());

  const auto selection_begin = std::chrono::steady_clock::now();
  for (const int penalty : data->path_penalty) {
    if (penalty >= config_.point_per_path_threshold) {++result.penalty_rejected;}
  }
  judge_path_rejected_ = 0U;
  selected_path_ = pathScoreAndSelect(data, mode);
  result.judge_path_rejected = judge_path_rejected_;
  result.selection_ms = elapsedMilliseconds(selection_begin, std::chrono::steady_clock::now());
  if (selected_path_ < 0) {
    // V5.3: 终点 0.6 m 内若所有采样轨迹都被墙面碰撞否决，直接微调分支不依赖
    // 轨迹库速度，用 path_id=0 计算并向终点收敛，避免离终点几厘米处原地不动。
    const double fine_distance = std::hypot(goal_base.x, goal_base.y);
    if (config_.fine_tune_fallback_without_path && fine_distance <= config_.dwa_fine_tune_distance) {
      selected_path_ = 0;
      result.selected_path = 0;
      result.command = CmdCalculate(data, local_goal_global_.x, local_goal_global_.y,
        local_goal_global_.yaw, 0, mode, &result);
      result.success = result.status == PlannerStatus::kRunning || result.goal_reached;
      result.command_ms = 0.0;
      result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
      return result;
    }
    // V5.4: 窄拐角脱困兜底——两级选轨均无可行轨迹时，若局部目标相对机身存在明显偏角
    // (|bearing| > 0.25 rad)，在 judgeRotate 确认旋转安全的前提下原地转向对准局部目标，
    // 使下一周期直行/小弧线轨迹恢复可行，避免在拐角持续 1101 (kNoFeasiblePath) 零速卡死。
    const double bearing = std::atan2(goal_base.y, goal_base.x);
    if (fine_distance > config_.xy_tolerance && std::abs(bearing) > 0.25) {
      const double min_escape_yaw = std::max(config_.planner_min_yaw, 0.35);
      const double max_escape_yaw = std::min(config_.max_theta, 0.65);
      double yaw_cmd = clampValue(config_.turn_yaw_kp * bearing, -max_escape_yaw, max_escape_yaw);
      if (std::abs(yaw_cmd) < min_escape_yaw) {
        yaw_cmd = std::copysign(min_escape_yaw, bearing);
      }
      yaw_cmd = clampValue(yaw_cmd, -config_.max_theta, config_.max_theta);
      if (judgeRotate(yaw_cmd)) {
        geometry_msgs::msg::Twist cmd;
        cmd.angular.z = yaw_cmd;
        cmdVelLimit(cmd, mode);
        result.command = cmd;
        result.status = PlannerStatus::kRunning;
        result.success = true;
        result.command_ms = 0.0;
        if (config_.publish_debug) {
          const auto visualization_begin = std::chrono::steady_clock::now();
          result.free_paths = dataVisualization(*data);
          result.visualization_ms = elapsedMilliseconds(visualization_begin, std::chrono::steady_clock::now());
        }
        result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
        return result;
      }
    }
    result.status = PlannerStatus::kNoFeasiblePath;
    const auto visualization_begin = std::chrono::steady_clock::now();
    result.free_paths = dataVisualization(*data);
    result.visualization_ms = elapsedMilliseconds(visualization_begin, std::chrono::steady_clock::now());
    result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
    return result;
  }

  result.selected_path = selected_path_; result.score = selected_score_;
  const std::size_t selected = static_cast<std::size_t>(selected_path_);
  result.selected_collision_count = data->path_penalty[selected];
  result.selected_penalty_1 = data->path_penalty_1[selected];
  result.selected_penalty_2 = data->path_penalty_2[selected];
  result.selected_penalty_3 = data->path_penalty_3[selected];
  const auto command_begin = std::chrono::steady_clock::now();
  result.local_path = calculateVizPath(selected_path_);
  result.command = CmdCalculate(data, local_goal_global_.x, local_goal_global_.y,
    local_goal_global_.yaw, selected_path_, mode, &result);
  result.command_ms = elapsedMilliseconds(command_begin, std::chrono::steady_clock::now());
  result.success = result.status == PlannerStatus::kRunning || result.goal_reached;
  if (config_.publish_debug) {
    const auto visualization_begin = std::chrono::steady_clock::now();
    result.free_paths = dataVisualization(*data);
    result.visualization_ms = elapsedMilliseconds(visualization_begin, std::chrono::steady_clock::now());
  }
  result.total_ms = elapsedMilliseconds(total_begin, std::chrono::steady_clock::now());
  return result;
}

}  // namespace m20_local_planner_ros2
