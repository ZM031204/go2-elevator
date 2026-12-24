# Go2 电梯流程版本记录

| 版本 | 日期 | 内容 |
|---|---|---|
| V1 | 2026-12-21 前后 | 最初电梯流程。 |
| V2 | 2026-12-22 | 三终端合并为一个入口（`~/go2.sh`）。 |
| V4.1 | 2026-12-22 | 测试录制版（`record-start/record-stop`，保存终端日志、后台日志、门点云）。 |
| V4.1.1 | 2026-12-22 | X11 锁文件修复版。 |
| 快照 V4.1-pre-1 | 2026-12-22 15:06 | `go2_console_before_door_yHa0Al`：两点导航、单终端启动，无门检测。 |
| 快照 V4.1-pre-2 | 2026-12-22 16:03 | `go2_console_before_front_YFp4l8`：加入 `door.py` 门检测初版。 |
| 快照 V4.1-pre-3 | 2026-12-22 17:56 | `go2_console_before_call_MVsqAM`：门检测/逼近段改进，无机械臂外呼与横移进梯。 |
| V5.0 | 2026-12-23 | 横移导航、连续 OPEN 3 s 自动进梯、人工核验后按 3 楼。 |
| V5.1 | 2026-12-24 | 修复 `watch_door` 默认参数导入顺序引发的启动崩溃；第二点前移 6 cm、容差 3 cm、进入 10 cm 后 10 s 未达转人工；路径跟踪横向速度限制 0.15 m/s（终点 0.6 m 内保留横移）；修复 `elevator-continue --execute` 参数校验；机械臂 `StopMove` 重试与 `StandUp` 兜底。 |

## V5.1 修改摘要

- `ros_ops.py`：`continue_from_button(confirm=None, watch=None)` 运行期解析 `manual_confirm/watch_door`；第二点验收使用 `goal2_xy_tolerance=0.03`；版本号 `__version__="5.1"`。
- `mission.json`：第二点 `(-3.64,-10.61)` → `(-3.636072,-10.550129)`（沿朝向 86.25° 前移 0.06 m）；`near_goal_timeout=10.0`；新增 `goal2_xy_tolerance=0.03`。
- `policy.py`：校验 `goal2_xy_tolerance`。
- `host.py`：允许 `elevator-continue --execute`；新增 `--version`。
- 导航参数 `dog_navigation_v04_m20pro.yaml`：`xy_tolerance: 0.03`、`max_lateral_speed_track: 0.15`、`dwa_fine_tune_distance: 0.6`。
- 规划器 `dwa_planner.cpp` / `local_planner_node.cpp` / `planner_config.hpp`：新增 `max_lateral_speed_track`，路径跟踪阶段过滤 `|vy| > 0.15` 的采样轨迹。
- 机械臂外层 `ZM/go2_arm/go2/stance_lock.py`：`StopMove(1003)` 重试 3×3 s；失败时记录警告并继续 `StandUp(1004)`（8 s 超时）锁腿；结果增加 `stop_move_fallback` 字段。
| V5.2 | 2026-12-24 | 机械臂 `stance_lock.py` 修复 DDS 发现竞态：等待请求订阅者与响应发布者齐备并稳定 0.25 s，每 0.5 s 重发直到收到响应；撤销 V5.1 的 `StandUp` 兜底；`StopMove` 超时 5.0 s。 |

## V5.2 修改摘要

- `ZM/go2_arm/go2/stance_lock.py`：`wait_discovery` 同时检查 `count_subscribers(/api/sport/request) >= 1` 与 `count_publishers(/api/sport/response) >= 1`，匹配后额外 spin 0.25 s；`send_api` 每 0.5 s 重发同一 `req_id` 请求直至收到响应或超时；`lock_stand` 恢复单次 `StopMove(1003)`（5 s）+ `StandUp(1004)`，删除 `StopMove` 重试与 `StandUp` 兜底。
- 控制台版本号更新为 5.2；`mission.json`、`ros_ops.py` 的 3 cm 容差/前移 6 cm/10 s 逻辑与 V5.1 相同。
