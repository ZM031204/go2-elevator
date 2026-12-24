# Go2 电梯流程版本记录

| 版本 | 日期 | 内容 |
|---|---|---|
| V1 | 2026-12-21 前后 | 最初电梯流程。 |
| V2 | 2026-12-22 | 三终端合并为一个入口（`~/go2.sh`）。 |
| V4.1 | 2026-12-22 | 测试录制版（`record-start/record-stop`）。 |
| V4.1.1 | 2026-12-22 | X11 锁文件修复版。 |
| 快照 V4.1-pre-1 | 2026-12-22 15:06 | `go2_console_before_door_yHa0Al`：两点导航、单终端启动，无门检测。 |
| 快照 V4.1-pre-2 | 2026-12-22 16:03 | `go2_console_before_front_YFp4l8`：加入 `door.py` 门检测初版。 |
| 快照 V4.1-pre-3 | 2026-12-22 17:56 | `go2_console_before_call_MVsqAM`：门检测/逼近段改进，无机械臂外呼与横移进梯。 |
| V5.0 | 2026-12-23 | 横移导航、连续 OPEN 3 s 自动进梯、人工核验后按 3 楼。 |
| V5.1 | 2026-12-24 | 修复 `watch_door` 默认参数导入顺序；第二点前移 6 cm、容差 3 cm；路径跟踪横向限速 0.15 m/s；修复 `elevator-continue --execute`。 |
| V5.2 | 2026-12-24 | 机械臂 `stance_lock.py` 修复 DDS 发现竞态：等待请求/响应端点齐备并稳定 0.25 s，每 0.5 s 重发；撤销 V5.1 的 StandUp 兜底。 |
| V5.3 | 2026-12-24 | 取消 0.10 m/10 s 近点自动取消；第二点导航中按 0 取消并接管；按完机械臂后 1=导航第三点 / 2=写死左移 0.60 m，导航中按 2 也可切换；门计数 4/6 深处即 OPEN；门监测不再因遥控改变站位中止；进梯前进 1.20 m；新增 `/cmd_vel` 闭环直接移动与 `move-test` 命令；规划器关闭终点在障碍内否决，终点微调在无可行轨迹时仍收敛并降低微调最小速度。 |

## V5.3 修改摘要

- 导航规划器 `m20_navigation_dog_fidelity_v044`：
  - `enable_goal_in_obstacle_check: false`：关闭“终点 0.25 m 内有障碍点就零速”的否决（电梯按钮前终点距墙约 0.6 m，第三点距侧墙约 0.22 m，会被误判导致完全不动）。
  - `dwa_planner.cpp`：终点 0.6 m 内若全部轨迹都被墙面碰撞否决，仍用 `CmdCalculate` 直接微调分支收敛；`fine_tune_min_x/y=0.08` 替代 0.25/0.30 的粗最小速度，避免 3 cm 容差下过冲。
  - `local_planner_node.cpp`：状态 1102/1101 时输出限频告警，方便下次日志定位。
- 控制台 `ros_ops.py`：
  - 删除 `near_goal_distance/near_goal_timeout` 10 秒倒计时；第二点/第三点持续导航。
  - `navigate` 在第二点监听 `0`（取消目标→停稳→人工遥控→按 1 按键）；第三点监听 `2`（取消目标→写死左移）。
  - 新增 `direct_move`：向 `/cmd_vel` 20 Hz 发布，按 `/ODOM` 闭环保持直线，限速/超时由参数控制；新增 `poll_key`、`cancel_active_goal`。
  - `run_sequence` 机械臂后新增 `third_choice`：`1`=导航左移 0.50 m，`2`=直接写死左移 `fallback_left_m=0.60 m`；`continue_from_button` 同样支持。
  - `watch_door`：去掉 `监测站位已改变` 的锚点/停稳检查（遥控微调不再退出）；连续 OPEN 3 s 后进梯距离改为 `entry_forward_m=1.20 m`。
  - `zero_command`：未收到 `/cmd_vel`（`commands=None`）视为零速，修复 `elevator-continue --execute` 误报“任务取消、存在活动目标或未确认零速度”。
- `door.py`：OPEN 规则由“中间 4 格全深且 near 极少”改为 `deep.sum() >= 4` 且 `deep[1:5] >= 3`、无实心门面格、中间格近点回波 ≤ max(2, 2% total)。
- `host.py`：新增 `move-test`（`--direction/--distance/--speed/--cancel-nav/--execute`），版本号 5.3。
- `mission.json`：删除 `near_goal_distance/near_goal_timeout`；`third` 新增 `fallback_left_m=0.60`、`entry_forward_m=1.20`、`direct_speed=0.12`。
- `policy.py`：旧近点字段改为可选校验，新增 third 字段校验。
