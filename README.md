# go2-elevator

宇树 GO2（NX `amov@172.101.2.225`）电梯任务：最小可运行代码 + 历史版本归档。最新 **V5.3（2026-12-24）**。

## 目录

| 路径 | 说明 |
|---|---|
| `go2_console/` | 最新 V5.3 控制台：宿主机入口 `go2.sh`、`host.py`；容器内 `stack.py` / `ros_ops.py` / `policy.py` / `door.py`；`mission.json`、测试、使用说明 |
| `versions/` | 5 个历史现场快照（见下表）；无模型/环境/日志 |
| `navigation_changes/` | 导航包 `m20_navigation_dog_fidelity_v04` 的改动文件（yaml + 3 个 C++ 源文件）与补丁 |
| `zm_patch/` | 机械臂按键技能最小源码（`go2_arm/`、`skills/`、`config/`、`sdk/` 源码等；不含权重、模型、STL 网格） |

部署路径：`~/go2.sh` → `/home/amov/ros2_foxy_ws/config/go2_console/go2.sh`；容器 `ros2_foxy` 将 `/home/amov/ros2_foxy_ws` 映射为 `/ros2_ws`；机械臂技能在 `~/ZM`。

## 版本与测试问题 / 修改

| 版本/归档 | 日期 | 当时问题 | 对应修改 |
|---|---|---|---|
| `versions/V4.1-pre-1_before-door` | 2026-12-22 15:06 | 三终端启动繁琐、门状态需人工看 | 合并为 `~/go2.sh` 单入口 + 两点导航 + 停稳验收；尚无门检测 |
| `versions/V4.1-pre-2_before-front` | 2026-12-22 16:03 | 需要自动判断电梯门 | 加入 `door.py` 初版（前方区域 OPEN/CLOSED/UNKNOWN） |
| `versions/V4.1-pre-3_before-call` | 2026-12-22 17:56 | 门检测深度阈值/遮挡未校准 | 正面门区判定、保存 `door_scans`、遮挡返回 UNKNOWN；仍无外呼/横移 |
| `versions/V5.0` | 2026-12-23 | 加入横移进梯与 3 楼按键后：`watch_door` 导入崩溃；直行横移（vy 最大 0.6 m/s）；第二点 10 cm 容差残差 2.6~4.1 cm；`elevator-continue --execute` 被拒；机械臂 `StopMove` 响应超时 | 见 V5.1、V5.2 |
| **V5.1**（git tag） | 2026-12-24 | 启动崩溃、横移、第二点对齐、恢复入口 | ① `continue_from_button` 默认参数改 `None`，运行期取 `watch_door`；② 第二点目标沿 86.25° 前移 6 cm 至 `(-3.636072,-10.550129)`，容差 3 cm（`xy_tolerance` / `goal2_xy_tolerance=0.03`），距目标 0.10 m 起计时 10 s 未达转人工；③ 路径跟踪阶段过滤 `\|vy\|>0.15` 的 DWA 轨迹（终点 0.6 m 内保留横移）；④ 允许 `elevator-continue --execute`；⑤ 曾加 `StopMove` 重试 + `StandUp` 兜底（V5.2 撤销） |
| **V5.2** | 2026-12-24 | 按 1 后机械臂多次 `StopMove` 5 s 超时，即便狗静止 | 根因：DDS 发现竞态，helper 只等 `/api/sport/request` 有订阅者就发送，`/api/sport/response` 本地订阅尚未匹配，回包被丢。修改 `stance_lock.py`：`wait_discovery` 同时要求请求订阅者≥1、响应发布者≥1 并稳定 0.25 s；`send_api` 每 0.5 s 重发同一请求直到收到匹配响应；撤销 `StandUp` 兜底，`StopMove` 失败立即中止，超时 5.0 s |
| **V5.3**（当前） | 2026-12-24 | ① 第二点到 5~13 cm 后原地不动（持续输出 Goal 2 但狗不前进）；② 按完电梯按 1 导航第三点狗完全不动；③ 门检测要求 6/6 过严，开门也常判 UNKNOWN；遥控微调站位后报“监测站位已改变”退出；④ 进梯仅前进 0.50 m；⑤ 要求不设 0.10 m/10 s 自动取消、提供人工接管与写死移动兜底、新增直接移动测试命令 | ① 根因是规划器贴墙终点零速：`goal_in_ob_dis=0.25 m` 把距墙 0.22~0.25 m 的电梯前/第三点判为“终点在障碍内”(状态 1102)；且 0.6 m 内全部轨迹被碰撞否决时直接返回 kNoFeasiblePath 零速。修改：`enable_goal_in_obstacle_check: false`；`fine_tune_fallback_without_path: true`（无轨迹时仍用 `CmdCalculate` 微调）；`fine_tune_min_x/y: 0.08` 替代 0.25/0.30 避免 3 cm 容差过冲；`local_planner_node.cpp` 对 1102/1101 限频告警。② `navigate` 删除近点 10 s 倒计时，第二点导航中按 `0` 取消目标→停稳→人工遥控→按 `1` 按键；第三点导航中按 `2` 取消并转写死移动。③ 按完机械臂后 `third_choice` 提示 `1`=导航左移 0.50 m / `2`=直接写死左移 0.60 m；新增 `direct_move()` 向 `/cmd_vel` 20 Hz 闭环（按 `/ODOM` 校正，限速 0.12 m/s，结束自动刹停并等待停稳），`elevator-continue` 同样支持；`zero_command` 将未收到 `/cmd_vel` 视为零速，修复恢复入口误报“未确认零速度”。④ `door.py` 改为深处 ≥4/6 且中间 ≥3/6、无实心门面格、中间近点回波 ≤ max(2, 2% total) 即 `OPEN`；`watch_door` 删除位置锚点与 `ensure_idle` 的 guard（遥控改站位不再中止，只响应停止请求）；进梯距离 `entry_forward_m=1.20`。⑤ 新增 `~/go2.sh move-test --direction forward --distance 0.5 [--cancel-nav] --execute` 及 `ros_ops.py move` 子命令 |

> V1（最初三终端流程）、V4.1/V4.1.1 未留下独立完整目录；现场保留上述 4 个部署前快照（`versions/V4.1-pre-*`、`versions/V5.0`）与 V5.3 快照，V5.1/V5.2 以 git tag 归档。V5.0 快照含 12-24 11:17 的 `watch_door` 热修；V5.1/V5.2/V5.3 现场快照目录分别为 `go2_console_v50_20261224_1345`、`go2_console_v52_20261224_1600` 及当前 `go2_console`。

## 完整流程（V5.3）

1. `~/go2.sh start` → RViz 核对点云/地图 → `~/go2.sh check`。
2. `~/go2.sh elevator --execute`：
   1. 第一点 `(-3.64, -11.84)` 到点停稳复核；
   2. 第二点 `(-3.636072, -10.550129)`：3 cm 容差，持续导航（不再 10 s 自动取消）。觉得到不了就按 `0` 回车：取消目标→停稳→人工遥控调整→按 `1` 按键；正常到点也输入 `1`（`0` 退出）；
   3. 机械臂 DOWN 外呼：`StopMove(1003)` → `StandUp(1004)` 锁腿 → 按压 → 回零锁止 → `BalanceStand(1002)` 解锁；`StopMove` 未确认则中止，不移动、不锁腿；
   4. 按完提示选择：`1`=导航到第三点（以当前位姿左移 0.50 m）；`2`=退出导航、直接写死左移 0.60 m 进入门检测。选 `1` 后导航中仍可按 `2` 取消并转写死左移；
   5. 门监测：深处 ≥4/6 即 `OPEN`，连续 3 s → 前进 **1.20 m** → 右转 90°；遥控调整站位不会退出监测；
   6. 人工确认在轿厢内面对面板，输入 `1` 按 3 楼。
3. 恢复：已成功外呼后执行 `~/go2.sh elevator-continue --execute`（从当前位姿选 `1`/`2` → 门检测 → 进梯 1.20 m → 3 楼）。
4. 直接移动测试：
   - 导航中（如第二点导航时另开终端）`~/go2.sh move-test --direction forward --distance 0.5 --cancel-nav --execute`：先取消活动目标再直走 0.5 m；
   - 空闲时 `~/go2.sh move-test --direction forward --distance 0.5 --execute`；不加 `--execute` 只预览。
5. 其他：`~/go2.sh cancel` / `stop` / `logs`；录制 `record-start` / `record-stop`（全程不要加 `sudo`）。

## 验证边界

- V5.3 导航包 `colcon build` 成功（新参数 `enable_goal_in_obstacle_check` 已编入二进制）；容器内 `py_compile`、`policy.validate_config`、`test_door.py` 9 项、`test_direct_move_local.py`（仿真桥验证直走 0.5 m/左移 0.6 m 闭环误差 <5 cm）、`test_ros_sequence.py` 19 场景（含 `fallback` 写死左移）全部通过；V5.2 stance 修复保留。
- 未让机器狗真机移动、未下发 `StandUp`/机械臂动作；真机首次测试仍需人工监护，尤其关注 3 cm 容差停车、贴墙终点微调、`direct_move` 的 `/cmd_vel` 与定位方向一致性。
