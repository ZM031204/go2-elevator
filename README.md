# go2-elevator

宇树 GO2（NX `amov@172.101.2.225`）电梯任务：最小可运行代码 + 历史版本归档。最新 **V5.4（2026-12-25）**。

## 目录

| 路径 | 说明 |
|---|---|
| `go2_console/` | 最新 **V5.4** 控制台：宿主机入口 `go2.sh`、`host.py`；容器内 `stack.py` / `ros_ops.py` / `policy.py` / `door.py`；`mission.json`、测试、使用说明 |
| `versions/` | 历史现场快照（`V4.1-pre-*`、`V5.0`、`V5.3`、`V5.4`）；无模型/环境/日志 |
| `navigation_changes/` | 导航包 `m20_navigation_dog_fidelity_v04` 改动文件（yaml + C++ 源文件）、补丁（`v5.1` / `v5.3` / `v5.4`）与默认起始位姿配置 `relocation_m20pro.yaml` |
| `zm_patch/` | 机械臂按键技能最小源码（`go2_arm/`、`elevator/panel_261112.py`、`skills/`、`config/`、`scripts/`、`sdk/` 源码、`tests/` 等；不含权重、模型、STL 网格、录像） |
| `deploy_v54_to_nx.sh` | 一键定向同步 V5.4 到 NX（自动备份 V5.3、无 `--delete` 保护模型权重、增量编译规划器并执行只读/离线回归测试） |

部署路径：`~/go2.sh` → `/home/amov/ros2_foxy_ws/config/go2_console/go2.sh`；容器 `ros2_foxy` 将 `/home/amov/ros2_foxy_ws` 映射为 `/ros2_ws`；机械臂技能在 `~/ZM`（不触碰旧版 `~/rebot_grasp` 与 `~/.local/bin/rebot-run`）。

## 版本与测试问题 / 修改

| 版本/归档 | 日期 | 当时问题 | 对应修改 |
|---|---|---|---|
| `versions/V4.1-pre-1_before-door` | 2026-12-22 15:06 | 三终端启动繁琐、门状态需人工看 | 合并为 `~/go2.sh` 单入口 + 两点导航 + 停稳验收；尚无门检测 |
| `versions/V4.1-pre-2_before-front` | 2026-12-22 16:03 | 需要自动判断电梯门 | 加入 `door.py` 初版（前方区域 OPEN/CLOSED/UNKNOWN） |
| `versions/V4.1-pre-3_before-call` | 2026-12-22 17:56 | 门检测深度阈值/遮挡未校准 | 正面门区判定、保存 `door_scans`、遮挡返回 UNKNOWN；仍无外呼/横移 |
| `versions/V5.0` | 2026-12-23 | 加入横移进梯与 3 楼按键后：`watch_door` 导入崩溃；直行横移（vy 最大 0.6 m/s）；第二点 10 cm 容差残差 2.6~4.1 cm；`elevator-continue --execute` 被拒；机械臂 `StopMove` 响应超时 | 见 V5.1、V5.2 |
| **V5.1**（git tag） | 2026-12-24 | 启动崩溃、横移、第二点对齐、恢复入口 | ① `continue_from_button` 默认参数改 `None`，运行期取 `watch_door`；② 第二点目标沿 86.25° 前移 6 cm 至 `(-3.636072,-10.550129)`，容差 3 cm，距目标 0.10 m 起计时 10 s 未达转人工；③ 路径跟踪阶段过滤 `\|vy\|>0.15` 的 DWA 轨迹（终点 0.6 m 内保留横移）；④ 允许 `elevator-continue --execute` |
| **V5.2**（git tag） | 2026-12-24 | 按 1 后机械臂多次 `StopMove` 5 s 超时，即便狗静止 | `stance_lock.py` 双端点 DDS 发现等待 + 每 0.5 s 重发同一请求 |
| `versions/V5.3`（git tag `v5.3`） | 2026-12-24 | 贴墙终点被 `goal_in_ob_dis` 误判为 1102 零速；门检测过严；进梯距离短；需要人工接管和 `/cmd_vel` 闭环直移 | 关闭 `enable_goal_in_obstacle_check`、`fine_tune_fallback_without_path: true`；取消 10 s 倒计时、加 `0` 接管与 `direct_move` / `move-test`；门检测 4/6 OPEN；进梯 1.20 m |
| `versions/V5.4`（`v5.4` 分支） | 2026-12-25 | ① 3 cm 容差与 0.08 m/s 微调下限导致全流程反复不到点、拐角报 1101 卡死；② 每次开机都要在 RViz 手拉定位，关掉 RViz/断 X11 还会停掉定位导航栈；③ 第二点离外呼面板略远且手动微调易被防御性检查打断；④ 机械臂 `StopMove` 重发复用同一 `req_id` 易被误拒、`host.py` 末尾 `break` 导致同会话 3 楼按键超时；⑤ 电梯轿厢有镜面且不在静态地图内，进梯时 Super-LIO `/ODOM` 发生剧烈跳变（左偏 -14.5 m）导致 `direct_move` 往左拉偏；⑥ 轿厢横向无障碍面板的绿色 `1` 键与两侧 `-1` / `8` 键容易漏检，且缺现场相机/OCR 复盘数据 | ① **导航与拐角脱困**：回退过严容差（`xy_tolerance=0.10`、`fine_tune_min_x/y=0.25/0.30`、`goal2_xy_tolerance=0.15`、`third.xy_tolerance=0.12`）；`dwa_planner.cpp` 两阶段选路（常规保持 `\|vy\|<=0.15`，无可行路径时放开侧移并支持 `judgeRotate` 安全原地转正）+ Go2 机身 `robotLength=0.70`、`pointPerPathThre=2`、`dwa_fine_tune_distance=0.95`。② **免拉点定位与 RViz 解耦**：`relocation_m20pro.yaml` 固化办公室默认初始位姿 `(13.164, 0.501, yaw=-97.35°)`（实测开机自动锁点无需手拉）；新增 `~/go2.sh pose [home]` 一键下发 `/initialpose`；`stack.py` 将 RViz 退出与主导航栈解耦（关闭 RViz 自动转 headless，不停定位/导航/桥接）。③ **控制台与进梯抗镜面**：第二点沿 `点1→点2` 通道向量前移至 `(-3.635768, -10.450129)`；移除干扰人工遥控微调的防御性位姿/速度中止；第三点取消 2 号写死分支，直接沿通道左法向导航平移 `0.80 m`；门检测连续 `OPEN` 改为 `2.0 s`（容忍单帧 `UNKNOWN` 抖动）；进梯段（`1.50 m` → 右转 `90°` → 前进 `0.30 m`）改用 Go2 本体里程计 `/utlidar/robot_odom`（免疫轿厢镜面与无地图区 Super-LIO 炸飞）+ 单步 `>0.35 m` 跳变保护 + 窄前向 `\|y\|<0.14 m, x<0.25 m` 激光急停；修复 `host.py` 首轮按键 `break` bug。④ **机械臂技能与感知升级**：`stance_lock.py` 每次重发分配新 `req_id` 并默认 `StopMove` 失败降级继续 `StandUp`；新增实时画面 HTTP MJPEG（`:8090`）与 MobaXterm X11 `rebot-view`；新增异步楼层识别录像 `floor_recorder.py`（自动落盘 `~/ZM/recordings/floor_*`）；升级 `elevator/panel_261112.py` 横向无障碍面板链式外圈补全（`confirm_rim` + `recover_panel_rims` + `numeric_grid` 10 列）与局部 CLAHE 抗反光 OCR 重试（`buttons_per_update=12`），实测轿厢录像 **9/9 楼层（`-1, 1..8`）全检出可选** |
| **V5.5.2**（当前，`v5.5` 分支） | 2026-12-25 | ① 进梯慢、直行转弯间有 ~2 s 停顿、缺少自动出梯；② 轿厢内 Livox MID360 前倾 `12°` 导致开门后地面上翘挡住走廊、透视投影把侧墙吸进门格导致初版出梯门检测失效；③ 轿厢宽仅 `1.98 m`，贴墙 `0.65 m` 易顶面板墙；④ `direct_turn` 末段 `0.16 rad/s` 与后退 `0.10 m/s` 落入 Go2 死区导致 8~12 s 超时；⑤ 乘梯等待 18 s 期间 `body_odom` 航向漂移 `+5.6°` 导致出梯起步偏航 | ① **进出梯提速与全自动单开门出梯**：本体里程计进/出梯提速至 `0.45 m/s`、持久 `/cmd_vel` Publisher 消除段间停顿；新增 `~/go2.sh door-exit` / `exit-elevator`。② **轿厢门检测实机点云修复**：`door.classify_cabin()` 加入 `+12°` 去雷达俯仰倾角、直走廊 `\|y\|<0.36 m`、`max_door_m=2.50 m`，实机 36 s 双开双关 rosbag **105/105 稳态帧 100% 准确**。③ **轿厢安全贴近与死区修复**：`after_turn_forward_m` 与 `exit.back_m` 调为 `0.55 m`（保持面板段无 0.28 m 激光截停以满足雷达距墙 10~15 cm 按键需求）；`direct_turn()` 设 `yaw_tol=0.05 rad`、`min_wz>=0.32 rad/s`，`direct_move()` 末段下限 `0.16/0.18 m/s`。④ **出梯门法向防漂移**：利用阶段 1 锁存的关门平面斜率 + 当前实时航向 `live_yaw - atan(slope)` 修正出梯直行方向，`exit.turn_right_deg=90°`。⑤ **机械臂方案 B 代码保留**：`zm_patch/` 保留 53 姿态软件零偏与垂直法向复核代码及 `hand_eye_plan_b.npz`，运行配置维持已验证基线。 |

## 完整流程（V5.5.2）

1. `~/go2.sh start`（办公室默认起跑点自动锁点 `(13.164, 0.501), -97.4°`；如需手动重发初始位姿可执行 `~/go2.sh pose home`；关闭 RViz 不影响后台栈）→ `~/go2.sh check`。
2. （可选）查看机械臂实时识别与按压画面：浏览器打开 `http://<NX_IP>:8090/`，或在 MobaXterm SSH 终端执行 `rebot-view`。
3. `~/go2.sh elevator --execute`：
   1. 第一点 `(-3.64, -11.84)` 到点停稳复核；
   2. 第二点 `(-3.635768, -10.450129)`（容差 `0.15 m`）：支持按 `0` 取消导航转人工遥控微调，到达或人工调好后输入 `1` 授权按键（`0` 退出）；
   3. 机械臂 `DOWN` 外呼：`StopMove(1003)`（best-effort 告警）→ `StandUp(1004)` 严格锁腿 → 识别按压 → 回零锁止 → `BalanceStand(1002)` 解锁；
   4. 外呼完成后自动沿 `点1→点2` 通道左法向导航平移 **0.80 m** 到电梯门正中（`dwa_fine_tune_distance=0.95`）；
   5. 门监测：深处 ≥ 4/6 即 `OPEN`，连续 **2.0 s**（容忍单帧 `UNKNOWN` 抖动）→ 切换至 Go2 本体里程计 `/utlidar/robot_odom` 执行通道定向进梯：**0.45 m/s 前进 1.50 m → 原地右转 92° → 0.28 m/s 前进 0.55 m**（免疫轿厢镜面与地图外 `/ODOM` 飘移）；
   6. 人工确认轿厢内面对楼层面板，输入 `1` 按 **3 楼**（同时后台异步录制相机帧、深度与 OCR 调试日志到 `~/ZM/recordings/floor_*`）；
   7. **全自动单开门出梯**：按完 3 楼后自动 **后退 0.55 m → 原地右转 90° → 轿厢内自校准两阶段门监测（先确认关门 1.5 s 锁存门面斜率，再等到达开门 2.0 s）→ 按锁存门法向修正航向后以 0.45 m/s 直行 2.00 m 驶出电梯**。
4. 恢复入口：外呼已按下后执行 `~/go2.sh elevator-continue --execute`；轿厢内单独测试出梯执行 `~/go2.sh exit-elevator --execute`（只读测门 `~/go2.sh door-exit`）。
5. 常用辅助命令：`~/go2.sh pose [home]` / `move-test` / `door` / `door-exit` / `exit-elevator` / `watch` / `cancel` / `stop` / `logs` / `record-start` / `record-stop`。

## 验证情况（V5.5.2）

- **NX 真机与实测录包验证**：
  - 办公室开机 `~/go2.sh start` 免 RViz 拉点自动定位实测通过（锁定 `(13.154, 0.505), -97.4°`）。
  - 实机 36 s 轿厢 `/livox/lidar` 双开双关 rosbag 回放验证：`door.classify_cabin()` **105/105 稳态帧 100% 准确**，半开过渡帧 0 误触发。
  - 实机录制的轿厢真实画面（`floor_20261225_120456_F3`）离线全量跑真实 PP-OCRv6，横向无障碍面板 **9/9 楼层键（`-1, 1, 2, 3, 4, 5, 6, 7, 8`）** 全部检出并可被 `geometry.select_floor` 正确选中。
- **编译与自动回归测试**：
  - NX 容器内 `colcon build --packages-select m20_navigation_dog_fidelity_v04` 编译通过。
  - NX 容器内 `go2_console`：单元测试 **32/32 PASS**、`test_direct_move_local.py`（含本体里程计镜面跳变 + 出梯门法向防漂移）**PASS**、`test_ros_sequence.py` **19/19 PASS**。
  - 本地 `go2_arm`（49/49）与 NX `~/ZM` `press_call.sh --simulate` / `press_floor.sh --simulate` 全部通过。
