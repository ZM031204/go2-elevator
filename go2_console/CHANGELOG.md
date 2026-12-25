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
| **V5.4** | 2026-12-25 | 导航容差回退与拐角脱困（两阶段侧移 + `judgeRotate` + `robotLength=0.70`）；默认办公室初始位姿固化免拉点（`relocation_m20pro.yaml` + `~/go2.sh pose [home]`）与 RViz 退出解耦；第二点前移至 `(-3.635768, -10.450129)` 并移除干扰遥控微调的防御性中止；第三点直接左移 `0.80 m`；开门 `2.0 s` 后切换 Go2 本体里程计 `/utlidar/robot_odom` 执行抗镜面进梯（`1.50 m` → 右转 `90°` → `0.30 m`）；修复 `host.py` 末尾 `break` bug；机械臂升级 `stance_lock` 新 `req_id` 重发、实时 MJPEG/X11 画面转发、楼层识别异步录像、横向无障碍面板 `-1/1/8` 链式外圈补全与抗反光 OCR 重试。 |
| **V5.5** | 2026-12-25 | 进出梯本体里程计闭环提速（`direct_speed=0.45 m/s`、内部限速放开至 `0.60 m/s`、`max_wz=0.85 rad/s`）；复用持久 `/cmd_vel` Publisher 并缩短刹停/段间缓冲，消除直行结束到转向间的 ~2 s 停顿；转弯后贴近楼层面板改 `0.40 m`（带 `0.18 m` 优雅提前刹停防误中止）；新增单开门全自动出梯流程（按完 3 楼后本体里程计后退 `0.40 m` → 原地右转 `90°` → 轿厢内自校准两阶段门监测 `door.classify_cabin`：先确认关门 `1.5 s` 锁存门面再等开门 `2.0 s` → 直行 `2.00 m` 出梯）及独立调试命令 `door-exit` / `exit-elevator`。 |
| **V5.5.1** | 2026-12-25 | 基于实机 36 s 轿厢 `/livox/lidar` rosbag 彻底修复 `door.classify_cabin()`（`+12°` 去雷达俯仰倾角消除地面串扰 + 直走廊 `|y|<0.36 m` 消除侧墙透视污染 + `max_door_m=2.50 m`，实机 105/105 稳态帧 100% 准确）；收紧 `direct_turn()` 容差 `0.08 -> 0.025 rad`（~1.4°）并加 `92.0°` 转向补偿；进梯贴近与出梯后退增至 `0.50 m` / `0.65 m`；同步落地机械臂方案 B（后按需求回退运行配置并保留代码）。 |
| **V5.5.2** | 2026-12-25 | 针对 1.98 m 轿厢内 `0.65 m` 贴墙顶箱与死区超时问题修复：① `third.after_turn_forward_m` 与 `exit.back_m` 回调至 `0.55 m`（保持面板贴近段无 0.28 m 激光截停以满足雷达距墙 10~15 cm 按键需求）；② `direct_turn()` 容差 `0.05 rad`、最小角速度 `>=0.32 rad/s`，`direct_move()` 末段速度下限提至 `0.16 / 0.18 m/s`，彻底消除转弯/后退死区 8~12 s 超时；③ 出梯改用锁存轿门法向斜率 + 当前实时航向 `live_yaw - atan(slope)` 免疫乘梯期间 IMU 航向漂移，`exit.turn_right_deg` 改 `90.0°`。 |

## V5.5.2 修改摘要

- **轿厢贴近距离安全回调（`mission.json`、`ros_ops.py`）**：实测轿厢净宽 `1.98 m`（半宽 `0.98 m`），将 `third.after_turn_forward_m` 与 `exit.back_m` 由 `0.65 m` 回调至 `0.55 m`，保留面板贴近段 `lidar_stop_m=None`（雷达距墙 `10~15 cm` 方可按到按键），消除顶墙并兼顾按压工作距。
- **消除转弯与后退低速死区超时（`ros_ops.py`）**：`direct_turn()` 默认 `yaw_tol=0.05 rad`（~2.9°）、末段 `min_wz=0.32 rad/s`；`direct_move()` 末段速度下限提升至前向 `0.16 m/s`、后退/侧移 `0.18 m/s`（停止阈值 `0.025 m`），解决实机 `12 s` 转向超时与 `8.4 s` 后退超时卡停。
- **出梯航向免疫乘梯漂移（`ros_ops.py`、`mission.json`）**：`watch_cabin_door()` 阶段 1 锁存关门激光平面 `(slope, dist)` 存入 `node.last_cabin_door_plane`；`exit_elevator()` 出梯直行前按 `live_yaw - atan(slope)`（限幅 `±15°`）对齐真实门面法向，同时 `exit.turn_right_deg` 改回 `90.0°`，避免乘梯期间 IMU 漂移导致起步偏航擦门框。

## V5.5.1 修改摘要

- **出梯轿厢门检测实机点云修复（`door.py`、`mission.json`、`ros_ops.py`）**：
  - 实测 36 s `/livox/lidar` rosbag 定位到 V5.5 失效的三大根因：① `livox_frame` 前倾约 `12°` 未去倾角导致开门后厅外地面上翘挡住走廊回波；② 透视投影 `y*(plane/depth)` 在近门 `0.58 m` 时把 `156` 个侧墙/反光点吸进两侧门格破坏关门锁存；③ `max_door_m=1.85 m` 偏小。
  - 修复后在真实 36 s 双开双关录包回放：`t=1.6 s` 锁存 `0.576 m` 关门基线，两次开门（`t=10.4 s`、`t=22.4 s`）全部精准触发出梯，105/105 稳态帧 100% 准确，半开过渡帧 0 误触发。
- **转向精度与直行距离（`ros_ops.py`、`mission.json`）**：
  - `direct_turn()` 默认 `yaw_tol` 由 `0.08 rad`（4.6°）收紧至 `0.025 rad`（~1.4°），末段最小角速度 `0.16 rad/s` 防抖；进梯/出梯右转角可配（默认 `92.0°`）。
  - `third.after_turn_forward_m` 与 `exit.back_m` 同步增至 `0.65 m`（贴近面板段限速 `0.28 m/s` 并关闭 `0.18 m` 近墙激光提前截停，进出梯 1.50 m / 2.00 m 激光急停保持开启）。
- **机械臂方案 B（`go2_arm` / NX `~/ZM/`）**：
  - 53 姿态跨天棋盘格联合优化求得软件关节零偏 `J4=+7.5475°`、`J5=-6.9502°` 与新 `hand_eye.npz`（`t_y=+9.0 mm` 贴合 D405 左目基线，留一法跨天验证 3D 误差降 3 倍：`19.4 -> 6.9 mm`、`2.13° -> 0.62°`），清零历史经验偏置；
  - 运动学层透明实现 `q_model = q_motor + dq`（保持 `safe_home()` 与 `head_up()` 原始电机角不动，0 硬件 Flash 写入、可一键回退）；
  - 外呼/楼层两项 Skill 开启 `0.18 m` 垂直面板法向对准与近距二次视觉复核（高位按键 6-DOF 不可达自动切位置 IK，近距反光复核超时自动按已标定法向目标完成按压）。

## V5.5 修改摘要

- 提速与消除段间停顿（`go2_console/ros_ops.py`、`mission.json`）：
  - `direct_speed` 提至 `0.45 m/s`（内部硬上限 `0.35 -> 0.60 m/s`，收尾速度地板 `0.20/0.06 -> 0.28/0.10 m/s`）；贴近/后退面板使用 `0.30 m/s`；`direct_turn` `max_wz=0.85 rad/s`。
  - `Observer.cmd_publisher()` 懒创建并复用 `/cmd_vel` Publisher（避免每次重新等 DDS 发现）；刹停循环由 `8×0.05 s + 1.2 s` 缩至 `4×0.05 s + 0.5 s(<=0.08)`，段间 `pause_calm` 由 `0.8 s` 缩至 `0.25 s`。
- 转弯后贴近面板改 `0.40 m`：
  - `third.after_turn_forward_m: 0.30 -> 0.40`；加入 `stop_as_arrived=True` + `lidar_stop_m=0.18`，如提前接近面板墙则优雅刹停并继续进入 3 楼确认，不中断流程。
- 轿厢内自适应门检测与全自动出梯（`go2_console/door.py`、`ros_ops.py`、`host.py`、`policy.py`、`mission.json`）：
  - 新增 `door.classify_cabin()`：只扫描正前方中央 6 格（`|y|<0.36 m`），完全不依赖厅外 `0.35 m` 门框墙与 `0.38 m` 凹深，免疫轿厢侧墙与后壁镜面；先对关着的轿门自拟合门距与斜率（允许 ±14° 航向偏差）。
  - 新增 `watch_cabin_door()` 两阶段状态机：阶段 1 连续确认 `CLOSED ≥ 1.5 s` 并锁存轿门基线（彻底杜绝出发层门未关完就误走出去）；阶段 2 相对锁存轿门检测 `OPEN ≥ 2.0 s`（容忍单帧 `UNKNOWN` 抖动，门外 0.25 m 站人或门内遮挡均判 `UNKNOWN`）。
  - 新增 `exit_elevator()`：按完 3 楼后自动沿本体里程计后退 `0.40 m` → 原地右转 `90°` 面向电梯门 → 轿厢两阶段门监测 → 以 `0.45 m/s` 直行 `2.00 m` 驶出电梯（带 `0.30 m` 窄前向激光急停）。
  - `host.py` 升级版本号至 `go2_console V5.5`，新增 `~/go2.sh door-exit` 与 `~/go2.sh exit-elevator [--execute]`。

## V5.4 修改摘要

- 导航规划器 `m20_navigation_dog_fidelity_v04`（`navigation_changes/v5.4_navigation.patch`）：
  - `dog_navigation_v04_m20pro.yaml` / `planner_config.hpp`：回退 `xy_tolerance: 0.10`（从 0.03）、`fine_tune_min_x: 0.25` / `fine_tune_min_y: 0.30`（从 0.08/0.08），消除全流程到点反复不收敛卡死；保留 `enable_goal_in_obstacle_check: false` 与 `fine_tune_fallback_without_path: true`；将 `dwa_fine_tune_distance` 提至 `0.95`，保证第三点左移 0.80 m 全程走直线平移微调分支；针对 Go2 机身尺寸下调 `robotLength: 0.80 -> 0.70`、`pointPerPathThre: 1 -> 2`，避免窄拐角噪点误判卡死。
  - `dwa_planner.cpp`：`pathScoreAndSelect()` 改为两阶段选路（Pass 1 优先过滤 `|vy| <= 0.15` 保持走廊直行，仅当 Pass 1 无可行轨迹时 Pass 2 放开至全量 `maxSpeedY`）；`runDWA()` 在两阶段仍无可行前向路径时启用 `judgeRotate` 安全原地转正脱困，消除拐角持续报状态 1101 原地锁死。
- 默认初始位姿与 RViz 解耦（`navigation_changes/relocation_m20pro.yaml`、`go2_console/stack.py`、`host.py`、`ros_ops.py`、`mission.json`）：
  - `relocation_m20pro.yaml`：将 `init_pose` 固化为办公室默认起跑位姿 `[13.164, 0.501, 0.0, 0.0, 0.0, -97.35]`（`super_lio_reloc.h` 按角度解析 RPY），实测 `~/go2.sh start` 开机自动锁点，无需每次在 RViz 手拉 `2D Pose Estimate`。
  - `mission.json` / `host.py` / `ros_ops.py`：新增 `start_pose` 配置与 `~/go2.sh pose [home]` 命令，随时重发 `/initialpose`。
  - `stack.py`：RViz 关闭或 X11 断开时仅将状态切换为 headless，不再连带终止 `localization`、`navigation`、`bridge` 主栈。
- 控制台与抗镜面进梯（`go2_console/mission.json`、`ros_ops.py`、`policy.py`、`host.py`）：
  - 第二点沿 `点1 -> 点2` 通道向量继续前移至 `(-3.635768, -10.450129)`；回退 `goal2_xy_tolerance=0.15`、`third.xy_tolerance=0.12`；移除阻碍遥控微调的防御性位姿/速度中止检查。
  - 新增 `corridor_heading(config)` 统一通道方向（约 89.83°）；删除 `third_choice` 与 2 号写死左移分支，外呼成功或 `elevator-continue` 后直接沿通道左法向导航平移 `left_offset_m=0.80 m`。
  - 门监测连续 `OPEN` 持续时间缩至 `door_open_hold_s=2.0 s` 并容忍单帧 `UNKNOWN` 抖动。
  - **镜面免疫进梯**：现场日志证实电梯轿厢内镜面与无地图区会导致 Super-LIO `/ODOM` 剧烈跳变（左偏 -14.475 m）进而把 `direct_move` 拉向左墙。现将 `mission.json` 接入 `"body_odom": "/utlidar/robot_odom"`（Go2 本体 150 Hz 里程计，实机核验正立右手系 `odom -> base_link`），进梯全段（进梯前航向对正 → 直线前进 `entry_forward_m=1.50 m` → 原地右转 `90°` → 靠拢面板 `after_turn_forward_m=0.30 m`，限速 `direct_speed=0.28 m/s`）切换至 `odom_source='body'`，并加入单步 `> 0.35 m` 跳变拦截与窄前向 `|y| < 0.14 m, x < 0.25 m` 激光急停；轿厢内按楼层前 `ensure_idle(require_map_odom=False)` 不再被失效的 `/ODOM` 阻断。
  - `host.py`：修复 `elevator()` socket 循环末尾误加 `break` 导致同一会话无法响应轿厢内 3 楼按键（`b'F'`）的 bug。
- 机械臂 `~/ZM`（`zm_patch/`，来自 `go2_arm`）：
  - `go2_arm/go2/stance_lock.py`：保留 V5.2 双端点 DDS 发现等待，改为每次重发分配全新 `req_id`（避免 Go2 去重丢弃重发包）；默认 `StopMove(1003)` 失败/超时仅告警并继续 `StandUp(1004)`（`StandUp` 仍严格校验），可通过 `--strict-stop-move` 恢复严格模式。
  - 实时画面转发（`go2_arm/skills/preview_stream.py`、`vision_daemon.py`、`scripts/rebot_view.py`、`scripts/rebot-view`）：`vision_daemon` 内置 HTTP MJPEG 流（默认 `http://<NX_IP>:8090/`），并提供 MobaXterm X11 查看命令 `rebot-view`，与控制流解耦且不污染 stdout JSON。
  - 异步楼层相机/OCR 录像（`go2_arm/skills/floor_recorder.py`、`elevator_runner.py`、`skills/arm_press_elevator_floor/scripts/press_floor.py`）：每次执行楼层按键自动异步录制原始 RGB、深度 `.npy`、标注图与 `ocr_debug.jsonl` 到 `~/ZM/recordings/floor_<时间>_F<楼层>/`（滚动保留最近 15 次，支持 `--no-record` 关闭）。
  - 横向无障碍面板召回与抗反光 OCR（`elevator/panel_261112.py`、`config/261105_my_elevator.yaml`）：
    - 提高每帧 OCR 预算 `buttons_per_update: 12`，增加局部 CLAHE 抗反光二值化与高光带阈值（`185, 195, 205`）；
    - `confirm_rim()` 放宽局部圆心偏移（`±0.24r` 含对角）与内缩半径比例（`0.80x`，适配绿色外框 `1` 键），保持严格阈值（`score >= 0.78`、`quadrant >= 0.50`）；
    - `panel_search_box()` 与 `recover_panel_rims()` 支持横向/正交链式外圈补全（上限 12 次探测），`numeric_grid()` 最大列数从 `6` 增至 `10`；
    - `RegionOCR.retry_unread()` 优先补读未读键、按同行锚点外推并针对孤立竖笔画与弱 `'1'` 触发单键重试。实测真机轿厢录像 9/9 楼层（`-1, 1, 2, 3, 4, 5, 6, 7, 8`）全检出可选。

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
