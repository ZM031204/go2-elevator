# go2-elevator

宇树 GO2（NX `amov@172.101.2.225`）电梯任务：最小可运行代码 + 历史版本归档。最新 **V5.2（2026-12-24）**。

## 目录

| 路径 | 说明 |
|---|---|
| `go2_console/` | 最新 V5.2 控制台：宿主机入口 `go2.sh`、`host.py`；容器内 `stack.py` / `ros_ops.py` / `policy.py` / `door.py`；`mission.json`、测试、使用说明 |
| `versions/` | 4 个历史现场快照（见下表）；无模型/环境/日志 |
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
| **V5.2**（当前） | 2026-12-24 | 按 1 后机械臂多次 `StopMove` 5 s 超时，即便狗静止 | 根因：DDS 发现竞态，helper 只等 `/api/sport/request` 有订阅者就发送，`/api/sport/response` 本地订阅尚未匹配，回包被丢。修改 `stance_lock.py`：`wait_discovery` 同时要求请求订阅者≥1、响应发布者≥1 并稳定 0.25 s；`send_api` 每 0.5 s 重发同一请求直到收到匹配响应；撤销 `StandUp` 兜底，`StopMove` 失败立即中止，超时 5.0 s |

> V1（最初三终端流程）、V4.1/V4.1.1 未留下独立完整目录；Codex 现场只保留上述 4 个部署前快照。V5.0 快照含 12-24 11:17 的 `watch_door` 热修。

## 完整流程（V5.2）

1. `~/go2.sh start` → RViz 核对点云/地图 → `~/go2.sh check`。
2. `~/go2.sh elevator --execute`：
   1. 第一点 `(-3.64, -11.84)` 到点停稳复核；
   2. 第二点 `(-3.636072, -10.550129)`：3 cm 容差；进入 0.10 m 后 10 s 未达则取消目标、停车转人工；
   3. 人工核对后输入 `1`（`0` 退出）；
   4. 机械臂 DOWN 外呼：`StopMove(1003)` → `StandUp(1004)` 锁腿 → 按压 → 回零锁止 → `BalanceStand(1002)` 解锁；`StopMove` 未确认则中止，不移动、不锁腿；
   5. 以按 1 位姿为基准左移 0.50 m（第三点）；
   6. 连续 `OPEN` ≥3 s → 前进 0.50 m → 右转 90°；
   7. 人工确认在轿厢内面对面板，输入 `1` 按 3 楼。
3. 恢复：已成功外呼后执行 `~/go2.sh elevator-continue --execute`（从当前位姿续跑左移→门检测→进梯→3 楼）。
4. 其他：`~/go2.sh cancel` / `stop` / `logs`；录制 `record-start` / `record-stop`（全程不要加 `sudo`）。

## 验证边界

- V5.1 已重新编译导航包，`test_ros_sequence.py` 18 个场景通过；V5.2 已通过 `py_compile`、容器内导入与 `stance_lock` 假 transport 单测。
- V5.2 在机器人静止未站立状态（`mode=0`、`body_height≈0.076 m`）下连续 3 次独立进程调用 `StopMove(1003)` 均在 0.305 s 内收到 `code=-1`，不再出现 5 s 超时；`code=0` 需站立/运动状态下现场复测。
- 未让机器狗实际移动、未实际下发 `StandUp`/机械臂动作；真机首次测试仍需人工监护。
