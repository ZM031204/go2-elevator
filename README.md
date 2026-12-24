# go2-elevator

宇树 GO2 电梯任务最小可运行代码汇总（截至 2026-12-24，V5.1）。

## 内容

- `go2_console/`：最新 **V5.1** 控制台（宿主机入口 `go2.sh`、`host.py`、容器内 `stack.py` / `ros_ops.py` / `policy.py` / `door.py`、`mission.json`、使用说明与测试）。
- `versions/`：历史版本快照（V4.1-pre-1/2/3、V5.0），用于追溯对比。
- `navigation_changes/`：为了让路径跟踪不横移、第二点 3 cm 停准所做的导航修改（`m20_navigation_dog_fidelity_v04` 改动文件 + `v5.1_navigation.patch`）。
- `zm_patch/`：机械臂按键技能最小代码（`go2_arm/`、`skills/arm_press_elevator_call`、`skills/arm_press_elevator_floor`、`config/`、`sdk/` 源码、`docs/` 等；不含视觉权重、模型和 STL 网格，这些需沿用机器人上的原目录）。

> 环境/部署路径以机器人现场为准：`~/go2.sh` 指向 `/home/amov/ros2_foxy_ws/config/go2_console/go2.sh`；容器 `ros2_foxy` 将 `/home/amov/ros2_foxy_ws` 映射为 `/ros2_ws`；机械臂技能位于 `~/ZM`。

## V5.1 完整流程

1. 启动：`~/go2.sh start` → 检查 `status` → 在 RViz 核对初始定位/点云与地图重合。
2. 任务预览：`~/go2.sh elevator`。
3. 执行：`~/go2.sh elevator --execute`：
   1. 第一点 `elevator_approach (-3.64, -11.84)`：到点后复核停稳（位置 ≤0.18 m、航向 ≤0.25 rad、连续 1 s 静止）。
   2. 第二点 `elevator_align (-3.636072, -10.550129)`：沿朝向 86.25° 前移 0.06 m；规划器 `xy_tolerance=0.03`；距目标 ≤0.10 m 起计时，10 s 仍未到点则取消当前 Action，停车后转人工接管。
   3. 屏幕提示第二点误差；确认安全后输入 `1`（`0` 退出）。
   4. 机械臂 DOWN 外呼：`Go2Stance` 先 `StopMove(1003)` 最多 3 次×3 s；若仍超时/返回 -1，按“底盘已停稳”前提直接 `StandUp(1004)` 锁腿（8 s 超时），再执行按压、回零锁止、`BalanceStand(1002)` 解锁；只有返回成功且锁/解锁正常才继续。
   5. 以按 `1` 时的实际位姿为基准向左 0.50 m（第三点，地图避障、非严格直线），到位并停稳。
   6. 持续检测电梯门；连续 `OPEN` ≥3 s 后沿当前朝向前进 0.50 m、原地右转 90°。
   7. 人工确认机器狗在轿厢内且正对数字楼层面板，输入 `1` 才按 3 楼（`0` 结束）。
4. 任意时刻 `~/go2.sh cancel` 请求取消；`~/go2.sh stop` 停后台服务；`~/go2.sh logs` 看日志；测试前后 `record-start` / `record-stop`。
5. 若人工已外呼但自动流程退出：确认机械臂撤回、底盘停稳后执行 `~/go2.sh elevator-continue --execute`（V5.1 已修复原先被 argparse 误拒的问题），从当前位姿续跑左移→门检测→进梯→3 楼。

## V5.1 主要修复

- 启动崩溃 `NameError: watch_door`：`continue_from_button` 默认参数改为 `None`，函数体内取 `manual_confirm/watch_door`。
- 直行时横着走：路径跟踪阶段 DWA 候选轨迹过滤 `|vy| > max_lateral_speed_track (0.15 m/s)`；距终点 0.6 m 内微调分支保留横向能力（第三点左移 0.5 m）。
- 第二点对齐：目标点前移 6 cm、容差 3 cm、10 s 近点超时转人工。
- `elevator-continue --execute` 参数校验修复。
- 机械臂 `StopMove(1003)` 重试 + `StandUp(1004)` 兜底，避免偶发无响应直接中断。

## 已知未在真机复测项（重要）

本次改动完成了代码/配置部署、C++ 重新编译（`m20_navigation_dog_fidelity_v04` 48 s）、容器内导入与离线 Action 集成测试（`test_ros_sequence.py` 18 个场景全部 PASS），但**未让机器人实际跑动、未实际发送 StandUp/机械臂动作**。现场首次测试仍需人工监护并核对：

- 3 cm 容差与 10 s 超时在实机定位噪声下的实际停车误差；
- 禁用大幅横移后，走廊弯道处的通过性；
- `StopMove` 重试/兜底后 `StandUp` 是否能让底盘稳定锁腿。

## 版本记录

见 `go2_console/CHANGELOG.md`。
