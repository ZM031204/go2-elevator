---
name: arm_press_elevator_floor
description: 控制搭载在机器狗上的机械臂与眼在手相机识别轿厢内数字楼层面板并按压指定楼层键，完成后安全回零并保持零位上电锁止；不控制机器狗底盘或进出电梯。
---

# arm_press_elevator_floor

确认机器狗已进入电梯轿厢并在数字楼层面板正前方停稳后再调用本 Skill。支持独立直接调用（无需必须先执行 `arm_press_elevator_call`）：

```bash
bash ~/.emergeagent/agents/emerge_planner/workspace/skills/arm_press_elevator_floor/scripts/press_floor.sh \
  --floor "{{floor}}" \
  --execute
```

## 执行规则

- `--floor` 必填，支持整数楼层或地下层写法（如 `3`、`12`、`-1`、`B1`，其中 `B1` 自动归一化为 `-1`）。
- 必须显式传入 `--execute` 才会驱动机械臂与底盘锁止；离线校验参数可传 `--simulate`，仅验证识别不运动可传 `--dry-run`。
- `--execute` 默认按以下安全时序自动协同底盘姿态：**先发 Go2 `StopMove(1003)`（默认 best-effort 告警降级，可通过 `--strict-stop-move` 启用严格门控）→ `StandUp(1004)` 站立锁死并停稳（严格校验）→ 机械臂抬头识别并按压 → 机械臂安全回零并在 `0°` 锁止（`motors_locked=true`）→ 最后发 `BalanceStand(1002)` 解除底盘锁定**（若桌面单测机械臂无狗底盘，可追加 `--no-dog-lock` 跳过底盘锁止）。
- 默认通过 `vision_daemon` 在 `http://<NX_IP>:8090/` 推送带检测/OCR 标注的实时 MJPEG 画面（浏览器直看，或在 MobaXterm SSH 另开标签执行 `rebot-view` 以 X11 弹窗查看）；传 `--no-preview` 可关闭。
- 机械臂直接抬至一次抬头观察位 `[0, -25, -50, -10, 0, 0]`；视觉默认走本机常驻预热服务 `arm_vision_daemon`（若此前执行过 `arm_press_elevator_call` 则零冷启动直接复用；若跳过外呼直接调用，则在相机开启与底盘锁止/抬头期间并行拉起守护进程，异常时自动降级为本进程轻量 `geometry_only` OCR）。
- 可选 `--press-stage approach` 仅移动至按钮前安全前置点停住不触压，默认 `contact` 执行触压并撤回。
- 无论按压成功、超时未识别目标楼层（`NOT_FOUND`）或规划异常，都会严格先完成机械臂安全回零锁止，再解除 Go2 站立锁定（防止狗腿过热且避免出电梯时机械臂晃动）。

## 输出与判定

- `stdout` 仅输出一行紧凑 JSON；过程日志全部写入 `stderr`。
- 只有返回 `status=SUCCESS`、`mode=ELEVATOR_FLOOR_EXECUTE` 且 `homed=true` 才表示楼层按键按压及回零锁止完成；`status=NOT_FOUND` 会附带已识别到的 `detected_floors` 供上游判断是否需要调整狗体站位。
