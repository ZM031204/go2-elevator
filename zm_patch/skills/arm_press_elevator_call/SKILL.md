---
name: arm_press_elevator_call
description: 控制搭载在机器狗上的机械臂与眼在手相机识别并按压电梯外呼上/下行按键，完成后安全回零并保持零位上电锁止；不控制机器狗底盘移动或进出电梯。
---

# arm_press_elevator_call

确认机器狗已导航并停稳在电梯外呼面板正前方后再调用本 Skill。单次调用完成抬头观察、外呼双键识别、按压、撤回和回零锁止：

```bash
bash ~/.emergeagent/agents/emerge_planner/workspace/skills/arm_press_elevator_call/scripts/press_call.sh \
  --direction "{{UP|DOWN}}" \
  --execute
```

## 执行规则

- `--direction` 必填，支持 `UP`（上行）或 `DOWN`（下行）。
- 必须显式传入 `--execute` 才会驱动机械臂与底盘锁止；离线校验流程参数可传 `--simulate`，仅验证相机识别不运动可传 `--dry-run`。
- `--execute` 默认按以下安全时序自动协同底盘姿态：**先发 Go2 `StopMove(1003)`（默认 best-effort 告警降级，可通过 `--strict-stop-move` 启用严格门控）→ `StandUp(1004)` 站立锁死并停稳（严格校验）→ 机械臂抬头识别并按压 → 机械臂安全回零并在 `0°` 锁止（`motors_locked=true`）→ 最后发 `BalanceStand(1002)` 解除底盘锁定**（若桌面单测机械臂无狗底盘，可追加 `--no-dog-lock` 跳过底盘锁止）。
- 默认通过 `vision_daemon` 在 `http://<NX_IP>:8090/` 推送带检测标注的实时 MJPEG 画面（浏览器直看，或在 MobaXterm SSH 另开标签执行 `rebot-view` 以 X11 弹窗查看）；传 `--no-preview` 可关闭。
- 机械臂直接抬至已验证的二次抬头观察位 `[0, -40, -75, -10, 0, 0]`（无需等待一次抬头超时）；外呼视觉采用纯圆环几何检测，同时自动在后台异步预热 `arm_vision_daemon`，供后续 `arm_press_elevator_floor` 零冷启动复用。
- 可选 `--press-stage approach` 仅移动至按钮前安全前置点停住不触压，默认 `contact` 执行触压并撤回。
- 无论按压成功、超时未找到（`NOT_FOUND`）或规划失败，都会严格先完成机械臂安全回零锁止，再解除 Go2 站立锁定（防止狗腿过热且避免进出电梯时机械臂晃动）。

## 输出与判定

- `stdout` 仅输出一行紧凑 JSON；过程日志全部写入 `stderr`。
- 只有返回 `status=SUCCESS`、`mode=ELEVATOR_CALL_EXECUTE` 且 `homed=true` 才表示外呼按压及回零锁止完成；`status=NOT_FOUND` 表示限定时间内未稳定识别到外呼双键（机械臂已回零锁止），应由上游调整狗体位置或重试。
