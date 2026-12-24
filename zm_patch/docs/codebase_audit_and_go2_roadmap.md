# `261117Seeed` 全量代码深度审计与宇树 GO2 协同改造路线图

> [!NOTE]
> 本文基于对 [261117Seeed](file:///home/lenovo/zm_arm/261117Seeed)（当前 `feat/bottle-grasp` / `jetson-baseline` 分支）全量非测试代码（73 个文件、约 **19,036 行**，含 Jetson TensorRT 增量与内置 `reBotArm_control_py` SDK）的逐模块审查整理，重点识别**当前实机隐患**与**后续对接宇树 GO2 机器狗协同操作的核心阻塞点**。

---

## 一、 系统现状总览

### 1.1 资产评估：哪些值得复用，哪些必须重构

| 层级 | 现状评估 | 结论 |
| :--- | :--- | :--- |
| **硬件抽象与基础驱动**（D405、`motorbridge`、Pinocchio URDF 模型） | 链路已在本机 RTX 4060 与 Orin NX 双端跑通 | **可保留并加固**（补线程锁、时间戳、防静默归零、串口 `by-id`） |
| **视觉识别能力**（YOLOE-26L-seg、MobileCLIP2、RapidOCR Torch/TRT） | 推理速度优秀（RTX 4060 约 14.7 ms / 4.5 ms），具备开放词汇基础 | **可复用引擎，但需重构上层定位与感知策略**（去掉纯圆环/正立假设与双层偏移补丁） |
| **运动规划与底层控制**（`motion.py`、`rebotarm_endpose_controller.py`、`grasp_driver.py`） | 存在多线程竞态、无碰撞检测、盲按无力控、无流式伺服接口等严重隐患 | **上狗前必须先修 P0 安全缺陷，再补碰撞检测与伺服能力** |
| **任务状态机与入口编排**（`journey_261113.py`、`app.py`、`grasp.py`） | 巨石文件 + OpenCV/键盘强耦合 + 运行时 Monkey-Patching + 人工按 `C` 交接 | **无法直接对接 GO2，建议抽离为无 UI 的 Skill 服务层** |

### 1.2 当前系统真实调用拓扑与痛点分布

```mermaid
flowchart TD
    UI["CLI + OpenCV 窗口 + termios 原始终端"] --> Journey["journey_261113.py (1162行巨石主循环)"]
    Journey -->|"importlib 动态执行并篡改"| MainPy["scripts/main.py (原始抓取脚本)"]
    Journey -->|"Queue 传 4.6MB 原始图 (无取消机制)"| Worker["子进程 PerceptionWorker"]
    Worker --> YOLO["YOLOE-26L / 静态 TensorRT .engine"]
    Worker --> Panel["panel_261112 / call_panel / floor_display (强正立圆环假设)"]
    Worker --> OCR["RapidOCR Torch / TRT (串行 batch=1)"]
    Journey --> Geom["geometry.py (双层 base 经验偏移 + 静态水平基座假设)"]
    Journey -->|"cancelled 回调里塞满 cv2.imshow + stdin"| Motion["motion.py (1189行, Monkey-Patch SDK)"]
    Motion -->|"无锁共享 _q_target / _data"| SDK["reBotArm_control_py (500Hz 控制线程)"]
    SDK -->|"硬编码 /dev/ttyACM0 + 无包时间戳 + 无碰撞检查"| Arm["B601-DM 机械臂"]
    GO2["宇树 GO2 机器狗 (当前完全游离于代码之外)"] -.->|"人工遥控 + 按 C 确认"| Journey
```

---

## 二、 全量代码问题分级清单

### P0：高危硬件安全与致命 Bug（实机长期调试与上狗前必须优先修复）

> [!CAUTION]
> 以下 P0 问题均已在源码中逐行核实，在桌面或机器狗实机运行时可能直接引发**机械臂暴冲、空中失能砸机、撞击机身/障碍物或过载推倒机器狗**。

#### P0-1：`Robot.stop()` 遇单帧掉包会“静默归零”暴冲
* **代码位置**：[rebotarm.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/actuator/rebotarm.py#L717-L720)、[rebotarm.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/actuator/rebotarm.py#L484)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L1091-L1094)
* **根因**：`RebotArm.get_state()` 在任意电机 `motor.get_state()` 返回 `None` 时**静默用 `0.0` 填充**。尽管 [motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L267) 注释里警告过这一点，但 `Robot.stop()`、`head_up()`、`move_position()`、`safe_home()` 与 `GraspDriver._prime_arm_target()` 仍直接调用 `arm.get_state()`。
* **后果**：停止瞬间若某关节反馈为 `None`，`0.0` 通过 `np.isfinite` 检查，**急停/停止指令反而会把该关节以满速 `5 rad/s` 猛拉回 0 度**。

#### P0-2：500 Hz 控制循环无锁数据竞态 + Pinocchio `self._data` 并发写坏
* **代码位置**：[rebotarm_endpose_controller.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L114-L126)、[rebotarm_endpose_controller.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L334-L353)、[rebotarm_endpose_controller.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L370)
* **根因**：
  1. `_q_target`、`_qd_target`、`_vlim_override`、`_moving` **没有任何互斥锁保护**。轨迹发送线程和主线程原地修改数组时，500 Hz `_loop_cb` 逐电机下发指令，极易在同一个控制周期下发**撕裂的混合关节目标**或错配的 `(q_target, vlim)`。
  2. MIT 模式下 500 Hz 线程用 `self._data` 计算重力前馈，同时主线程在 `move_to_ik` / `move_to_traj` 中用**同一个 `self._data`** 跑 `solve_ik`，存在未定义行为与内存状态污染。
  3. 500 Hz 线程之外，主线程多处直接并发调用串口读写（`request_feedback` / `poll_feedback_once` / `send_pos_vel`），违背了单线程串口总线串行化假设。

#### P0-3：退出、异常与模式切换时存在“空中失能砸臂 / 丢物”隐患
* **代码位置**：[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L448)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L620-L624)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L1098-L1111)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L1166)、[rebotarm_endpose_controller.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L146-L151)、[main.py](file:///home/lenovo/zm_arm/261117Seeed/scripts/main.py#L318-L324)
* **具体场景**：
  1. **跨会话砸臂**：`finish_task` 退出时关闭控制线程和串口但**不失能电机**（`motion.py:1166`）；若异常停在半空，下次启动 `start_driver()` 第 448 行立刻先 `disable_motors()`，机械臂瞬间自由落体砸下。
  2. **切换夹爪失能**：`switch_gripper_to_posvel()` 在半空放置位停掉 6 轴控制循环，一旦异常直接 `arm.disconnect()` 失能全臂。
  3. **停止/退出丢物**：MIT 夹爪模式下 `Robot.stop()` 直接下发 `kp=0, tau=0` 立刻松爪掉物；`scripts/main.py` 退出时在回零前先 `release_gripper()`，半空直接丢弃夹持物体。
  4. **未预置启动猛冲**：原生 `RebotArmEndPose.start()` 未读取当前关节角，`_q_target` 默认为全零，直接调用会全速砸向零位（仅靠 `GraspDriver._prime_arm_target` 绕过）。

#### P0-4：全链路零碰撞检测（自碰撞、狗体碰撞、桌面/轿门碰撞）
* **代码位置**：[robot_model.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/kinematics/robot_model.py#L59-L61)、[main.py](file:///home/lenovo/zm_arm/261117Seeed/scripts/main.py#L307-L312)、[default.yaml](file:///home/lenovo/zm_arm/261117Seeed/config/default.yaml#L70)、[rebotarm_endpose_controller.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L189-L209)
* **根因**：URDF 中虽定义了完整碰撞网格，但代码从未调用 `pin.buildGeomFromUrdf` / `coal` 碰撞检测。
* **后果**：
  * `J2, J3 ∈ [-3.14, 0]` 允许小臂/D405 直接折回撞击 `link2` 或底座；
  * `safe_home()` 在关节空间直接拉直线回零，完全无视中间的电梯面板、桌面或 **GO2 机器狗头部与激光雷达**；
  * `default.yaml` 中的 `min_base_z_m: -0.01`（本身就低于底座平面 1 cm）在 `scripts/main.py`、`elevator/grasp.py` 和 `journey_261113.py` 中**根本没有被检查**。

#### P0-5：500 Hz 串口泛洪 + 无包时间戳 + USB 断连“假在线”且重连损坏
* **代码位置**：[rebotarm.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/actuator/rebotarm.py#L410-L468)、[rebotarm.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/actuator/rebotarm.py#L738-L781)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L355)
* **根因**：
  1. `JointGroup.get_positions(request_feedback=False)` **忽略参数**，在 500 Hz 重力补偿/MIT 循环中无条件向每个电机高频发查询帧，极易撑爆 921600 波特率串口。
  2. 所有 `send_*` / `_poll_feedback` 都静默吞掉 `CallError`/`Exception`，且 `MotorState` **没有接收时间戳**——机器狗走路震松 USB 后，系统仍一直读到旧缓存，误以为机械臂静止在线。
  3. `RebotArm.reconnect()` 不会恢复 `_connected`、不会重建电机模式与控制循环、且替换 `self._groups` 导致控制器持有的旧对象悬空；`disconnect()` 漏调 `motor.close()` 会泄漏串口句柄。

#### P0-6：强刚度 `POS_VEL` 盲按实体按钮，零力控/过载保护
* **代码位置**：[app.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/app.py#L595)、[app.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/app.py#L614-L641)、[261105_my_elevator.yaml](file:///home/lenovo/zm_arm/261117Seeed/config/261105_my_elevator.yaml#L121)、[rebotarm_dm.yaml](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/config/rebotarm_dm.yaml#L40-L116)
* **根因**：按电梯按钮全程使用高刚度位置环 `POS_VEL`（`pos_kp=60~150`，带积分项 `pos_ki=0.5~1.0`），`press_travel_m: 0.0` 纯靠视觉+经验补偿开环顶到估计表面，从不读取多关节力矩做接触检测或过载退让。
* **后果**：一旦深度多估 1~2 cm 顶在坚硬不锈钢电梯面板上，积分项持续饱和输出最高 27 Nm（J1~J3）力矩——**轻则堵转伤臂，重则直接把四足站立的 GO2 顶翻或推退**。

#### P0-7：逆解与轨迹跟踪忽略失败标志且缺少奇异点保护
* **代码位置**：[rebotarm_endpose_controller.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L302-L312)、[clik_tracker.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/trajectory/clik_tracker.py#L34-L54)、[clik_tracker.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/trajectory/clik_tracker.py#L126-L138)、[robot_model.py](file:///home/lenovo/zm_arm/261117Seeed/sdk/reBotArm_control_py/reBotArm_control_py/kinematics/robot_model.py#L77-L83)
* **根因**：
  1. `move_to_traj` 从不检查 `track_trajectory()` 返回的 `pt.ik_success`，即使 CLIK 发散也会直接发给真机执行。
  2. 阻尼因子 $\lambda = 10^{-6} \max(1, 10\|e\|)$ 在接近肘部/腕部奇异点且跟踪误差较小时保持 $10^{-6}$，线性求解无 `LinAlgError` 保护与步长截断；零空间限位梯度按 $1/(q - q_{\min})$ 爆炸。
  3. `get_joint_limits()` 存在 1-based `jid` 越界/错位 Bug；`clik_tracker._clamp_config()` 会把无界关节（含未来浮动基座自由度）强行夹成 `0.0`。

---

### P1：直接影响“抓瓶子”与定位鲁棒性的核心算法/工程缺陷

#### P1-1：双层基座系经验偏移叠加，掩盖了真实手眼/TCP 误差
* **代码位置**：[camera_utils.py](file:///home/lenovo/zm_arm/261117Seeed/utils/camera_utils.py#L37-L51)、[geometry.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/geometry.py#L141-L145)、[geometry.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/geometry.py#L248-L261)、[default.yaml](file:///home/lenovo/zm_arm/261117Seeed/config/default.yaml#L16-L19)、[261105_my_elevator.yaml](file:///home/lenovo/zm_arm/261117Seeed/config/261105_my_elevator.yaml#L77-L86)
* **问题剖析**：
  * 实测 `hand_eye.npz` 已标定相机在末端系位姿（相对 `end_link +X` 下倾 16.0°），但 `compose_cam_to_base_transform` 在最左侧强加了基座系平移 `hand_eye_compensation_m = [-0.02, -0.02, -0.05]`（模长 **5.74 cm**）；电梯模式又在其后叠加第二层基座系偏移 `target_offset_base_m = [+0.040, +0.050, +0.023]`（模长 **6.80 cm**），而真实工具尖端偏移 `tip_offset_in_end_m` 至今仍为未实测的 `[0, 0, 0]`。
  * 物理安装误差和夹爪指尖偏移固定在**末端系 `end_link`** 里，会随腕部姿态和 J1 偏航旋转。硬加在 `base_link` XYZ 上只在一个固定朝向下凑巧对准，**只要换姿态（`button_orientation: free`）或狗换停车角度，误差立刻放大数厘米**。
  * 此外，手眼标定脚本 [collect_handeye_eih.py](file:///home/lenovo/zm_arm/261117Seeed/scripts/collect_handeye_eih.py#L51-L77) 激励姿态 Roll/Yaw 变化过小、无残差与外点剔除（[hand_eye.py](file:///home/lenovo/zm_arm/261117Seeed/calibration/hand_eye.py#L89-L124)）、ArUco 未开亚像素角点细化（[aruco_pose.py](file:///home/lenovo/zm_arm/261117Seeed/calibration/aruco_pose.py#L50-L53)）。

#### P1-2：抓取估计存在多目标误抓与“立放瓶子”几何局限
* **代码位置**：[ordinary_grasp.py](file:///home/lenovo/zm_arm/261117Seeed/utils/ordinary_grasp.py#L65-L69)、[ordinary_grasp.py](file:///home/lenovo/zm_arm/261117Seeed/utils/ordinary_grasp.py#L123-L151)、[ordinary_grasp.py](file:///home/lenovo/zm_arm/261117Seeed/utils/ordinary_grasp.py#L201-L202)、[transforms.py](file:///home/lenovo/zm_arm/261117Seeed/utils/transforms.py#L168)、[grasp_driver.py](file:///home/lenovo/zm_arm/261117Seeed/drivers/robot/grasp_driver.py#L312-L327)
* **具体缺陷**：
  1. **不按类别过滤**：`select_best_grasp()` 只取全局置信度最高的目标——当前配置里混有 `"elevator control panel"`、`"yellow banana"`、`"bottle"`，若镜头同时看到电梯面板，抓取阶段会把电梯面板选成抓取目标。
  2. **立放圆柱瓶子易撞翻**：`ordinary_grasp.py` 强制沿**相机视线方向**（约 55° 斜向下）下探抓取，适合桌面平放香蕉，但不适合立放水瓶（应水平侧抓）；且不校验 `jaw_width_m <= 0.09 m`、不设最小有效深度像素数与有效深度范围；`object_length_m` 第 202 行向量用错。
  3. **透明瓶穿透**：对整块 Mask 取 0.50~0.75 分位深度，透明塑料瓶易穿透到背景桌面/墙面导致抓取过深。
  4. **夹爪力控状态机边界**：`GraspDriver.grasp()` 要求行程 `>= 0.30 rad` 才判定接触，**抓较粗瓶子时会超时误判空抓并松爪**；单帧 `|vel| < 0.05` 无防抖易误报；搬运过程无滑脱检测；URDF 夹爪行程（`5.7 cm`）与代码常量（`9 cm`）不一致。

#### P1-3：D405 相机驱动未绑定序列号、无深度滤波且内参/畸变未对齐
* **代码位置**：[realsense.py](file:///home/lenovo/zm_arm/261117Seeed/drivers/camera/realsense.py#L20-L60)、[realsense.py](file:///home/lenovo/zm_arm/261117Seeed/drivers/camera/realsense.py#L116-L125)、[realsense.py](file:///home/lenovo/zm_arm/261117Seeed/drivers/camera/realsense.py#L158-L173)
* **问题**：`config/default.yaml` 中的 `camera.serial` **从未传给 RealSense SDK**（GO2 若带机身双目/深度相机，重启极易绑错相机并套错手眼矩阵）；深度转换 `(depth_raw * scale).astype(uint16)` 直接截断且无溢出裁剪；未启用空间/时间/空洞滤波、无硬件帧时间戳、无手动曝光上限；`intrinsics.npz` 畸变系数不校验回退分辨率。

#### P1-4：电梯感知与 OCR 强耦合特定正立圆环/黑框样式
* **代码位置**：[perception.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/perception.py#L131-L196)、[panel_261112.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/panel_261112.py#L145-L184)、[call_panel_261112.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/call_panel_261112.py#L27-L55)、[floor_display_261113.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/floor_display_261113.py#L59-L112)
* **问题**：
  * **仅支持圆环按钮与正视角度**：霍夫圆要求 `edge_support >= 0.85` 在 `[0.94r, 1.06r]` 内，方按钮/椭圆按钮或视角倾斜 >25° 失效；按钮分组硬要求 `>= 4` 个且横滚 <15°；OCR 无方向分类器，横滚 >15° 精度骤降；仅支持纯数字楼层（拒识 `B1`/`G`/`L`）。
  * **外呼硬编码**：仅凭图像 Y 上下关系判 `UP/DOWN`（不读箭头）、硬要求恰好 2 个圆环（首末层单键或附近有刷卡孔即失效）。
  * **LCD 楼层屏硬编码**：假设黑底水平矩形、数字必须在**右半区**、且连通域在 `1~4` 个（**7 段数码管/点阵字会断裂超过 4 个连通域而失效**）。
  * **YOLOE 实际未参与面板定位**：[perception.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/perception.py#L788-L790) 中 YOLOE 检测出电梯面板后仅改变日志来源标签，不裁剪 ROI 也不辅助找漏检按钮。

#### P1-5：0.1 s 粗采样 + 线性关节插值引发的轨迹偏离与 J4 振荡
* **代码位置**：[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L154-L168)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L218-L263)、[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L459-L483)、[261105_my_elevator.yaml](file:///home/lenovo/zm_arm/261117Seeed/config/261105_my_elevator.yaml#L31-L44)
* **问题**：10 Hz IK 采样后线性关节插值到 100 Hz，破坏了 MIN_JERK 的 $C^2$ 速度平滑性且无中点笛卡尔偏离校验，同时从不填充 `_qd_target`。J4（4310 小电机承受约 1.77 kg 末端负载）依赖 4 层临时补丁（降 `kp/ki`、分两段启动、到点后降 `vlim=0.05`、误差门限咬合）维持稳定，上狗受机身扰动后极易复发振荡。

#### P1-6：Jetson TensorRT 桥接脆弱与多进程 IPC 瓶颈
* **代码位置**：[tensorrt_yolo.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/tensorrt_yolo.py#L13-L58)、[tensorrt_ocr.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/tensorrt_ocr.py#L50-L69)、[tensorrt_yolo.cpp](file:///home/lenovo/zm_arm/261117Seeed/elevator/tensorrt_yolo.cpp#L48-L116)、[app.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/app.py#L226-L264)
* **问题**：
  * `tensorrt_yolo.cpp` 缺失 CMake/编译脚本且依赖 TensorRT 8 废弃 API（`enqueueV2`、`getBindingIndex`），未来升级 JetPack 会无法编译；
  * TRT OCR 逐框 `batch=1` 同步调用 `cudaStreamSynchronize`，未发挥 GPU 批处理优势；
  * 子进程 IPC 通过 `Queue` 序列化传输 2.7~4.6 MB 原始 RGB-D 数组且**无法打断在途推理**；若单帧耗时超过 `max_observation_age_s: 0.8s`，主循环会持续丢弃结果直到搜索超时。

---

### P2：长期维护与团队协作的技术债务

1. **巨石文件 + 日期命名蔓延**：`motion.py`（1189 行）、`journey_261113.py`（1162 行）、`panel_261112.py`（1112 行）、`app.py`（1091 行）、`perception.py`（862 行）合计超过 5,400 行；8 个日期脚本与 4 个日期库模块并存，存在 5 套重叠的抓取实现和 2 套分叉的缓存/子进程逻辑。
2. **重度 Monkey-Patching 与私有 API 侵入**：[grasp.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/grasp.py#L19-L46) 用 `importlib` 动态加载并篡改 `scripts/main.py` 全局函数与 `sys.argv`；[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L218-L263) 原地替换 SDK `_send_loop` 并读写十余个 `_` 私有字段；[journey_261113.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/journey_261113.py#L118-L126) 用 `DisplayOCR.__new__` 绕过构造器窃取内部 OCR 句柄。
3. **4 份配置文件分散且静默篡改**：`default.yaml`、`261105_my_elevator.yaml`、`261113_my_journey.yaml`、`rebotarm_dm.yaml` 存在同名参数覆盖（`ready_pose` vs `grasp_ready`）、内存静默改写（YAML 写 `panel_type: printed`，[261113_my_elevator_journey.py](file:///home/lenovo/zm_arm/261117Seeed/scripts/261113_my_elevator_journey.py#L117) 静默改成 `physical`，导致与 `261110` 脚本互相冲突）。
4. **夹爪模式单向锁死与无任务断点恢复**：[motion.py](file:///home/lenovo/zm_arm/261117Seeed/elevator/motion.py#L591-L625) 只有 `MIT → POS_VEL`，没有逆向 `POS_VEL → MIT`，**同一次任务内按完电梯后无法再次力控抓取物体**；任意阶段异常均直接终止进程退出。

---

## 三、 对接“宇树 GO2 机器狗协同”的 6 大核心阻塞点

> [!IMPORTANT]
> 现有代码本质是**“假设固定在水平桌面上的单机械臂脚本”**。要把机械臂真正和 GO2 协同起来，以下 6 个根本性架构假设必须逐一打破：

| 阻塞点 | 当前代码假设 | 上 GO2 后的真实后果 |
| :--- | :--- | :--- |
| **1. 浮动基座盲区（无世界/机身 TF 链）** | 全部定位与静止判定（`settle()`、`check_cached_observation`、`TemporalButtonTracker`）只读机械臂自身 `T_base_end` | GO2 迈步、滑移或车身下沉时 `T_base_end` 纹丝不动，系统误判静止，拿过期的 `base_link` 坐标去抓/按导致严重偏靶 |
| **2. 动力学与重力方向写死** | `EARTH_GRAVITY = (0,0,-9.81)` 从不随机身姿态更新；`vertical_panel` / `level_pose` 均按机械臂 `base_link` 拉平；URDF 质量 `4.93 kg` 约为实际 `2.58 kg` 的 1.9 倍 | GO2 在斜坡、下蹲前倾或上下台阶俯仰 15~25° 时，重力补偿算错方向、面板法向偏移；机械臂前伸产生的 15~25 Nm 静态倾覆力矩也不通知 GO2 平衡控制器 |
| **3. 可达空间与狗身高度天然错配** | 固定基座 6-DoF IK（`get_arm_joint_count` 拒绝浮动基座模型），IK 失败直接报错回零退出 | 装在 GO2 背上（离地 ~0.35~0.45 m）后：抓地面物体处于 `z_base ≈ -0.40 m`（**不联动 GO2 下蹲前倾根本够不到**）；按 1.0~1.3 m 电梯按键位于可达上限（**不联动 GO2 移步/增高极易 IK 失败**） |
| **4. 狗体微晃击穿桌面级严格门控** | 缓存校验允许深度差 `≤3 mm`、模板匹配 `NCC ≥ 0.97`（±3 px）、三帧重定位离散 `≤8 mm`、静态到位 `≤0.25°/2 mm` | GO2 即使原地站立也存在 2~10 mm、0.5~2° 呼吸晃动，叠加机械臂移动引起的狗体反冲与无上限曝光模糊，现有视觉门控会持续失败超时 |
| **5. UI/键盘阻塞主循环 + 无流式伺服** | `cv2.imshow` 与 `termios` 嵌入动作 `cancelled()` 回调，非 TTY 直接抛错；轨迹全是“整段规划 → 阻塞回放 → 停死” | 无法作为 ROS2 节点 / GO2 协同服务被外部调用；无法运行高频闭环视觉伺服（IBVS/PBVS）实时抵消狗身晃动 |
| **6. 人工交接断点 + 感知/视野缺口** | `WAIT_CALL`、`BOARD`、`WAIT_DISPLAY` 靠人按 `C` 交接；搜索重试只抬 2 次 J2/J3，无 J1 水平扫视；无电梯门开闭检测 | 无法自主进出轿厢；D405 基线仅 18 mm（最佳 `0.07~0.50 m`），狗体离墙 0.6~0.8 m 时深度误差骤增至 ~5 cm，必须用主动感知/底盘逼近配合 |

---

## 四、 分阶段重构与 GO2 协同演进路线图

### 目标解耦架构（适配 GO2 + B601-DM + D405）

```mermaid
flowchart LR
    subgraph Coord["任务编排层 (BehaviorTree / 有限状态机 / 可选 LLM)"]
        BT["Mission Coordinator (无 UI, 可断点恢复)"]
    end

    subgraph TF["统一状态与坐标层 (TF2 / 状态估计)"]
        State["map -> odom -> go2_base (IMU rpy + 站稳标志) -> arm_base -> end_link -> tip / d405"]
    end

    subgraph Perception["常驻感知服务 (共享内存 / 最新帧)"]
        Cam["D405 驱动 (绑定 serial + 滤波 + 硬件时间戳)"]
        Det["统一推理后端 (Host PyTorch / Jetson TRT)"]
        Tasks["目标分割抓取 / 电梯面板+OCR / 电梯门状态"]
    end

    subgraph ArmSkill["机械臂 Skill 服务 (去 UI, CancellationToken)"]
        IK["Pinocchio + Coal 碰撞检查 (含 GO2 包络体)"]
        Ctrl["线程安全控制器 (力矩监测 + 双向 MIT/POS_VEL + 视觉伺服接口)"]
    end

    subgraph DogSkill["宇树 GO2 协同接口 (eth0 DDS / SportClient)"]
        GO2Ctrl["底盘微调 (dx,dy,dyaw) + 机身姿态 (height,pitch) + 站稳门控"]
    end

    BT -->|"Skill Goal / Preempt"| ArmSkill
    BT -->|"Nav / Align / Crouch"| DogSkill
    BT -->|"Query Target / Door"| Perception
    State --> Perception
    State --> ArmSkill
    State --> DogSkill
    ArmSkill -->|"IK 不可达 -> 建议底盘补偿量"| BT
```

### 建议执行节奏（由低风险到高协同，不推倒重来）

#### Phase 0：桌面上狗前必做加固（优先消除 P0 隐患 + 跑稳瓶子抓取）
1. **修 4 个最致命的底层安全缺陷**：
   * 给 `RebotArmEndPose` 共享状态加锁、分离 `_ctrl_thread` 与主线程各自的 Pinocchio `Data` 实例；
   * 修复 `JointGroup.get_positions(request_feedback=False)` 忽略参数与 `get_state()` 掉包静默填 `0.0` 的暴冲 Bug；
   * 为串口反馈补上宿主机单调时间戳 + 断连超时检测，并在 `config` 中支持 `/dev/serial/by-id/...` 绑定；
   * 在 `plan_*` 与 `safe_home` 前增加**简单高效的碰撞/包络禁区检查**（桌面高度平面、自碰撞关节禁区、后续追加 GO2 头部/机身包围盒）。
2. **根治标定与抓取逻辑**：
   * 实测真实的 `tip_offset_in_end_m`，用充足 Roll/Pitch/Yaw 激励与亚像素角点重做一次带残差验收的手眼标定，**消除 `hand_eye_compensation_m` 与 `target_offset_base_m` 两层基座系补丁**；
   * 为 `ordinary_grasp.py` 增加：**目标类别白名单过滤**（屏蔽电梯面板）、`jaw_width_m` 校验、有效深度范围与滤波，以及**针对立放瓶子的水平侧抓策略**；修复 `GraspDriver` 宽物体抓取 `_startup_dist` 卡死问题。

#### Phase 1：架构解耦——抽离无 UI 的可复用 Skill 层
1. 将当前 `journey_261113.py` / `app.py` / `grasp.py` 拆分为 3 个独立边界：
   * **Perception Service**：常驻运行，支持通过配置无缝切换 Host PyTorch 与 Jetson TensorRT，采用共享内存传递最新帧；
   * **Arm Skill Interface**：暴露 `grasp(target_class)`、`place(xyz)`、`scan_panel(mode)`、`press_button(label)`、`read_floor()`、`stow()`、`home()`，使用 `CancellationToken` 替代 `cv2.waitKey`/`termios`；支持夹爪 `MIT <-> POS_VEL` 双向切换；
   * **独立 Visualizer / CLI**：仅订阅状态与标注图，无界面时零报错，随时可被 ROS2 Action Server 或 Python 调度器调用。
2. 合并 3 份混乱 YAML 为单一 Schema（如 `robot_config.yaml` + `profiles/{host_torch, jetson_trt}.yaml`），移除所有运行时静默篡改和 `importlib` Monkey-Patching。

#### Phase 2：接入宇树 GO2 实现“松耦合全身协同”
1. **打通通信与统一 TF**：利用 Orin NX 上已经 `UP` 的 `eth0` 接通 GO2 DDS/SDK2，订阅 GO2 `HighState`（机身 IMU `roll/pitch/yaw`、线/角速度、足端力、站姿高度）。
2. **重力与站稳联动**：
   * 将重力方向由写死 `base_link Z` 升级为由 GO2 IMU 实时投影，修正面板法向与接近方向；
   * 用 GO2 速度/足端接触状态替代单纯机械臂 `T_base_end` 作为 `settle()` 与缓存失效依据；在狗行走前后强制清空局部三维缓存。
3. **可达性反推底盘协同（核心价值）**：
   * 当目标在地面抓不到时，由 Arm Skill 返回 `UNREACHABLE(suggested_go2_pose)`，自动指令 GO2 **降低机身高度 + 适度前倾（Body Height/Pitch）+ 前后微调站位**；
   * 当电梯按钮过高或过偏时，自动让 GO2 **微调站位/增高站姿**，而不是像现在这样直接报错退出任务。
4. **放宽抗微晃视觉策略**：限制 D405 最大曝光防运动模糊，启用空间/时间滤波，将桌面级硬阈值替换为视觉-惯性平滑跟踪。

#### Phase 3：高阶闭环能力（视觉伺服 + 柔顺力控 + 自主乘梯）
1. **实时流式控制与 Eye-in-Hand 视觉伺服**：改造 SDK 支持非阻塞在线目标更新（如 Ruckig OTG 或速度环控制），在近距抓取和按按钮阶段用腕部视觉实时补偿 GO2 站立微晃。
2. **多关节力矩接触检测**：利用达妙电机反馈电流/力矩实现“接触即停 + 恒力按压 + 碰撞立即回撤”，真正安全地按压实体电梯按钮并确认按压动作。
3. **自主进出电梯闭环**：补齐电梯门开闭感知（深度/激光雷达）、按钮点亮确认、J1 水平主动扫描，最终彻底取代 `WAIT_CALL`/`BOARD`/`WAIT_DISPLAY` 的人工按 `C` 交接。
