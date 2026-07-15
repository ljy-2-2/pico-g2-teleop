# Galaxis PICO G2 teleoperation

Status: arm-only implementation verified; continuous arm + omnipicker control blocked on a missing GDK contract (2026-07-14)

## What

- Problem / goal: 提供 Galaxis 自有的 PICO 4 Ultra 到 AgiBot G2 双臂与 `omnipicker` 遥操项目。
- User-visible behavior: 左右 Grip 分别以相对 6DoF 控制左右臂；Trigger 比例控制同侧夹爪。默认 dry-run；真机要求双确认参数，夹爪要求额外开关。
- Success criteria: Galaxis 包名、命令、脚本、文档和配置无旧项目品牌；PICO 输入、坐标映射、GDK 健康检查、超时、限速、夹爪逻辑和所有测试行为保持不变。
- Out of scope: 全身、底盘、头部、灵巧手、自动切换运动模式、自动错误恢复、仿真和自动真机测试。

## How

- Approach: 使用 `galaxis_pico_g2_teleop` 作为唯一 Python 包，`galaxis-pico-g2-teleop` 作为唯一安装命令，隔离供应商 PICO binding 为内部实现细节。手臂命令维持 50 Hz；夹爪仅在启动张开或 Trigger 值变化时下发，避免干扰手臂伺服链路。
- Components / files touched: 包、客户端、G2 控制器、配置、启动脚本、测试、项目元数据、README 与本文件。
- Risks / unknowns: PICO SDK binding 的实际 Python 模块名与 GDK API 名称由外部供应商固定，不能重命名；首次真机仍需低速、单侧、现场监护验证。
- Safety boundary: 默认不初始化 GDK 或发送命令。真机需要 `--robot --i-understand-real-robot-will-move`、交互终端、有效的新鲜 PICO 数据和 GDK 健康状态；夹爪还需 `--enable-grippers`。不自动控制实体机器人。
- Verification plan: 检查全部导入/CLI 元数据、运行单元测试与编译检查、核对 `--mapping-report`；不运行真机运动。

## GDK arm/gripper interlock

- Problem / goal: 用户在同时按住手臂 Grip 与夹爪 Trigger 时观察到剧烈颤抖，并要求程序启动时夹爪默认张开、随后由 Trigger 闭合。
- User-visible behavior: 启用夹爪的真机启动阶段，双夹爪各收到一次 `0.0 rad` 张开请求。Trigger 目标变化时，手臂位姿流先停至少 100 ms，再发送夹爪位置；夹爪请求后至少 250 ms 才重新捕获手臂参考位姿。因此同时按 Grip/Trigger 不会并发占用两种 GDK 控制接口。
- Success criteria: `EndEffectorPoseControl` 和 `move_ee_pos` 不在同一个控制窗口发送；启动张开只发送一次；静止 Trigger 不发夹爪命令；恢复手臂时采用新参考位姿，不产生跳变。
- Out of scope: 声称 GDK 支持真正的手臂/夹爪同周期并行伺服、绕开 GDK 服务互斥、自动真机测试或移除实体急停需求。
- Approach: GDK 日志确认两条接口对应不同发布主题：`/wbc/end_effector_pose_control` 与 `/MotionControlService/JointPosition/request`。新增 `GripperArmInterlock`，在夹爪请求前等待现有 60 ms 手臂命令过期，夹爪后再等待稳定期；期间不刷新任何手臂姿态。
- Components / files touched: `hardware/g2_teleop_controller.py`、`config/g2_teleop.json`、`tests/test_g2_teleop.py`、`README.md` 和本文件。
- Risks / unknowns: 扣 Trigger 时手臂会有安全性的短暂停顿；若 GDK 在严格串行后仍抖动，应停止真机并联系机器人供应商确认该控制模式是否允许 `MoveEEPos` 与末端位姿伺服在同一会话中切换。
- Safety boundary: 已要求立即停止颤抖的真机；本修复只运行 fake GDK、编译和 CLI help，未发送真机命令。
- Verification plan: 单测 interlock 的 100 ms 静默期和 250 ms 恢复期、启动开爪和 Trigger 变化；运行 unittest、compileall、diff check；真机先单侧、无负载、低速验证。

### Verification record

- 10 项单元测试通过，其中新增 interlock 在手臂活动时不提前发送夹爪、夹爪发送后保持恢复延迟的断言。
- `compileall`、`--help` 与 `git diff --check` 通过；未运行真机动作。

## Continuous arm + omnipicker architecture decision

- Problem / goal: 按住 Grip 操作手臂时扣同侧 Trigger，手臂必须不断流、夹爪必须连续跟随，且不能再出现控制接口抢占导致的颤抖。
- Root cause: 当前手臂走 `end_effector_pose_control`（GDK 内部逆解的笛卡尔位姿伺服），夹爪走 `move_ee_pos`（`/MotionControlService/JointPosition/request`）。两者是不同控制链路；先前的 interlock 通过暂停手臂避免并发，因此必然造成用户感受到的停顿，不能作为连续遥操方案。
- GDK evidence: 本机 GDK 的 Python `joint_servo_control()` 文档明确要求 100 Hz，并明确说明“如需同时控制末端执行器，需要使用该接口下发控制命令”。该接口需要每个手臂的目标关节角；本机安装包不包含 G2 URDF，也未暴露 Python 可调用的 G2 逆运动学接口。
- Candidate unified interface: 本机 binding 还暴露 `trajectory_tracking_control()`，它可在同一 `A2DTrajectoryAction` 中携带 `left_arm`、`right_arm`、`left_effector`、`right_effector`。但随 GDK 安装的文档没有定义 omnipicker 对应的 `control_type`、值域/单位、运行频率或真机示例，不能把猜测的控制字和参数发送给实体机器人。
- Required input before implementation: 与当前 GDK 版本完全一致的官方示例或供应商确认，二选一即可：
  1. `trajectory_tracking_control` 同时驱动 G2 手臂 `ABS_POSE` 与 omnipicker 的最小真机示例（包括 `left_effector/right_effector.control_type`、数值范围、参考坐标系、频率）；或
  2. G2 双臂 URDF/标定模型，加上官方 IK 接口或关节/末端坐标约定，使项目能在每个 10 ms 周期安全地得到 14 个手臂关节角，再通过单一 `joint_servo_control` 帧附带 `idx31_gripper_l_inner_joint1` / `idx71_gripper_r_inner_joint1`。
- Safety boundary: 在缺少上述契约时，不把 `trajectory_tracking_control` 或关节伺服接入真机 CLI，也不以自行推导的 IK 控制真实 G2。当前 interlock 只能作为“禁止并发”的临时防抖措施，不能承诺连续性。
