# 更新记录

---

## 2026-12-10 | 小幅度 Yaw 对角微步防内外八修复策略接入（变体 13 / 14）

### 新增
- 变体 13 `velocity_v2_s45_yawfix2/iteration_5352`（`RL_POLICY=13`，Stage 4.5 平地/崎岖全向 + 小幅度 Yaw 对角微步防内外八 + 真机链路对齐）；
  权重副本 `weights/velocity_v2_s45_yawfix2_it5352.pkl`（SHA256 `97cf2896…3eaeb5f`），导出误差 Actor `5.722e-6`、HIM 闭环 `5.424e-6`。
- 变体 14 `velocity_v2_s53j_yawfix2/iteration_7822`（`RL_POLICY=14`，Stage 5.3.2 上下台阶 + 小幅度 Yaw 对角微步防内外八）；
  权重副本 `weights/velocity_v2_s53j_yawfix2_it7822.pkl`（SHA256 `28796aed…16234bd8`），导出误差 Actor `3.606e-6`、HIM 闭环 `6.676e-6`。
- 解决小幅度偏航（`|wz| = 0.15 ~ 0.50 rad/s` 及慢速微转向）时四轮贴地扭身导致轮子内外八、稳定性差的问题：
  - `s45_yawfix2@5352`（`deploy_emulation`）：`yaw=±0.18 rad/s` 四轮死锁率 `100% → 0~1%`（`10.3 Hz` 对角微步、达成率 `81~85%`、前后横向错切 `6.2~7.3 mm`）；`yaw=+0.50` 外倾角 p95 由 `34.5°` 压至 `5.6°`、错切由 `261.5 mm` 降至 `9.8 mm`；平地与 Stage 4.5 崎岖地 17 指令均 **`17/17`**（崎岖 `RMSE=0.0789/0.0340/0.0660` 全面优于变体 9）。
  - `s53j_yawfix2@7822`（`deploy_emulation`）：消除变体 12 在 `0.18~0.50 rad/s` 的四轮贴地扭身死区（错切由 `55~216 mm` 降至 `11~23 mm`，切换为 `6.4~14.7 Hz` 对角迈步），同时保持 8 种子真机链路 `<=15 cm` **`133/160 (83.1%)`**、`15 cm` 专职下台 **`8/8 (100%)`**。

### 修改
- `include/strategy/policy_set.h` / `src/strategy/policy_set.cpp` / `include/strategy/policy_variant.h`：新增变体 13 / 14（完整保留变体 0..12 与默认变体 8）。
- `src/app/examples/ex_rl.cpp`：更新 `RL_POLICY=13` / `RL_POLICY=14` 现场推荐说明。

---

## 2026-12-07 | Stage 5.3.1 平顺上台真机链路上下台阶策略接入（变体 12）

### 新增
- 变体 12 `velocity_v2_s53i_v1/iteration_7621`（`RL_POLICY=12`，Stage 5.3.1 平顺上台真机链路上下台阶）；
  权重副本 `weights/velocity_v2_s53i_v1_it7621.pkl`（SHA256 `2e53106b…fa1681fb`），导出误差 Actor `3.815e-6`、HIM 闭环 `5.841e-6`。
- 解决变体 11（`s53_v1@7500`）全高度上台阶踉跄问题，并全面提升通过率：
  - `sim2sim --deploy_emulation`：`08/11/13 cm` 代表上台峰值倾角由 `22.5°/13.2°/15.6°` 降至 **`8.4°/8.4°/8.2°`**；
  - 8 种子真机链路（`deploy_emulation`）：`<=15 cm` **`140/160 (87.5%)`**（变体 11 为 `124/160`）、`0.05..0.11 m` `96/96 (100%)`、`15 cm` 爬台 `13/24`（`6/24`）、专职下台 `8/8`（`5..15 cm` `40/40`）；
  - 纯原生 MuJoCo（`plain`）：`<=15 cm` **`144/160 (90.0%)`**、摔倒 `1/160`；Stage 4.0 / 4.5 17 指令均 `16/17`。

### 修改
- `include/strategy/policy_set.h` / `src/strategy/policy_set.cpp` / `include/strategy/policy_variant.h`：接入 `POLICY_VELOCITY_V2_S53I_7621 = 12`（完整保留变体 0..11 与默认变体 8）。
- `src/app/examples/ex_rl.cpp`：更新 `RL_POLICY=12` 上下台阶推荐说明。

---

## 2026-12-06 | Stage 5.3 真机链路对齐上下台阶策略接入（变体 11）与横移门控对齐

### 新增
- 变体 11 `velocity_v2_s53_v1/iteration_7500`（`RL_POLICY=11`，Stage 5.3 真机链路对齐上下台阶）；
  权重副本 `weights/velocity_v2_s53_v1_it7500.pkl`（SHA256 `e52c7a8f…1eb8cdc`），导出误差 Actor `1.91e-6`、HIM 闭环 `2.86e-6`。
- 相比变体 10（`s52@7350`）：纯原生 MuJoCo 8 种子 `<=15 cm` 由 `123/160` 升至 `131/160`（摔倒由 `17/160` 降至 `3/160`，降 5.7 倍）；
  真机链路仿真（`±3 rad/s` 腿速反馈饱和 + 轮速低通 `0.2` + 钳位 `±13.5` + `clip 2.5`）下 `15 cm` 专职下台达 `8/8`（`5..15 cm` `40/40`）、`15 cm` 爬坡 `6/24`（`s52` 为 `2/24`）、Stage 4.5 崎岖地 `17/17` 存活。

### 修改
- `include/strategy/policy_set.h` / `src/strategy/policy_set.cpp` / `include/strategy/policy_variant.h`：接入 `POLICY_VELOCITY_V2_S53_7500 = 11`（保留变体 0..10 与默认变体 8 不变）。
- `src/motion/motion_controller.cpp`：站立锁轮门控补入 `fabsf(cmd_[1]) < rl::WHEEL_CMD_MOVE_THR`，与训练侧横移/零指令门控一致。
- `src/app/examples/ex_rl.cpp`：补充 `RL_POLICY=11` 说明（平地/崎岖地仍建议 `RL_POLICY=9`）。

### 已知限制
- 真机链路仿真下 `15 cm` 爬坡仍偶发第 4 只后轮在台缘停滞（`6/24` 完全上台），`13~15 cm` 台阶实车试验仍需吊绳/护栏。

---

## 2026-12-04 | velocity_v2 + HIM 策略接入（变体 9 / 10）与部署安全加固

### 新增
- 变体 9 `velocity_v2_s45_v1/iteration_5000`（全向速度基线）、变体 10 `velocity_v2_s52_v1/iteration_7350`（Stage 5 上下台阶）；
  权重副本 `weights/velocity_v2_*.pkl`（SHA256 与 RL_Train `checkpoints/baselines/` 一致）。
- `include/strategy/him_estimator.h`：HIM 6×53 → 318→128→64→3 在线前向，先压栈再估计、写回 obs[0:3]（与训练一致）。
- `tool/export_policy.py`：带 `estimator_params` 的 checkpoint 自动导出 HIM 权重 + 单次/8 步闭环参考，
  导出时与训练侧 `him_runtime` + flax actor 逐步比对（误差 < 1e-5）；旧 checkpoint 导出结果逐字节不变。
- `bin/policy_selftest`：逐变体 action clip、HIM 单次前向与闭环序列回归。

### 修改
- `PolicyWeights` 增加 `him` / `action_clip`（变体 0~8 = nullptr / 1.0，行为不变；9/10 = HIM / 2.5）。
- `MotionController::rlStep`：HIM 写 obs[0:3]；轮速目标钳位 ±13.5 rad/s（防实测越过 15 rad/s 自动急停）；
  动作非有限值急停；IMU 超过 200 ms 无新四元数急停；`lastFault()` 给出急停原因；新增 `blendTo()`。
- Example37：IMU 在**使能电机前**检查（打不开/1 s 无数据直接退出）；`RL_POLICY=<id>` 运行时选变体（默认仍为 8）；
  HIM 变体不加 `cmd_bias_vx`，进 RL 前 1.5 s 过渡到 DEFAULT_POSE（`RL_PRE_BLEND=0` 关闭）。
- `float_to_uint`：NaN 防护 + 输入/输出饱和钳位（消除负数/NaN 转 unsigned 的未定义行为与 31 位上界翻转）。
- `XboxController`：手柄断连时摇杆/按键状态清零（原先锁死断连前的推杆值）。
- `main.cpp`：RL 示例未加载 `dmcan_fastdispatch.so` 时醒目告警（请用 `./run.sh`）。

### 已知限制
- 变体 10 多种子鲁棒性不足：sim2sim 8 个 DR 种子下 15 cm 上下台 0~4/8 成功；只能吊绳/扶持试验。

## 2026-06-07 | 电机标定系统

### 新增

- `include/motor_calibration.h`
  - 定义 `MotorCalibrationParam` 结构体：包含 `pos_scale`、`vel_scale`、`pos_offset`
  - 定义 `MOTOR_CALIBRATION[4][3]` 静态矩阵：4个CAN端口 × 3个电机的标定参数表
  - 实现 `ApplyMotorCalibration()` 函数：自动应用标定转换

### 修改

- `src/motor_drive/ele_motor.cpp`
  - 添加 `#include "motor_calibration.h"`
  - 修改 `unpack_frame()` 函数：在解包完成后调用 `ApplyMotorCalibration()` 应用标定参数

### 功能说明

**问题背景：** 12个电机由于厂家原因，位置和速度方向不一致

**解决方案：** 矩阵式标定系统

- **矩阵布局**：`MOTOR_CALIBRATION[can_port][motor_id - 1]`
  - 4个CAN端口 (CAN0~3) × 3个电机 (ID 1~3) = 12个电机

- **标定参数**：
  - `pos_scale`: 位置缩放系数 (1.0f 正常，-1.0f 反向)
  - `vel_scale`: 速度缩放系数 (1.0f 正常，-1.0f 反向)
  - `pos_offset`: 位置偏移值 (默认 0.0f)

- **工作流程**：
  ```
  原始CAN数据 → unpack_frame() → 电机状态更新 
  → ApplyMotorCalibration() → 标定后的数据
  ```

### 使用方法

1. **编辑标定矩阵** — 修改 `include/motor_calibration.h` 中的 `MOTOR_CALIBRATION` 值

   示例：
   ```cpp
   // CAN0 电机2：位置反向，速度正常
   {-1.0f, 1.0f, 0.0f},
   
   // CAN1 电机1：位置和速度都反向，有0.5的位置偏移
   {-1.0f, -1.0f, 0.5f},
   ```

2. **重新编译** — `cd build && cmake .. && make`

3. **自动应用** — 所有12个电机的位置和速度反馈自动应用标定参数

### 技术特点

✅ 编译时内联，零运行时开销

✅ 矩阵布局清晰，对应每个电机一目了然

✅ 自动应用，无需修改控制代码

✅ 支持位置反向、速度反向、位置偏移

---

## 2026-06-04 | Threadmanagement

### 修改

- `include/motor_manager.h`
  - 补充缺失的 `m_can_devices` 成员声明（`std::vector<std::unique_ptr<CanDevice>>`）
  - 补充 `#include "can_device.h"`

- `src/motor_manager.cpp`
  - 修正 `SendThreadFunc()` 中 SPEED 模式参数错误：`motor.kp` → `motor.kvp`（速度环 Kp 字段）

---

## 2026-08-17 | 冗余代码清理

### 删除

- `src/base/` 整目录：`common`、`crc16`、`log`、`md5`、`jsoncpp`、`network`、`serial`、`BleConfigLib`、`DTUCloudConfigLib`（均为死代码，应用层从未引用）。
- `data_types.h`：`MotorCommand`、`MotorConfig`、`ErrorCode` 三个死类型；`MotorStatus` 的 `ack`/`fault` 字段（从不赋值，故障改由 `error_code` 表示）。
- `ele_motor`：`unpack_cmd()`、`has_error()`、`clear_error()`（死函数）。
- `BspCan`/`CanDevice`：`CanDeviceWrapper` 中间层、`IsDeviceRunning()`、`GetReceivedFrameCount()`、`GetSentFrameCount()`、`InitAllDevices()`、`StartAllDevices()`、`StopAllDevices()`、`m_is_opened`、`m_received_count`。
- `ThreadState::ERROR` 枚举值。

### 修改

- `robot_calibration.h`：零位偏移改为直接引用 `MOTOR_CALIBRATION[0][*].pos_offset`，`MOTOR_CALIBRATION` 改为 `constexpr`，消除双份常量。
- `unpack_frame()`：复用 `unionFloat`，不再手写匿名 union。
- `CanDevice::Stop()`：改为返回 `VCI_ResetCAN` 的实际结果。
- `MotorManager`：移除残留的 `m_can_devices` 成员，设备初始化仅走 `BspCan` 单例。


---

## 2026-08-30 | 分层重组 + USB2CAN + traj_v28 + 轮控 SPEED 迁移

### 2026-08-26 框架分层重组
- `src/` 拆为 `app|runtime|strategy|motion|motor|transport` 分层；`include/` 同步分层（`bsp/`、`thread/`、`RoboTasks/`、`motor_drive/` 目录移除）。

### 2026-08-27 达妙 USB2CAN + 策略迁移
- 接入达妙 USB2CAN（`lib/damiao_sdk`，默认后端；需新版 libstdc++ + libusb，CMake 自动探测 `CONDA_LIB_DIR`）。
- 策略迁移到 traj_v28/iteration_3000（`RL_Train/code`，v28 默认 PD250/damping4）。

### 2026-08-28 参数辨识 + 站立稳定
- Example47 整狗 chirp 参数辨识；motor_send 1ms→2ms（500Hz）；USB2CAN recv 取空队列。
- 站立稳定：JOINT_IMPEDANCE（hip 300/10/tau_ff-10 等）、CMD_BIAS_VX=-0.05、WHEEL_KD 2→1。

### 2026-08-29 RL 轮控 SPEED 迁移
- 轮子从「阻抗前馈扭矩」迁移到「固件 SPEED 速度环」（`SendSpeed(vel, kvp, ki)`，1kHz 闭环）。
- 轮控安全层：WHEEL_SOFT_KVP（软启动）、WHEEL_CMD_ALPHA（轮速低通）、WHEEL_CMD_MOVE_THR（移动门控锁轮）。

### 2026-08-30
- sim2real 双开对比工具（`run_dual_compare.sh` + `tool/compare_sim2real.py`）、趴下姿态（Example51）、重力前馈测量（Example53）。

---

## 2026-09-29 | 摩擦前馈 + 权重迭代 + 全面审查修复

### 2026-09-01 摩擦前馈 + 扭矩命令限幅
- `463d230`：新增腿关节摩擦前馈 `τ_ff = fc·tanh(τ_pd/2) + fv·dq`（`include/strategy/rl_controller.h` + `src/strategy/rl_controller.cpp`：`LEG_FF_ENABLE`/`LEG_FF_TANH_K`/`LEG_FF_FC`/`LEG_FF_FV`），方向用 PD 扭矩 `tanh` 决定，避免静止时符号抖动；`include/motor/ele_motor_def.h` 新增 `TORQUE_CMD_LIMIT` 命令扭矩 clamp（当时 Hip/Thigh 110、Calf 200、Wheel 52），`MOTOR_LIMITS` 协议量程同步。
- `72200b0`：新增 Example54 吊装摩擦辨识（重力标定 + 前馈恒速扫掠 + 离线回归 b/fc±σ），配套 `tool/friction_id_offline.py`、`tool/verify_friction_ff.py`。
- `a723bb3`：注释与文档整理，对齐代码现状（数值 / 路径 / 示例号 / 量程）。

### 2026-09-03 权重同步 iteration_2100
- `ada57ff`：`weights/iteration_2100.pkl` 入库，`tool/export_policy.py` 导出参数化（`--ckpt`）并默认指向该权重，`include/strategy/policy_weights.h` + `policy_test_ref.h` 重新导出。

### 2026-09-05 稳定版存档 + 摩擦前馈高频化
- `f10a2f5`：稳定版存档 —— 摩擦辨识完成、S2R 遥测记录（`s2r_recorder`）、标定与扭矩修正。
- `5c4b30a`：摩擦前馈高频化到 500Hz（`MotorManager::SetLegTauFFOverride` + `examples_common` 的 `EnableRlFrictionFF`/`DisableRlFrictionFF`），Ex56 A/B 腿跟踪误差 −46%。

### 2026-09-07 Ex37 激活 + gait_phase 对齐训练
- `0544f6c`：RL 遥操作行走稳定，`src/app/main.cpp` 激活 `Example37_RLTeleopControl`；`tool/plot_rlrun.py` 支持 sim 记录。
- `0ee431f`：gait_phase 尾 8 通道对齐训练 —— 由交错 `[sinFL,cosFL,…]` 改为**分组** `[sin×4, cos×4]`（`src/strategy/rl_controller.cpp`，`obs[56..59]` / `obs[60..63]`）。

### 2026-09-11 ~ 09-22 权重迭代链
- `3039927`（09-11）iteration_3500；`33b672e`（09-12）iteration_4350（med_posefree_s4_v3.3）；`b61216e`（09-15）回退到 stable iteration_2100（v28_v3_resume）；`0d0257c`（09-17）iteration_5350（宽摩擦 DR，地形适应）。
- `98ef8ea`（09-22，**当前 HEAD**）：权重切换 **iteration_9754**（降低抬腿幅度）—— `weights/iteration_9754.pkl` 入库 + `tool/export_policy.py` 默认指向 + `policy_weights.h`/`policy_test_ref.h` 重新导出。
- `weights/` 最终只保留 `iteration_9754.pkl`（当前）与 `iteration_2100.pkl`（历史）；3500/4350/5350 于本次审查清理。

### 2026-09-13 Ex57 + sim2sim wheel_gate + 真机参数
- `bfadc76`：新增 Example57 单腿零位对照（验证 CONV_A/B 与物理零位）。
- `88a64e1`：sim2sim 加 `--wheel_gate`，复现真机站立锁轮门控（阈值同 `rl::WHEEL_CMD_MOVE_THR=0.1`）。
- `6546688`：真机参数调整 —— 腿重力前馈清零、轮软限位 30Nm、Ex37 量程 0.7。（⚠️ 该提交信息与 `JOINT_IMPEDANCE` 的 thigh `tau_ff` 符号不一致，见 `memory/FACT.md` 的「待现场确认」项。）

### 2026-09-29 全面审查修复（本次）
**代码（死代码清理）**
- `include/strategy/rl_controller.h` + `src/strategy/rl_controller.cpp`：删除无调用者死代码簇 `wheel_torque()`、`WHEEL_FF[4][2]`、`WHEEL_FF_ENABLE`、`WHEEL_SOFT_LIMIT_ENABLE`、`WHEEL_VEL_SOFT_LIMIT`、`WHEEL_SOFT_LIMIT_TORQUE`、`WHEEL_TORQUE_LIMIT`、`LEG_TORQUE_LIMIT`（历史数值留档于 `memory/FACT.md`）。
- `include/motor/ele_motor.h`：删除死成员 `state_mutex`（实际加锁为 `MotorManager::m_motor_mutex`）。
- `include/app/examples/ex_diag.h` + `src/app/main.cpp`：删除 `Example55_SingleLegLimitMeasure` 的声明与被注释调用（该示例从未实现，取消注释即链接失败）。
- `src/app/main.cpp`：删除未使用的全局 `static RobotApp g_app;`（其析构会访问已销毁的 `MotorManager` 单例，属静态析构顺序 UB）及随之无用的 include。

**代码（bug 修复）**
- `src/motor/ele_motor.cpp` + `include/motor/motor_calibration.h`：修复参数回帧**二次标定** —— 单寄存器回帧只标定被更新的字段，补上原先完全没做的 `MOTOR_OR_torque` 标定，日志 raw 值改为标定前捕获；新增按字段 helper `ApplyMotorCalibrationPos/Vel/Torque`。
- `src/transport/can_device.cpp`：`DWORD` 用 `%d` 打印改 `%lu`；`include/common/log_control.h`：注释里的 `/*` 触发 `-Wcomment`；`types.h`：`#endif` 注释与宏名不符。
- `src/transport/usb2can_transport.cpp`：`recv` 用 `operator[]` 会给未打开通道凭空建条目 → 改 `find`。
- `src/app/examples/examples_common.cpp`：`poll_key` 改为带缓冲的状态解析（修读方向键时字节分次到达丢键）。
- `src/motion/motion_controller.cpp`：三个插值函数在 `mm_==nullptr` 或 `total<=0` 时会崩 / 产生 NaN（加保护）。
- 未使用符号：`ex_rl.cpp` typedef、`ex_diag.cpp` `POS_LIMIT`、`ex_basic.cpp` `dt`。

**代码（注释修正，值不变）**
- `include/motion/robot_calibration.h`：θ1 上限 15°、删除"仍压在 0 边界"等与代码不符的注释、修正引用已删除 Example55 的措辞。
- ⚠️ 仍**保持原值不变、仅标注**的两处安全冲突（待现场确认）：`JOINT_IMPEDANCE[..][THIGH].tau_ff` 代码 `+5.0f`（注释 / `6546688` 写 −5）；`UPPER_LIMIT_THETA1_DEG` 代码 `15.0f`（旧注释写 +30°）。

**sim2sim 同步**
- `dogurdf_sim2sim_deploy/run_sim2sim.sh`：默认 checkpoint 由 `checkpoints/dogurdf_velocity/iteration_3000.pkl` 改为 `../weights/iteration_9754.pkl`（**与真机同一份**），支持 `SIM2SIM_CKPT=<path>` 覆盖；`checkpoints/` 内 450/3000 标注为历史存档，不再与真机同步。

**文档**
- `memory/FACT.md`、`UPDATE.md`、`memory/JOURNAL.jsonl` 与 `docs/*`、根目录指南全面同步到当前代码：权重 9754、示例 17~57 共 40 个（55 从未实现）/ 激活 Ex37、量程 120/120/200/52、轮控保护 `WHEEL_ESTOP_*`、`SIM_DT=0.005 / DECIMATION=4`、gait_phase 分组布局等。

---

## 2026-10-06 | 标定稳定分支 + 节拍修正 + 5350 演示策略

### 新建 `stable` 分支
- 从 `develop` 拉出 **`stable`**，作为**对外演示 / 现场稳定运行**的基线；日常实验仍在 `develop`。
- 根目录新增 **`STABLE.md`**：记录当前稳定策略 = **h52_s45_v4 / iteration_5350**、为什么选它、以及本分支包含的稳定化改动。

### Ex37 切换到 iteration_5350
- 恢复被删权重：`weights/iteration_5350.pkl` 于 2026-09-29 仓库清理时删除，
  由 git 历史 `0d0257c` 恢复，`git hash-object` 校验与原 blob `d19b3d60…` **逐字节一致**。
- 用 `tool/export_policy.py --ckpt weights/iteration_5350.pkl --out-weights include/strategy/policy_weights_5350.h --out-ref include/strategy/policy_test_ref_5350.h` 导出（形状 64-512-256-128-16，与另两套一致）。
- 新增第 3 个运行时变体 `rl::POLICY_H52S45_V4_5350 = 2`；`POLICY_VARIANT` 默认改为 **2**；
  **Example37 改为强制 5350**；Example30 扩展为**同时校验三套权重**（9754/10000/5350 全通过）。

### 控制节拍修正（500 Hz 达标）
- `src/runtime/thread_manager.cpp`：LOOP 线程由「`func(); sleep_for(interval-elapsed)`」
  改为**绝对 deadline 网格**（`next += period; sleep_until(next)`）。
  旧实现每轮多睡 ~50µs（Linux 默认 timer_slack），2ms 周期下累积成 ~486 Hz（−2.8%）；
  修正后实测 **500.000 Hz**。影响 `motor_receive` / `motor_send`（全示例生效）。
- `include/app/examples_common.h`：新增 `LoopPacer`（同款绝对节拍），
  **Example37 / Example61** 策略环改用它 → 实测 **50.000 Hz**（原 20.57 ms/步 ≈ 48.6 Hz）。
- 真机验证：`dataset_20261004_155443.csv` 实测行率 **499.92 Hz**（修复前 485.95 Hz），
  策略间隔中位 **20.002 ms**（修复前 20.574 ms）。

### Example61 按键
- `B` 键由「硬急停」改为**与 Example37 一致的优雅趴下**（`do_lie_down`），并把判断提升到每拍执行，
  使**标准对比序列进行中也能按 B/START 安全退出**；`Ctrl+C` 仍为硬急停。

---

## 2026-10-04 ~ 10-08 | PACE 复现 Phase 0 + 模型参数修正 + 反馈链路定位（补记）

> 这一段当时只写了提交信息、没进本文件，2026-10-12 整理时补记（详见 `memory/FACT.md` 对应章节）。

### PACE 复现（新增专题，`docs/PACE_*.md` + `paper_2509.06342/`）
- 方法依据 arXiv 2509.06342（IJRR 2026）：辨识 `p = [I_a, d, τ_f, q̃_b, T_d]ᵀ ∈ R^{4n+1}`（12 腿 = **49 参**），
  损失 = 时均关节位置平方误差，激励 = 固定基座 + 悬空 + **位置 chirp 20 s**，优化 = CMA-ES / 4096 并行回放。
- **Phase 0 完成**：Isaac Lab 2.3.2 vs mjlab 1.2.0 双仿真器对照；配置层 49 维上下界逐字一致、
  资产同源（URDF 字节相同）；两侧各自拟合自产数据、**五个真值全部还原**（误差 ≤0.33%）——
  但属自洽拟合，只证明实现正确、不能区分仿真器。
- **资产归因（解掉 P0 阻塞）**：上游 URDF 57.0279 kg / 96 links，MuJoCo 编译后仅 30.4490 kg（基座掉 26.58 kg），
  Isaac USD 实测 51.6357 kg / 17 bodies；**运动链质量逐项吻合**（THIGH 5.1322 相同、SHANK+FOOT 焊合等价、HIP 在场），
  差异全在被焊死的基座上 ⇒ 对固定基座辨识等价；浮动基座 RL 训练前**必须修**。
- **真机侧**：新增 `Example62_PaceChirpCollect`（12 腿同时位置 chirp，0.1→10 Hz / 20 s / 400 Hz）
  + `tool/pace_export_dataset.py` + `docs/PACE_REAL_ROBOT_PROCEDURE.md`（前置条件 / 固件补偿寄存器 / 验收判据）。
  中途修了一个真 bug：下发必须 `urdf_to_status`、记录必须 `status_to_urdf`（否则 thigh 差 ~78°）。
  轮子改为**不使能 + 胶带物理固定**（PACE 无轮式平台，轮关节无重力负载）。

### 模型与动力学参数（`dogurdf.xml`）
- `armature` 由无依据的统一 `0.01` 改为**逐关节物理基线** = 规格书转子惯量 × 减速比²：
  hip/thigh **0.0289**、calf **0.1575**、wheel **0.00396**（关节侧折算值；固件 `0x45` 是电机侧，差 N²）。
- 远端质量与 hip/thigh/calf 惯量重算后，**髋连杆改动被回退**（结论：HFE 电机装在 HAA 轴上、原 CAD 值正确）。
- 现状：总质量 **57.94 kg**（真机 57.46，+0.8%）；sim2sim 与训练模型的连杆质量已对齐。

### 反馈链路 100 ms 攒批（新发现，见 `memory/FACT.md` §反馈链路）
- 用 `log/pace/` 的 10 次采集查明：`GetStatus()` 的位置更新间隔中位数 **96.8 ms**，
  8000 拍里只有 **387 拍**有变化 ⇒ 控制环实际只看到 **~10 Hz** 的位置反馈。
- 根因定位到厂商 SDK：`libdm_device.so` 的 `usb_handle_thread_func()` 把 libusb 事件收割超时写死 **100 ms**
  （`.rodata@0x151d8`，全库仅此一处），且不提供任何可调项。

---

## 2026-10-12 | 反馈链路诊断落地 + Example62 采集修复 + 合并 stable

### 新增：反馈链路诊断工具链
- `tool/libusb_fastpoll.c`（新）：LD_PRELOAD 垫片，把上述 100 ms 事件收割超时压到 `DMCAN_POLL_US`（默认 1 ms，0 = 关闭）。
  CMake 目标 `usb_fastpoll` → `bin/libusb_fastpoll.so`；`run.sh` 自动接线；不加载即原行为。
  硬件无关实测：不加载 100.157 ms / 加载 1.193 ms / `DMCAN_POLL_US=5000` → 5.089 ms / `=0` → 100.156 ms。
- `src/app/main.cpp`：启动时**自检垫片是否真的加载**（漏写 `LD_PRELOAD`、被 `setcap` 的 `AT_SECURE` 忽略、
  被 `DMCAN_POLL_US=0` 关闭——这三种情况从外部完全看不出来）。
- `src/transport/usb2can_transport.cpp`：新增 `DMCAN_RXDIAG=1` 探针，打印 `onRecv` 到达间隔直方图，
  用于判定攒批发生在厂商栈内部还是我们自己的消费路径。
- `src/runtime/thread_manager.cpp`：`pthread_setschedparam` 失败**不再静默降级**，打印一次告警并说明开启方式。
  （实测本机 `ulimit -r` = 0 ⇒ **SCHED_FIFO 从未生效**，500 Hz 收发线程一直跑在 CFS 上；
  ⚠️ 开启请用 `limits.conf` 的 `rtprio`，**不要用 `setcap`** —— 那会让 `LD_PRELOAD` 失效、垫片白做。）
- ⚠️ **真机实测结论**：垫片加载后突发间隔**仍是 99~100 ms**（`meas` 20.1 Hz，垫片前 17.8 Hz）
  ⇒ 攒批在 libusb 之下，垫片不够；下一步按 `DMCAN_RXDIAG` 直方图决定是否换 socketcan 传输层。

### Example62 采集修复
- **PD 增益** `50/1` → `rl::LEG_KP/rl::LEG_KD`（= **250/4**，与真机部署同源）：PACE 硬规则是"辨识与部署同一套增益"。
- **起立方式**：原为"目标直接等于 `DEFAULT_POSE`"（一个 tick 到位，kp=250 下变成猛拽）⇒ 改为
  读当前位 → **线性插值 10 s**（对齐 `Example47`）→ **静置 5 s** → 取实测角作 chirp 偏置；新增该阶段越限保护。
- **节拍**：删除 `usleep(1e6/HZ)`（= 睡 2.5 ms + 循环体 0.22 ms），改绝对 deadline 等距调度。
  真机实测 **+8.6~8.9% → −0.003%**（20.00 s 整 8000 拍），`pace_export_dataset.py` 的时间基判据由"全部拒收"变为通过。
- 新增 `tool/pace_qc.py`：一条命令出体检表（拍数/周期偏差/最大单拍/`meas` 刷新率/各关节最长保持/
  无反馈通道/末行截断），`--compare A B` 对比两次运行，退出码 0 = 全过。

### 合并 stable
- `ca9486e` 把 `stable`（运行时三变体 + 5350 演示策略 + 节拍修正）合并进 `develop`。
  冲突仅 `main.cpp`（示例激活 + 顶部注释），其余（`CMakeLists.txt`/`thread_manager.cpp`/`SIM2REAL_DATA_FEEDBACK.md`）自动合并且**双方改动均保留**。
- 合并后验证：编译零告警；二进制内**三套权重俱在**；`Example30` 离线回归
  **9754 = 1.67e-6 / 10000 = 4.29e-6 / 5350 = 2.38e-6 全通过**；`weights/iteration_5350.pkl` 与 git 历史 `0d0257c` **逐字节一致**。
- 激活示例切到 **Example37**（`37ad2d2`），运行时会自报 `[策略] h52_s45_v4/iteration_5350（可前进）`。
- ⚠️ 遗留：`run_sim2sim.sh` 默认 checkpoint 仍是 `iteration_9754`，与真机（5350）不一致 ⇒
  对比须 `SIM2SIM_CKPT=../weights/iteration_5350.pkl`。

---

## 2026-10-12（续）| 新增姿态可视化工具 + 发现名义站姿不一致

### 新增 `tool/pose_view.py`（Python + MuJoCo，调试用）
- 用真实 MJCF 做**正运动学**（只 `mj_forward`、**不跑物理**），把 12 个腿关节画成**连杆骨架**：
  关掉 mesh（group 1）、显示碰撞体（group 3）。
  ⚠️ 踩到一处：MJCF 里**所有碰撞体的 `rgba` alpha 都是 0**（仿真里本来不可见），
  只切 geomgroup 会得到一副**隐形的骨架** ⇒ 工具里强制把 group3 置为不透明。
- 数据源三种，自动识别：`log/dataset_*.csv`（status/CAN 序 + IMU quat）、
  `log/recv_*.csv`（同，无 IMU）、`log/pace/chirp_*.csv`（已是 URDF/PACE 序）。
  **换算常数从 `sim2real_conv.cpp` / `dogurdf.py` 解析，不手抄**（项目规范）。
- 机身位姿用 IMU quat；⚠️ IMU **无磁力计 ⇒ 偏航基准任意**（2026-10-06 数据集首帧就是 51° 偏航），
  默认 `--imu-mode yaw0`：以首帧为基准去掉初始偏航（保留真实转向），另有 `full/tilt/none`。
- 窗口内按键：空格暂停、`N` 单步、`R` 回起点、`1..4` 切预设、`0` 隐藏机身、`Q` 退出。
- 另带 `--selftest`（不开窗口验证坐标链路，含 FK 检查）与 `--shot x.png`（离屏出图给文档用）。
- ⚠️ `log/recv_*.csv` 的 `elapsed_ms` 是**按突发打戳**的（100 ms 攒批，见 `memory/FACT.md` §反馈链路），
  37.88 s 只组出约 820 帧 ⇒ recv 回放"一跳一跳"是**数据本身如此**，不是工具的问题。

### 🔴 发现：部署侧 `DEFAULT_POSE` 与训练/sim2sim 的名义站姿不一致
- `src/strategy/sim2real_conv.cpp` 的 `DEFAULT_POSE` calf = **−0.35**；
  `dogurdf_sim2sim_deploy/src/dogurdf.py` 的 `NOMINAL_CALF` = **−0.53**（`NOMINAL_TORSO_HEIGHT` = 0.40）。
  差 **0.18 rad = 10.31°**，而 `sim2real_conv.h` 的注释写着"与 dogurdf.py 的 NOMINAL_* 一致"——**这句是错的**。
- 用新工具做 FK 实测（机身 z = 0.40 m，四腿相同）：
  calf **−0.53** → 轮心 z **113.7 mm**（= 轮半径，**刚触地**）、轮心比髋后 24.5 mm；
  calf **−0.35** → 轮心 z **63.6 mm**（**陷地 50 mm**）、轮心比髋后 59.5 mm。
- 影响：若训练侧确实用 −0.53，则 `joint_pos_rel = q − DEFAULT_POSE` 的 4 个小腿通道带
  **−0.18 rad 的恒定偏置**，`leg_pos_target` 的基点也差同样多。
- **本次只标注、不改数值**（改它会直接改变真机站姿与策略观测）。待查 repo 外的 `RL_Train/code`
  真实训练配置 + 现场确认后再定。
- 可视化复核：`tool/pose_view.py --preset default|nominal`（侧视对比图见 `tmp_s2r/figs/`）。

### 姿态可视化接上实时（UDP 姿态流）
- 新增 `include/common/pose_stream.h`（header-only）：把 **16 个 URDF 关节角 + IMU 姿态**
  用 **非阻塞 UDP** 发给 `tool/pose_view.py`（164 字节/帧，格式对 Python 端有 static_assert 兜底）。
  · **必须由本进程发**：达妙适配器同一时刻只能被一个进程占用（libusb claim 接口），
    可视化进程没法自己读 CAN。
  · **默认关闭**：`POSE_STREAM=1` 才建 socket；不开时 `send()` 只有一次 bool 判断。
  · viewer 没开也不影响机器人（UDP 无连接、丢帧无妨、永不阻塞控制环）。
  · 环境变量：`POSE_STREAM` / `POSE_HOST`(127.0.0.1) / `POSE_PORT`(45555) / `POSE_HZ`(100)。
- 接入点：`MotionController::rlStep()`（Ex25/36/37/51/61 等所有走 MotionController 的 RL 示例自动可用），
  在 50 Hz 环末尾发一帧"实际姿态 + 指令目标"。发的是 **URDF 坐标 + POLICY 序**（MuJoCo 期望的那层）。
- `tool/pose_view.py` 新增 `--udp [port]`：后台线程收流、只保留最新帧，
  界面显示 `seq / 包率 / 丢包数`；无包时回退显示预设。`--shot` 也可配合 `--udp` 实时抓帧存档。
- `run.sh` 注释里加了开启方式（`POSE_STREAM=1 ./run.sh`）。
- **端到端验证（无需机器人）**：合成发送端（直接 include pose_stream.h）+ 接收端
  → 40/40 包、0 丢、q/q_target/quat/gyro 逐位相符；`--udp --shot` 出图正常（机身按 quat 横滚）。

### 新增 `Example63_PassivePoseMonitor`：**不使能电机**的被动姿态监视

动机：**电机在未使能状态下也能响应参数读取**，所以可以做一个"绝不产生力矩"的姿态监视器，
用来安全地看姿态（尤其是零位核对这类准静态场景）。

- 做法：`ReadParam(…, MOTOR_OR_angle=0x0F)` 走"读写参数"帧（**不发任何控制/力矩帧**），
  回复由 `unpack_frame` 的参数分支解析并同样过 `ApplyMotorCalibrationPos`
  ⇒ `GetStatus()` 得到标定后的 status 角，再 `rl::status_to_urdf` 转 URDF 喂 MuJoCo。
- **只启 `motor_receive` 线程**（`ReadParam` 直接发帧，不需要 `motor_send`）。
- 轮询：500 Hz 每拍发 1 个请求、16 拍扫完全部电机 ⇒ **整帧 ≈ 31 Hz**；
  再叠加 IMU（`Z_DOWN_X`）组姿态，经 UDP 姿态流发给 `tool/pose_view.py --udp`。
- ⚠️ **安全前提**：不使能 = 无保持力矩 = **狗会软掉**，必须架起/吊起（或本就趴着）。
  本示例不会使能任何电机、不会产生运动指令。
- ⚠️ 实测踩到的坑（已加防护）：**驱动器未上电时参数请求发得出去、没人回**，
  `position` 恒为 0 ⇒ `status_to_urdf(0) == CONV_B`（hip +1.70°/thigh −55.14°/calf −73.52°），
  看起来像个"合法姿态"，viewer 分不出来。现用 `Usb2CanTransport::RxCount()` 判活：
  **本秒零回帧 ⇒ 告警并停发姿态流**。
- 真机实测（2026-10-13，适配器已插但驱动器未上电）：适配器 2 台/4 路打开成功、整帧 30 次/s、
  IMU 有；因零回帧而正确进入"停发 + 告警"分支。**待驱动器上电后再验读数是否正确**。

### 真机上电后实测 Ex63（2026-10-13）—— 流程走通，并修了两处 bug

✅ **"不使能也能读关节角"得到证实**：适配器 2 台/4 路打开、整帧 30 次/s、UDP 29.2 包/s 丢 0、
IMU 正常（roll +2.0°/pitch +6.3°），16 个关节读数稳定且**四条腿各不相同**。
全程未使能、未发任何力矩/控制帧。

修掉的两处（都是我前面引入的）：
1. **Ex63 存活判断粒度错**：原按每个扫描周期（32 ms）判断"本周期有没有回帧"，但回帧是
   **~100 ms 突发投递**的 ⇒ 32 ms 窗口里大多本来就没帧 → 误报"驱动器没上电"并把姿态流一起
   停掉（整帧从 30 掉到 10~11）。改为"**曾经**收到过回帧就持续发"，判活/告警放到每秒块里，
   并区分"从未收到"与"本秒无回帧（突发投递的正常间隙）"。
2. **`pose_view --udp` 下 `yaw0` 等于没生效**：偏航基准 q0 原来只从 CSV 源取，实时模式拿不到
   ⇒ 狗朝任意偏航站着（实测 46°）。改为用**收到的第一帧**懒初始化（viewer 与 `--shot` 两条路径）。

🔴 **查出真硬件问题**：`log/recv_*.csv` 按 (can_port, motor_id) 统计回帧 ⇒
**CAN3-M4（RR 轮）= 0 帧**，其余 15 个电机各 ~375 帧 ⇒ 该电机不回帧，viewer 里的 0.00
是"没读到"而非真位置。待查接线/上电/节点 ID。

### 新增 `tool/pose_view.sh`（包装脚本）
- 自动挑选装了 mujoco 的 python（显式 `$PY` 优先 → 本项目约定路径 → PATH），再 exec
  `pose_view.py`，省得每次手打长路径；所有参数原样透传。
- 顺带在文档里明确 **不要用 sudo**：本工具不需要特权，而 sudo 会丢 XAUTHORITY ⇒ 窗口打不开；
  且 `$PY` 为空时 `sudo $PY tool/pose_view.py` 会退化成 `sudo tool/pose_view.py` ⇒
  "command not found"（用户实际踩到）。

### 🔴 修复 FR hip 方向反了（现场确认）+ 顺带纠一个提交混入

现场用 Ex63 被动监视 + viewer 逐腿核对，用户确认：**右前(FR) hip 的观测方向是反的**
（把 FR 腿远端往机器人左侧推，URDF 读数反而变小；其余腿正常）。

**这不是显示问题**：`CONV_A/CONV_B` 同时被观测（`status_to_urdf`）与动作（`urdf_to_status`）
路径使用且精确互逆 ⇒ 策略下发的 FR hip **动作在物理上同样是反的**，而反馈自洽所以站着
（hip 名义值≈0）看不出来。

**怎么定位到的**：
- 链路 `URDF = CONV_A·(pos_scale·raw + pos_offset) + CONV_B`；hip 的 `CONV_A=+1`（四条腿同）、
  而电机层 `pos_scale` 是**对角同号**：FL −1 / FR +1 / RL +1 / RR −1。
- 该对角模式自 `57cd63b`(2026-06-13 "补充物理0位") 引入后**从未复核**（中间只有 `f10a2f5`
  把 vel_scale 同步成 pos_scale）。
- 模型侧真值（实测）：MJCF 四条 hip 的世界轴**全是 (+1,0,0)**，FK 验证「hip 正 ⇒ 该腿远端向
  机器人左侧(+y)移动」**四条腿一致**；模型本身左右严格镜像；`dogurdf.py` 四条腿共用
  `NOMINAL_HIP`。⇒ hip 的 URDF 语义必须统一，对角模式里必有错。

**改法**（`src/strategy/sim2real_conv.cpp`）：把该关节的**整个映射取反**——
`CONV_A[3]: +1→−1` 且 `CONV_B[3]: +0.0297→−0.0297`，于是 `urdf_new ≡ −urdf_old`
⇒ **零位一点不动、方向翻转**，且 `urdf_to_status` 仍精确互逆（观测与动作同步翻转）。
- ⚠ 只翻 `CONV_A` 会让零位偏 `2×CONV_B = 0.0594 rad (3.4°)`。
- ⚠ 不动电机层 `pos_scale`（那是"物理编码器正方向"的实测声明，且只改它同样挪零位）。

**验证（无需机器人）**：用**实际编译出的常量**跑 `status_to_urdf/urdf_to_status` ⇒ 仅 FR hip
从 `+0.3297` 变 `−0.3297`，其余 15 个关节逐位不变；raw 域零点四条腿全部不动；互逆误差 1.2e-7
（float 精度极限）。

**同步**：`sim2real_conv.h` 注释、`docs/SIM2REAL_DEPLOY.md`、`memory/FACT.md`；
`tool/plot_rlrun.py` 原来**硬编码** `CONV_B_HIP=0.0297, A=+1`（第二真值来源，改完必错）
⇒ 改为从 `sim2real_conv.cpp` **解析** CONV_A/CONV_B 并逐腿换算；
`motor_calibration.h` 里那条"FR hip 偏 +0.18 ⇒ 把 offset 提到 0.78"的旧评估**加了警示**：
它发生在符号被确认反了之前，很可能是符号错误的表象，**重新现场核实前不要再动 offset**。

**待办**：RL(左后) hip 未确认（电机层与 FR 同号，首要嫌疑），thigh/calf 也建议一并复核；
判据：腿远端向**左**推 ⇒ hip 读数**变大**，向**后**推 ⇒ thigh/calf 读数**变大**。

**顺带纠正**：上一提交 `56a6ade` 的 `git add -A` 把当时工作区里 `main.cpp` 的
"Ex63 激活"状态一并提交了（而 `FACT.md` 记的当前激活是 Ex37）⇒ 本次把 `main.cpp`
恢复为 **Ex37 激活**（Ex63 回到注释态），与文档一致。

### 🔴 查清 IMU 打开失败：物理层故障（不是软件）+ 新增 `tool/check_imu.py`

现象：真机上 IMU 打不开（程序打印 `[WARN] IMU 打开失败` / Ex63 提示"机身姿态按水平处理"）。

**证据链（时间线）**：
| 时间 | 事件 |
|---|---|
| 10-13 19:06:55 | `ch341 1-4:1.0: ch341-uart converter detected` → `usb 1-4: attached to ttyUSB0` |
| 10-13 19:18:10 | **`ttyUSB0: ch341-uart converter now disconnected`** / `device disconnected` |
| 10-16 20:14:49（本次开机） | 整个开机周期**无任何 ttyUSB/ch341 记录**（IMU 再没枚举成功） |
| 10-16 22:07:23–25 | 同一端口 **1-4**：`device descriptor read/64, error -71`(EPROTO) ×4 → `not accepting address` → 内核放弃 |

⇒ IMU = **CH340 USB 转串口，挂 USB 端口 1-4 → `/dev/ttyUSB0`**；**描述符阶段就失败 ⇒ udev/用户态根本没参与**。
结论：线材/接头/供电/USB 口/CH340 模块的**物理层问题**。

**排除项（都查过了）**：
- **brltty**：`brltty`/`brltty-udev` 均 `masked`+`inactive`；`/usr/lib/udev/rules.d/85-brltty.rules:293`
  确实匹配 CH340（`1a86/7523`）但 `brltty_usb_run` 标签唯一动作是
  `ENV{SYSTEMD_WANTS}+="brltty-udev.service"` ⇒ 服务已 mask = 空操作 ⇒ **排除**。
- **权限**：`bruce` 在 `dialout` 组 ✓（另：FACT.md 早前记的"CH340 udev MODE=0666 规则"其实不存在，
  但不影响）；**ModemManager**：snapd 规则对 `1a86:7523` 设了 `ID_MM_DEVICE_MANUAL_SCAN_ONLY=1` ✓。
- **软件/配置**：串口路径与波特率（`/dev/ttyUSB0` @115200）与 10-13 成功那次完全一致，代码没动。
- **CAN 适配器**：是 `ttyACM*`（cdc_acm），与 IMU 无关；内核 `cdc_acm: probe of 1-x:1.3 failed with
  error -16` 是 SDK libusb 抢占接口的 EBUSY，**每次跑程序都会打，属正常**。

**新增 `tool/check_imu.py`**（纯标准库，不依赖机器人）——为什么需要它：
- `ImuDevice::Initialize()` **只判 `open()` 成功，不验证有没有有效帧** ⇒ "IMU 有"不代表数据在流；
- IMU 缺失时 RL 示例**只打印 WARN 就继续跑**，姿态退化成单位四元数（假设机身水平）⇒ 策略平衡信号是假的。

功能：解析维特 WT 帧（`0x55` + type + 8 数据 + SUM，定长 11），统计各类帧率/校验失败/帧头外字节，
打印 quat（含 `Z_DOWN_X` 安装补偿，可 `--raw` 关闭）与 roll/pitch/yaw、gyro；设备不存在时给出
`lsusb`/`journalctl -k -f` 排查步骤；退出码可脚本化（0 正常 / 1 打不开 / 2 无有效帧 / 3 自检失败）。
带 `--selftest`：用**伪终端**灌合成帧验证解析器（自检当场抓出我两个 bug：① pty slave 默认 canonical
模式会按换行缓冲、吃掉无换行的帧；② 维特帧是**定长 11 字节**，陀螺帧 8 个数据字节（6 角速度 + 2 温度），
只填 6 个会让帧变 9 字节、后续全部错位）。

### 2026-10-17 反馈链路（T-A）机制细化 + 两个新工具

**T-A 仍成立**（CAN 回帧每 ~77~100 ms 才交付一次 ⇒ 策略的关节观测量化到 ~10 Hz），
但排除了两处原有嫌疑，并把定位收窄到 **SDK 的入站派发层**。

新工具：
- `tool/libusb_xferprobe.c` → `bin/libusb_xferprobe.so`：LD_PRELOAD 探针，打印 SDK 的
  `libusb_submit_transfer` 请求（端点/类型/长度/超时）、实测完成间隔与 `actual_length` 直方图；
  支持 `DMCAN_XFER_BYTES=<n>` 夹小 bulk IN 请求长度做 A/B。
- `Example64_FeedbackRateDiag`：**不使能电机**，全速发参数读取帧制造 RL 级入站流量，
  统计 `MotorPosUpdateCount()`（新增计数器：`current_position` 被写入的次数）⇒ 应用可见更新率。
  env：`FB_REQ_HZ`（总请求率，默认 8000 ≈ RL 的 16×500 Hz）/ `FB_SECS`。

实测结论：
1. **攒批与帧类型无关**：RL 控制帧回帧（500 帧/s）与参数读回帧（504 帧/s）**都是**
   "每时刻最多 51 帧、每秒仅 13~15 个投递时刻" ⇒ 属 SDK 入站派发层。
2. **不是 USB 传输长度**：SDK 异步 bulk IN 请求 **4096 B / timeout=0**（ep 0x81/0x83），
   但每次完成实际只带回 **~23 B（≈1 帧）**、完成间隔 **32~127 µs**；
   `DMCAN_XFER_BYTES=512` 夹小后 A/B **无差别**。
3. **也不是 100 ms 事件超时**（与既有垫片真机无效一致）；故 `libusb_fastpoll.so` 保持现状即可。
4. ⚠️ **测量陷阱（本轮踩到并纠正）**：`log/rl_*.csv` 是 `%.4f`，静止关节读数**逐位重复**
   （相邻帧 |Δ| 中位 = 0）⇒ "值不变"≠"没更新"。**判新鲜度必须用突发结构**（同一毫秒的帧数 /
   每秒投递时刻数）。用"写入次数/秒"也会误判——100 ms 一批的 50 帧照样给出 500 次/s。
   PACE 原始数据交叉验证：chirp 时 `des_*` 每拍都变（Δ 中位 2.47e-3 rad），`meas_*` 却
   **连续 40 拍（100 ms）完全相同** ⇒ 关节在动而反馈冻结，陈旧是真的。
5. 🔴 **CAN3-M1（RR hip）在 8000 请求/s 下 0 次更新**（其余 15 个电机各 ~498 Hz）⇒ 该电机
   **根本不回帧**，是独立于攒批的硬件问题（10-13 那次是 CAN3-M4，同一腿"换着电机"不回）。

### Ex63 增强：逐电机静默检测（自己点名哪个电机没回帧）

现场 symptom：`RR hip` 打印 **`+1.70°`**，而它正好等于 `CONV_B[hip] = +0.0297 rad`
—— 即 `status = 0`，**该电机根本没回帧**。但 `+1.70°` 看起来完全像个合法姿态，
肉眼无法区分"真在 1.7°"和"没数据"。

现用上一轮新增的 `MotorPosUpdateCount()`（`current_position` 被写入的次数）做**每秒增量判活**：
某电机本秒计数零增长 ⇒ 直接点名：

```
🔴 本秒无回帧的电机 1 个：CAN3-M1 ⇒ 这些通道的读数恒等于 CONV_B，**不是真实姿态**
```

现场验证（2026-10-16 23:24）：只 `CAN3-M1`（RR hip）被点名，同腿 M2/M3/M4 正常
⇒ 故障只在那个电机的接线/插头，**不是整条 CAN3 总线**（与"CAN3 上任何时刻恰好一个电机静默、
且换过（10-13 是 M4）"的间歇故障规律一致）。

### 去掉误导性的"垫片未加载"告警（F5 用户的困扰）

现场：用 VS Code F5 调试时看到
`[INFO] libusb 回帧垫片: 🔴 **未加载** ⇒ CAN 回帧将被攒成 ~100 ms 一批，关节位置反馈只有 ~10 Hz`
——看起来像报错，其实是 F5 直接跑 `bin/can_motor_app`（不走 `run.sh`，没设 `LD_PRELOAD`）。
**而该垫片已被实测证明对本 SDK 无效**（见上节），所以这条告警两头都不成立。

改动：
- `main.cpp`：删掉"未加载就红色告警"的分支，只在**已加载**时打印一行中性提示；注释里写明
  "F5/直接跑不加载它是正常的"。
- `run.sh`：**不再自动加载**该垫片（保留手动方式与环境变量说明），避免"以为是它在起作用"。
- `tool/libusb_fastpoll.c`：文件头加醒目结论——对真机攒批无效，攒批在 SDK 入站派发层。

⚠️ F5 配套注意：`[1] + Done "/usr/bin/gdb" ...` 只是 bash 报告的作业结束，不是错误。
另：**跑之前确认机器人动力电已开**——否则所有电机 0 帧/s，看起来就像"程序坏了"
（2026-10-17 实测：断电时 16 个电机全 0；上电时 15 个各 ~500 Hz，CAN3-M1 静默）。

### 2026-10-17 部署新策略 rw9_plain_v1.1_s4 / iteration_8001（合并 origin/develop）

`git merge origin/develop`（远程 5cbd2be），三处冲突的处理：

| 文件 | 处理 |
|---|---|
| `include/strategy/sim2real_conv.h` | **采纳远程** `DEFAULT_POSE = hip 0 / thigh −0.03 / calf −0.116`（对齐 `RL_Train/code/src/robots/dogurdf.py` 的 **0.52 m 站高标定**），并把此前"旧值 −0.35 与训练侧差 0.18 rad、FK 下陷地 50 mm"的存疑**归档为已闭环** |
| `include/strategy/policy_set.h` | 采纳远程"多套"表述 → 改为**四套**（9754/10000/5350/8001） |
| `src/app/examples/ex_rl.cpp` | **保留本地**「运行时取 `rl::CurrentPolicy()`」，不采用远程硬编码 `"iteration_8001.pkl"`（单一真值来源） |

自动合并已核对：`sim2real_conv.cpp` 同时保留远程的 `DEFAULT_POSE` 与本地 10-13 的 **FR hip 符号修复**
（`CONV_A[3]=−1`、`CONV_B[3]=−0.0297`）。

**新增 `tool/policy_selftest.cc` + CMake 目标 `policy_selftest`**（`./bin/policy_selftest`）：
纯离线 MLP 数值回归，**不碰 CAN/USB、不启动真机程序**，因此无硬件时也能验证"新策略是否正确接入"。
实测四套变体 `mlp_forward(REF_OBS)` vs `REF_ACTION` 最大误差 **1.3e-6 ~ 4.3e-6**（阈值 1e-3），
且 `mlp_forward_clipped`（action_clip=1.0）输出全在 [−1,1] ✓。

⚠ 新策略标注 **`terrain_trained=false`**：只训练过平地，**不得用于楼梯/崎岖地面**。

### 🎯 100 ms 攒批的根因（反汇编定位）+ 修复垫片

用 `objdump` 静态分析 `libdm_device.so`（**没有启动真机程序**）定位到确切口：

```
can_bus_box::notification_thread_func()      ← 入站帧派发线程（它才调我们的 onRecv）
  10318: movdqa 0x4ec0(%rip),%xmm0    # .rodata@0x151e0 = timespec{tv_sec=0, tv_nsec=0x05F5E100}
  10325: movaps %xmm0,0x40(%rsp)
  10330: call   nanosleep             # ← 每轮睡 100,000,000 ns = **100 ms**
```

全库仅两个 `nanosleep` 调用点：派发线程 **100 ms**（@0x151e0）、心跳线程 10 ms（@0x151f0）。
⇒ 帧由 libusb 回调压进队列后，**100 ms 才派发一次**，与"~10 Hz、每次 ~50 帧"完全吻合；
也解释了为何夹 libusb 事件超时（@0x151d0 的 timeval{0,100000}）无效。

**新增 `tool/dmcan_fastdispatch.c` → `bin/dmcan_fastdispatch.so`**：LD_PRELOAD 拦截 `nanosleep`，
**仅当调用方位于 `libdm_device.so` 内且请求 >20 ms** 才夹到 `DMCAN_TICK_US`（默认 1 ms），
因此心跳 10 ms、我们自己的 `sleep()/usleep()` 全部不受影响。

用法：
```bash
LD_PRELOAD=./bin/dmcan_fastdispatch.so ./bin/can_motor_app
# 或 VS Code F5：launch.json 的 "environment" 加
#   { "name": "LD_PRELOAD", "value": "${workspaceFolder}/bin/dmcan_fastdispatch.so" }
```
验证：配合 `Example64` 看每电机位置更新率是否从 ~8 Hz 提到 ~500 Hz；退出时会打印
"缩短 N 次 / 原样放过 M 次 / 最大请求时长"。

⚠ 安全自测已过（从我们自己的代码调 `nanosleep(50ms)` 实测 50.1 ms，未被夹）；
**真机效果尚未验证** —— 需要你允许启动程序后再测。

### Ex64 增加"间隔分位数"——把速率与新鲜度分开

陷阱：Ex64 原来只统计 `current_position` 被写入的**次数/秒**，而"100 ms 一批的 50 帧"照样是
500 次/s ⇒ 攒批未修时也会显示 ~500 Hz，**看不出问题**。

新增 `MotorPosGapPercentile(can, motor, pct)`（`ele_motor.cpp`：每次位置写入记一次 log2 µs
间隔直方图），Ex64 表格变成：

```
电机              更新率    间隔中位   间隔p90    判读
CAN0-M1(hip)    498.3 Hz      0 µs    98304 µs  🔴 攒批中(~100ms 一批)
                                                            ↑ 修好后应为 ~2048 µs / ✅ 新鲜
```

判据：**中位 + p90 同时 ≈2 ms** 才算新鲜；只看"更新率"会被攒批欺骗。

### ✅ 攒批修复的真机 A/B 验证（投递时刻 13/s → 470/s）

用 `Example64`（960 请求/s×16 = 8000 请求/s，不使能电机）测得：

| | 更新率（速率） | **投递时刻/s** | 间隔中位 | 判读 |
|---|---|---|---|---|
| A) 不加载垫片 | 494.7 Hz | **12.5 ~ 14.9 /s** | 2~4 µs（批内） | 🔴 每 100 ms 才交付 |
| B) `dmcan_fastdispatch.so` | 498.6 Hz | **456 ~ 485 /s** | **1024 µs** | ✅ 均匀投递 |

⚠️ **注意判据**：只看"更新率"两组都是 ~500 Hz，**看不出差别**（攒批只是推迟交付、帧不丢）；
必须看"投递时刻/s"（相邻写入间隔 >1 ms 才算新时刻）。

垫片日志确认命中点：`把请求 100000 µs 夹到 1000 µs`（正是 100 ms 的派发节拍）；
心跳的 10 ms 被原样放过（`原样放过 22 次`）。`run.sh` 已自动加载该垫片。

顺带：`CAN3-M1` 现在 **499 Hz** —— RR hip 的接线问题已修好 ✓。

**需要复核的旧结论**：PACE 的 `I_a`/`T_d` "辨不出来"（原以为是反馈 10 Hz 阶梯）理由不再成立；
`docs/ACTION_DELAY_MEASURE.md` 的"≈24 ms"建议在修复后用 Ex38 重测。

### 关闭腿摩擦前馈（`LEG_FF_ENABLE = false`）

现场要求关闭。改 `include/strategy/rl_controller.h` 的 `LEG_FF_ENABLE: true → false`：

- `leg_friction_ff()` 第一行 `if (!LEG_FF_ENABLE) return 0.0f;` ⇒ **所有示例同时失效**；
- 已安装的 500 Hz override 回调（Ex25/Ex36 的 `EnableRlFrictionFF`）自动变成**空操作**
  （lambda 内部调用 `leg_friction_ff`，返回恒 0），**无需改任何调用点**；
- 与**重力前馈** `tau_ff` 无关（`JOINT_IMPEDANCE[][].tau_ff` 目前全为 0）。

预期影响：库仑项 2.40/3.36/4.82、1.64/1.89/4.54、2.59/2.13/6.17、1.84/2.56/5.38 N·m
（接近部分关节 PD 输出量级）撤掉后，**静止/低速的位置误差会变大，calf 最明显**。
恢复：改回 `true` 重编译（0.3 s）。

### 新增 `docs/SIGN_MAP.md`：工程里所有"改关节量正负"的位置

起因：FR hip 的符号在 10-13 与 10-17 两次现场判断中给出**相反结论** ⇒ 说明符号链有多层，
"看上去反了"很容易改错层/改错关节。文档把从编码器到策略的**全部**符号点列清：

- **① 电机层**（`MOTOR_CALIBRATION.pos_scale/vel_scale/pos_offset` + 4 个 Apply 函数）
- **② 策略层**（`CONV_A/CONV_B` + `status_to_urdf`/`urdf_to_status` 精确互逆）
- **③ 力矩记录**（`tau_policy = CONV_A * tau_can`，仅落盘）
- **④ 前馈/叠加扭矩**（在 **status 坐标**叠加，之后才逆标定 ⇒ **不乘 CONV_A**）
- **⑤ IMU 安装补偿**（gyro 的 y/z 取反、quat `(−x,w,−z,y)`）
- **⑥ 动作→目标**（`ACTION_SCALE`，只有缩放）  **⑦ 工具侧**（`plot_rlrun.py` 现读 A/B）

核心公式：**净位置符号 = `pos_scale × CONV_A`**；并给出当前净符号表：

| 关节 | FL | FR | RL | RR |
|---|---|---|---|---|
| hip | −1 | **+1** | **+1** | −1 |
| thigh / calf / wheel | −1 | +1 | −1 | +1 |

⇒ **thigh/calf/wheel 三者都是"左右镜像"，只有 hip 是"对角"** —— 这是唯一的重点怀疑信号，
但文档明确写了"模型证明不了哪个对，必须测量定案"，并给出三级验证法
（电机层单电机 / 策略层**四腿横向比较** / 运动验证）+ 7 条历史坑（vel_scale 必须同步、
POLICY_TO_MJX 旧名反义、前馈坐标、只翻 A 会挪零位、工具别硬编码 A/B、IMU 两处翻转、DEFAULT_POSE 只是偏移）。

另：**FR hip 已回退为 `CONV_A=+1, CONV_B=+0.0297`**（10-13 的取反被 10-17 现场复核推翻），
`CONV_B` 同步回正以保零位。

### pose_view 增加 `--dump`：逐项对照"终端数字 vs 可视化收到的数字"

现场症状：**Ex63 终端里的角度/方向接近准确，但三维可视化不一致**。

先要分清两种完全不同的原因：
- 终端对、可视化"整个姿态"都不像 ⇒ 多半是**姿态流没开**（Ex63 打印 `姿态流 关` 时 viewer 收不到包，
  只能回退显示**预设**，会打印"🔴 没等到姿态流 ⇒ 改用预设"）；
- 终端对、可视化里只有**机身朝向**不对 ⇒ IMU 路径（`SetMount` / `--imu-mode yaw0`）。

`--dump` 每秒把**viewer 实际收到**的 16 个角（度）与 quat 欧拉角打印出来，可直接和 Ex63 终端表格
逐项比对：数字一致 ⇒ 问题在渲染/姿态；数字不一致 ⇒ 问题在传输/解析。

用法：`./tool/pose_view.sh --udp --dump`

### 🔍 FR/RR hip 同时翻号（依据：模型约定 + 现场"右侧两条朝负方向"的观察）

现场：**四条腿的 hip 在终端里全为正值**，但 MuJoCo 画面里**右侧两条（FR、RR）朝负方向**。

关键事实：MJCF 里**四条 hip 的世界轴全是 `(+1,0,0)`**（`mj_forward` 的 `d.xaxis` 实测）。
所以**同一个正值**让四条腿绕同一世界方向转：
- 左腿（y>0）hip **+ ⇒ 向外撇**（远端正 +y）
- 右腿（y<0）hip **+ ⇒ 向内收**（同样向 +y）

⇒ **在模型里，"左右对称外八"对应的数值是镜像的：`FL +a, FR −a, RL +a, RR −a`**。
四条全正必然被画成"左外撇 / 右内收" —— **渲染没错，是数据与真实姿态不符**。

因此改动：**FR 与 RR 的 hip 同时翻号**（`CONV_A[3]`、`CONV_A[9]` 由 +1 改 −1；
`CONV_B[3]`、`CONV_B[9]` 由 +0.0297 改 −0.0297 以保零位）。

> 这也解释了 10-13 的反复：当时**只翻了 FR、没动 RR** ⇒ 永远对不上 ⇒ 反复回退。

改后净符号（A × pos_scale）：

| 腿 | hip | thigh | calf |
|---|---|---|---|
| FL | −1 | −1 | −1 |
| FR | −1 | +1 | +1 |
| RL | +1 | −1 | −1 |
| RR | +1 | +1 | +1 |

**验证判据（下次现场）**：真机保持**对称**姿态时，终端四个 hip 应呈**镜像**（FL 与 FR 反号）；
MuJoCo 画面应与真机一致。若现在变成"左侧两条不对"，说明该翻的是 FL+RL（把 3、9 换回、翻 0、6）。

### IMU 安装方向：加环境变量覆盖 + 修工具的 quat 补偿

现场报告：**IMU 的 yaw 和 pitch 是反的**（roll 正常）。

**这个症状本身就是判据**：pitch/yaw 取反、roll 不变 = 绕 **X 轴 180°** 旋转的特征 ——
正是 `ImuMount::Z_DOWN_X` 补偿（gyro 的 gy/gz 取反；quat `(w,x,y,z)→(−x,w,−z,y)`）所做的事。
⇒ 说明**实际安装方向很可能不是 Z_DOWN_X**，而工程里 12 处调用点都硬编码了它。

改动：
- `include/strategy/imu_device.h` 的 `SetMount()` 支持环境变量覆盖：
  `IMU_MOUNT=up`（= `Z_UP`，不补偿）/ `IMU_MOUNT=down_x`（= `Z_DOWN_X`）；
  不设则用调用点传入值（原行为不变），并打印一行确认信息。
- `tool/check_imu.py`：`apply_mount()` **补上了 quat 的 180°X 变换**（之前只补 gyro、漏了 quat
  ⇒ 打印出的 roll/pitch/yaw 是未补偿的，正好会误导这次诊断）；`--mount` 增加 `Z_UP`/`none`。

验证方法（10 秒）：
```bash
python3 tool/check_imu.py --mount Z_UP        # 不补偿
python3 tool/check_imu.py --mount Z_DOWN_X    # 补偿
# 倾斜 IMU（抬头/低头、左右偏航），看哪一套的 pitch/yaw 与实物一致
```
定下来之后，把 12 处 `imu.SetMount(ImuMount::Z_DOWN_X)` 统一改成正确的那个（建议同时加常量，
避免又散落 12 处）。

⚠️ **对策略的影响**：`projected_gravity = world2self(quat,[0,0,−1])` **对 yaw 不敏感**
（重力沿世界 z），但**对 pitch/roll 敏感** ⇒ **pitch 反了会直接污染策略的姿态观测**，
必须修好再跑 RL；yaw 反只影响可视化朝向与落盘，不影响策略。

### 🔴 修好 IMU 四元数的补偿顺序（症状：yaw/pitch 反了、roll 正常）

现场给出真实安装：**X 向前、Y 向右、Z 向下** ⇒ 传感器系相对机体系 `M = diag(1,−1,−1)`（绕 X 180°），
`q_M = (0,1,0,0)`。**所以 `Z_DOWN_X` 这个安装选项本来就是对的**，错的是四元数的乘法顺序。

**向量与旋转的变换方式不同**（这是本 bug 的根源）：
- 向量（gyro）：`v_body = M·v_sensor` ⇒ `(gx, −gy, −gz)` —— 旧代码**是对的**
- 旋转（quat）：`q_body = q_raw ⊗ q_M` ⇒ **右乘** `(w,x,y,z) → (−x, w, z, −y)`
  旧代码写的是**左乘** `q_M ⊗ q_raw`（等于对旋转做共轭 `q_M·q·q_M`）

**共轭的效果恰好是：绕 X 的 roll 不变、绕 Y/Z 的 pitch/yaw 取反** —— 与现场症状逐项吻合。
数值验证（纯数学）：

| 机体真实姿态 | 左乘（旧） | 右乘（新） |
|---|---|---|
| pitch +10° | **−10°** | +10° |
| roll +10° | +10° | +10° |
| yaw +30° | **−30°** | +30° |

⚠️ **影响远大于可视化**：`projected_gravity = world2self(quat,[0,0,−1])` **对 pitch/roll 敏感、
对 yaw 不敏感** ⇒ pitch 反了会**直接污染策略的姿态观测**，很可能是"RL 控制效果不好"的贡献者之一。
（yaw 反只影响可视化朝向与落盘。）

同步：`tool/check_imu.py` 的 `apply_mount()` 改成同一公式（工具与 C++ 必须逐位一致，否则诊断会被误导）。
`IMU_MOUNT=up|down_x` 环境变量保留，仅作调试用。

### 2026-10-19 PACE 采集的两个问题

**① `[FASTDISPATCH]` 刷屏**：进度打印原来"每 200 次夹取一次"，而派发跑 ~1 kHz ⇒ 每秒刷 5 行。
改为**每 10 秒最多一次**（时间节流），并补上 `now_us()` 的定义（原先只有调用没有定义）。
彻底静默：`DMCAN_FASTDISPATCH_QUIET=1`。

**② 起立姿态腿太低、轮子蹭地**：新增 **`rl::stand_pose()`**，把"真机起立/摆放目标"
与 `DEFAULT_POSE` **分开**：

| | 用途 | 能不能为了调站高去改 |
|---|---|---|
| `DEFAULT_POSE` | **训练侧**名义姿态，参与策略观测 `joint_pos_rel = q − DEFAULT_POSE` | ❌ 改了会给策略观测引入恒定偏置 |
| **`stand_pose()`** | 真机起立/摆放目标（Ex37/Ex61 的 `standTo`、Ex62 的插值目标） | ✅ 就是这个 |

默认值 = `DEFAULT_POSE`，可用环境变量**实时覆盖**（4 条腿相同，不用重编）：

```bash
STAND_THIGH_DEG=-5.7 STAND_CALF_DEG=-1.7 ./run.sh 62
```

MJCF FK 实测（轮半径 113 mm，`dogurdf.xml`）：

| thigh | calf | 轮子刚触地时的站高 | 相对当前 |
|---|---|---|---|
| −1.7° (−0.03) | −6.6° (−0.116) | **520 mm** ← 当前默认 | — |
| −3.4° | −4.6° | 530 mm | +10 |
| −4.6° | −2.9° | 538 mm | +18 |
| −5.7° | −1.7° | 544 mm | +24 |
| −7.4° | 0° | 552 mm | +32 |
| −9.2° | +1.7° | 560 mm | +40 |

即"减小大腿-小腿夹角 + 减小大腿与水平面夹角"方向正确，**每档 ≈ +8~10 mm**。
默认 520 mm 正好等于训练侧标注的 0.52 m 站高 ⇒ 现在轮子蹭地说明**真机比模型更高**
（轮半径或连杆长度与模型有差），按上表往上加即可。

### 站高定为 **480 mm**（2026-10-19 现场）

用 MJCF（`dogurdf.xml`，轮半径 113 mm）按两个约束反解 `stand_pose()` 的默认关节角：

1. 轮子刚触地时的机身高度 = **480 mm**
2. 轮心正好在**髋关节正下方**（与 `dogurdf.py` 的名义姿态定义一致）

解得：

| | thigh | calf | 说明 |
|---|---|---|---|
| **新默认（480 mm）** | **−1.09° (−0.0190)** | **−15.04° (−0.2624)** | thigh 几乎保持竖直、**只靠膝弯**降 40 mm |
| 训练 `DEFAULT_POSE`（未动） | −1.7° | −6.6° | → 站高 520 mm |
| 旧 (0.20 / −0.35) | +11.5° | −20.1° | → 站高 449 mm |

已写入 `stand_pose()` 的默认值（**`DEFAULT_POSE` 未动**，策略观测基准不受影响）。
仍可临时覆盖：`STAND_THIGH_DEG=-7.4 STAND_CALF_DEG=0 ./run.sh 62`。

### 2026-10-19 PACE 参数化 + QC 动力学门禁

**背景**：第一份合格采集（`chirp_20261019_210101.csv`，悬空固定、时间基/反馈率全绿）暴露出新瓶颈：
关节摩擦 ≈7 N·m，而 chirp 命令力矩上限只有 `0.06 rad × kp 250 = 15 N·m` ⇒ **激励/摩擦 ≈ 1.8:1**，
导致黏滞拍 8.6%、中位力矩 8.2 N·m 大部分在"喂摩擦"，`I_a`/`T_d` 难辨（`τ_f` 反而一定标得出）。
另有 1.5% 的拍力矩撞 27 N·m 限幅（LH_KFE 单独达 9%），这些拍的反推力矩与实际不符。

**① Ex62 参数改为环境变量可覆盖**（不用改源码重编）：

```
PACE_DURATION_S  PACE_F0_HZ  PACE_F1_HZ  PACE_AMP_RAD  PACE_KP  PACE_KD  PACE_HZ
```

推荐下一份采集参数（命令力矩 20 N·m < 27 不限幅，摩擦比 3.6:1）：

```bash
PACE_AMP_RAD=0.10 PACE_KP=200 PACE_F1_HZ=5 ./run.sh 62
```

**② `tool/pace_qc.py` 增动力学门禁**（读同名 `.meta.txt` 自动取 kp/kd/amp）：

| 判据 | 阈值 | 本次实测 |
|---|---|---|
| 摩擦/激励比 | ≥ 3:1 | **1.8:1** ⚠️ |
| 力矩限幅拍 | < 1% | **1.5%** ⚠️（LH_KFE 9%） |
| 黏滞拍（\|v\|<0.01） | < 5% | **8.6%** ⚠️ |
| 可用带宽 | ≥ 2 Hz | **5.7 Hz** ✅（段增益 0.92…0.16） |

结论分三档：时间基不合格 ⇒ 不可用；时间基过但动力学不足 ⇒ **可拟合**（τ_f/偏置可信，I_a/T_d 不确定度大）；
全过 ⇒ 通过。`--strict` 让动力学项也影响退出码，`--tau-max` 可改限幅阈值。

### 2026-10-19 QC 指标修正（我先前两处误判）

| 项 | 之前（错） | 现在（对） | 依据 |
|---|---|---|---|
| 力矩上限 | 27 N·m | **Hip/Thigh 120、Calf 200 N·m** | `include/motor/ele_motor_def.h::TORQUE_CMD_LIMIT` |
| 摩擦比定义 | `kp·amp / median\|τ\|` | `kp·amp / τ_f`，τ_f 取**黏滞拍**中位力矩 | 前者分母含动态力矩 ⇒ 循环论证 |
| 黏滞指标 | 门禁（<5%） | **仅信息行** | 实测速度由 0.381 mrad 量化位置差分得到，低频段量化噪声主导 |
| 结论建议 | 固定文案 | 按幅值给建议 | 幅值已到位时不应再喊"加大幅值" |

修正后三份采集的真实情况：**均无力矩限幅（0.0%）**，摩擦/激励比 2.3~2.4:1（τ_f 估计 5~8 N·m）。
`[21:10:39]` 那份（amp 0.10 / kp 200 / 0.1–5 Hz）是**最好的一份**：时间基 +0.000%、反馈 398 Hz、
无截幅、带宽 4.1 Hz、meta 与实测一致 ⇒ **建议用它做拟合**（多份也可合并，增加数据量）。

### 2026-10-19 PACE 采集 PD 增益改回部署值 250

曾为规避"27 N·m 限幅"把 `PACE_KP` 降到 200 —— 但本工程命令上限实际是 **Hip/Thigh 120、Calf 200 N·m**
（`ele_motor_def.h::TORQUE_CMD_LIMIT`），25 N·m 根本不会削顶。且 PACE 硬规则要求
**辨识 PD == 部署 PD**（`rl::LEG_KP/KD` = 250/4），用 200 标定出的模型不能用于 250 部署。
⇒ `run-PACE-62` 任务改为 `PACE_AMP_RAD=0.10 / PACE_KP=250 / PACE_KD=4 / PACE_F1_HZ=5`。
（`~/Downloads/PACE_20261019_211039/` 那份 kp=200 的数据只作探索性拟合，不可直接部署。）

### 2026-10-19 更正：机身固定在架上时，站高与"腿的离地余量"是**反相关**

我一度按"用轮子站立"的模型推导余量，方向反了。正确关系（机身由架子刚性固定，地面在下）：

| 站高（数值） | 腿的状态 | 轮子相对机身 | 离地余量 |
|---|---|---|---|
| **越小**（腿收得越多） | 弯得多 | **越高** | **越大** |
| 越大（腿伸直） | 直 | 越低 | 越小（520 mm 时比 480 低 40 mm） |

⇒ PACE 采集应取**小站高**（现默认 480 mm，`stand_pose()`；要更多余量可再设
`STAND_CALF_DEG=-20` 之类往下调）。**不要**为了"余量"去抬高站高——那是反的。
轮子上下行程只与幅值有关（MJCF FK）：0.05→29 mm、0.06→34 mm、**0.07→40 mm**、0.10→57 mm。

### 2026-10-19 站高改为 **460 mm**

按"轮心在髋正下方 + 站高 460 mm"反解：**thigh +0.89°、calf −19.00°**（校核 460.00 mm / 轮心 x 偏差 0.00）。
写入 `stand_pose()` 默认；`DEFAULT_POSE`（520 mm，策略观测基准）未动。

| 站高 | thigh | calf | 固定架上轮子相对机身高度 |
|---|---|---|---|
| 449 mm（旧 0.20/−0.35） | +11.46° | −20.06° | 最高 |
| **460 mm（本次）** | **+0.89°** | **−19.00°** | 比 480 高 20 mm |
| 480 mm（上一档） | −1.09° | −15.03° | 比 520 高 20 mm |
| 520 mm（训练默认） | −1.70° | −6.60° | 最低 |

轮子上下行程（460 mm 姿态，MJCF FK）：幅值 0.05→29 mm、0.06→34 mm、**0.07→40 mm**、0.10→57 mm。

### 2026-10-26 机架限制：chirp 操作点必须在 thigh ∈ [0°, +45°]

现场：**大腿不能水平** —— 只能从竖直**向后摆 ≤45°**，否则打到固定架子。
远端方案的 `CHIRP_BASE = (0, +1.00, −0.75)`（thigh +57.3°）**违反该限制**，已改。

可行域（幅值 0.12 + 摩擦滞后 ≈0.032 ⇒ 单侧偏移 0.152 rad）：
`thigh ∈ [8.7°, 36.3°]`、`calf ∈ [−48.6°, +11.3°]`。

在可行域内取「chirp 全过程轮子最低点最高」的解：**thigh +30° / calf −45°**

| 指标 | 大腿竖直 | 新操作点 |
|---|---|---|
| chirp 中轮子最低点（髋下） | 424 mm | **223 mm** ⇒ 多约 200 mm 余量 |
| thigh 最大 | — | 38.7°（机架 45°，留 6.3°） |
| calf 最小 | — | −53.7°（URDF −57.3°，留 3.6°） |

可用环境变量免重编调参：`PACE_BASE_THIGH_DEG` / `PACE_BASE_CALF_DEG`（默认 30 / −45）。
采前会打印**预检**：thigh/calf 的预期范围与机架/URDF 限位对照，超限直接标红。

### 2026-10-26 F7 一键采集（30 方案 + 免回车）

`run-PACE-62` 任务的环境变量固定为 **30 方案**，按 F7 即用，不依赖手敲：

```
PACE_AMP_RAD=0.12  PACE_KP=250  PACE_KD=4  PACE_F1_HZ=5
PACE_BASE_THIGH_DEG=30  PACE_BASE_CALF_DEG=-45
PACE_DEV_LIMIT=0.3  PACE_AUTO_START=1
```

`PACE_AUTO_START=1` ⇒ 跳过"按回车开始"，改为 **3 秒倒计时（Ctrl+C 取消）**，
便于一键采集；不设该变量时仍是原来的回车确认（更安全）。

启动时应按此打印（可据此确认参数生效）：

```
[预检] 操作点 thigh +30.0° / calf -45.0°，单侧偏移 0.152 rad
       thigh 范围 [+21.3°, +38.7°]（机架允许 [0°, 45°]）  ✅
       calf  范围 [-53.7°, -36.3°]（URDF 限位 [-57.3°, +20.1°]）  ✅
[参数] PACE_AMP_RAD=0.12 覆盖默认 0.12
[自动] PACE_AUTO_START=1 ⇒ 3 秒后开始（Ctrl+C 取消）...
```

### 2026-10-26 采集被"偏离保护"掐断 → 阈值放宽到 0.4

现象：`chirp_20261026_193033.csv` 只有 **4322 拍 / 10.80 s**（应 8000/20s），且上一次
（19:28）**也是 4322 拍** ⇒ 确定性中止。

定位：用第 0 拍实测值当 base 逐关节比对，**RH_KFE 偏离 0.3006 rad**，刚好越过
`PACE_DEV_LIMIT=0.3` ⇒ 保护触发（不是硬件问题，是我设的阈值太紧）。

为什么会有 0.30 rad 的偏离（幅值只有 0.12）：2~3 Hz 处闭环增益 1.24→1.42 且相位滞后大，
`|des−meas|` 由相位主导 ⇒ 该频段的偏离天然是幅值的 2~2.5 倍（实测最大 0.30，估算 4~5 Hz
时饱和在 ~0.30）。⇒ 阈值放到 **0.4**（F7 任务已改），既留余量又能拦住真跑飞。

同时修 `pace_qc.py`：**分频段增益的频率必须按实际时长换算**。截断的采集只扫到
`f0+(f1−f0)·t_last/T`（本次 = 2.75 Hz），原来会按 meta 的 5 Hz 标注，把 2.7 Hz 的数据
标成 4.7 Hz ⇒ 误判带宽。

该份其它指标都很好：周期 2.4998 ms、反馈 394 Hz、无削顶、摩擦/激励 **4.1:1**、meta 一致
⇒ 只要跑满 20 s 就是可用数据。

### 2026-10-26 每关节 chirp 相位：镜像 + 前后反相（避免整机共振）

问题：12 关节全同相 ⇒ 整机被推成刚体运动，与固定架共振。
现场要求：**左腿外摆时右腿也外摆**、**前腿前摆时后腿下摆**。

实现：`CHIRP_PHASE[12]`（每关节相位偏移，`des = base + amp·sin(ph + phase[i])`），
`PACE_PHASE_MODE` 三档：

| 模式 | 含义 |
|---|---|
| **mirror（默认）** | 髋左右反相（同时外摆）+ 大腿/小腿前后反相 |
| same | 旧行为：12 关节全同相 |
| spread | 12 关节相位 2πk/12 等分（去相关最强） |

mirror 模式的相位表（0=同相，π=反相）：

```
        hip  thigh  calf
FL        0     0     0
FR        π     0     0
RL        0     π     π
RR        π     π     π
```

原理：URDF 里四个髋轴世界方向相同 (+1,0,0) ⇒ 左侧 + 为外摆、右侧 + 为内摆，
故右侧取 π 才能"同时外摆"；大腿正方向=向后 ⇒ 前后取 π 形成一前一后。
`phase_mode` 会写进 `.meta.txt`；`des_*` 列本身已包含相位，拟合侧无需额外处理。

### 2026-10-26 幅值 0.12 → 0.08（共振区振动力过大）

现场反馈：机身已确认调平，12~22 N·m 的"静摩擦"估计是**大力激励本身**造成的 ——
3.0~3.5 Hz 处闭环增益 1.63，实际摆幅被放大 60%，实测轮子行程 137 mm、关节最大偏离 359 mrad。

同一 kp 下力矩/行程/偏离都与幅值成正比 ⇒ 三者同步缩小（按 amp 0.12 实测线性外推）：

| amp | 激励力矩 | 轮子行程 | 最大偏离 | 摩擦比(τ_f≈8) |
|---|---|---|---|---|
| 0.12（上份） | 30.0 N·m | 137 mm | 359 mrad | 3.8:1 |
| 0.10 | 25.0 N·m | 114 mm | 299 mrad | 3.1:1 |
| 0.09 | 22.5 N·m | 103 mm | 269 mrad | 2.8:1 |
| **0.08（本次）** | **20.0 N·m** | **91 mm** | **239 mrad** | **2.5:1** |
| 0.07 | 17.5 N·m | 80 mm | 209 mrad | 2.2:1 |

取 **0.08**：振动降 33%，偏离远离 0.4 保护线，摩擦比仍刚好满足 ≥2.5:1 的判据。
若要进一步降振动又不想丢低频激励，可选"幅值随频率衰减"的包络（>2 Hz 后线性降到 50%），
需要时再加。

### 2026-10-26 幅值 0.08 实测：与 0.12 同一份"动态内容"，振动降 31%

| 指标 | amp 0.12 | **amp 0.08** |
|---|---|---|
| 拍数 / 时长 | 8000 / 20 s ✅ | **8000 / 20 s ✅** |
| 轮子垂向行程 | 137 mm | **95 mm（−31%）** |
| 关节最大偏离 | 359 mrad | **256 mrad（远离 0.4 保护线）** |
| 静摩擦估计（中位） | 12.8 N·m | **8.7 N·m** |
| 　　后腿 LH/RH_HAA | 20.8 / 22.5 | **11.3 / 10.5** |
| 左右差 / 前后差 | 0.7 / 6.0 N·m | 0.7 / 2.6 N·m |
| 共振峰增益（3.5 Hz） | 1.63 | **1.58** |
| 相位滞后（3.5 Hz） | +72° | +81° |

**结论：降幅值后频响几乎不变（增益/相位与 0.12 份一致）⇒ 动态信息没损失**，
而"静摩擦估计"从 12.8 降到 8.7 N·m、后腿的虚高（20~22）消失 ⇒ 证实此前那些大值是
**大力激励本身**引起的（3~3.5 Hz 共振放大 60%），不是真实摩擦。
⇒ **测 τ_f 要在小幅值下测**；大幅值会把动力学污染进静态估计。

摩擦/激励比 2.3:1（略低于 2.5 判据）是该幅值的固有代价；要更高只能加到 0.09~0.10。
