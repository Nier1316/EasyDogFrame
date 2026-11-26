# 项目事实

> 时效性标注：✅ 最新 / ⚠️ 过时（值或结论已变） / 🔴 失效（对象已删除） / 🗄️ 历史存档。
> 本文件为工程事实总表，最后逐项对照代码：**2026-10-12**（HEAD `ca9486e`，已合并原 `stable` 分支）。
> 2026-10-12 本次整理补入：反馈链路 100 ms 攒批（§反馈链路）、模型 armature/惯量（§模型与动力学参数）、
> PACE 复现进度、运行时三变体策略、2026-10 变更要点。

## 工程位置与构建
- 主工程：`/home/sysu/Desktop/Project/Bruce/EasyDogFrame/Bruce/simplify`（四足机器狗电机控制框架，CMake + C++17，分层重组后）。
- 构建：`cmake -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build -j$(nproc)`，产物 `bin/can_motor_app`；2026-09-29 全量编译通过。
- 分层（代码注释里的 L0~L7）：`include/` 与 `src/` 同名分层 —— `common`（L0 公共类型 / 日志分类 / CSV 与 S2R 落盘）、`transport`（L1 `CanTransport` + 两后端）、`motor`（L2 `EleMotor`/MIT 编解码、L3 `MotorManager` 单例）、`runtime`（L4 `ThreadManager`/`RobotApp`/电机收发线程）、`motion`（L5 `MotionController`/腿运动学/整机参数）、`strategy`（L6 观测+PD+MLP / 真机↔URDF / IMU / 手柄）、`app`（L7 `main.cpp` + 示例）。
- 🔴 已删除（勿再引用）：`bsp/`（BspCan → CanTransport）、`thread/`（thread_manager 已移入 runtime/）、`RoboTasks/`、`motor_drive/`、`src/base/`、`data_types.h`、`RobotDog`（从未实现）。
- 传输层：`CanTransport` 纯虚接口 + `CanetTransport`(TCP) / `Usb2CanTransport`(达妙)，配置结构 `TransportConfig`。**默认后端 = 达妙 Usb2CanTransport**（`src/motor/motor_manager.cpp` 兜底）；CANET **已弃用**，仅 Example27/28 直接使用。达妙链接需新版 libstdc++(GLIBCXX_3.4.32) + libusb(≥1.0.26)，CMake 自动探测 conda lib 路径（`-DCONDA_LIB_DIR` 可覆盖）。

## 硬件拓扑与节拍
- 4 路总线 × 4 电机 = 16 电机：motor_id 1=髋 hip、2=大腿 thigh、3=小腿 calf、4=轮 wheel；tx_id=motor_id，rx_id=50+motor_id。
- 线程：`motor_receive` / `motor_send` 各 **2ms（500Hz）**，注册 SCHED_FIFO 优先级 80（`src/runtime/motor_io.cpp`）；`robot_calibration.h` `CONTROL_HZ=500`。
- ⚠️ **SCHED_FIFO 实际从未生效**（2026-10-08 实测）：本机 `ulimit -r` = **0** ⇒ `pthread_setschedparam` 返回 `EPERM`，500 Hz 收发线程一直跑在 **CFS** 上。现已改为**打印告警**（不再静默降级）。开启方式：`/etc/security/limits.conf` 加 `"<用户> - rtprio 99"`（重新登录生效）；**不要用 `setcap`** —— file capability 会让内核置 `AT_SECURE`，动态链接器随之**忽略 `LD_PRELOAD`**，反馈垫片失效（见 §反馈链路）。
- ✅ **周期改用绝对 deadline 网格**（2026-10-06，`ThreadManager::run_thread`）：`next += period; sleep_until(next)`，不累积睡眠偏差（实测 500.000 Hz，原 486 Hz / −2.8%）；50 Hz 策略环另加 `LoopPacer`（`include/app/examples_common.h`）。Example62 的 400 Hz 采集循环也是同一套锚点等距调度。
- 电机环：轮子走**固件 SPEED 速度环**（`SendSpeed(vel, kvp, ki)`，固件内部 1kHz 闭环）；腿关节走固件**阻抗环**（kp/kd/tau_ff）。
- 标定单一真值来源：`MOTOR_CALIBRATION[4][4]`（`include/motor/motor_calibration.h`）；`robot_calibration.h` 直接引用其 `pos_offset`，勿手抄字面量。

## RL 部署（dogurdf 轮足策略）
### 权重链路（2026-10-06 起 = **运行时三变体**，默认 5350）
- **九套**权重头**同时编译进程序**（变体 0~8；2026-10-28 新增 1500 / 6503 / **pace_s45_6800**；2026-11-26 新增 **demo45x2_s45_8650**）（`policy_weights.h` 9754 / `_standturn.h` 10000 / `_5350.h` 5350 /
  `_rw9_plain_v11_s4.h` 8001 … `_dogurdf_demo45x2_s45_it8650.h`），由 `strategy/policy_set.{h,cpp}` 在运行时选择；**换策略不需要重新编译**。
  `POLICY_VARIANT` 只是默认值（**2026-11-26 起 = 8 / dogurdf_demo45x2_s45_it8650**）。详见下文「### 策略变体与权重」。
- 变体 8 = `dogurdf_demo45x2_s45/iteration_8650`：部署 demo 链（`scripts/train_demo_stage45.sh`，RUN_PREFIX=demo45x2）
  从用户验收基线 `stance_s1_v1/1500` 走完 stage 2→3→4→4.5 的终点（累计 7204 iter），观测通道同为**缩放 0.25/0.05**；
  训练地形 = **stage 4.5 整图连续 Perlin 崎岖地**（hfield all_rough、rough_range 0.075），台阶/楼梯仍未训练。
- 变体 7 = `dogurdf_pace_s45/iteration_6800`：变体 6（6503）的直接续训（6504→6800），观测通道同为**缩放 0.25/0.05**；
  训练地形 = **stage 4.5 整图连续 Perlin 崎岖地**（hfield all_rough、rough_range 0.075），台阶/楼梯仍未训练。
- 真机当前（main.cpp 激活 `Example37`）跑 **dogurdf_demo45x2_s45 / iteration_8650（变体 8，可前进 + 转向 + stage-4.5 崎岖地）**；`Example61` 强制 `standstep_s4 / iteration_10000`。二者可同进程共存。
- 网络：`64 → 512 → 256 → 128 → 16`，中间层 ELU 激活、输出层无激活（`include/strategy/mlp.h`）。
- ⚠️ **sim2sim 默认 checkpoint 与真机已不一致**：`dogurdf_sim2sim_deploy/run_sim2sim.sh` 默认 `../weights/iteration_9754.pkl`（2026-09-29 按当时真机 9754 对齐而定），而真机 `Example37` 自 2026-10-06 起用 **5350** ⇒ 做对比**必须** `SIM2SIM_CKPT=../weights/iteration_5350.pkl`，否则两边跑的是**两个不同策略**、结论无效。（`SIM2SIM_CKPT=<path.pkl>` 可覆盖已有。）
- 🗄️ 历史存档（**不再与真机同步**）：`dogurdf_sim2sim_deploy/checkpoints/dogurdf_velocity/{iteration_450,iteration_3000}.pkl`；`weights/` 现有 **`iteration_5350.pkl`（稳定/演示，2026-10-06 从 git 历史恢复）** + `iteration_9754.pkl` + `iteration_2100.pkl`（历史），`iteration_3500/4350.pkl` 仍已删除。
- ⚠️ 9754 / 2100 / 3000 三个 checkpoint 的 actor 形状相同（64-512-256-128-16），可互换加载。

### 关键常量（`include/strategy/rl_controller.h`）
- `NUM_JOINTS=16`、`NUM_LEG_JOINTS=12`、`NUM_WHEELS=4`、`OBS_DIM=64`、`ACTION_DIM=16`
- `ACTION_SCALE=0.25`、`WHEEL_VEL_SCALE=12.5`
- `LEG_KP=250`、`LEG_KD=4`（对齐 `dogurdf_sim2sim_deploy/src/sim2sim.py` 的 `LEG_KP/LEG_KD` 默认值；⚠️ 300/10 是 V30 参数勿混淆，历史曾用 250/40。注：当前部署权重 `iteration_9754` 的训练侧 PD 参数本仓库未记录，如需追证请查 `RL_Train/code` 训练配置）
- `WHEEL_KD=1.0`（**仅 RL 阻抗诊断路径用**；轮子实际走固件 SPEED 环，此量不参与真实控制）
- `CONTROL_DT=0.02`（50Hz）、`GAIT_CYCLE=0.6`、`GAIT_OFFSET={0.0, 0.5, 0.5, 0.0}`
- 轮子 SPEED 环：`WHEEL_KVP=3.0`、`WHEEL_KVI=0.05`（⚠️ 历史 0.3 在 RL 上积分过强致疯转）、`WHEEL_SOFT_KVP=0.1`（起立/回位软启动）、`WHEEL_CMD_ALPHA=0.2`（轮速目标低通 @50Hz）、`WHEEL_CMD_MOVE_THR=0.1`（移动/静止门控，站立锁轮）
- ⚠️ `WHEEL_CMD_DEADZONE=0.5` **已弃用**（会削减转向差速 action，改由门控接管），仅留历史值
- 腿摩擦前馈：`LEG_FF_ENABLE=true`、`LEG_FF_TANH_K=0.5`；`LEG_FF_FC[12]`（POLICY 序，Nm）= FL 2.40/3.36/4.82、FR 1.64/1.89/4.54、RL 2.59/2.13/6.17、RR 1.84/2.56/5.38（hip/thigh/calf）；`LEG_FF_FV[12]` 全 0（Ex54 回归 b 不可靠）
- 🔴 **扭矩限幅不在本文件**：`LEG_TORQUE_LIMIT` 已删除。真机限幅由 `include/motor/ele_motor_def.h` 的 `MOTOR_LIMITS`（协议量程）+ `TORQUE_CMD_LIMIT`（编码前命令 clamp）决定 = **Hip 120 / Thigh 120 / Calf 200 / Wheel 52 Nm**（2026-08-30 固件改限幅，2026-09-04 Hip/Thigh 110→120）。

### 观测布局（`src/strategy/rl_controller.cpp`，共 64）
`base_lin_vel(3)=0 | base_ang_vel(3) | projected_gravity(3) | joint_pos_rel(12) | joint_vel(16) | last_action(16) | command(3) | gait_phase(8)`
- `gait_phase` 为**分组**布局：`obs[56..59]=sin(2πφ)×4脚`、`obs[60..63]=cos(2πφ)×4脚`（**不是**交错）。φ = `fmod(step*0.02/0.6 + GAIT_OFFSET[foot], 1)`；`0ee431f`（2026-09-07）由交错改为分组以对齐训练。
- `world2self(q,v)` 等价 `brax rotate(v, quat_inv(q))`；`projected_gravity = world2self(quat, [0,0,-1])`。

### 关节序与真机↔URDF 转换
- **顺序置换（2026-09-30 更名）**：`POLICY_TO_CAN = {0,1,2,4,5,6,8,9,10,12,13,14,3,7,11,15}`（policy→can）；
  `CAN_TO_POLICY = {0,1,2,12, 3,4,5,13, 6,7,8,14, 9,10,11,15}`（can→policy）。POLICY 序 = 12 腿 + 4 轮；CAN/MJX 序 = 每腿 hip/thigh/calf/wheel。
  ⚠ **旧名 `POLICY_TO_MJX`/`MJX_TO_POLICY` 的字面含义与实际语义正好相反**（数组值没错、名字骗人；旧 `POLICY_TO_MJX` 实为 can→policy）。
  已按语义重命名，旧名保留为**引用别名**（`const int (&OLD)[N] = NEW;`）故既有调用点行为不变；新代码一律用新名。
  自检：`/tmp/perm_test`（9 项：腿/轮范围、双向互逆、双射、抽查、别名等价）全部通过。
- `DEFAULT_POSE`（POLICY 序）：hip 0、thigh **−0.03**、calf **−0.116**、wheel 0（四腿相同）。
  ✅ 2026-10-17 起以 `RL_Train/code/src/robots/dogurdf.py` 的 **0.52 m 站高标定**为准（此前是
  +0.20/−0.35，与训练侧差 0.18 rad=10.31°，FK 下轮心会陷地 ~50 mm —— 旧值确为错，已更正）。
  🔴⚠ **2026-10-12 核对：与 dogurdf `NOMINAL_*` 并**不一致**！** dogurdf.py 是 `NOMINAL_CALF = −0.53`
  （`NOMINAL_TORSO_HEIGHT = 0.40`），两者差 **0.18 rad = 10.31°**。FK 实测（机身 0.40 m）：
  calf −0.53 → 轮心 z **113.7 mm**（= 轮半径，刚触地）；calf −0.35 → 轮心 z **63.6 mm**（陷地 50 mm）。
  ⇒ 若训练侧真用 −0.53，则 `joint_pos_rel = q − DEFAULT_POSE` 的 4 个小腿通道带 **−0.18 rad 恒定偏置**。
  **数值未改动**，待查 `RL_Train/code` 训练配置 + 现场确认。工具：`tool/pose_view.py --preset default|nominal`。
- `CONV_A`：每腿 hip/thigh/calf = `+1, −1, +1`，四轮 `+1`；`CONV_B`：每腿 `+0.0297, −0.9624, −1.2832`，四轮 `0`。
  📍 **全部符号改动点的清单/判据/历史坑见 `docs/SIGN_MAP.md`**（2026-10-17 整理：电机层
  `pos_scale`、策略层 `CONV_A/B`、力矩记录、status 坐标的前馈、IMU 安装补偿、工具侧）。
  ⚠ **例外：FR hip = (−1, −0.0297)** —— 2026-10-13 现场确认其观测方向原本反了（腿远端往
  机器人左侧推、URDF 读数反而变小），修法是把该关节**整个映射取反**（A 与 B 同时翻号），
  于是 `urdf_new ≡ −urdf_old` ⇒ 零位不动、方向翻转，且 `urdf_to_status` 仍精确互逆
  （观测与动作同步翻转）。只翻 A 会让零位偏 2×CONV_B = 3.4°。**RL hip 未确认**（电机层
  与 FR 同号，首要嫌疑）；判据：腿远端向**左**推 ⇒ hip 读数**变大**、向**后**推 ⇒ thigh/calf **变大**。
- hip 符号的**电机层**（`MOTOR_CALIBRATION[..][0].pos_scale`）是**对角同号**：FL −1 / FR +1 /
  RL +1 / RR −1，自 `57cd63b`(06-13) 引入后从未复核 ⇒ 与 MJCF 的"四条 hip 世界轴全 (+1,0,0)、
  四条腿共用 NOMINAL_HIP"相矛盾，`CONV_A/B` 正是纠正它的地方（不要动 pos_scale：那是
  "物理编码器正方向"的实测声明，且只改它同样会挪零位）。
- 关系：`URDF = CONV_A*GetStatus + CONV_B`；`GetStatus = (URDF − CONV_B)/CONV_A`（`src/strategy/sim2real_conv.cpp`）。

### 标定表（`include/motor/motor_calibration.h`）
- `MOTOR_CALIBRATION[4][4]`（`{pos_scale, vel_scale, pos_offset}`，**vel_scale 必须 = pos_scale**）：

| CAN | Hip | Thigh | Calf | Wheel |
|---|---|---|---|---|
| 0 (FL) | −1, −1, 0.611 | +1, +1, 0.441 | −1, −1, 0.211 | −1, −1, 0 |
| 1 (FR) | +1, +1, 0.611 | −1, −1, 0.441 | +1, +1, 0.211 | +1, +1, 0 |
| 2 (RL) | +1, +1, 0.611 | +1, +1, 0.441 | −1, −1, 0.211 | −1, −1, 0 |
| 3 (RR) | −1, −1, 0.611 | −1, −1, 0.441 | +1, +1, 0.211 | +1, +1, 0 |

- ⚠️ FR hip `pos_offset` 代码 = **0.611**；曾评估 0.78（实测 FR hip 下发位置偏 RL +0.18），但**未落地**，勿按 0.78 写。
- 方向约定：反馈侧 `pos*scale+offset`、`vel*scale`、`torque*pos_scale`；发送侧 `pos=(pos−offset)*scale`、`vel*scale`、`torque*pos_scale`。按字段 helper 为 `ApplyMotorCalibrationPos/Vel/Torque`，`ApplyMotorCalibration` 是三者的组合。

### 关节阻抗与整机参数（`include/motion/robot_calibration.h`）
- `JOINT_IMPEDANCE[4][3]`（kp/kd/tau_ff）：hip 300/10/**−10**；thigh 250/10/**代码 +5.0f**；calf 250/10/**+12（CAN0/1）/ +20（CAN2/3）**。
- ⚠️ **待现场确认**：thigh `tau_ff` **代码 = +5.0f**；历史行内注释与提交 `6546688` 曾写 `−5`，现注释已标注为 +5（代码值）+ 待核实。**保持代码值不变**，上真机前人工确认符号。
- `CONTROL_HZ=500`；连杆 `LEG_L1=0.1308`、`LEG_L2=0.34`、`LEG_L3=0.343`；机身 `BODY_LENGTH=0.653`、`BODY_WIDTH=0.16`、`BODY_SIZE_HEIGHT=0.06`。
- 关节限位（deg）：θ1 `[−60, +15]`、θ2 `[−70, +90]`、θ3 `[+60, +180]`。
- ⚠️ **待现场确认**：`UPPER_LIMIT_THETA1_DEG` **代码 = 15.0f**，但旧注释写"放宽到 +30°"。**保持代码值不变**，勿按 +30 写。
- 站立姿态（真机标定角）：`STAND_HIP/THIGH/CALF = 0 / −60 / +60`；趴下姿态：`LIE_DOWN = +11.4 / −55.2 / +12.6`（Example50 标定）。
- `WHEEL_KVP=3.0`（与 `rl::WHEEL_KVP` 同值）。
- ⚠️ `LINK_DYNAMICS` / `BODY_MASS` / `MOTOR_DRIVE` **仍是 TODO 占位未实测**（全 0 / 占位 1.0），动力学解算勿依赖。

### 轮控安全（🔴 旧策略侧软限位已删除）
- 轮速保护由 `MotorManager`（`src/motor/motor_manager.cpp`）承担：`WHEEL_ESTOP_KVP=3.0`、`WHEEL_ESTOP_VEL_CMD=0.02 rad/s`（避 v=0 固件歧义）、`WHEEL_ESTOP_VEL=15.0 rad/s` 自动触发、`WHEEL_ESTOP_GRACE_TICKS=1000`（2s 静默窗口）。自动超速为**瞬态**（只当次制动）；手动 `WheelEmergencyStop()` 才保持。
- 固件模式同步 `MODE_SETTLE_TICKS=20`（写模式后等 ~40ms 再发控制帧）；轮速一阶低通 α=0.2（仅轮，`src/motor/ele_motor.cpp`）。
- 🔴 **2026-09-29 删除**（迁移 SPEED 后无调用者的死代码；历史数值留档，**勿再依赖**）：
  - `rl::wheel_torque()` = `kd·(WHEEL_VEL_SCALE·action − vel) + WHEEL_FF 前馈 + 速度软限位`
  - `WHEEL_FF[4][2]` = FL{+0.6,−0.6} FR{+0.5,−0.4} RL{+0.8,−0.8} RR{+0.5,−0.4}（Ex35 实测，CAN2 阻力最大）；`WHEEL_FF_ENABLE=false`
  - `WHEEL_SOFT_LIMIT_ENABLE`（曾 true）、`WHEEL_VEL_SOFT_LIMIT=5.0 rad/s`、`WHEEL_SOFT_LIMIT_TORQUE=30.0 Nm`（2026-08-30 由 10→30）
  - `WHEEL_TORQUE_LIMIT=52.0`（曾 53）、`LEG_TORQUE_LIMIT=250`（历史 150，从未参与 clamp）

### sim2sim 对齐与已知差异（`dogurdf_sim2sim_deploy/src/sim2sim.py`）
- 与真机一致的常量：`ACTION_SCALE=0.25`、`WHEEL_VEL_SCALE=12.5`、`LEG_KP/LEG_KD=250/4`、`GAIT_CYCLE_TIME=0.6`、`GAIT_PHASE_OFFSETS=(0,0.5,0.5,0)`、gait_phase 分组布局、`CONTROL_DT=0.02`。
- 积分参数：`SIM_DT=0.005`、`DECIMATION=4`（→ 控制 50Hz）。⚠️ 旧文档写的 `SIM_DT=0.002/DECIMATION=10` **已过时**；本仓库无 `MOTOR_DECIMATION`。
- `--real_actuator` 把仿真扭矩上限对齐真机（hip/thigh 120、calf 200、wheel 52）并默认 1 步动作延迟；`--wheel_gate` 复现真机站立锁轮门控（阈值 0.1）；不带 `--real_actuator` 时仿真仍用 `LEG_TORQUE_LIMIT=250 / WHEEL_TORQUE_LIMIT=53`。
- ⚠️ 仍存在的建模差异：sim2sim 轮子走 `kd·(w_target − qd)`（`WHEEL_KD=2.0`），真机轮子走固件 SPEED 环（`kvp=3.0, ki=0.05`）。
- 时延：真机纯传输延迟实测 ≈24ms（可信区间 18~30ms），建议 `action_delay_steps=1`（见 `docs/ACTION_DELAY_MEASURE.md`）；**训练是否含 action delay 的旧文档说法互斥，以 `RL_Train/code` 训练配置为唯一真源**。
- 固件速度环：驱动器手册（`Doc/集成驱动器使用说明-V1.pdf`）明确 `τ_des = Kvp(ω_des−ω_act) + Kvi·Dt·Σ(ω_des−ω_act)`，**`Dt = 50 µs`**（固件内 20 kHz）——远快于上位机 500 Hz 指令率，故 sim2sim 的差异主要在**指令路径/饱和/死区**而非内环带宽。

## 模型与动力学参数（`dogurdf_sim2sim_deploy/assets/bot_model/dogurdf/dogurdf.xml`，2026-10-07/08）

- **armature = PACE 的 `I_a` 物理基线**（替换原先无依据的统一 0.01）= 规格书转子惯量 × 减速比²：
  hip/thigh **0.0289**（SEAF90A16NG01 0.11 g·m² × 16.221²）、calf **0.1575**（SETZ120CI-1JD 0.346 × 21.333²）、
  wheel **0.00396**（SEAF90A6NL01 0.11 × 6²）。
  ⚠️ 这是**关节侧折算值**；固件寄存器 `0x45` 是**电机侧**（1.10e-4 / 3.46e-4 / 1.10e-4），两者差 N²，勿混用。
  仅含转子、不含减速机齿轮 ⇒ 属**下限**，真值可能再高 10~30%。
- **质量/惯量修正（10-07 `6aca882` / 10-08 `debd015`→`18d0210`）**：
  thigh m=4.40、CoM 距 HFE 轴 (0,0,−0.0639)、diag=(0.0498,0.0498,0.0040)（KFE 电机 2.55 在轴心 + 曲柄 0.23 + 连杆 0.29 + 结构 1.33）；
  calf m=0.82、CoM 取中点、diag=(0.00804,0.00804,0.0002)；
  **髋连杆惯量回退到原 CAD 值**（CoM=0.0129 m、diag=(0.00109,0.00092,0.00056)）—— 结论是
  **HFE 电机装在 HAA 轴上、随侧摆一起转**，故髋连杆 CoM 本就贴近侧摆轴，原 CAD 值是对的。
- 当前状态：**总质量 57.94 kg**（真机 57.46，**+0.8%**）；FL 腿关节空间惯量 hip 0.7537 / thigh 0.6699 / calf 0.4680。
- ⚠️ 髋连杆 1.5 kg = HFE 电机 1.4 + 支架 0.1；躯干 21.5 kg **不含** HFE 电机 ⇒ 无重复计算。
- 🔴 仍空缺：`robot_calibration.h` 的 `LINK_DYNAMICS` 全 0、`BODY_MASS=0`（TODO 未实测，Ex58/59 工具已就绪）；
  `MOTOR_DRIVE[].inertia` 是**电机侧**占位 0，应填 1.10e-4 / 3.46e-4 / 1.10e-4。

## PACE 复现（2026-10-04 起，专题见 `docs/PACE_*.md`）

- **方法**（arXiv [2509.06342](https://arxiv.org/abs/2509.06342)，IJRR 2026）：辨识 `p = [I_a, d, τ_f, q̃_b, T_d]ᵀ ∈ R^{4n+1}`
  （12 腿关节 = **49 参**），损失 = 时均关节位置平方误差（Eq.3），激励 = **固定基座 + 悬空 + 位置 chirp 20 s**，
  优化 = CMA-ES / 4096 并行回放。目标是**取消动力学域随机化**。
- **Phase 0 已完成**：Isaac Lab 2.3.2 vs mjlab 1.2.0 双仿真器对照，两侧各自拟合自产数据、**五个真值全部还原**
  （I_a 0.1000/0.1000、d 4.5000/4.5001、τ_f 0.0500/0.0498、q̃_b 0.0500/0.0501、T_d 均 5 步，误差 ≤0.33%）——
  但这是**自洽拟合**，只证明实现正确、**不能区分仿真器**。
- **资产归因**（P0 阻塞已解）：上游 URDF 声明 57.0279 kg / 96 links，MuJoCo 编译后仅 30.4490 kg（基座侧掉 26.58 kg）；
  Isaac USD 实测 51.6357 kg / 17 bodies。**运动链质量逐项吻合**（THIGH 5.1322 两侧相同、SHANK+FOOT 焊合等价、HIP 在场），
  差异全在被焊死的基座上 ⇒ 对固定基座辨识**等价**；但用于浮动基座 RL 训练**必须先修**（那是另一台机器人）。
- **真机侧**：`Example62_PaceChirpCollect`（12 腿关节同时 chirp，0.1→10 Hz / 20 s / 400 Hz / 0.06 rad，
  **PD = 部署值 `rl::LEG_KP/LEG_KD` = 250/4**，轮子不使能且胶带物理固定）→ `log/pace/chirp_*.csv`
  → `tool/pace_export_dataset.py` 转 `chirp_data.pt`。**前置：狗刚性固定、离地、固件补偿开关冻结。**
- **节拍已修**：`usleep(1e6/HZ)`（= 睡 2.5 ms + 循环体 0.22 ms）→ 绝对 deadline 等距调度，
  真机实测 **+8.6~8.9% → −0.003%**（20.00 s 整 8000 拍），过 `pace_export_dataset.py` 的 <1% 门。
- **体检工具**：`tool/pace_qc.py`（拍数 / 周期偏差 / 最大单拍 / `meas` 刷新率 / 各关节最长保持 /
  无反馈通道 / 末行截断；`--compare A B` 对比两次运行；退出码 0 = 全过）。
- **未完成**：`tool/pace_fit.py`（CMA-ES + MJX 批量回放）、`sim2sim --replay`、`pace_validate.py` 均**未编写**；
  **且受 §反馈链路 的 100 ms 攒批制约，`I_a`/`T_d` 目前辨不出来**。
- 📌 **专题文档：`docs/CONTACT_PHASE_SIM2REAL.md`**（2026-09-29）—— 开源框架（legged_gym / Isaac Lab / unitree_rl_{gym,mjlab} / walk-these-ways / HIM / DreamWaQ / RMA / Cheetah-Software / OCS2 / Quad-SDK / ANYmal-W / Go2-W / CTBC / Wheel-Legged-Gym）在**触地接触检测、相位检测、sim2real gap 补偿**上的代码级做法，以及本项目分阶段落地建议。
- 现状：**本项目没有任何触地/接触检测代码**（全仓 grep 仅命中"腿悬空不触地"之类注释）。相位为**开环** `gait_phase`（8 维分组 sin/cos）。
- 可用的接触信号条件：**16 路关节力矩反馈（含 4 轮，500 Hz）** + 腿 FK + 轮子连续接地。**缺**：足端/轮端力传感器、质量与惯量模型（`LINK_DYNAMICS` 全 0、`BODY_MASS=0`）、`leg_kinematics.h` 的**雅可比**（需新增）。
- 落地顺序（详见专题文档 §7）：**v0 质量/惯量辨识 + 解析雅可比 + 力矩通道校验** → v1 纯本体指示器（打滑 `δ>0.1 m/s`、轮驱动扭矩残差 2~5 N·m、3 帧滑窗连续接触置信度）→ v2 支撑腿筛选 + 接触锚定里程计 → v3 才考虑接触概率进策略（需重训）。
- ⚠️ 不要做**接触触发的相位重置**：轮足无清晰 GRF 上升沿，有噪时可能永不重置（ANYmal 的 `GaitAdaptation` 也只做"提前触地"一种）。

## 示例（demo）与运行方式
- 示例总数 **46**，编号 **17~63**（编号不连续；1~16 已清理，**Example55 从未实现、2026-09-29 删除其声明**；58/59/60 为 2026-09-29 新增，**61 为 10-02、62 为 10-06、63 为 10-13** 新增）。
- 分发机制：改 `src/app/main.cpp` 的注释 + 重新编译，**无命令行参数、无注册表**。
- **当前激活 = `Example37_RLTeleopControl`**（`main.cpp` 结尾唯一未注释的调用）。

### 触地检测前提件（2026-09-29 新增，见 `docs/CONTACT_PHASE_SIM2REAL.md` §7.0）
- **解析雅可比**（`include/motion/leg_kinematics.h`）：`leg_jacobian`（髋系）/ `leg_jacobian_body`（体系，= R·J_hip）/ `leg_cond_proxy`（无量纲条件数代理）/ `leg_foot_force_body`（`f = (Jᵀ)⁻¹τ`，`cond > 50` 拒绝）/ `leg_foot_force_to_torque`（`τ = Jᵀf`）。已与 `leg_fk`/`leg_fk_all` 中心差分逐元素比对（<5e-4）+ τ→f→τ 往返自检（9.5e-7）。
- **条件数实测**（FL，体系）：膝伸直（`q3 ≈ −0.211`，即 `t3_int=0`）→ **1.8e7**；距伸直 0.02 rad → 103；0.05 rad → 41；DEFAULT_POSE → **15**；STAND → **1.8**。⇒ **力误差 ≈ 力矩误差 × cond**：本项目腿摩擦 1.6~6.2 N·m、重力矩 8~20 N·m，不扣掉就是几十牛的力误差。
- **角度坐标**：`leg_fk`/`leg_jacobian` 的输入 = `GetStatus().position` = `SendImpedance` 的位置参数（**同一坐标**，Ex18 把 `leg_ik` 输出直接下发）；不要再减 `THETA*_OFFSET`。
- **新增示例**（`src/app/examples/ex_sysid.cpp` / `include/app/examples/ex_sysid.h`）：
  - **Example58 `TorqueChannelCheck`**：力矩通道校验（零偏/增益/符号/线性度）。`kp=kd=0 ⇒ τ=τ_ff`，逐电机 `0→+T1→+T2→0→−T1→−T2→0`；轮子默认跳过（会转起来）。落盘 `log/sysid/torque_check_*.csv`。
  - **Example59 `GravityMassIdentify`**：重力矩系数 `G_j = m·g·d` 与质量-质心。单关节小幅慢扫 14 点 → 对 `[sinθ, cosθ, 1]` 最小二乘 ⇒ `G_j = √(a²+b²)`（与角度零点约定无关）；配合称重反推 `d`、配合 Ex47 的 `J` 得 `I_c = J − m·d²`；打印建议的 `LINK_DYNAMICS`/`BODY_MASS`。落盘 `log/sysid/gravity_summary_*.csv`。
- ⚠️ 分工：`J/B/f_c/K_g` 由 **Example47** 辨识、腿摩擦由 **Example54** 辨识 —— 58/59 **不重复**，只补 Ex47 给不出的"大范围重力矩幅值"与"质量/质心"。
- 文件分工：`ex_basic.cpp`（17~23，7 个）、`ex_diag.cpp`（24, 26~29, 33, 34, 39~50, 54, 57, **63**，22 个）、`ex_rl.cpp`（25, 30~32, 35~38, 51~53, 56, **61**，13 个）、**`ex_sysid.cpp`（58~59，2 个）**、**`ex_probe.cpp`（60, 62，2 个）** = 共 **46 个**。
- 关键示例：Ex25 完整 RL + 手柄；Ex30 离线链路回归（不碰 CAN，**同时校验九套权重**）；Ex34 轮子方向核对；Ex35 轮摩擦前馈标定（历史）；Ex36 RL 站立循环；**Ex37 RL 遥操作（硬编码钉住变体 8=demo45x2_s45/8650，即部署 demo 链走完 stage 2→3→4→4.5 的终点）**；Ex38 动作延迟辨识；Ex47 整狗 chirp 辨识；Ex49 轮 SPEED 环 kvp 扫描；Ex51 站立→趴下；**Ex58 力矩通道校验**；**Ex59 重力矩/质量-质心辨识**；Ex54 吊装摩擦辨识；Ex56 固定 yaw 遥测落盘；Ex57 单腿零位对照（验证 CONV_A/B）；**Ex61 站立/原地转向遥操作（强制 10000）**；**Ex62 PACE 式 chirp 采集（400 Hz，写 `log/pace/`；支持 PACE_AMP_RAD / PACE_PHASE_MODE 等环境变量）**；**Ex63 被动姿态监视（不使能电机，只读 `0x0F` 角度 + IMU → UDP 姿态流给 `tool/pose_view.py`；⚠ 不使能 ⇒ 狗会软掉，需架起/吊起）**。
- ⚠️ **无需使能也能读关节角**（Ex63 用的就是这条路）：`ReadParam(…, MOTOR_OR_angle=0x0F)` 走"读写参数"帧，回复由 `unpack_frame` 的参数分支解析并同样经 `ApplyMotorCalibrationPos` ⇒ `GetStatus()` 是标定后的 status 角。**但没有使能的电机不发周期回帧**（Ex62 里 4 个未使能的轮子 0 帧）。
  ⚠️ 2026-10-13 实测：**驱动器未上电时参数请求发得出去、没人回**，`position` 恒 0 ⇒ `status_to_urdf(0)=CONV_B` 看着像合法姿态；Ex63 已加"本秒零回帧"判活并停发。
- `examples_common` 只有 4 个 helper：`RawTerminal`、`poll_key`、`g_rl_stop`+`rl_signal_handler`、`EnableRlFrictionFF/DisableRlFrictionFF`。
- ⚠️ 安全现状（2026-09-29 脚本复核）：42 个示例中 **29 个会使能电机**（脚本按函数体内直接调 `EnableMotor`/`PreEnableZeroTorque` 统计为 27 个；Ex58/59 经公共 helper `init_zero_torque()` 使能），其中 **13 个装了 `SIGINT` 急停** —— Ex25/34/35/36/37/38/51/52/53/54/56/**58/59**；其余 **16 个**（Ex18/19/20/21/22/23/29/32/41/44/45/46/47/48/49/57）会使能但没有软急停，运行前须留安全距离、可随时断电。

### 策略变体与权重（2026-10-06：**运行时三变体**，默认 = 5350 演示稳定）
- **三套权重同时编译进程序**，示例在进入 RL 前**运行时选择**：
  `include/strategy/policy_set.h`（`rl::SetPolicyVariant()` / `rl::PolicyOf()` / `rl::CurrentPolicy()`），
  实现在 `src/strategy/policy_set.cpp`（三套权重头各包进独立命名空间
  `wt_smalllift` / `wt_standturn` / `wt_5350`）。
  - `0` = **smalllift_s45 / iteration_9754**（2026-09-19，可 vx 前进 + 转向）。
  - `1` = **standstep_s4 / iteration_10000**（2026-10-02，只有静止站立 `[0,0,0]` 与原地迈步转向 `[0,0,wz]`，
    vx 恒 0，**不支持前进**）→ **Example61 强制使用**。
  - `2` = **h52_s45_v4 / iteration_5350**（2026-09-17，宽摩擦 DR + 地形适应，可前进）
    → **默认变体**，**Example37 强制使用**，**演示/稳定策略**（见根目录 `STABLE.md`）。
- `include/strategy/policy_variant.h` 的 `#define POLICY_VARIANT` 现在**只是默认变体**（= 2 / 5350）；
  **换策略不再需要重新编译**。
- `mlp.h` 的 `mlp_forward()` 经 `rl::CurrentPolicy()` 取权重；结构体字段用小写 `w0/b0/w1/b1/w2/b2/wo/bo`
  （避开 `<termios.h>` 的 `B0` 波特率宏）。
- 三套权重头：`policy_weights.h`（9754）+ `policy_weights_standturn.h`（10000）+
  `policy_weights_5350.h`（5350）；参考对同名 `policy_test_ref*.h`。
- ⚠️ **5350 的 checkpoint 曾被删除**：`weights/iteration_5350.pkl` 于 2026-09-29 清理时删除，
  2026-10-06 由 git 历史 `0d0257c` 恢复（blob `d19b3d60…`，逐字节一致）。
- **Ex30 现在同时校验三套**：`mlp_forward(REF_OBS)` vs `REF_ACTION` 最大绝对误差
  **9754 = 1.67e-6、10000 = 4.29e-6、5350 = 2.38e-6（均通过）**。
- `tool/export_policy.py` 新增 `--out-weights/--out-ref`（可导出到变体文件，不覆盖旧权重）。
- **接口不变**：obs 仍是 64 维、action 16 维、MLP 512/256/128 + ELU；
  `GAIT_CYCLE=0.6` 与 `GAIT_OFFSET=(0,0.5,0.5,0)` 与训练侧 `GAIT_CYCLE_TIME=0.6`/`GAIT_PHASE_OFFSETS` 一致；
  `ACTION_SCALE=0.25`、`LEG_KP/KD=250/4`、`WHEEL_VEL_SCALE=12.5` 均与 `RL_Train/code/src/sim2sim.py` 对齐。
- 新权重导出验证：kernel shapes 一致、flax-vs-numpy 最大误差 1.43e-6；
  **C++ 侧 Ex30 离线回归 `mlp_forward(REF_OBS)` vs `REF_ACTION` 最大绝对误差 4.29e-6（通过）**。
- 训练命令范围（standturn）：`wz ∈ ±1.0`（"turn [0,0,wz] commands only"，见 standturn 实验的 notes），
  `vx` 不在分布内 ⇒ **新示例把 `mcfg.cmd_bias_vx` 设为 0**（Ex37 的 `-0.05` 是给前进策略抵轮子偏置的）。
- 新示例 **Example61_RLStandTurnTeleop**（`ex_rl.cpp`；运行时**强制变体 1**；⚠️ main.cpp **当前激活的是 Example37**，不是它）：
  右摇杆水平=原地转向（死区内=精确 `[0,0,0]`=站立）、A=强制站立、B/START=优雅趴下、q=退出（Ctrl+C 硬急停）、
  **手柄 Y=跑标准对比序列**（站立 5s → 左转 8s → 站立 3s → 右转 8s → 站立 3s，上升沿触发）、推摇杆=中止序列回手动、键盘 x=中止序列；
  默认开 500 Hz 统一数据集录制（`cmd_wz` 列即为命令串，离线可直接按命令分段对齐 sim/real）。

### sim2real 数据回馈（专题，见 `docs/SIM2REAL_DATA_FEEDBACK.md`）
- 原则：**数据不进训练，进训练的是仿真里的 `p(s'|s,a)` 与观测模型**。录音必须凑齐"**我命令了什么 + 实际发生了什么 + 共用一个单调时钟**"，才能把控制延迟与执行器动态分开。
- **记录现状**：`recv_*.csv`（raw+cal、500 Hz、默认开）、`rl_*.csv` / `rlrun_*/trace.csv`（50 Hz、含 quat/gyro/τ）已有；
  **缺口**：`LogFileSwitch::SEND`（下发的 pos/vel/kp/kd/τ_ff）**默认关** → 做 sim2real 必须打开；
  **IMU 无独立落盘**（只有 50 Hz 进 trace）；**Vbus 从未读**（手册有 `MOTOR_OR_Vbus 0x07`，`ReadParam` 可读）；温度同理。
- **最大的结构性 gap = 轮子**：真机是固件速度环（手册 `Dt = 50 µs`），sim2sim 是 `kd·(w_target − qd)`（`WHEEL_KD=2.0`）—— **模型结构不同，调 DR 补不上**。要么把仿真轮子建成速度伺服（主流做法），要么真机改成力矩控制，二者不可混。
- **四条消费路径**：① 参数辨识→改仿真模型（最快，不需重训）；② 实测离散度→定 DR 区间（"少而准"）；③ **轨迹回放拟合**（真机录 30~60s 500Hz 指令+反馈 → `sim2sim --replay` → CMA-ES 拟合参数，残差谱还能分诊）；④ 真机微调/历史隐变量（最后做，且只治感知误差）。
- 已有资产：`tool/compare_sim2real.py`（**缺 τ 对比与互相关时移**，建议先补）、`run_dual_compare.sh`、`sim2sim.py --record`。

### 统一 sim2real 数据集录制（2026-09-29 新增，`include/common/s2r_dataset.h`）
- **一行 = 一个 500 Hz 收发节拍**：`wall_ms,t_ms` + 16 电机 `(c_mode + c_pos/c_vel/c_kp/c_kd/c_tau + m_pos/m_vel/m_tau + m_temp + m_vbus)` + `gyro(3)/quat(4)` + `cmd(3)` = **188 列**。
  产物 `log/dataset_<ts>.csv` + `.meta.txt`。索引是 **CAN 顺序**（`i = can*4 + motor_id-1`），`c_*` 语义随 `c_mode_i` 变化。
- **实时性**：生产者（`MotorManager::SendOnce`）只做一次 ~0.6 KB 拷贝进 **8192 槽无锁环形缓冲**，队列满则丢弃并计数；格式化与写盘在独立写线程（1 MB 全缓冲，1 s flush 一次）。**绝不阻塞 500 Hz 控制环。**
- 采集时自动以 **1 Hz** 轮询 `Vbus(0x07)`（每路 1 号电机，4 个）与 `temperature(0x0D)`（16 个）→ 共 20 帧/s（稳态 8000 帧/s 的 0.4%）。
  ⚠ `MOTOR_OR_Vbus` 在 Ex24 参数表里**从未读过**，属首次启用；回读恒 0 就在分析里忽略该列。为此 `EleMotor` 新增 `current_vbus` 字段。
- 离线工具（`tool/`，每个都有 `--selftest`）：`dataset_health.py`（体检：频率/丢帧/范围/"能用来做什么"）、`delay_fit.py`（延迟 T_d + 一阶 τ）、`wheel_servo_fit.py`（轮速伺服：T_d/τ/K/死区/饱和 + `kd_equiv`）；`compare_sim2real.py` 增补 τ 对比与互相关时移。
  - 已验证：`delay_fit` 用**独立生成**的 188 列数据集（真值 T_d=26.0 ms / τ=30.0 ms）→ 输出 T_d **26.0 ms**、τ 29.0 ms、K 1.000；`wheel_servo_fit` 自测 → T_d 18.0/18.0、τ 40.0/40.0、死区 0.40/0.40、ω_max 精确。
  - ⚠ 已知不一致：轮子 `kd` 在 `dogurdf_sim2sim_deploy/src/sim2sim.py` 是 **2.0**、在 `include/strategy/rl_controller.h`（`rl::WHEEL_KD`）是 **1.0**（注释记为"历史 2.0 → 1.0"）。改仿真前先确认用哪个。
- 🚩 **真机操作手册：`docs/REAL_ROBOT_HANDOVER.md`**（自足：安全铁律 / T0~T8 逐步清单 / 判据 / 异常处理 / 回传报告模板）。
- 自测：`/tmp/test_dataset`（合成 3000 行）→ 188 列、行数一致、`t_ms` 单调、0 丢弃，全部通过。
- 详见 `docs/SIM2REAL_DATA_FEEDBACK.md`（§7 是**真机测试清单 T0~T8**）。

## 反馈链路：CAN 回帧被攒成 ~100 ms 一批（🚩 2026-10-08 新发现，**未解决**）

> ### 2026-10-17 机制细化（T-A 仍成立，但排除了两处嫌疑）
>
> 用两个新工具重测（`tool/libusb_xferprobe.c` 传输探针 + `Example64_FeedbackRateDiag`）：
>
> 1. **攒批是真的，且两条路径一样**（用"同一毫秒内的帧数"这一突发结构判据）：
>    - RL 控制帧回帧（电机使能）500 帧/s → **每时刻最多 51 帧，每秒仅 ~13 个投递时刻**
>    - 参数读回帧（不使能）504 帧/s → 每时刻最多 51 帧，每秒 ~15 个时刻
>    ⇒ 一次交付 ~50 帧 / ~77~100 ms，**与帧类型无关** ⇒ 属性属于 **SDK 的入站派发层**。
> 2. **不是 USB 传输长度**：SDK 用**异步 bulk IN 请求 4096 B、timeout=0**
>    （`libusb_submit_transfer`，端点 0x81/0x83）；但每次完成实际只带回 **~23 B（≈1 帧）**、
>    完成间隔 **32~127 µs**（很快）。`DMCAN_XFER_BYTES=512` 夹小请求长度后 **A/B 无差别**。
> 3. **也不是 `libusb_handle_events_timeout_completed` 的 100 ms 超时**（垫片真机无效，与此一致）。
> 4. ⚠️ **一个易踩的测量陷阱**：`log/rl_*.csv` 记录的是 `%.4f`，静止关节的读数是**逐位重复**的
>    （相邻帧 |Δ位置| 中位数 = 0），于是"值不变"会被误读成"没更新"。**要判新鲜度必须看突发结构
>    （同一毫秒的帧数 / 投递时刻数），不能看数值是否变化。**
> 5. 交叉验证（PACE 原始数据，`log/pace/chirp_20261008_212815.csv`）：chirp 时
>    `des_*` 相邻Δ 中位 2.47e-3 rad（每拍都变），而 `meas_*` 峰峰 0.164 rad 却
>    **连续 40 拍（100 ms）完全相同** ⇒ 关节明显在动、反馈仍然冻结 ⇒ 陈旧是真的。
> 6. 🔴 同时确认：**CAN3-M1（RR hip）在 8000 请求/s 下 0 次更新**（其余 15 个电机各 ~498 Hz）
>    ⇒ 该电机**根本不回帧**（独立于攒批的硬件问题，10-13 那次是 CAN3-M4 不回，同一腿"换着电机"不回）。
>
> ### 🎯 2026-10-17 反汇编定位到根因：`notification_thread_func` 里 `nanosleep(100 ms)`
>
> ```
> can_bus_box::notification_thread_func()  （= 入站帧派发线程，它才调我们的 onRecv）
>   10318: movdqa 0x4ec0(%rip),%xmm0    # .rodata@0x151e0 = timespec{ tv_sec=0,
>   10325: movaps %xmm0,0x40(%rsp)      #                            tv_nsec=0x05F5E100 }
>   10330: call   nanosleep             # ← 每轮睡 **100,000,000 ns = 100 ms**
> ```
>
> 全库**只有两个** `nanosleep` 调用点：
>
> | 地址 | 线程 | timespec（.rodata） | 时长 |
> |---|---|---|---|
> | `0x10330` | **`notification_thread_func`**（入站派发） | `@0x151e0` | **100 ms** ← 节拍来源 |
> | `0x136e9` | `heartbeat_thread_func` | `@0x151f0` | 10 ms |
>
> 机制：libusb 回调（`can_bus_box::transfer_callback`）把帧压进 moodycamel 队列 →
> **派发线程 100 ms 才醒一次**、一次把积压全交给我们 ⇒ 上位机看到 ~10 Hz / ~50 帧一批。
> 这也解释了为什么夹 libusb 事件超时（`@0x151d0` 的 timeval{0,100000}）**没有效果**。
>
> ### ✅ 已修复并真机 A/B 验证（2026-10-17）
>
> `tool/dmcan_fastdispatch.c` → `bin/dmcan_fastdispatch.so`
> LD_PRELOAD 拦截 `nanosleep`，**仅当"调用方在 libdm_device.so 内 且 请求 >20 ms"**才夹到
> `DMCAN_TICK_US`（默认 1 ms）⇒ 只命中派发线程，心跳 10 ms 与我们自己的 sleep 都不动。
> **实测（Ex64，8000 请求/s，不使能电机）：**
>
> | | 投递时刻/s | 间隔中位 | 判读 |
> |---|---|---|---|
> | 不加载垫片 | **12.5 ~ 14.9 /s** | 2~4 µs（批内） | 🔴 每 100 ms 才交付一次 |
> | 加载垫片（`DMCAN_TICK_US=1000`） | **456 ~ 485 /s** | **1024 µs** | ✅ 均匀投递 |
>
> 垫片日志直接确认命中点：`把请求 100000 µs 夹到 1000 µs`（= 100 ms）；心跳的 10 ms 被原样放过。
> `run.sh` 已自动加载。
>
> **影响面复核（此前基于攒批得出的结论需要更新）**：PACE 的 `I_a`/`T_d` 原先"辨不出来"的
> 理由（400 Hz chirp 被记成 10 Hz 阶梯）**不再成立**——真正的采样率是 400 Hz，只是交付成批；
> `docs/ACTION_DELAY_MEASURE.md` 的"≈24 ms"也应在此修复后用 Ex38 重测。
> **剩余问题**：为什么恰好 ~100 ms / ~51 帧一批。
> **可行路线**：① 试 LD_PRELOAD 拦截 SDK **导出**的 `can_bus_box::transfer_callback`
> （`_ZN11can_bus_box17transfer_callbackEP15libusb_transfer`）绕过其派发；② 换 SocketCAN 传输层（对策 B）。

- **现象**：`MotorManager::GetStatus()` 的位置在两次刷新之间**冻住**，控制环实际只看到 **~10 Hz**
  的位置反馈。实测（2026-10-08 PACE 采集 `log/pace/chirp_20261008_205728.csv`）：**8000 拍里只有 387 拍**
  有任何关节发生变化，更新间隔中位数 **96.8 ms**，且 12 个关节**同时**跳变（阶梯步长 0.03~0.04 rad，
  是 16-bit LSB 的 80~110 倍 ⇒ 不是量化误差）。
- **证据链**：`log/recv_*.csv` 里 `raw_pos` 每簇 35~50 帧、**簇间 99~101 ms**，同簇内多帧共享同一个
  `wall_ms`（一次性排空积压）；自 **2026-09-04**（最早的 recv 日志）起、跨所有示例与负载，周期都钉在
  99~101 ms。500 Hz 数据集（`log/dataset_*.csv`）的 `m_pos/m_vel` 游程同样是 49 拍 = 98 ms。
- **根因已定位到厂商栈**：`lib/damiao_sdk/linux/x86_64/libdm_device.so` 的
  `can_bus_box::usb_handle_thread_func()` 把 `libusb_handle_events_timeout_completed()` 的等待超时
  **写死成 100 ms** —— `.rodata@0x151d8 = timeval{0,100000}`，**全库仅此一处 100000**；反汇编
  `dba0: movdqa 0x151d0 → dbbd: call libusb_handle_events_timeout_completed`。该 SDK **不提供**任何
  轮询/超时可调项（`dmcan.h` 全是 `dmcan_device_*`）。
- **对策 A（已实现，真机实测未生效）**：`tool/libusb_fastpoll.c` LD_PRELOAD 垫片把该超时压到
  `DMCAN_POLL_US`（默认 1 ms；0 = 关闭），`run.sh` 自动加载，`main.cpp` 启动时自检垫片是否真的在。
  硬件无关验证：不加载 100.157 ms / 加载 1.193 ms / 5000µs→5.089 ms / 0→100.156 ms。
  **但 2026-10-08 真机三次采集的突发间隔仍是 99~100 ms**（`meas` 20.1 Hz，垫片前 17.8 Hz）
  ⇒ 攒批在 libusb **之下**（SDK 内部派发线程或设备侧），垫片不够。
- **诊断位已就位**：`DMCAN_RXDIAG=1` 打印 `onRecv` 到达间隔直方图 —— 峰值在 **≈2 ms** 说明厂商栈投递
  正常、瓶颈在我们自己的消费路径（16 核负载 1，可能性低）；在 **≈100 ms** 则只能**换传输层**。
- **对策 B（未做）**：新写 `SocketCanTransport`（内核 socketcan，逐帧投递 + 内核时间戳），
  `CanTransport` 接口现成，参照 `src/transport/usb2can_transport.cpp` 约 150 行。
- **影响面（都基于同一份反馈，结论需复核）**：`docs/ACTION_DELAY_MEASURE.md` 的"≈24 ms 纯传输延迟"
  （4~6 Hz 已贴 Nyquist 5 Hz）、Ex47 的 `J/B`（当时归因速度反馈延迟）、Ex54 摩擦、Ex58/59 力矩与重力辨识、
  以及 **PACE 辨识**（400 Hz chirp 被记成 10 Hz 阶梯 ⇒ 5~10 Hz 激励段不可观测，`I_a`/`T_d` 辨不出来，
  只剩 `d`/`τ_f`/`q̃_b` 等低频项可信）。
- 附带（未证实）：`Usb2CanTransport::send()` 在持全局 `m_mutex` 状态下做 USB 调用（~8000 次/s），
  `onRecv` 每帧取锁两次 —— 属可优化项。
- 手柄：左摇杆上推=+vx 前进、右摇杆左推=+wz 左转(CCW)，vy 恒 0，量程 vx±1.0 m/s、wz±1.0 rad/s；B 键急停；Ctrl+C 急停。
- 站立前冲补偿 `CMD_BIAS_VX = −0.05`（Ex36/Ex37/Ex51/Ex53 + `MotionController::cmd_bias_vx`）：抵消策略 wheel action 正向偏置。⚠️ 其绝对值必须 < 训练 `turn_lin_threshold`(0.1)，否则退出纯 yaw gate 变扭腿。
- 🔴 **2026-10-17 IMU 安装补偿的四元数乘法顺序修好了**（现场："yaw 和 pitch 是反的、roll 正常"）。
  实际安装 = **X 前、Y 右、Z 下** ⇒ 传感器系相对机体系是 `M = diag(1,−1,−1)`（绕 X 180°），
  `q_M = (0,1,0,0)`。**向量与旋转的变换方式不同**：
  · 向量（gyro）：`v_body = M·v_sensor` ⇒ `(gx, −gy, −gz)` ✓ 一直是对的
  · 旋转（quat）：`q_body = q_raw ⊗ q_M` ⇒ **右乘** `(w,x,y,z)→(−x, w, z, −y)`
  · 旧实现写的是左乘 `q_M ⊗ q_raw`（= 对旋转做共轭），效果恰好是 **roll 不变、pitch/yaw 取反**
    —— 与现场症状逐项吻合。数值验证：pitch+10 → 旧 −10/新 +10；yaw+30 → 旧 −30/新 +30；roll 两者一致。
  ⚠ 影响很大：`projected_gravity` 用这个 quat ⇒ **pitch 反了会直接污染策略的姿态观测**。
  `IMU_MOUNT=up|down_x` 环境变量仅作调试用；安装方向本来就该是 `Z_DOWN_X`。
- IMU（维特 HWT606，`/dev/ttyUSB0`，安装 `Z_DOWN_X`，115200）：`base_ang_vel`=gyro（机体系 rad/s）；`projected_gravity`=world2self(quat,[0,0,−1])。放平判读 pgr≈(0,0,−1)；右倾→pgr.y 变负；开机需机身水平（水平校准基准）。
- ⚠️ IMU 串口：`/dev/ttyUSB0` 曾被 Ubuntu **brltty 盲文服务抢占**（`PRODUCT==1a86/7523`）。已 `systemctl stop/disable/mask brltty` 与 `brltty-udev` 修复，勿再启用。
  **2026-10-16 复核**：两者 `masked`+`inactive` ✓；`/usr/lib/udev/rules.d/85-brltty.rules:293` 仍匹配 CH340、但 `brltty_usb_run` 标签唯一动作是 `ENV{SYSTEMD_WANTS}+="brltty-udev.service"` ⇒ 服务已 mask，**空操作**，brltty 彻底排除。
  （另：FACT.md 早前记的"CH340 udev MODE=0666 规则"在 `/etc/udev/rules.d` 里**并不存在**；不影响使用 —— 用户 `bruce` 在 `dialout` 组，且 snapd 规则对 `1a86:7523` 设了 `ID_MM_DEVICE_MANUAL_SCAN_ONLY=1` 挡住 ModemManager 探测。）
- 🔴 **2026-10-16 IMU 掉了（真机故障，不是软件）**：IMU 是 **CH340 USB 转串口，挂 USB 端口 1-4 → `/dev/ttyUSB0`**。
  时间线：`10-13 19:06:55` 枚举成功（`ch341 1-4:1.0 … attached to ttyUSB0`）→ **`10-13 19:18:10` `device disconnected`** → 本次开机（`10-16 20:14:49`）**整个周期无任何 ttyUSB/ch341 记录** → `10-16 22:07` 同一端口 1-4 插上后 `device descriptor read/64, error -71`(EPROTO) ×4 → `not accepting address` → 内核放弃。
  ⇒ **描述符阶段就失败 ⇒ udev/用户态根本没参与**，属线材/接头/供电/USB 口/CH340 模块的物理层问题。
  排查命令：`lsusb | grep -i 1a86`（应见 CH340）、`journalctl -k -f`（拔插时看），自检工具 **`tool/check_imu.py`**。
  ⚠️ **达妙 CAN 适配器是 `ttyACM*`（cdc_acm），不是 IMU**；内核里 `cdc_acm: probe of 1-x:1.3 failed with error -16` 是 SDK libusb 抢占接口导致的 EBUSY，**每次跑程序都会打，属正常**。
- ⚠️ **IMU 缺失时 RL 示例只打印 WARN 然后继续跑**（`ex_rl.cpp` 多处 "gyro/quat 用默认值（机器人会失控，务必急停）"）：姿态观测退化成**单位四元数 = 假设机身完全水平** ⇒ 策略的主动平衡信号是假的。**IMU 没修好之前不要跑 RL 示例**（Ex63 被动读不受影响，它会提示"机身姿态按水平处理"）。
- ⚠️ `ImuDevice::Initialize()` **只判 `open()` 成功，不验证有没有有效数据帧** ⇒ "IMU 有"不等于数据在流（`tool/check_imu.py` 就是补这个）。串口路径在 8 处硬编码 `/dev/ttyUSB0`。
- ⚠️ 代码教训：`rl::world2self`/`build_observation` 要求 quat 是**连续 float[4]**。写 IMU 读取时统一用数组 + `GetQuat(quat[0],...)`，勿用独立局部变量地址。
- 控制台日志分类：`include/common/log_control.h` 的 `LogCat`（SYSTEM/MOTOR/RL/IMU/WHEEL/CAN/DIAG）+ `LOG_SWITCH[]`；CSV 落盘开关 `include/common/motor_logger.h` 的 `LogFileSwitch`；S2R 遥测 `include/common/s2r_recorder.h`。
- Python 工具（`tool/`）：`export_policy.py`（ckpt → `policy_weights.h`/`policy_test_ref.h`）、`compare_sim2real.py`（sim `--record` CSV vs 真机 `log/rl_*.csv` 按 `wall_ms` 对齐）、`friction_id_offline.py`（Ex54 落盘 → fc/fv 回归，含 `--demo` 自测）、`verify_friction_ff.py`、`plot_rlrun.py`、`plot_motor_torque.py`、`plot_joint_torque.py`。
- 🗄️ 轮子乱转根因（2026-08-21 Example36 诊断锁定，已修复存档）：起立目标 `STAND_*` 与 RL 目标 `DEFAULT_POSE` 跳变 → 腿猛动带轮子 → 轮速冲高 → 制动饱和 → 污染策略观测 → 发散。修复：起立目标改用 `urdf_to_status(DEFAULT_POSE)` 消除跳变。

## 2026-09 变更要点
- 09-01 `463d230` 腿摩擦前馈 `fc·tanh(τ_pd/2)+fv·dq` + 电机扭矩命令限幅（当时 Hip/Thigh 110、Calf 200、Wheel 52）；`72200b0` Example54 吊装摩擦辨识；`a723bb3` 注释与文档对齐代码现状。
- 09-03 `ada57ff` 权重同步 iteration_2100。
- 09-05 `f10a2f5` 稳定版存档（标定与扭矩修正 / S2R 遥测记录）；`5c4b30a` 摩擦前馈高频化 500Hz（`SetLegTauFFOverride`，Ex56 A/B 腿跟踪误差 −46%）。
- 09-07 `0544f6c` Ex37 遥操作行走稳定（设为激活示例）；`0ee431f` gait_phase 交错→分组（对齐训练）。
- 09-11 `3039927` iteration_3500；09-12 `33b672e` iteration_4350；09-15 `b61216e` 回退到 iteration_2100；09-17 `0d0257c` iteration_5350；09-22 `98ef8ea` iteration_9754（当前）。
- 09-13 `bfadc76` 新增 Ex57 单腿零位对照；`6546688` 真机参数调整（腿重力前馈清零 / 轮软限位 30Nm / Ex37 量程 0.7）；`88a64e1` sim2sim `--wheel_gate`。

## 2026-10 变更要点
- 10-02 `65d7a5e` 接入 standstep_s4/iteration_10000（站立/原地转向）+ Example61 + 策略变体开关；`ebafe11` 对比序列改由手柄 Y 键触发（上升沿检测）。
- 10-04~05 PACE 调研与方案：`e27b19f` 开源框架 sim2real gap 检索、`a115bbe` 复现方案、`a4c8dc1`/`f4643ac` 回填论文未给项、`c565295`/`15c4a3e` Phase 0 双仿真器协议与可比性核对、`44558fc` 资产同源锁定 + P0 阻塞（编译模型丢 26.6 kg）、`f47e73b`/`a8af6b9` Isaac USD 实测归因。
- 10-06 `6329cd2` Phase 0 正式拟合完成；`84e1a9b` Example62 真机采集 + 流程文档；`69da793` 修坐标系 bug（下发 `urdf_to_status` / 记录 `status_to_urdf`）；`cc1318e` 轮子改不使能 + 胶带物理固定。
- 10-06 `56d89a6`（原 `stable`）**运行时三变体**（9754/10000/5350 同时编译）+ 默认 **5350 演示/稳定策略** + Example37 强制 5350 + 恢复 `weights/iteration_5350.pkl` + `ThreadManager` 绝对 deadline 网格 + `LoopPacer` + Ex61 B 键改优雅趴下。见 `STABLE.md`。
- 10-07 `a96a4d3` armature 改逐关节实测基线；`6aca882` 修正远端质量并消除 sim2sim 与训练模型的连杆质量不一致。
- 10-08 `debd015`→`18d0210` 重算 hip/thigh/calf 惯量后又**回退髋连杆改动**（原 CAD 值正确，HFE 电机在 HAA 轴上）。
- 10-08 **反馈链路 100 ms 攒批定位**（`e4f9ad4`：垫片 + 自检 + SCHED_FIFO 告警 + RXDIAG 探针）——见 §反馈链路；同日 Example62 起立改线性插值 + 静置 5 s、PD 取部署值 250/4、400 Hz deadline 等距节拍（`4dad2f7`，真机 −0.003%）、新增 `tool/pace_qc.py`。
- 10-12 激活示例切到 Example37（`37ad2d2`），随后 `ca9486e` **合并 `stable` 进 `develop`**（冲突仅 `main.cpp`，Ex30 三套权重回归 1.67e-6 / 4.29e-6 / 2.38e-6 全通过）。

## 本次审查修复（2026-09-29）
1. `dogurdf_sim2sim_deploy/run_sim2sim.sh`：默认 checkpoint → `../weights/iteration_9754.pkl`（与真机同权重），支持 `SIM2SIM_CKPT` 覆盖。
2. `src/motor/ele_motor.cpp`：修复**参数回帧二次标定** —— 单寄存器回帧原先对 `position/velocity/torque` 三者整体再标定一次（符号被翻回 / offset 重复叠加），现只标定被更新的那个字段；`MOTOR_OR_torque` 原先**完全没标定**，现补上；日志 raw 值改为在标定前捕获。
3. `include/motor/motor_calibration.h`：按字段标定 helper `ApplyMotorCalibrationPos/Vel/Torque` 启用，`ApplyMotorCalibration` 改为其组合（配合第 2 条）。
4. `include/motor/ele_motor.h`：删除死成员 `state_mutex`（全仓无任何使用，实际加锁为 `MotorManager::m_motor_mutex`）。
5. `include/strategy/rl_controller.h` + `src/strategy/rl_controller.cpp`：删除死代码簇 `wheel_torque()`、`WHEEL_FF[4][2]`、`WHEEL_FF_ENABLE`、`WHEEL_SOFT_LIMIT_*`、`WHEEL_TORQUE_LIMIT`、`LEG_TORQUE_LIMIT`（历史数值见上文「轮控安全」节）。
6. `include/app/examples/ex_diag.h` + `src/app/main.cpp`：删除 `Example55_SingleLegLimitMeasure` 的声明与被注释调用（该示例从未实现，取消注释即链接失败）。
7. `src/app/main.cpp`：删除未使用的全局 `static RobotApp g_app;`（其析构会访问已销毁的 `MotorManager` 单例，属静态析构顺序 UB）及随之无用的 `#include "runtime/robot_app.h"`。
8. bug 修复：`can_device.cpp` 的 `DWORD` 用 `%d` 打印（改 `%lu`）；`log_control.h` 注释里的 `/*` 触发 `-Wcomment`；`ex_rl.cpp` 未使用 typedef、`ex_diag.cpp` 未使用变量 `POS_LIMIT`、`ex_basic.cpp` 未使用变量 `dt`；`MotionController` 三个插值函数在 `mm_==nullptr` 或 `total<=0` 时会崩 / 产生 NaN（加保护）；`Usb2CanTransport::recv` 用 `operator[]` 会给未打开通道凭空建条目（改 `find`）；`examples_common.cpp` 的 `poll_key` 读方向键时字节分次到达会丢键（改为带缓冲的状态解析）；`types.h` 的 `#endif` 注释与宏名不符。
9. `include/motion/robot_calibration.h`：修正与代码不符的注释（θ1 上限 15°、"仍压在 0 边界"等），以及引用已删除 Example55 的措辞。
10. 仍**保持原值不变、仅标注**的两处冲突（安全相关，⚠️ **待现场确认**）—— 见上文 `JOINT_IMPEDANCE[..][THIGH].tau_ff`（代码 `+5.0f` / 注释与 `6546688` 写 `−5`）与 `UPPER_LIMIT_THETA1_DEG`（代码 `15.0f` / 旧注释 `+30°`）。

## 注意
- `PLAN.md`（12 电机）与 `TODO.md` 滞后于代码（实际 16 电机）；`TODO.md` 列的 Bug 1~5 多已在代码中修复。
- 零位偏移唯一真值来源是 `MOTOR_CALIBRATION[].pos_offset`；`robot_calibration.h` 直接引用它，勿再手抄字面量。
- 训练权威 = `RL_Train/code`（非 `dogurdf_sim2sim_deploy`，后者是历史快照）。
- `RobotDog` 类仍未实现；`include/runtime` 的 `state_calc`/`monitor` 预留线程至今未实现；`RobotApp` 当前无调用者（示例各自建局部 `ThreadManager`）。
- ⚠️ **sim2sim 与真机现在不是同一个策略**：`run_sim2sim.sh` 默认仍是 `iteration_9754`，而真机 Ex37 用 **5350** ⇒ 对比必须 `SIM2SIM_CKPT=../weights/iteration_5350.pkl`，否则结论无效。
- ⚠️ **SCHED_FIFO 从未生效**（本机 `ulimit -r`=0）：500 Hz 收发线程一直跑在 CFS 上。要用 `limits.conf` 的 `rtprio`；**别用 setcap**（置 `AT_SECURE` 会让 `LD_PRELOAD` 垫片失效）。
- ⚠️ **两处"文档 vs 代码"的悬案仍保持原值、仅标注**：`JOINT_IMPEDANCE[..][THIGH].tau_ff`（代码 `+5.0f` / 注释与 `6546688` 写 `−5`）、`UPPER_LIMIT_THETA1_DEG`（代码 `15.0f` / 旧注释 `+30°`）——上真机前人工确认。
