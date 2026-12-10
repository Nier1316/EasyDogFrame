// ===== RL/前馈/延迟辨识示例 25,30-32,35-38 =====
// 由原单文件 example.cpp 示例拆包而来（现拆到 src/app/examples/），公共 helper 见 app/examples_common.h
//
// ---- RL 示例（25 策略控制 / 30 链路验证 / 36 站立 / 37 遥操作 / 51-53 流程）的权重来源 ----
// 多套策略权重**同时编译进程序**（见 policy_set.cpp），均由 tool/export_policy.py 从
// weights/*.pkl 导出。示例在进入 RL 前用 rl::SetPolicyVariant() 选自己那一套：
//   Example37 → POLICY_DOGURDF_DEMO45X2_S45_8650（默认；RL_POLICY=9/10 选 velocity_v2 HIM 变体）；
//   Example61 → POLICY_STANDTURN_10000（站立/原地转向）。
//   HIM 变体（9/10）只有走 MotionController（Ex37/Ex61）才会在线估计 obs[0:3]；
//   Example25/36 等手写循环不跑 HIM，不要给它们选 HIM 变体。
// 换权重流程：export_policy.py（--ckpt 指定，--out-weights 指定变体头）→ 重新编译 →
// 跑 Example30 做 MLP 数值回归门（同时核对全部 REF_OBS/REF_ACTION；HIM 闭环跑 bin/policy_selftest）。
#include "app/examples/ex_rl.h"
#include "app/examples_common.h"
#include "motion/motion_controller.h"
#include "transport/canet_transport.h"
#include "transport/usb2can_transport.h"
#include "motor/motor_manager.h"
#include "motor/motor_calibration.h"
#include "runtime/thread_manager.h"
#include "common/motor_logger.h"
#include "common/log_control.h"
#include "common/s2r_recorder.h"
#include "common/s2r_dataset.h"   // 统一 500Hz 数据集（可选，见 RECORD_DATASET）
#include "motion/robot_calibration.h"
#include <cstdio>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <thread>
#include <chrono>
#include <ctime>

using logctl::LogCat;
#include "strategy/rl_controller.h"
#include "strategy/mlp.h"
#include "strategy/policy_set.h"        // 运行时策略权重（多套都编译进来）
#include "strategy/imu_device.h"
#include "strategy/xbox_controller.h"
#include <termios.h>
#include <fcntl.h>
#include <poll.h>

void Example25_RLPolicyControl() {
    printf("\n========== Example 25: RL Policy Control (dogurdf) ==========\n");
    printf("[INFO] 50 Hz RL 循环，Ctrl+C 急停（失能所有电机）\n");
    printf("[INFO] 零位对齐已做（L形测量）：观测/动作经 rl::CONV_* 转 URDF 约定\n");
    printf("[INFO] 数值为近似，低增益验证后微调；Ctrl+C 急停\n\n");

    const int HZ = 50;  // 与训练一致（CONTROL_DT = 0.02 s）

    // ---- 初始化电机 ----
    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    // CAN1 显式换达妙 USB2CAN（需 udev 0666 + 波特率 1M 匹配电机总线；
    // 其余 3 路走 motor_manager.cpp 的默认后端 USB2CAN）
    motor_mgr.SetChannelTransport(1, &Usb2CanTransport::GetInstance());
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // 预写固件模式：腿 IMPEDANCE + 轮 SPEED（固件阻抗忽略 vel_des，轮速度控制走 SPEED）
    for (int cp = 0; cp < 4; cp++) {
        for (int mi = 1; mi <= 3; mi++) {
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
        }
        motor_mgr.SetControlMode(cp, 4, SPEED);
    }
    usleep(100000);

    // 使能 16 电机
    for (int cp = 0; cp < 4; cp++) {
        for (int mi = 1; mi <= 4; mi++) {
            motor_mgr.EnableMotor(cp, mi);
        }
    }
    usleep(200000);

    // ---- 初始化 IMU（可选）----
    ImuDevice imu;
    // 实际安装：Z 轴朝下、绕 X 轴翻面（X 不变，Y/Z 反向）
    imu.SetMount(ImuMount::Z_DOWN_X);
    const char* imu_port = "/dev/ttyUSB0";
    bool imu_ok = imu.Initialize(imu_port, 115200);
    if (!imu_ok) {
        printf("[WARN] IMU 打开失败 (%s)，gyro/quat 用默认值（机器人会失控，务必急停）\n",
               imu_port);
    }

    // ---- 手柄速度命令（可选；映射对齐 sim2sim.py 的 GamepadReader）----
    XboxController controller;
    bool pad_ok = controller.Initialize();
    if (!pad_ok)
        printf("[WARN] 手柄未连接，cmd 保持原地站立；接入后需重启程序生效\n");

    // ---- 起立到真机实测站立指令角（CAN order，12 腿关节）----
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }
    float start_pos[12];
    for (int leg = 0; leg < 4; leg++) {
        for (int j = 0; j < 3; j++) {
            start_pos[leg * 3 + j] = motor_mgr.GetStatus(leg, j + 1).position;
        }
    }

    printf("[INFO] 起立中...\n");
    const int STAND_FRAMES = 500;  // 500 / 50 Hz = 10 s
    for (int f = 0; f <= STAND_FRAMES; f++) {
        if (g_rl_stop) break;
        float t = (float)f / STAND_FRAMES;
        for (int leg = 0; leg < 4; leg++) {
            for (int j = 0; j < 3; j++) {
                float pos = start_pos[leg * 3 + j]
                          + (stand_q[leg * 3 + j] - start_pos[leg * 3 + j]) * t;
                motor_mgr.SendImpedance(leg, j + 1, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
            motor_mgr.SendSpeed(leg, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);  // 轮 0 速弱增益（SPEED 软启动）
        }
        usleep(1000000 / HZ);
    }
    printf("[INFO] 起立完成，进入 RL 循环\n");

    // ---- RL 主循环（50 Hz）----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）

    float last_action[16] = {0.0f};
    float wheel_v_lp[4] = {0.0f, 0.0f, 0.0f, 0.0f};   // 轮速目标低通状态（SPEED 下发前平滑）
    // 速度命令量程，与 sim2sim.py GamepadReader 默认一致（max_vx=1.0, max_vyaw=1.0）
    const float MAX_VX = 1.0f;   // m/s
    const float MAX_WZ = 1.0f;   // rad/s
    // 初始原地站立；手柄接入后每步由摇杆覆盖（左摇杆Y=前进, 右摇杆X=偏航, B=急停）
    float cmd[3] = {0.0f, 0.0f, 0.0f};
    int step = 0;

    printf("[INFO] RL 循环启动，Ctrl+C 急停\n");
    while (!g_rl_stop) {
        // 1) 读 16 电机（CAN order，标定后 = 指令角）
        float pos_can[16], vel_can[16];
        for (int cp = 0; cp < 4; cp++) {
            for (int mi = 1; mi <= 4; mi++) {
                MotorStatus st = motor_mgr.GetStatus(cp, mi);
                int mjx = cp * 4 + (mi - 1);
                pos_can[mjx] = st.position;
                vel_can[mjx] = st.velocity;
            }
        }

        // 2) CAN order -> policy order -> URDF 约定。
        //    真机 GetStatus 角用电机标定约定，与策略训练用的 URDF 约定存在
        //    每关节符号/偏移差异（大腿符号相反），经 rl::CONV_* 转成 URDF 约定，
        //    策略观测/动作才能与训练一致。
        float pos_policy[16], vel_policy[16];
        for (int i = 0; i < 16; i++) {
            pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
            vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
        }

        // 3) 读 IMU
        float gyro[3] = {0.0f, 0.0f, 0.0f};
        float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
        if (imu_ok) {
            imu.GetGyro(gyro[0], gyro[1], gyro[2]);
            imu.GetQuat(quat[0], quat[1], quat[2], quat[3]);
        }

        // 3.5) 手柄速度命令（对齐 sim2sim.py GamepadReader）：
        //      左摇杆上推 = +vx 前进；右摇杆左推 = +wz 左转(CCW)；vy 恒 0；B 键急停
        if (pad_ok) {
            controller.Poll();
            const XboxState& st = controller.GetState();
            cmd[0] = -st.left_stick_y  * MAX_VX;
            cmd[1] =  0.0f;                              // vy 恒 0，与训练一致
            cmd[2] = -st.right_stick_x * MAX_WZ;
            if (st.b) {
                printf("[WARN] 手柄 B 键急停\n");
                g_rl_stop = 1;
            }
        }

        // 4) 观测 -> 推理 -> 下发
        float obs[64];
        rl::build_observation(gyro, quat, pos_policy, vel_policy,
                              last_action, cmd, step, obs);
        float action[16];
        rl::mlp_forward_clipped(obs, action);

        for (int cp = 0; cp < 4; cp++) {
            for (int mi = 1; mi <= 4; mi++) {
                int mjx = cp * 4 + (mi - 1);
                int p = rl::CAN_TO_POLICY[mjx];
                if (mi <= 3) {
                    // 动作目标角是 URDF 约定，转回真机 GetStatus 约定再下发
                    float q_target = rl::urdf_to_status(rl::leg_pos_target(action[p], p), p);
                    // 扭矩前馈：JOINT_IMPEDANCE.tau_ff（重力）+ 腿摩擦前馈（库仑）
                    const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                    // 摩擦前馈已由 500Hz SendOnce override 实时叠加（EnableRlFrictionFF），
                    // 此处只发常量重力前馈，避免 20ms 旧值双份。
                    float tau_ff = ip.tau_ff;
                    motor_mgr.SendImpedance(cp, mi, q_target, 0.0f,
                                            rl::LEG_KP, rl::LEG_KD, tau_ff);
                } else {
                    int w_idx = p - rl::NUM_LEG_JOINTS;   // POLICY 轮索引 12..15 → 0..3
                    // 轮子：SPEED 固件速度环（2026-08-29 迁移）。固件阻抗忽略 vel_des 实测轮
                    // 不动，速度控制改走 SendSpeed(vel/kvp/ki)，固件内部 1kHz 闭环。
                    // 目标速度一阶低通抑制推杆/松杆 cmd 骤变振荡（τ≈100ms @50Hz）。
                    float tv_raw = rl::WHEEL_VEL_SCALE * action[p];
                    wheel_v_lp[w_idx] += rl::WHEEL_CMD_ALPHA * (tv_raw - wheel_v_lp[w_idx]);
                    // 轮速目标：低通后原样执行（死区已弃用，见 rl_controller.h WHEEL_CMD_DEADZONE）
                    float cmd_v = wheel_v_lp[w_idx];
                    // 站立门控：无移动指令时轮子强制静止（策略站立时后轮常有正 action，真机会精确执行成溜车）
                    if (fabsf(cmd[0]) < rl::WHEEL_CMD_MOVE_THR && fabsf(cmd[2]) < rl::WHEEL_CMD_MOVE_THR)
                        cmd_v = 0.0f;
                    motor_mgr.SendSpeed(cp, mi, cmd_v, rl::WHEEL_KVP, rl::WHEEL_KVI);
                }
            }
        }

        // 5) 更新 last_action
        for (int i = 0; i < 16; i++) {
            last_action[i] = action[i];
        }

        // 6) 跌倒检测（重力投影 z > -0.34 ≈ 70° 倾斜）
        if (obs[8] > -0.34f) {
            printf("[WARN] 跌倒检测触发 (proj_grav_z=%.2f)，急停\n", obs[8]);
            break;
        }

        step++;
        usleep(1000000 / HZ);
    }

    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);

    // ---- 清理：失能 + 停线程 ----
    printf("[INFO] 正在失能...\n");
    for (int cp = 0; cp < 4; cp++) {
        for (int mi = 1; mi <= 4; mi++) {
            motor_mgr.DisableMotor(cp, mi);
        }
    }

    imu.Shutdown();
    controller.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] Example25 完成\n");
}

// ================= 示例 30：RL 策略链路离线验证（不碰 CAN） =================
// 用导出工具生成的 REF_OBS/REF_ACTION 验证 MLP 权重与推理、观测构建 vs sim2sim.py。
// 纯 CPU，不初始化 CAN、不使能电机。
void Example30_RLPolicyLinkTest() {
    printf("\n========== 示例 30：RL 策略链路离线验证 ==========\n");
    printf("[INFO] 不碰 CAN。全部十一套权重各用 REF_OBS(64) 跑 mlp_forward，对比 REF_ACTION(16)。\n");

    // 1) MLP 前向 vs 参考输出（九套变体都验：0=9754 / 1=10000 / 2=5350 / 3=8001 /
    //    4=9002 / 5=1500_legacy / 6=pace_stg4_6503 / 7=pace_s45_6800 / 8=demo45x2_s45_8650 /
    //    9=velocity_v2_s45_5000 / 10=velocity_v2_s52_7350）
    bool all_ok = true;
    for (int vid = rl::POLICY_SMALLLIFT_9754; vid < rl::POLICY_VARIANT_COUNT; vid++) {
        const rl::PolicyWeights& w = rl::PolicyOf(vid);
        rl::SetPolicyVariant(vid);

        float act[16];
        rl::mlp_forward(w.ref_obs, act);

        float max_err = 0.0f;
        int   max_idx = -1;
        for (int i = 0; i < rl::ACTION_DIM; i++) {
            float e = std::fabs(act[i] - w.ref_action[i]);
            if (e > max_err) { max_err = e; max_idx = i; }
        }
        const bool ok = max_err < 1e-3f;
        all_ok = all_ok && ok;

        printf("\n  [变体 %d] %s\n", vid, w.name);
        printf("    mlp_forward(REF_OBS) vs REF_ACTION：最大绝对误差 = %.6e（%s，idx=%d）\n",
               max_err, ok ? "通过" : "失败", max_idx);
        if (!ok) {
            for (int i = 0; i < rl::ACTION_DIM; i++)
                printf("      a[%2d]  got=%.6f  ref=%.6f\n", i, act[i], w.ref_action[i]);
        }
    }
    printf("\n    %s\n", all_ok
        ? "  [OK] 全部 MLP 权重与网络结构均正确（HIM 闭环见 bin/policy_selftest）"
        : "  [FAIL] 权重/结构有问题，需用 tool/export_policy.py 重新导出");

    // 恢复编译期默认变体，避免影响本示例后续（观测样本）与同进程其它逻辑
    rl::SetPolicyVariant(POLICY_VARIANT);

    // 2) 观测构建样本（固定输入），供与 Python sim2sim._build_observation 比对。
    //    这里 gyro 用机体系，quat 用单位四元数（机身水平），pos/vel 全 0（=default 附近）。
    float gyro[3] = {0.1f, -0.2f, 0.3f};
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float pos[16], vel[16];
    for (int i = 0; i < 16; i++) { pos[i] = 0.0f; vel[i] = 0.0f; }
    float la[16] = {0.0f};
    float cmd[3] = {0.3f, 0.0f, 0.1f};
    float obs[64];
    rl::build_observation(gyro, quat, pos, vel, la, cmd, 10, obs);
    printf("\n  build_observation 样本输出（gyro=[0.1,-0.2,0.3], quat=单位, pos/vel=0, step=10）:\n");
    for (int i = 0; i < 64; i += 8) {
        printf("    obs[%2d..%2d] = %.6f %.6f %.6f %.6f | %.6f %.6f %.6f %.6f\n",
               i, i + 7, obs[i], obs[i + 1], obs[i + 2], obs[i + 3],
               obs[i + 4], obs[i + 5], obs[i + 6], obs[i + 7]);
    }

    printf("\n[INFO] 示例30 完成（未初始化 CAN）。\n");
    fflush(stdout);
}

// ================= 示例 31：RL 零位对齐（摆腿读角，不使能电机） =================
// 目的：测量"仿真默认姿态"对应的真机标定后指令角，填入 rl::DEFAULT_POSE。
// 做法：不使能电机（零扭矩，可自由摆腿），周期发 MOTOR_OR_angle 读参数帧，
//       GetStatus 返回标定后指令角。用户手动把每只脚（轮轴心）摆到仿真默认
//       足端位置，从显示中读取各关节角。
// 仿真默认足端（body 系，轮轴心，来自 dogurdf sim2sim/MJCF）：
//   FL/FR = (±0.267, ±0.2558, -0.3364)  RL/RR = (-0.386, ±0.2558, -0.3364)
// 注意：DEFAULT_POSE 只需 12 个腿关节角（轮子在策略 obs 里不参与 joint_pos_rel），
//       轮子填 0。40 秒窗口，每 0.5s 刷新显示，结束时打印最终候选数组。
void Example31_RLZeroAlign() {
    printf("\n========== 示例 31：RL 零位对齐 + 关节范围扫描 ==========\n");
    printf("[INFO] 不使能电机（零扭矩），用读参数帧读位置。电机驱动须供电。\n");
    printf("[INFO] 自动记录每个关节的 min/max：来回掰各关节到机械极限，程序帮你记。\n");
    printf("[INFO] 也可顺带把脚摆到仿真默认足端位置读角（DEFAULT_POSE 候选）。\n");
    printf("[INFO] 90 秒窗口，每 0.5s 刷新。\n\n");

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");   // 只需接收线程解包读参回帧
    sleep(1);

    // 仿真默认足端目标（body 系，轮轴心）
    const float target[4][3] = {
        { 0.267f,  0.2558f, -0.3364f},   // FL
        { 0.267f, -0.2558f, -0.3364f},   // FR
        {-0.386f,  0.2558f, -0.3364f},   // RL
        {-0.386f, -0.2558f, -0.3364f},   // RR
    };
    const char* legname[4] = {"FL", "FR", "RL", "RR"};

    printf("仿真默认足端目标（body 系，轮轴心，米）:\n");
    for (int leg = 0; leg < 4; leg++)
        printf("  %s: (%.3f, %.3f, %.3f)   相对髋: (%.3f, %.3f, %.3f)\n",
               legname[leg], target[leg][0], target[leg][1], target[leg][2],
               target[leg][0] - LEG_MOUNT[leg][0],
               target[leg][1] - LEG_MOUNT[leg][1],
               target[leg][2] - LEG_MOUNT[leg][2]);
    printf("\n[操作] 逐腿摆到目标位置，读显示中的关节角并记录。\n");
    printf("       髋X轴/大腿/小腿电机驱动供电即可，不必使能（零扭矩）。\n\n");
    fflush(stdout);

    using clk = std::chrono::steady_clock;
    auto t_start = clk::now();
    int ms_since = 0;
    int quiet_cnt = 0;   // 连续无响应计数（判断电机驱动是否供电）
    float min_pos[16], max_pos[16];
    bool have_reading = false;

    while (true) {
        int elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            clk::now() - t_start).count();
        if (elapsed >= 90000) break;

        // 周期读 16 电机角度（读参数帧，非使能控制帧）
        float pos_can[16];
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++)
                motor_mgr.ReadParam(cp, mi, MOTOR_OR_angle);
        usleep(60000);   // 等回帧（10ms 地板 × 串行，16 帧约需 160ms，取 60ms 偏紧——多轮后跟上）

        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++)
                pos_can[cp * 4 + (mi - 1)] = motor_mgr.GetStatus(cp, mi).position;

        // 更新 min/max
        if (!have_reading) {
            for (int i = 0; i < 16; i++) min_pos[i] = max_pos[i] = pos_can[i];
            have_reading = true;
        } else {
            for (int i = 0; i < 16; i++) {
                if (pos_can[i] < min_pos[i]) min_pos[i] = pos_can[i];
                if (pos_can[i] > max_pos[i]) max_pos[i] = pos_can[i];
            }
        }

        // 无响应检测：若全部 ≈0 且长时间不变，提示驱动可能断电
        bool any = false;
        for (int i = 0; i < 16; i++) if (std::fabs(pos_can[i]) > 1e-4f) any = true;
        if (!any) quiet_cnt++;
        else quiet_cnt = 0;

        // 显示（每 0.5s 刷一次：当前值 + min/max 范围）
        ms_since += 60;
        if (ms_since >= 500) {
            ms_since = 0;
            int remain = (90000 - elapsed) / 1000;
            printf("\r[剩 %3ds] 当前: ", remain);
            for (int leg = 0; leg < 4; leg++) {
                int base = leg * 4;
                printf("%s(h%6.1f t%6.1f c%6.1f w%6.1f)  ",
                       legname[leg],
                       rad2deg(pos_can[base + 0]), rad2deg(pos_can[base + 1]),
                       rad2deg(pos_can[base + 2]), rad2deg(pos_can[base + 3]));
            }
            printf("\n         范围: ");
            for (int leg = 0; leg < 4; leg++) {
                int base = leg * 4;
                printf("%s[h%5.1f..%5.1f t%5.1f..%5.1f c%5.1f..%5.1f]  ",
                       legname[leg],
                       rad2deg(min_pos[base + 0]), rad2deg(max_pos[base + 0]),
                       rad2deg(min_pos[base + 1]), rad2deg(max_pos[base + 1]),
                       rad2deg(min_pos[base + 2]), rad2deg(max_pos[base + 2]));
            }
            printf("\n");
            fflush(stdout);
        }
        if (quiet_cnt >= 5) {
            printf("\n[WARN] 连续多轮读不到位置（全 0）。确认电机驱动已供电、CAN 正常。\n");
            quiet_cnt = 0;
        }
    }

    // ---- 结束时打印关节范围扫描结果 + DEFAULT_POSE 候选 ----
    printf("\n\n========== 关节范围扫描结果（机械真实限位，deg）==========\n");
    for (int leg = 0; leg < 4; leg++) {
        int base = leg * 4;
        printf("  %s: hip[%7.1f, %7.1f]  thigh[%7.1f, %7.1f]  calf[%7.1f, %7.1f]\n",
               legname[leg],
               rad2deg(min_pos[base + 0]), rad2deg(max_pos[base + 0]),
               rad2deg(min_pos[base + 1]), rad2deg(max_pos[base + 1]),
               rad2deg(min_pos[base + 2]), rad2deg(max_pos[base + 2]));
    }
    printf("\n对照项目旧限位(deg): hip[-60,0] thigh[-70,90] calf[60,180]\n");
    printf("对照 URDF 限位(deg): hip[-34.4,34.4] thigh[-40.1,100.3] calf[-57.3,20.1]\n");

    float pos_can[16];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            pos_can[cp * 4 + (mi - 1)] = motor_mgr.GetStatus(cp, mi).position;

    printf("\n========== 当前快照：DEFAULT_POSE 候选（POLICY order, rad）==========\n");
    printf("（12 腿关节 FL,FR,RL,RR 各 hip/thigh/calf，轮子=0；把每腿摆到目标足端后读）\n");
    printf("const float DEFAULT_POSE[16] = {\n");
    for (int p = 0; p < 16; p++) {
        float v = 0.0f;
        // p 是 **POLICY** 序号（下面 legname[p/3] 也按 policy 分组），要取它的 CAN 反馈
        // 必须用 POLICY_TO_CAN[p]（policy→can）。
        // ⚠ 2026-09-30 修的既有 bug：这里原写作旧名 POLICY_TO_MJX[p]（= 现 CAN_TO_POLICY，
        //   返回的是 policy 序号），等于"用 policy 序号去索引 pos_can"，从 p=3(FR-hip) 起
        //   读到的都是别的电机 —— 打印出的 DEFAULT_POSE 候选只有 FL 是对的。
        //   （DEFAULT_POSE 实际由 urdf_to_status 推导、四腿对称，未被该 bug 污染。）
        if (p < 12) v = pos_can[rl::POLICY_TO_CAN[p]];
        printf("    %.4ff,", v);
        if ((p + 1) % 3 == 0) printf("    // %s\n", legname[p / 3]);
        else if ((p + 1) % 4 == 0) printf("\n");
    }
    printf("};\n");

    thread_mgr.stop_thread("motor_receive");
    motor_mgr.Stop();
    printf("\n[INFO] 示例31 完成（未使能任何电机）。\n");
    fflush(stdout);
}

// ================= 示例 32：RL 默认姿态验证（命令到 DEFAULT_POSE，低增益） =================
// 目的：在跑完整 RL 循环前，验证 GetStatus↔URDF 转换是否正确——命令 16 电机
//      到 rl::DEFAULT_POSE（URDF 仿真默认，经 urdf_to_status 转回真机指令角），
//      低增益缓慢到位，确认能摆出仿真默认站姿、各关节方向正确。
// 增益：kp=150/kd=20（与 RL 起立一致），5s 慢插值；若姿态异常可立即 Ctrl+C。
void Example32_RLPoseCheck() {
    printf("\n========== 示例 32：RL 默认姿态验证 ==========\n");
    printf("[INFO] 命令 16 电机到 DEFAULT_POSE（经转换），kp=150/kd=20，5s 慢到位。\n");
    printf("[INFO] 预期：摆出仿真默认站姿（脚在默认位置）；异常立即 Ctrl+C。\n\n");

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);
    const char* legname[4] = {"FL", "FR", "RL", "RR"};

    // 写阻抗 + 使能
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    usleep(200000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(300000);

    // 目标：DEFAULT_POSE（URDF）转真机指令角。
    // 注意腿/轮判定：轮子是每路第 4 个电机（mjx%4==3），不是 mjx>=12！
    // 曾用 mjx<12 误把 RR 的腿关节（mjx=12,13,14）当轮子置 0，RR 姿态全错。
    float tgt_gs[16];
    for (int mjx = 0; mjx < 16; mjx++) {
        int p = rl::CAN_TO_POLICY[mjx];
        if (mjx % 4 != 3)  // 腿关节
            tgt_gs[mjx] = rl::urdf_to_status(rl::DEFAULT_POSE[p], p);
        else               // 轮子：自由
            tgt_gs[mjx] = 0.0f;
    }

    // 读取当前角度作为起点
    float start[16];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            start[cp * 4 + (mi - 1)] = motor_mgr.GetStatus(cp, mi).position;

    printf("目标(真机指令角,deg): ");
    for (int leg = 0; leg < 4; leg++)
        printf("%s(h%6.1f t%6.1f c%6.1f)  ", legname[leg],
               rad2deg(tgt_gs[leg * 4 + 0]), rad2deg(tgt_gs[leg * 4 + 1]),
               rad2deg(tgt_gs[leg * 4 + 2]));

    // 目标角超限核对（真机指令限位来自 robot_calibration.h §4）。
    // CONV_B 基于一次 L 形目测，若转换后目标角出界（当前 thigh≈-71.8° 略超 -70°），
    // 说明测量有误差，需现场微调 CONV_B，避免硬顶机械限位。
    bool over = false;
    const char* jname[3] = {"hip", "thigh", "calf"};
    const float lo[3] = {LOWER_LIMIT_THETA1_DEG, LOWER_LIMIT_THETA2_DEG, LOWER_LIMIT_THETA3_DEG};
    const float hi[3] = {UPPER_LIMIT_THETA1_DEG, UPPER_LIMIT_THETA2_DEG, UPPER_LIMIT_THETA3_DEG};
    printf("\n[限位核对] 真机指令限位(deg) hip[%g,%g] thigh[%g,%g] calf[%g,%g]\n",
           lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]);
    for (int leg = 0; leg < 4; leg++) {
        for (int j = 0; j < 3; j++) {
            float t = rad2deg(tgt_gs[leg * 4 + j]);
            if (t < lo[j] || t > hi[j]) {
                printf("  [WARN] %s-%s 目标 %7.1f° 超限 [%5.1f, %5.1f]\n",
                       legname[leg], jname[j], t, lo[j], hi[j]);
                over = true;
            }
        }
    }
    if (over)
        printf("[WARN] 存在超限目标角 → CONV_B 测量需微调；程序仍会执行，超限角将顶机械限位，务必盯紧电机。\n");

    printf("\n\n[INFO] 5s 插值到位...\n");
    fflush(stdout);

    const int FRAMES = 250;  // 5s @ 50Hz
    for (int f = 0; f <= FRAMES; f++) {
        float t = (float)f / FRAMES;
        for (int cp = 0; cp < 4; cp++) {
            for (int mi = 1; mi <= 3; mi++) {
                int mjx = cp * 4 + (mi - 1);
                float pos = start[mjx] + (tgt_gs[mjx] - start[mjx]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 250.0f, 20.0f, 0.0f);
            }
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);  // 轮自由
        }
        if (f % 25 == 0) {
            printf("\r  [%3.0f%%] ", t * 100);
            for (int leg = 0; leg < 4; leg++)
                printf("%s(h%6.1f t%6.1f c%6.1f)  ", legname[leg],
                       rad2deg(motor_mgr.GetStatus(leg, 1).position),
                       rad2deg(motor_mgr.GetStatus(leg, 2).position),
                       rad2deg(motor_mgr.GetStatus(leg, 3).position));
            fflush(stdout);
        }
        usleep(20000);  // 50Hz
    }

    // 保持 3s，观察是否稳定
    printf("\n[INFO] 保持 3s（观察是否稳定、脚是否在默认位置）...\n");
    for (int f = 0; f < 750; f++) {
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                int mjx = cp * 4 + (mi - 1);
                motor_mgr.SendImpedance(cp, mi, tgt_gs[mjx], 0.0f, 250.0f, 20.0f, 0.0f);
            }
        usleep(20000);
    }

    printf("\n[INFO] 到位后各腿实际角度: ");
    for (int leg = 0; leg < 4; leg++)
        printf("%s(h%6.1f t%6.1f c%6.1f)  ", legname[leg],
               rad2deg(motor_mgr.GetStatus(leg, 1).position),
               rad2deg(motor_mgr.GetStatus(leg, 2).position),
               rad2deg(motor_mgr.GetStatus(leg, 3).position));
    printf("\n\n[判读] 对照目标：是否到达且姿态像 dogurdf 默认站姿。\n");
    printf("      脚若不在默认位置/方向不对 → 转换有问题，调 CONV_*。\n");

    // 缓慢插值回到初始位置（5s），测试完不留机器在 DEFAULT 姿态
    printf("\n[INFO] 缓慢插值回到初始位置（5s）...\n");
    for (int f = 0; f <= FRAMES; f++) {
        float t = (float)f / FRAMES;
        for (int cp = 0; cp < 4; cp++) {
            for (int mi = 1; mi <= 3; mi++) {
                int mjx = cp * 4 + (mi - 1);
                float pos = tgt_gs[mjx] + (start[mjx] - tgt_gs[mjx]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 250.0f, 20.0f, 0.0f);
            }
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);  // 轮自由
        }
        if (f % 25 == 0) {
            printf("\r  [%3.0f%%] ", t * 100);
            for (int leg = 0; leg < 4; leg++)
                printf("%s(h%6.1f t%6.1f c%6.1f)  ", legname[leg],
                       rad2deg(motor_mgr.GetStatus(leg, 1).position),
                       rad2deg(motor_mgr.GetStatus(leg, 2).position),
                       rad2deg(motor_mgr.GetStatus(leg, 3).position));
            fflush(stdout);
        }
        usleep(20000);
    }
    printf("\n[INFO] 已回到初始位置。\n");

    // 清理
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("\n[INFO] 示例32 完成。\n");
    fflush(stdout);
}

// ================= 示例 35：轮电机前馈标定 =================
// 目的：测量四个轮电机在悬空状态下"恰好克服静摩擦开始转动"的正/负扭矩。
//   ⚠ 2026-09-29：这套值原本喂给 rl::wheel_torque() 的摩擦前馈补偿
//     （tau = KD*(VEL_SCALE*a - vel) + tau_ff）。轮控改用固件 SPEED 速度环后该函数
//     已无调用者并被删除，本示例现**只做测量**：输出结果仅供存档/复核（例：判断某路
//     轮子阻力是否异常偏大），不再需要回填到任何常量。
// 流程：记录初始腿位置 → 5s 起立（四腿支撑、轮子悬空）→ 逐电机标定（CAN0→CAN3）：
//   先测正扭矩：↑/↓ 从 0 以 0.1 梯度调（正阶段 clamp≥0），轮子恰好转动时按回车记录；
//   再测负扭矩：同样从 0 往下调（负阶段 clamp≤0），回车记录。
// → 4 电机测完打印每路正/负前馈值 → 5s 回位 → 失能。
// 注：需从集成终端运行（stdin 为真实终端）；Ctrl+Q 提前退出（回位+失能）。


void Example35_WheelFFCalibrate() {
    printf("\n========== 示例 35：轮电机前馈标定 ==========\n");
    printf("[WARN] 将使能 16 电机并起立（5s），轮子悬空。\n");
    printf("       每轮分别标定：↑/↓ 调扭矩(0.1梯度)，轮子恰好转动时按回车确认。\n");
    printf("       Ctrl+Q 退出（回位并失能）。请确保机器平稳支撑。\n\n");

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    signal(SIGINT, rl_signal_handler);
    g_rl_stop = 0;

    // 使能 16 电机（阻抗模式）
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    usleep(200000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(300000);

    // 读初始腿位置 + 起立目标（STAND_*，真机实测站立指令角）
    float start_pos[12];
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        for (int j = 0; j < 3; j++)
            start_pos[leg * 3 + j] = motor_mgr.GetStatus(leg, j + 1).position;
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }

    auto send_leg = [&](const float* q) {
        for (int leg = 0; leg < 4; leg++)
            for (int j = 0; j < 3; j++)
                motor_mgr.SendImpedance(leg, j + 1, q[leg * 3 + j], 0.0f, 200.0f, 20.0f, 0.0f);
    };

    // 5s 慢插值起立（250 frames @ 50Hz），轮子 0 扭矩
    printf("[INFO] 起立中（5s，四腿支撑、轮子悬空）...\n");
    const int STAND_FRAMES = 250;
    for (int f = 0; f <= STAND_FRAMES && !g_rl_stop; f++) {
        float t = (float)f / STAND_FRAMES;
        for (int leg = 0; leg < 4; leg++)
            for (int j = 0; j < 3; j++)
                motor_mgr.SendImpedance(leg, j + 1,
                    start_pos[leg * 3 + j] + (stand_q[leg * 3 + j] - start_pos[leg * 3 + j]) * t,
                    0.0f, 200.0f, 20.0f, 0.0f);
        for (int cp = 0; cp < 4; cp++)
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        if (f % 50 == 0) { printf("\r  [%3.0f%%] ", t * 100); fflush(stdout); }
        usleep(20000);
    }
    printf("\n[INFO] 起立完成，轮子悬空。开始逐电机标定。\n");

    RawTerminal term;   // 进入 raw 模式（非阻塞键盘），析构自动恢复
    if (!term.ok) {
        printf("[ERROR] 无法进入 raw 终端模式（请从集成终端运行）\n");
        g_rl_stop = 1;
    }

    // 按键读取：0=无 1=UP 2=DOWN 3=ENTER 4=QUIT
    auto read_key = []() -> int {
        unsigned char c;
        if (read(STDIN_FILENO, &c, 1) != 1) return 0;
        if (c == '\n' || c == '\r') return 3;          // 回车
        if (c == 'q' || c == 'Q') return 4;            // 退出
        if (c != 0x1b) return 0;                       // 非 ESC
        unsigned char s[2];
        if (read(STDIN_FILENO, &s[0], 1) != 1) return 0;
        if (read(STDIN_FILENO, &s[1], 1) != 1) return 0;
        if (s[0] != '[') return 0;
        if (s[1] == 'A') return 1;                     // ↑
        if (s[1] == 'B') return 2;                     // ↓
        return 0;
    };

    const char* legname[4] = {"FL(C0)", "FR(C1)", "RL(C2)", "RR(C3)"};
    float ff_result[4][2] = {};   // [can][0]=正扭矩前馈, [1]=负扭矩前馈

    for (int can = 0; can < 4 && !g_rl_stop; can++) {
        printf("\n========== 标定 %s 轮电机 ==========\n", legname[can]);

        // ---- 正扭矩前馈 ----
        printf("[正扭矩] 从 0 开始，↑ 加 0.1 / ↓ 减 0.1（≥0）；轮子恰好开始转动时按回车。\n");
        float tau = 0.0f;
        bool done = false;
        while (!g_rl_stop && !done) {
            int k = read_key();
            if      (k == 1) tau += 0.1f;
            else if (k == 2) tau = std::max(0.0f, tau - 0.1f);
            else if (k == 3) done = true;
            else if (k == 4) g_rl_stop = 1;
            // 下发：当前电机 tau，其他轮 0，腿保持站立
            send_leg(stand_q);
            for (int cp = 0; cp < 4; cp++)
                motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f,
                                        cp == can ? tau : 0.0f);
            printf("\r  正扭矩=%+5.2f Nm | 轮速=%+6.3f rad/s  ", tau,
                   motor_mgr.GetStatus(can, 4).velocity);
            fflush(stdout);
            usleep(20000);
        }
        printf("\n");
        ff_result[can][0] = tau;
        for (int cp = 0; cp < 4; cp++)
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        usleep(300000);

        // ---- 负扭矩前馈 ----
        printf("[负扭矩] 从 0 开始，↓ 减 0.1 / ↑ 加 0.1（≤0）；轮子恰好开始转动时按回车。\n");
        tau = 0.0f;
        done = false;
        while (!g_rl_stop && !done) {
            int k = read_key();
            if      (k == 2) tau -= 0.1f;
            else if (k == 1) tau = std::min(0.0f, tau + 0.1f);
            else if (k == 3) done = true;
            else if (k == 4) g_rl_stop = 1;
            send_leg(stand_q);
            for (int cp = 0; cp < 4; cp++)
                motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f,
                                        cp == can ? tau : 0.0f);
            printf("\r  负扭矩=%+5.2f Nm | 轮速=%+6.3f rad/s  ", tau,
                   motor_mgr.GetStatus(can, 4).velocity);
            fflush(stdout);
            usleep(20000);
        }
        printf("\n");
        ff_result[can][1] = tau;
        for (int cp = 0; cp < 4; cp++)
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        usleep(300000);
    }

    // ---- 打印结果 ----
    // 仅作测量记录（2026-09-29 起轮子摩擦前馈路径已删除，无需回填任何常量）
    printf("\n========== 前馈标定结果（仅存档）==========\n");
    printf("wheel_idx 0..3 = FL,FR,RL,RR；正向/负向恰好起转扭矩 (Nm)：\n");
    for (int can = 0; can < 4; can++)
        printf("    { %+6.3ff, %+6.3ff },  // %s\n",
               ff_result[can][0], ff_result[can][1], legname[can]);

    // ---- 5s 回位 ----
    printf("\n[INFO] 回位中（5s）...\n");
    for (int f = 0; f <= STAND_FRAMES && !g_rl_stop; f++) {
        float t = (float)f / STAND_FRAMES;
        for (int leg = 0; leg < 4; leg++)
            for (int j = 0; j < 3; j++)
                motor_mgr.SendImpedance(leg, j + 1,
                    stand_q[leg * 3 + j] + (start_pos[leg * 3 + j] - stand_q[leg * 3 + j]) * t,
                    0.0f, 200.0f, 20.0f, 0.0f);
        for (int cp = 0; cp < 4; cp++)
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        if (f % 50 == 0) { printf("\r  [%3.0f%%] ", t * 100); fflush(stdout); }
        usleep(20000);
    }
    printf("\n[INFO] 已回位。\n");

    // 失能 16 电机
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);
    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);

    thread_mgr.stop_thread("motor_send");
    thread_mgr.stop_thread("motor_receive");
    motor_mgr.Stop();
    printf("\n[INFO] 示例35 完成。\n");
    fflush(stdout);
}

// ================= 示例 36：RL 站立循环（无手柄，对照 Example25） =================
// 与 Example25 的唯一区别：去掉手柄。cmd 恒为 {0,0,0} 原地站立。
// 目的：定位"轮电机乱转"——
//   若本示例稳定：问题在手柄（SDL 初始化干扰 / 摇杆回中漂移越过死区）。
//   若仍乱转：问题在 pos_scale（扭矩方向）/ 观测链路。
void Example36_RLStandLoop() {
    printf("\n========== Example 36: RL 站立循环（USB2CAN 4 路，无手柄） ==========\n");
    printf("[INFO] 50 Hz RL 循环，cmd 固定 {0,0,0} 原地站立，4 路全走达妙 USB2CAN。\n");
    printf("[INFO] 与 Example25 唯一区别：无手柄。Ctrl+C 急停。\n\n");

    const int HZ = 50;  // 与训练一致（CONTROL_DT = 0.02 s）

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    motor_mgr.SetTransport(&Usb2CanTransport::GetInstance());   // 4 路全 USB2CAN
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // 预写固件模式：腿 IMPEDANCE + 轮 SPEED（固件阻抗忽略 vel_des，轮速度控制走 SPEED）
    // 腿零扭矩预置覆盖残留避免使能瞬间冲；轮 0 速弱增益软启动（假速度偏移窗口内力矩小）。
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.PreEnableZeroTorque(cp, mi);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);  // 轮 0 速弱增益预置
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    // IMU（可选）
    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    if (!imu_ok)
        printf("[WARN] IMU 打开失败，gyro/quat 用默认值（机器人会失控，务必急停）\n");

    // 起立目标：A/B 验证（2026-08-27）——复用 CANET 时代真机实测站立角 STAND_*（{0,-60°,60°}），
    // 排除 urdf_to_status(DEFAULT_POSE) 转换路径引入的偏差（该转换转出 thigh -66.6°/calf 53.5°，
    // 与 STAND 不一致，疑为后腿姿态异常根源）。起立到位后再 1s 过渡到 DEFAULT_POSE（RL 基准）。
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }
    float start_pos[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            start_pos[leg * 3 + j] = motor_mgr.GetStatus(leg, j + 1).position;

    printf("[INFO] 起立中（10s，目标 STAND_* 真机角 {0,-60°,60°}）...\n");
    const int STAND_FRAMES = 500;  // 500 / 50 Hz = 10 s
    for (int f = 0; f <= STAND_FRAMES; f++) {
        if (g_rl_stop) break;
        float t = (float)f / STAND_FRAMES;
        for (int leg = 0; leg < 4; leg++) {
            for (int j = 0; j < 3; j++) {
                float pos = start_pos[leg * 3 + j]
                          + (stand_q[leg * 3 + j] - start_pos[leg * 3 + j]) * t;
                motor_mgr.SendImpedance(leg, j + 1, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
            motor_mgr.SendSpeed(leg, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);  // 轮 0 速弱增益（SPEED 软启动）
        }
        // 诊断：每 0.5s 打印 4 路 hip(1)/thigh(2) 的 enabled/目标/实际/扭矩。
        // 判读：某路 en=0 → SendOnce 跳过（未使能）；trq≈0 且 act 不动 → 固件未执行；
        //       tgt 一直等于 act → 目标计算异常（start_pos 读错）。
        if (f % 25 == 0) {
            printf("[STAND] t=%4.2f |", t);
            for (int cp = 0; cp < 4; cp++) {
                for (int j = 1; j <= 2; j++) {
                    MotorStatus st = motor_mgr.GetStatus(cp, j);
                    float tgt = start_pos[cp * 3 + j - 1]
                              + (stand_q[cp * 3 + j - 1] - start_pos[cp * 3 + j - 1]) * t;
                    printf(" C%d-%d en%d tgt%+.2f act%+.2f trq%+.1f",
                           cp, j, (int)st.enable, tgt, st.position, st.torque);
                }
            }
            printf("\n");
            fflush(stdout);
        }
        usleep(1000000 / HZ);
    }

    // 过渡：STAND → DEFAULT_POSE（1s），平滑进 RL，避免首帧目标跳变
    float dp_q[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            dp_q[leg * 3 + j] = rl::urdf_to_status(rl::DEFAULT_POSE[leg * 3 + j], leg * 3 + j);
    printf("[INFO] 过渡到 DEFAULT_POSE（1s，RL 基准）...\n");
    for (int f = 0; f <= 50; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 50.0f;
        for (int leg = 0; leg < 4; leg++) {
            for (int j = 0; j < 3; j++) {
                float pos = stand_q[leg * 3 + j]
                          + (dp_q[leg * 3 + j] - stand_q[leg * 3 + j]) * t;
                motor_mgr.SendImpedance(leg, j + 1, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
            motor_mgr.SendSpeed(leg, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);  // 轮 0 速弱增益（SPEED 软启动）
        }
        usleep(1000000 / HZ);
    }
    printf("[INFO] 起立完成，进入 RL 站立循环\n");

    // ---- RL 主循环（50 Hz，cmd 固定原地站立）----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）

    float last_action[16] = {0.0f};
    float wheel_v_lp[4] = {0.0f, 0.0f, 0.0f, 0.0f};   // 轮速目标低通状态（SPEED 下发前平滑）
    // 向前溜车抵消（2026-08-28 重新启用）：实测 traj_v26/iteration_1100 的 wheel action
    // 仍有正向偏置（cmd=0 时均值 +0.005~+0.051 → 整体前冲，解除挂钩后速度环振荡疯转）。
    // 给向后 cmd 让策略输出抵消前冲。量级从 -0.05 起，观察前冲是否消失，负太多会变后退。
    const float CMD_BIAS_VX = -0.05f;
    float cmd[3] = {CMD_BIAS_VX, 0.0f, 0.0f};
    int step = 0;

    // S2R 遥测自动记录（log/rlrun_<ts>/trace.csv，Ctrl+C 退出后打印绘图命令）
    S2RRecorder::inst().begin("Example36 RL 站立循环（cmd bias -0.05）");

    // 接收链路心跳检测（诊断"接收线程卡死 / SDK 回调停"）：
    //   ReceiveOnce 心跳停滞 → 报警一次并区分两类（见 MotorManager 头注释）
    int64_t last_rx_hb = -1;
    uint64_t last_rx_cnt = 0;
    bool rx_stall_warned = false;

    printf("[INFO] RL 循环启动：Ctrl+C 急停，按 q 优雅退出（失能轮 + 腿回位）\n");

    RawTerminal term;         // stdin 非阻塞，读 q 键
    bool graceful = false;    // true = 按 q 优雅退出
    while (!g_rl_stop) {
        // 0) 键盘检测：按 q 优雅退出（失能轮电机 + 腿回初始）
        if (term.ok) {
            unsigned char key;
            while (read(STDIN_FILENO, &key, 1) == 1)
                if (key == 'q' || key == 'Q') { graceful = true; g_rl_stop = 1; }
        }

        // 0.5) 接收链路心跳检测：ReceiveOnce 心跳停滞 → 报警（仅一次）
        if (!rx_stall_warned) {
            int64_t hb = MotorManager::GetReceiveHeartbeatMs();
            uint64_t cnt = Usb2CanTransport::RxCount().load();
            if (last_rx_hb >= 0 && hb == last_rx_hb) {
                bool cb_alive = (cnt > last_rx_cnt);
                printf("[WARN] 接收线程心跳停滞 %dms（RxCount=%llu，%s）→ %s\n",
                       step * 20, (unsigned long long)cnt,
                       cb_alive ? "SDK 回调仍触发" : "SDK 回调也停",
                       cb_alive ? "ReceiveOnce 卡死（日志写/锁阻塞）" : "USB2CAN 接收链路挂（URB/回调停）");
                rx_stall_warned = true;
            }
            last_rx_hb = hb;
            last_rx_cnt = cnt;
        }

        // 1) 读 16 电机（CAN order，标定后）
        float pos_can[16], vel_can[16], tau_can[16];
        for (int cp = 0; cp < 4; cp++) {
            for (int mi = 1; mi <= 4; mi++) {
                MotorStatus st = motor_mgr.GetStatus(cp, mi);
                int mjx = cp * 4 + (mi - 1);
                pos_can[mjx] = st.position;
                vel_can[mjx] = st.velocity;
                tau_can[mjx] = st.torque;
            }
        }

        // 2) CAN order -> policy order -> URDF 约定
        float pos_policy[16], vel_policy[16];
        for (int i = 0; i < 16; i++) {
            pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
            vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
        }

        // 3) 读 IMU
        float gyro[3] = {0.0f, 0.0f, 0.0f};
        float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
        if (imu_ok) {
            imu.GetGyro(gyro[0], gyro[1], gyro[2]);
            imu.GetQuat(quat[0], quat[1], quat[2], quat[3]);
        }

        // 4) 观测 -> 推理 -> 下发
        float obs[64];
        rl::build_observation(gyro, quat, pos_policy, vel_policy,
                              last_action, cmd, step, obs);
        float action[16];
        rl::mlp_forward_clipped(obs, action);

        float tau_wheel[4] = {0.0f, 0.0f, 0.0f, 0.0f};   // 诊断：记录各轮下发扭矩
        float qt_p[16] = {0.0f}, qtv_p[16] = {0.0f};    // S2R：策略目标(POLICY序 urdf) + 轮下发速度
        for (int cp = 0; cp < 4; cp++) {
            for (int mi = 1; mi <= 4; mi++) {
                int mjx = cp * 4 + (mi - 1);
                int p = rl::CAN_TO_POLICY[mjx];
                if (mi <= 3) {
                    float q_t_urdf = rl::leg_pos_target(action[p], p);
                    qt_p[p] = q_t_urdf;                       // S2R 捕获
                    float q_target = rl::urdf_to_status(q_t_urdf, p);
                    // 扭矩前馈：JOINT_IMPEDANCE.tau_ff（重力）+ 腿摩擦前馈（库仑）
                    const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                    float tau_pd = rl::LEG_KP * (q_t_urdf - pos_policy[p])
                                 - rl::LEG_KD * vel_policy[p];
                    float tau_ff = ip.tau_ff + rl::leg_friction_ff(tau_pd, vel_policy[p], p);
                    motor_mgr.SendImpedance(cp, mi, q_target, 0.0f,
                                            rl::LEG_KP, rl::LEG_KD, tau_ff);
                } else {
                    int w_idx = p - rl::NUM_LEG_JOINTS;
                    // 轮子：SPEED 固件速度环（2026-08-29 迁移）。固件阻抗忽略 vel_des 实测轮
                    // 不动，速度控制改走 SendSpeed(vel/kvp/ki)，固件内部 1kHz 闭环（无上位机振荡）。
                    // 目标速度一阶低通：抑制推杆/松杆 cmd 骤变导致的轮子振荡（τ≈100ms @50Hz）。
                    float tv_raw = rl::WHEEL_VEL_SCALE * action[p];
                    wheel_v_lp[w_idx] += rl::WHEEL_CMD_ALPHA * (tv_raw - wheel_v_lp[w_idx]);
                    // 轮速目标：低通后原样执行（死区已弃用，见 rl_controller.h WHEEL_CMD_DEADZONE）
                    float cmd_v = wheel_v_lp[w_idx];
                    // 站立门控：无移动指令时轮子强制静止（策略站立时后轮常有正 action，真机会精确执行成溜车）
                    if (fabsf(cmd[0]) < rl::WHEEL_CMD_MOVE_THR && fabsf(cmd[2]) < rl::WHEEL_CMD_MOVE_THR)
                        cmd_v = 0.0f;
                    motor_mgr.SendSpeed(cp, mi, cmd_v, rl::WHEEL_KVP, rl::WHEEL_KVI);
                    qtv_p[p] = cmd_v;                         // S2R 捕获轮下发速度
                    tau_wheel[w_idx] = rl::WHEEL_KD * (cmd_v - vel_policy[p]);  // 诊断：预估速度环扭矩
                }
            }
        }

        // 4.5) 诊断打印（每 25 步 = 0.5s 一次），按日志分类开关控制（log_control.h）
        //      RL  = action(腿+轮) + 下发扭矩  → 判断策略输出 / 控制律
        //      WHEEL = joint_pos_rel(12) + 轮速反馈  → 判断 CONV 正确性 / 轮速方向
        //      IMU  = projected_gravity + angvel     → 判断姿态观测是否污染策略
        if (step % 25 == 0) {
            LOG(LogCat::RL, "[RL %4d] cmd(%+.1f,%+.1f,%+.1f) aLeg[%+.2f %+.2f %+.2f %+.2f %+.2f %+.2f %+.2f %+.2f %+.2f %+.2f %+.2f %+.2f]\n",
                step, cmd[0], cmd[1], cmd[2],
                action[0], action[1], action[2], action[3], action[4], action[5],
                action[6], action[7], action[8], action[9], action[10], action[11]);
            LOG(LogCat::RL, "         aW[%+.2f %+.2f %+.2f %+.2f] tauW[%+.2f %+.2f %+.2f %+.2f]\n",
                action[12], action[13], action[14], action[15],
                tau_wheel[0], tau_wheel[1], tau_wheel[2], tau_wheel[3]);
            LOG(LogCat::WHEEL, "  qrel[FL%+.2f %+.2f %+.2f FR%+.2f %+.2f %+.2f RL%+.2f %+.2f %+.2f RR%+.2f %+.2f %+.2f]\n",
                obs[9], obs[10], obs[11], obs[12], obs[13], obs[14],
                obs[15], obs[16], obs[17], obs[18], obs[19], obs[20]);
            LOG(LogCat::WHEEL, "         vW[%+.2f %+.2f %+.2f %+.2f] vP[%+.2f %+.2f %+.2f %+.2f]\n",
                vel_can[3], vel_can[7], vel_can[11], vel_can[15],
                vel_policy[12], vel_policy[13], vel_policy[14], vel_policy[15]);
            LOG(LogCat::IMU, "  pgr(%+.3f,%+.3f,%+.3f) angvel(%+.2f,%+.2f,%+.2f)\n",
                obs[6], obs[7], obs[8], obs[3], obs[4], obs[5]);
            fflush(stdout);
        }

        // 4.6) RL 诊断写入 CSV（每控制步，log/rl_*.csv，供离线分析）
        MotorLogger::GetInstance().LogRL(step, cmd, obs, action, tau_wheel);

        // 4.7) tau → policy 序 URDF（×CONV_A，thigh=-1）+ S2R 落盘
        {
            float tau_policy[16];
            for (int i = 0; i < 16; i++)
                tau_policy[i] = rl::CONV_A[i] * tau_can[rl::POLICY_TO_CAN[i]];
            S2RRecorder::inst().step(step, 0, cmd, qt_p, qtv_p,
                                     pos_policy, vel_policy, tau_policy, quat, gyro);
        }

        // 5) 更新 last_action
        for (int i = 0; i < 16; i++)
            last_action[i] = action[i];

        // 6) 跌倒检测（重力投影 z > -0.34 ≈ 70° 倾斜）
        if (obs[8] > -0.34f) {
            printf("[WARN] 跌倒检测触发 (proj_grav_z=%.2f)，急停\n", obs[8]);
            break;
        }

        step++;
        usleep(1000000 / HZ);
    }

    // ---- 优雅退出（按 q）：失能轮电机，腿慢速回初始姿态 ----
    if (graceful) {
        printf("[INFO] 优雅退出：失能轮电机，腿回初始姿态（10s）...\n");
        for (int cp = 0; cp < 4; cp++)
            motor_mgr.DisableMotor(cp, 4);   // 只失能轮电机

        float cur_pos[12];   // 回位起点 = 当前腿位置
        for (int leg = 0; leg < 4; leg++)
            for (int j = 0; j < 3; j++)
                cur_pos[leg * 3 + j] = motor_mgr.GetStatus(leg, j + 1).position;

        const int RET_FRAMES = 500;   // 10s @50Hz，慢慢回
        for (int f = 0; f <= RET_FRAMES && !g_rl_stop; f++) {
            float t = (float)f / RET_FRAMES;
            for (int leg = 0; leg < 4; leg++)
                for (int j = 0; j < 3; j++) {
                    float pos = cur_pos[leg * 3 + j]
                              + (start_pos[leg * 3 + j] - cur_pos[leg * 3 + j]) * t;
                    motor_mgr.SendImpedance(leg, j + 1, pos, 0.0f, 200.0f, 20.0f, 0.0f);
                }
            if (f % 100 == 0) { printf("\r  [%3.0f%%] ", t * 100); fflush(stdout); }
            usleep(1000000 / HZ);
        }
        printf("\n[INFO] 腿已回初始姿态。\n");
    }

    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);

    // ---- S2R 收尾：关文件 + 打印绘图命令 ----
    S2RRecorder::inst().finish();

    // ---- 清理 ----
    printf("[INFO] 正在失能...\n");
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);

    imu.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] Example36 完成\n");
}

// ================= 示例 37：RL 遥操作（手柄前进/后退） =================
// 策略：默认仍为 dogurdf_demo45x2_s45 / iteration_8650（变体 8，现场验证过的部署策略）；
//       环境变量 RL_POLICY=<id> 覆盖：RL_POLICY=9 = velocity_v2 全向速度基线（HIM），
//       RL_POLICY=10/11 = 历史上下台阶变体，RL_POLICY=12 = Stage 5.3.1 平顺上下台阶基线（HIM），
//       RL_POLICY=13 = 平地/崎岖全向 + 小幅 Yaw 迈步防内外八（HIM，推荐），
//       RL_POLICY=14 = Stage 5.3.2 上下台阶 + 小幅 Yaw 迈步防内外八（HIM，推荐）。
//       与全局默认 POLICY_VARIANT 无关。
// 与 Example36 相同（起立 DEFAULT_POSE + q 优雅退出 + 诊断 + 软限位），
// 差别：加入 Xbox 手柄实时给速度命令。
//   左摇杆 Y 上推 = +vx 前进 / 下推 = -vx 后退
//   右摇杆 X 左推 = +wz 左转
//   B/START 键优雅趴下；q 键优雅退出（失能轮 + 腿回位）；Ctrl+C 硬急停。
//   旧变体（0~8）仍叠加 CMD_BIAS_VX=-0.05；HIM 变体训练过零指令驻停，不加偏置。
void Example37_RLTeleopControl() {
    printf("\n========== Example 37: RL 遥操作（手柄，走 MotionController） ==========\n");

    // 2026-12-04：新增 HIM 变体 9/10（velocity_v2，HIM 前向 / clip 2.5 / 轮速钳位由
    //   MotionController + PolicyWeights 自动处理），但**默认仍钉住变体 8**：
    //   变体 10 在 sim2sim 8 个 DR 种子 + 部署链路仿真下 15 cm 上下台仅 0~4/8 成功
    //   （RL_Train/code/reports/stage52_7350_multiseed_robustness.json），不宜直接作为默认。
    //   现场试验平地/崎岖地优先用 RL_POLICY=13（对照基线 RL_POLICY=9），
    //   上下台阶 + 小幅转向优先用 RL_POLICY=14（对照基线 RL_POLICY=12）。
    int policy_id = rl::POLICY_DOGURDF_DEMO45X2_S45_8650;
    if (const char* env = std::getenv("RL_POLICY")) {
        char* end = nullptr;
        const long v = std::strtol(env, &end, 10);
        if (end != env && *end == '\0' && v >= 0 && v < rl::POLICY_VARIANT_COUNT)
            policy_id = (int)v;
        else
            printf("[WARN] RL_POLICY=%s 非法（合法 0..%d），使用默认变体 %d\n",
                   env, rl::POLICY_VARIANT_COUNT - 1, policy_id);
    }
    rl::SetPolicyVariant(policy_id);
    const bool him_policy = rl::CurrentPolicy().him != nullptr;
    if (policy_id == rl::POLICY_VELOCITY_V2_S52_7350)
        printf("\033[1;33m[⚠ 注意] 变体 10（Stage 5 台阶）多种子仿真鲁棒性未达标：上台阶务必吊绳/有人扶，"
               "先平地、再 5/8 cm，逐级加高。\033[0m\n");
    printf("[策略] 变体 %d：%s（%s，%s，%s，action clip ±%.2f）\n", policy_id, rl::CurrentPolicy().name,
           rl::CurrentPolicy().has_forward_vx ? "可前进" : "⚠ 不支持前进",
           rl::CurrentPolicy().terrain_trained ? "地形适应" : "仅平地，勿用于楼梯/崎岖地面",
           him_policy ? "HIM 速度估计 ON" : "无 HIM",
           rl::current_action_clip());
    printf("[INFO] 50 Hz RL 循环。左摇杆=前进/后退，右摇杆=转向，B/START=趴下，q=优雅退出。\n\n");

    const int HZ = 50;

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    motor_mgr.SetTransport(&Usb2CanTransport::GetInstance());   // 4 路全 USB2CAN（与 Example36 一致）
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // IMU（**必需**，2026-12-04 起在使能电机之前检查）：
    //   旧流程先使能 16 电机、再开 IMU，打开失败只打印 WARN 照常起立进 RL —— 此时 quat 恒
    //   (1,0,0,0) ⇒ proj_grav_z 恒 -1 ⇒ 跌倒急停永远不触发，翻车也不会停机。
    //   现在：打不开、或 1 s 内收不到有效四元数，直接退出，电机从未使能。
    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    for (int i = 0; imu_ok && i < 100 && imu.QuatAgeMs() < 0; i++) usleep(10000);
    if (!imu_ok || imu.QuatAgeMs() < 0 || imu.QuatAgeMs() > 200) {
        printf("[ERROR] IMU 不可用（%s，quat age=%lld ms）——拒绝使能电机，退出。\n",
               imu_ok ? "已打开但无有效四元数" : "串口打开失败",
               (long long)imu.QuatAgeMs());
        imu.Shutdown();
        thread_mgr.stop_thread("motor_receive");
        thread_mgr.stop_thread("motor_send");
        motor_mgr.Stop();
        return;
    }
    printf("[INFO] IMU 就绪（quat age=%lld ms）\n", (long long)imu.QuatAgeMs());

    // 预写固件模式：腿 IMPEDANCE + 轮 SPEED（固件阻抗忽略 vel_des，轮速度控制走 SPEED）
    // 轮 0 速弱增益预置（软启动，假速度偏移窗口内力矩小）；腿由 sendInterpFrame PD 接管。
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    // 手柄速度命令（对齐 sim2sim.py GamepadReader；未连接时 cmd 保持 bias 站立）
    XboxController controller;
    bool pad_ok = controller.Initialize();
    if (!pad_ok)
        printf("[WARN] 手柄未连接，cmd 保持站立；接入后需重启生效\n");

    // ---- 运控层：起立到 DEFAULT_POSE + RL 循环 ----
    MotionController motion;
    MotionController::Config mcfg;
    mcfg.hz          = HZ;
    mcfg.max_vx      = 0.7f;   // 移动量程（用户 2026-08-30：vx 保持 0.5 保守）；HIM 变体爬 13~15 cm 需推到 0.5~0.6
    mcfg.max_wz      = 0.7f;   // 转向量程（用户 2026-08-30 满推改回 1.0 = 训练上限）
    // 抵消旧策略 wheel action 正向偏置（与 Example36 的 CMD_BIAS_VX 对齐）。
    // HIM 变体（velocity_v2）专门训练过零指令驻停，喂 -0.05 会让它在静止时持续收到后退指令。
    mcfg.cmd_bias_vx = him_policy ? 0.0f : -0.05f;
    mcfg.imu_timeout_ms = 200;  // IMU 断链 200 ms 即急停（HWT606 100 Hz，正常 age < 20 ms）
    motion.setConfig(mcfg);
    motion.init(motor_mgr, &imu);

    printf("[INFO] 起立中（10s）...\n");
    if (!motion.standTo(rl::stand_pose(), 10.0f, []() { return g_rl_stop != 0; })) {
        printf("[WARN] 起立被中止，直接失能退出\n");
        signal(SIGINT, SIG_DFL);
        DisableRlFrictionFF(motor_mgr);
        motion.emergencyStop();
        imu.Shutdown();
        controller.Shutdown();
        thread_mgr.stop_thread("motor_receive");
        thread_mgr.stop_thread("motor_send");
        motor_mgr.Stop();
        printf("[INFO] Example37 完成（起立中止）\n");
        return;
    }
    // HIM 变体：起立姿态 stand_pose()（460 mm，calf −0.33）与策略 nominal DEFAULT_POSE
    //   （520 mm，calf −0.116）差 ~12°。直接进 RL 时第 0 拍 Kp 200→250、Kd 20→4，四膝同时
    //   猛蹬一下；这里仍用起立 PD 花 1.5 s 平滑过渡到 DEFAULT_POSE 再进 RL（训练 episode
    //   也是从 nominal 附近开始）。blendTo 不改写回位起点。RL_PRE_BLEND=0 可关闭；旧变体不做。
    const char* pre_blend_env = std::getenv("RL_PRE_BLEND");
    const bool pre_blend = him_policy && !(pre_blend_env && std::strcmp(pre_blend_env, "0") == 0);
    if (pre_blend) {
        printf("[INFO] 过渡到策略 nominal 姿态 DEFAULT_POSE（1.5s）...\n");
        if (!motion.blendTo(rl::DEFAULT_POSE, 1.5f, []() { return g_rl_stop != 0; })) {
            printf("[WARN] 过渡被中止，直接失能退出\n");
            signal(SIGINT, SIG_DFL);
            DisableRlFrictionFF(motor_mgr);
            motion.emergencyStop();
            imu.Shutdown();
            controller.Shutdown();
            thread_mgr.stop_thread("motor_receive");
            thread_mgr.stop_thread("motor_send");
            motor_mgr.Stop();
            printf("[INFO] Example37 完成（过渡中止）\n");
            return;
        }
    }
    printf("[INFO] 起立完成，进入 RL 遥操作循环\n");

    // ---- RL 主循环（50 Hz，手柄遥操作）----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）

    float cmd[3] = {0.0f, 0.0f, 0.0f};
    motion.beginRL(cmd);

    // S2R 遥测自动记录（log/rlrun_<ts>/trace.csv，退出后打印绘图命令）
    S2RRecorder::inst().begin("Example37 RL 遥操作（手柄）");

    // ---- 统一 sim2real 数据集（可选，见 docs/SIM2REAL_DATA_FEEDBACK.md）----
    // 打开后：每 2ms 一行（188 列）= 16 电机的目标+反馈 + IMU + cmd，共时间基准。
    // ⚠ 约 420 KB/s（几分钟 ≈ 100 MB），日常跑保持 false，只在采集训练数据时改 true。
    constexpr bool RECORD_DATASET = false;
    if (RECORD_DATASET) {
        S2RDataset::inst().Begin("Example37 RL 遥操作（手柄）");
        // ⚠ 勿硬编码权重名：Ex37 运行时强制 5350，写死会导致录下来的数据自带错误标签。
        //   与 Example61 一致，取运行时真实策略（含 ckpt 路径）。
        S2RDataset::inst().Meta("weight", rl::CurrentPolicy().name);
        S2RDataset::inst().Meta("ckpt", rl::CurrentPolicy().ckpt);
        S2RDataset::inst().Meta("policy_id", std::to_string(rl::PolicyVariant()).c_str());
        S2RDataset::inst().Meta("example", "Example37");
        printf("[DATA] 统一数据集已开启 → %s（约 420 KB/s）\n", S2RDataset::inst().path());
    }

    printf("[INFO] RL 循环启动：左摇杆前进/后退，B/START=优雅趴下，q 优雅退出\n");

    RawTerminal term;         // q 键优雅退出
    bool graceful = false;
    bool do_lie_down = false; // START 键触发优雅趴下（身体缓降着地）
    LoopPacer pacer(HZ);      // 50Hz 绝对节拍（旧 usleep 会把推理/IO 耗时叠加到周期上）
    while (!g_rl_stop) {
        // 0) 键盘检测：按 q 优雅退出（失能轮 + 腿回位）
        if (term.ok) {
            unsigned char key;
            while (read(STDIN_FILENO, &key, 1) == 1)
                if (key == 'q' || key == 'Q') { graceful = true; g_rl_stop = 1; }
        }

        // 0.5) 手柄速度命令：左摇杆上推=+vx；右摇杆左推=+wz；B/START 键趴下
        if (pad_ok) {
            controller.Poll();
            const XboxState& st = controller.GetState();
            cmd[0] = -st.left_stick_y  * mcfg.max_vx + mcfg.cmd_bias_vx;
            cmd[1] =  0.0f;
            // 转向统一映射：左右同增益 1.0（用户 2026-08-30 改回，转向不到位另查原因）
            cmd[2] = -st.right_stick_x * mcfg.max_wz;
            // B/START 键：优雅趴下（Ctrl+C 仍为硬急停，轮子超速自动急停兜底）
            if (st.b || st.start) {
                printf("[INFO] 手柄 B/START 键：优雅趴下\n");
                do_lie_down = true;
                g_rl_stop = 1;
            }
            motion.setCmd(cmd);
        }

        // 0.9) 数据集注入（采样保持；未开启时只多一次原子读）
        if (S2RDataset::inst().active()) {
            float g[3], qd[4];
            if (imu_ok) { imu.GetGyro(g[0], g[1], g[2]); imu.GetQuat(qd[0], qd[1], qd[2], qd[3]); }
            else        { g[0] = g[1] = g[2] = 0.0f; qd[0] = 1.0f; qd[1] = qd[2] = qd[3] = 0.0f; }
            S2RDataset::inst().SetImu(g, qd);
            S2RDataset::inst().SetCmd(cmd);
        }

        // 1) RL 一步（读状态→obs→[HIM]→推理→下发→跌倒/IMU 断链/NaN 检测）
        if (!motion.rlStep()) {
            printf("[WARN] RL 急停：%s\n", motion.lastFault());
            break;
        }

        // 2) 诊断打印（每 25 步，log_control.h 开关控制）
        int step = motion.step();
        if (step % 25 == 0) {
            const float* a   = motion.lastAction();
            const float* tw  = motion.lastTauWheel();
            const float* obs = motion.lastObs();
            LOG(LogCat::RL, "[RL %4d] cmd(%+.1f,%+.1f,%+.1f) aW[%+.2f %+.2f %+.2f %+.2f] tauW[%+.2f %+.2f %+.2f %+.2f]\n",
                step, cmd[0], cmd[1], cmd[2],
                a[12], a[13], a[14], a[15], tw[0], tw[1], tw[2], tw[3]);
            LOG(LogCat::IMU, "  pgr(%+.3f,%+.3f,%+.3f) av(%+.2f,%+.2f,%+.2f) him_v(%+.2f,%+.2f,%+.2f)\n",
                obs[6], obs[7], obs[8], obs[3], obs[4], obs[5], obs[0], obs[1], obs[2]);
            fflush(stdout);
        }

        // 3) RL 诊断写入 CSV
        MotorLogger::GetInstance().LogRL(step, cmd, motion.lastObs(),
                                         motion.lastAction(), motion.lastTauWheel());

        pacer.wait();   // 绝对节拍：50Hz 不随推理/IO 耗时漂移
    }

    // ---- 优雅退出：START=趴下 / q=腿回初始 ----
    // ⚠ 退出循环时 g_rl_stop=1（B/START/q 键设的），lieDown/returnToStart 的 is_stopped
    //   回调会立即中止（第一帧就返回 true）→ 趴下/回位不生效（024949 日志实证）。
    //   必须重置为 0 才放行；趴下/回位期间 Ctrl+C 会再次设 g_rl_stop=1 中止。
    if (do_lie_down) {
        printf("[INFO] 优雅趴下（12s 身体缓降，轮子着地）...\n");
        g_rl_stop = 0;
        motion.lieDown(12.0f, []() { return g_rl_stop != 0; });
        printf("[INFO] 已趴下，保持 2s 稳定...\n");
        sleep(2);
    } else if (graceful) {
        printf("[INFO] 优雅退出：失能轮电机，腿回初始姿态（10s）...\n");
        g_rl_stop = 0;
        motion.returnToStart(10.0f, []() { return g_rl_stop != 0; });
        printf("\n[INFO] 腿已回初始姿态。\n");
    }

    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);

    // ---- S2R 收尾：关文件 + 打印绘图命令 ----
    S2RRecorder::inst().finish();
    if (S2RDataset::inst().active()) {
        S2RDataset::inst().Finish();
        printf("[DATA] 分析： python3 tool/dataset_health.py %s\n", S2RDataset::inst().path());
    }

    // ---- 清理 ----
    printf("[INFO] 正在失能...\n");
    motion.emergencyStop();

    imu.Shutdown();
    controller.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] Example37 完成\n");
}
// ================= 示例 38：执行器延迟辨识（Action Delay 测量） =================
// 目的：定出训练侧 action_delay_steps 的可信值（不靠估算，靠实测相位滞后）。
// 原理：给执行器发正弦命令，测反馈基波相对命令基波的相位滞后 φ(f)。
//       纯传输延迟在频域表现为线性相位：φ = -2πf·T_delay，T = |φ|/(2πf) 与 f 无关。
//       若 T 随 f 上升说明叠加了一阶惯性，取低频段 T 更接近纯延迟。
// 阶段A 腿位置扫频（4×calf，±0.03 rad，用 RL 的 KP/KD）：位置命令→实际位置闭环。
//       ⚠ 腿是位置闭环，滞后含 PD+机械惯性（低频即滞后），只是"上界"，非纯延迟。
// 阶段B 轮扭矩扫频（悬空，±1.0 Nm）：扭矩→轮速是开环积分环节，恒有 -90° 相移，
//       扣除 -90° 后余量 = 纯传输延迟（主判据）。死区摩擦污染低速段，取 4~6Hz 较可信。
// 关键实现点：命令与反馈用同一 steady_clock 实际时间轴（循环抖动不引入相位误差）；
//       反馈滞后为正 dphi（fit 用 sin 基准，滞后 δ 得 phase_f = 90°+ωδ）。
// 命令 50Hz（与 RL 一致，每步 20ms），最终 steps = round(T_wheel/20ms)。
void Example38_ActionDelayMeasure() {
    printf("\n========== 示例 38：执行器延迟辨识（Action Delay） ==========\n");
    printf("[WARN] 将使能 16 电机并起立到 RL 默认姿态（10s），四腿支撑、轮子悬空。\n");
    printf("       阶段A 腿位置扫频（calf ±0.03rad）→ 闭环滞后（上界）；\n");
    printf("       阶段B 轮扭矩扫频（±1.0Nm）→ 纯传输延迟（主判据）。\n");
    printf("       全程约 1 分钟。Ctrl+C 随时急停。结果给出建议 action_delay_steps。\n\n");

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) { printf("[ERROR] MotorManager 初始化失败\n"); return; }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    signal(SIGINT, rl_signal_handler);
    g_rl_stop = 0;
    const int   HZ = 50;                 // 与 RL 控制频率一致
    const float DT = 1.0f / HZ;

    auto cleanup = [&]() {
        printf("[INFO] 失能 16 电机\n");
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++)
                motor_mgr.DisableMotor(cp, mi);
        thread_mgr.stop_thread("motor_receive");
        thread_mgr.stop_thread("motor_send");
        motor_mgr.Stop();
    };

    // ---- 使能 16 电机（阻抗模式，先写模式后使能）----
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    // ---- 起立到 DEFAULT_POSE（10s 慢插值，与 RL 循环目标一致避免跳变）----
    float stand_q[12], start_pos[12];
    for (int leg = 0; leg < 4; leg++) {
        for (int j = 0; j < 3; j++) {
            int p = leg * 3 + j;
            stand_q[leg * 3 + j] = rl::urdf_to_status(rl::DEFAULT_POSE[p], p);
            start_pos[leg * 3 + j] = motor_mgr.GetStatus(leg, j + 1).position;
        }
    }
    printf("[INFO] 起立中（10s）...\n");
    const int STAND_FRAMES = 500;
    for (int f = 0; f <= STAND_FRAMES && !g_rl_stop; f++) {
        float t = (float)f / STAND_FRAMES;
        for (int leg = 0; leg < 4; leg++)
            for (int j = 0; j < 3; j++)
                motor_mgr.SendImpedance(leg, j + 1,
                    start_pos[leg * 3 + j] + (stand_q[leg * 3 + j] - start_pos[leg * 3 + j]) * t,
                    0.0f, 200.0f, 20.0f, 0.0f);
        for (int cp = 0; cp < 4; cp++)
            motor_mgr.SendImpedance(cp, 4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        if (f % 100 == 0) { printf("\r  [%3.0f%%] ", t * 100); fflush(stdout); }
        usleep(1000000 / HZ);
    }
    printf("\n[INFO] 起立完成。\n");
    if (g_rl_stop) { cleanup(); return; }

    // ---- 基波最小二乘拟合：y = a·cos(ωt) + b·sin(ωt) + c ----
    // 返回基波幅度与相位（atan2(b,a)）。窗口内信号须是稳定正弦（丢过渡段）。
    auto fit_wave = [](const float* t, const float* y, int n, float f,
                       float& amp, float& phase) -> bool {
        if (n < 8) return false;
        float ym = 0.0f;
        for (int i = 0; i < n; i++) ym += y[i];
        ym /= n;
        float w = 2.0f * 3.14159265f * f;
        float Scc = 0, Scs = 0, Sss = 0, Scy = 0, Ssy = 0;
        for (int i = 0; i < n; i++) {
            float c = cosf(w * t[i]), s = sinf(w * t[i]);
            float yd = y[i] - ym;
            Scc += c * c; Scs += c * s; Sss += s * s;
            Scy += c * yd; Ssy += s * yd;
        }
        float det = Scc * Sss - Scs * Scs;
        if (fabsf(det) < 1e-9f) return false;
        float a = (Scy * Sss - Scs * Ssy) / det;
        float b = (Scc * Ssy - Scs * Scy) / det;
        amp = sqrtf(a * a + b * b);
        phase = atan2f(b, a);
        return true;
    };
    // 归一化相位差到 [-π, π]
    auto wrap_pi = [](float p) {
        while (p > 3.14159265f)  p -= 2.0f * 3.14159265f;
        while (p < -3.14159265f) p += 2.0f * 3.14159265f;
        return p;
    };

    struct FRes { float f; float t_ms; };
    const int MAX_RES = 64;
    FRes leg_res[MAX_RES];  int leg_n = 0;
    FRes wres[MAX_RES];     int wres_n = 0;
    float tbuf[256], cbuf[256], fbuf[256];

    // ---- 实际时钟基准：命令与反馈用同一真实时间轴，循环抖动不引入相位误差 ----
    using clk = std::chrono::steady_clock;
    auto t_zero = clk::now();
    auto t_now  = [&]() {
        return std::chrono::duration<float>(clk::now() - t_zero).count();
    };

    // ============ 阶段A：腿位置扫频（4 条腿 calf，位置 PD 约束，安全） ============
    // ⚠ 腿是位置闭环：测出的滞后含 PD+机械惯性（低频即滞后），是"上界"而非纯传输延迟。
    //   纯延迟的主判据看阶段B 轮通道（开环扭矩→速度，扣除积分 -90° 后余量 = 纯延迟）。
    const float LEG_AMP     = 0.03f;                       // ±0.03 rad ≈ ±1.7°，支撑状态不晃机身
    const float LEG_FREQ[4] = {0.5f, 1.0f, 2.0f, 3.0f};
    const float LEG_DUR     = 2.5f;
    const int   NS          = (int)(LEG_DUR * HZ);         // 125 点
    printf("\n========== 阶段A：腿位置扫频（4×calf，±%.2f rad，闭环滞后/上界） ==========\n", LEG_AMP);
    for (int leg = 0; leg < 4 && !g_rl_stop; leg++) {
        float q0 = motor_mgr.GetStatus(leg, 3).position;  // 扫频基准 = 当前 calf 角
        for (int fi = 0; fi < 4 && !g_rl_stop; fi++) {
            float f = LEG_FREQ[fi];
            float w = 2.0f * 3.14159265f * f;
            for (int k = 0; k < NS; k++) {
                float t = t_now();                        // 实际时刻（命令/反馈同轴）
                tbuf[k] = t;
                cbuf[k] = LEG_AMP * sinf(w * t);
                for (int L = 0; L < 4; L++)
                    for (int j = 0; j < 3; j++)
                        motor_mgr.SendImpedance(L, j + 1,
                            (L == leg && j == 2) ? (q0 + cbuf[k]) : stand_q[L * 3 + j],
                            0.0f, rl::LEG_KP, rl::LEG_KD, 0.0f);
                fbuf[k] = motor_mgr.GetStatus(leg, 3).position - q0;
                usleep(1000000 / HZ);
            }
            int skip = (int)(0.5f / f / DT) + 2;          // 丢前 0.5 周期（低频过渡更长）
            if (skip > NS - 10) skip = NS - 10;
            float amp_c, ph_c, amp_f, ph_f;
            bool ok = fit_wave(tbuf + skip, cbuf + skip, NS - skip, f, amp_c, ph_c) &&
                      fit_wave(tbuf + skip, fbuf + skip, NS - skip, f, amp_f, ph_f);
            if (ok && amp_f > 1e-4f) {
                float dphi = wrap_pi(ph_f - ph_c);        // 滞后为正（物理）
                float tms  = dphi / w * 1000.0f;          // 等效延迟（含闭环动态，上界）
                if (tms > 0) leg_res[leg_n++] = {f, tms};
                printf("  腿%d calf  f=%4.1fHz  滞后=%+6.1f°  T_上界=%6.1f ms  amp=%.4f rad\n",
                       leg, f, dphi * 180.0f / 3.14159265f, tms, amp_f);
            } else {
                printf("  [跳过] 腿%d calf f=%4.1fHz 拟合失败/幅值过小\n", leg, f);
            }
            usleep(300000);   // 频率间静置，位姿稳定
        }
    }

    // ============ 阶段B：轮子扭矩扫频（悬空，主判据） ============
    // 扭矩→轮速是积分环节（恒滞后 -90°），总滞后扣除 -90° 后余量 = 纯传输延迟 δ。
    // 死区摩擦会污染低速段，4~6Hz 较可信。W_AMP 降到 1.0 减少轮速超限被跳过。
    const float W_AMP     = 1.0f;                          // 超过静摩擦(0.5~0.8Nm)，连续转动
    const float W_FREQ[3] = {2.0f, 4.0f, 6.0f};            // 低频下扭矩→速度幅值过大，从 2Hz 起
    const float W_DUR     = 1.5f;
    const int   WN        = (int)(W_DUR * HZ);             // 75 点
    const int   WSKIP     = 10;
    printf("\n========== 阶段B：轮扭矩扫频（±%.2f Nm，悬空，扣除积分-90°=纯延迟） ==========\n", W_AMP);
    for (int w = 0; w < 4 && !g_rl_stop; w++) {
        for (int fi = 0; fi < 3 && !g_rl_stop; fi++) {
            float f = W_FREQ[fi];
            float ww = 2.0f * 3.14159265f * f;
            bool over = false;
            for (int k = 0; k < WN; k++) {
                float t = t_now();
                tbuf[k] = t;
                cbuf[k] = W_AMP * sinf(ww * t);
                for (int L = 0; L < 4; L++)
                    for (int j = 0; j < 3; j++)
                        motor_mgr.SendImpedance(L, j + 1, stand_q[L * 3 + j],
                                                0.0f, rl::LEG_KP, rl::LEG_KD, 0.0f);
                for (int c = 0; c < 4; c++)
                    motor_mgr.SendImpedance(c, 4, 0.0f, 0.0f, 0.0f, 0.0f,
                                            c == w ? cbuf[k] : 0.0f);
                float vel = motor_mgr.GetStatus(w, 4).velocity;
                fbuf[k] = vel;
                if (fabsf(vel) > 8.0f) over = true;       // 幅值过大保护，跳过该频率
                usleep(1000000 / HZ);
            }
            if (over) {
                printf("  [跳过] 轮%d f=%4.1fHz 轮速超 8 rad/s\n", w, f);
                continue;
            }
            float amp_c, ph_c, amp_f, ph_f;
            bool ok = fit_wave(tbuf + WSKIP, cbuf + WSKIP, WN - WSKIP, f, amp_c, ph_c) &&
                      fit_wave(tbuf + WSKIP, fbuf + WSKIP, WN - WSKIP, f, amp_f, ph_f);
            if (ok && amp_f > 1e-3f) {
                float dphi = wrap_pi(ph_f - ph_c);        // 总滞后（含积分 -90°），滞后为正
                if (dphi > 1.5707963f) {                  // 总滞后必须 > 90° 才有正延迟
                    float tms = (dphi - 1.5707963f) / ww * 1000.0f;
                    if (tms > 0) wres[wres_n++] = {f, tms};
                    printf("  轮%d  f=%4.1fHz  总滞后=%+6.1f°  纯延迟 T=%6.1f ms  amp=%.3f\n",
                           w, f, dphi * 180.0f / 3.14159265f, tms, amp_f);
                } else {
                    printf("  [跳过] 轮%d f=%4.1fHz 总滞后<90°（摩擦/噪声），无效\n", w, f);
                }
            } else {
                printf("  [跳过] 轮%d f=%4.1fHz 拟合失败/幅值过小\n", w, f);
            }
            usleep(300000);
        }
    }

    // ---- 汇总 ----
    printf("\n========== 结果汇总 ==========\n");
    auto avg_t = [](const FRes* r, int n) -> float {
        if (n <= 0) return 0.0f;
        float s = 0; for (int i = 0; i < n; i++) s += r[i].t_ms;
        return s / n;
    };
    float t_leg = avg_t(leg_res, leg_n);   // 上界
    float t_w   = avg_t(wres, wres_n);     // 纯延迟（主判据）
    printf("  腿闭环滞后（上界）：%d 个有效点，平均 T_leg ≈ %.1f ms（含 PD+机械惯性，仅作上限参考）\n",
           leg_n, t_leg);
    printf("  轮纯延迟（主判据）：%d 个有效点，平均 T_wheel ≈ %.1f ms（扣除积分 -90°）\n",
           wres_n, t_w);

    float t_total = t_w > 0.0f ? t_w : t_leg;   // 主判据无效时退用腿上界
    int steps = (int)roundf(t_total / 20.0f);
    if (steps < 1) steps = 1;
    printf("\n  纯传输延迟 T_delay ≈ %.1f ms → 建议 action_delay_steps = %d（50Hz，每步 20ms）\n",
           t_total, steps);
    if (wres_n == 0 && leg_n == 0)
        printf("  ⚠ 两通道均无有效数据，请检查电机连接、幅度/频率参数\n");
    else if (wres_n == 0)
        printf("  ⚠ 轮通道无有效数据，以上界 T_leg 代替（偏保守）；建议调低 W_AMP 后重测轮通道\n");

    cleanup();
    printf("[INFO] 示例 38 完成\n");
}

// ================= 示例 51：起立 → RL 站立 → 回车趴下 =================
// 目的：完整流程验证——插值起立到 STAND，进 RL 站立循环（50Hz），按回车缓慢趴下。
// 流程：起立(10s STAND {0,-60,60}) → 过渡 DEFAULT_POSE(1s) → RL 站立循环(回车退出) →
//       趴下(12s 缓降到 LIE_DOWN，手动标定值) → 保持 2s → 失能。
// 安全：起立/趴下慢速插值、轮子 0 速弱增益 + 站立门控锁轮、跌倒检测、Ctrl+C 急停。
void Example51_StandRLThenLieDown() {
    printf("\n========== Example 51: 起立 → RL 站立 → 回车趴下 ==========\n");
    printf("[INFO] 起立后 RL 站立，按回车触发缓慢趴下（LIE_DOWN）。Ctrl+C 急停。\n\n");
    const int HZ = 50;

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) { printf("[ERROR] 初始化失败\n"); return; }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // 使能：腿 IMPEDANCE（PreEnable 零扭矩）+ 轮 SPEED 0 速弱增益（软启动）
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.PreEnableZeroTorque(cp, mi);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    // IMU（可选）
    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    if (!imu_ok) printf("[WARN] IMU 打开失败，gyro/quat 用默认值\n");

    // ---- 起立到 STAND（真机角 {0,-60,60}，10s）----
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }
    float start_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            start_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    printf("[INFO] 起立中（10s 到 STAND {0,-60,60}°）...\n");
    for (int f = 0; f <= 500; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 500;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = start_pos[cp * 3 + mi - 1]
                          + (stand_q[cp * 3 + mi - 1] - start_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  起立 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }

    // ---- 过渡到 DEFAULT_POSE（1s，RL 基准）----
    float dp_q[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            dp_q[leg * 3 + j] = rl::urdf_to_status(rl::DEFAULT_POSE[leg * 3 + j], leg * 3 + j);
    printf("[INFO] 过渡到 DEFAULT_POSE（1s）...\n");
    for (int f = 0; f <= 50; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 50;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = stand_q[cp * 3 + mi - 1]
                          + (dp_q[cp * 3 + mi - 1] - stand_q[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已站立，进入 RL 站立循环\n");

    // ---- RL 站立循环（50Hz），回车触发退出 → 趴下 ----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）
    float last_action[16] = {0.0f};
    float wheel_v_lp[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float CMD_BIAS_VX = -0.05f;   // 抵消策略前冲（同 Example36）
    float cmd[3] = {CMD_BIAS_VX, 0.0f, 0.0f};
    int step = 0;
    printf("[INFO] RL 站立循环中（cmd 固定 %+.2f 站立）。按回车趴下，Ctrl+C 急停\n", CMD_BIAS_VX);
    printf("  （等待回车...）\n"); fflush(stdout);

    while (!g_rl_stop) {
        // 读 16 电机（CAN 顺序）
        float pos_can[16], vel_can[16];
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                MotorStatus st = motor_mgr.GetStatus(cp, mi);
                int mjx = cp * 4 + (mi - 1);
                pos_can[mjx] = st.position;
                vel_can[mjx] = st.velocity;
            }
        // CAN → URDF
        float pos_policy[16], vel_policy[16];
        for (int i = 0; i < 16; i++) {
            pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
            vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
        }
        float gyro[3] = {0, 0, 0}, quat[4] = {1, 0, 0, 0};
        if (imu_ok) {
            imu.GetGyro(gyro[0], gyro[1], gyro[2]);
            imu.GetQuat(quat[0], quat[1], quat[2], quat[3]);
        }
        // obs → 推理 → 下发
        float obs[64];
        rl::build_observation(gyro, quat, pos_policy, vel_policy, last_action, cmd, step, obs);
        float action[16];
        rl::mlp_forward_clipped(obs, action);
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                int mjx = cp * 4 + (mi - 1);
                int p = rl::CAN_TO_POLICY[mjx];
                if (mi <= 3) {
                    float q = rl::urdf_to_status(rl::leg_pos_target(action[p], p), p);
                    const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                    motor_mgr.SendImpedance(cp, mi, q, 0.0f, rl::LEG_KP, rl::LEG_KD, ip.tau_ff);
                } else {
                    int w = p - rl::NUM_LEG_JOINTS;
                    float tv = rl::WHEEL_VEL_SCALE * action[p];
                    wheel_v_lp[w] += rl::WHEEL_CMD_ALPHA * (tv - wheel_v_lp[w]);
                    float cv = wheel_v_lp[w];
                    // 站立门控：无移动指令锁轮（防溜车）
                    if (fabsf(cmd[0]) < rl::WHEEL_CMD_MOVE_THR && fabsf(cmd[2]) < rl::WHEEL_CMD_MOVE_THR)
                        cv = 0.0f;
                    motor_mgr.SendSpeed(cp, mi, cv, rl::WHEEL_KVP, rl::WHEEL_KVI);
                }
            }
        for (int i = 0; i < 16; i++) last_action[i] = action[i];
        // 跌倒检测
        if (obs[8] > -0.34f) { printf("[WARN] 跌倒检测触发 (pgr_z=%.2f)，急停\n", obs[8]); break; }
        // 回车检测（stdin 非阻塞）
        struct pollfd pfd = {STDIN_FILENO, POLLIN, 0};
        if (poll(&pfd, 1, 0) > 0) {
            char c = 0;
            if (read(STDIN_FILENO, &c, 1) == 1 && c == '\n') {
                printf("\n[INFO] 收到回车，开始缓慢趴下\n");
                break;
            }
        }
        step++;
        usleep(1000000 / HZ);
    }
    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);

    // ---- 趴下（12s 缓降到 LIE_DOWN，轮 0 速弱增益保持）----
    float lie_q[12];
    for (int leg = 0; leg < 4; leg++) {
        lie_q[leg * 3 + 0] = deg2rad(LIE_DOWN_HIP_DEG);
        lie_q[leg * 3 + 1] = deg2rad(LIE_DOWN_THIGH_DEG);
        lie_q[leg * 3 + 2] = deg2rad(LIE_DOWN_CALF_DEG);
    }
    float cur_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            cur_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    printf("[INFO] 趴下中（12s 缓降到 LIE_DOWN {%.0f,%.0f,%.0f}°）...\n",
           LIE_DOWN_HIP_DEG, LIE_DOWN_THIGH_DEG, LIE_DOWN_CALF_DEG);
    for (int f = 0; f <= 600; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 600;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = cur_pos[cp * 3 + mi - 1]
                          + (lie_q[cp * 3 + mi - 1] - cur_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  趴下 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已趴下，保持 2s 稳定...\n");
    sleep(2);

    // ---- 清理 ----
    printf("[INFO] 失能...\n");
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);
    imu.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] 示例51 完成\n");
}

// ================= 示例 52：固定转向命令 RL（sim2real 对比用） =================
// 目的：真机跑固定 yaw=0.5 转向 5s，产出 rl_*.csv 轨迹，与 sim2sim 的 --record 输出对比
//       （同策略 v28/3000、同命令，隔离真机执行差异）。
// 流程：起立 STAND → 过渡 DEFAULT_POSE → RL 循环 cmd 固定 {0,0,0.5} 跑 250 步(5s) → 趴下失能。
// 对比数据：log/rl_*.csv（qrel/vel/act/pgr，POLICY order，与 sim2sim --record 字段对齐）。
// 安全：站立门控锁轮（防溜）、跌倒检测、Ctrl+C 急停。5s 是实测安全上限（10s 可能倒地）。
void Example52_FixedCmdYaw() {
    printf("\n========== Example 52: 固定转向命令 RL（yaw=0.5，5s，sim2real 对比） ==========\n");
    const int HZ = 50;
    const int RUN_STEPS = 250;              // 5s
    const float CMD[3] = {0.0f, 0.0f, 0.5f}; // vx=0, vy=0, yaw=0.5（对齐 sim2sim）

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) { printf("[ERROR] 初始化失败\n"); return; }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // 使能：腿 IMPEDANCE + 轮 SPEED 0 速弱增益（软启动）
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.PreEnableZeroTorque(cp, mi);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    if (!imu_ok) printf("[WARN] IMU 打开失败，gyro/quat 用默认值\n");

    // ---- 起立到 STAND（10s）----
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }
    float start_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            start_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    printf("[INFO] 起立中（10s 到 STAND {0,-60,60}°）...\n");
    for (int f = 0; f <= 500; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 500;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = start_pos[cp * 3 + mi - 1]
                          + (stand_q[cp * 3 + mi - 1] - start_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  起立 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    // 过渡 DEFAULT_POSE（1s）
    float dp_q[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            dp_q[leg * 3 + j] = rl::urdf_to_status(rl::DEFAULT_POSE[leg * 3 + j], leg * 3 + j);
    printf("[INFO] 过渡到 DEFAULT_POSE（1s）...\n");
    for (int f = 0; f <= 50; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 50;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = stand_q[cp * 3 + mi - 1]
                          + (dp_q[cp * 3 + mi - 1] - stand_q[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已站立，进入 RL 转向循环（yaw=0.5，5s）...\n");

    // ---- RL 循环：cmd 固定 {0,0,0.5}，跑 RUN_STEPS 步 ----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）
    float last_action[16] = {0.0f};
    float wheel_v_lp[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float cmd[3] = {CMD[0], CMD[1], CMD[2]};
    int step = 0;
    bool fell = false;

    for (step = 0; step < RUN_STEPS && !g_rl_stop; step++) {
        float pos_can[16], vel_can[16];
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                MotorStatus st = motor_mgr.GetStatus(cp, mi);
                int mjx = cp * 4 + (mi - 1);
                pos_can[mjx] = st.position;
                vel_can[mjx] = st.velocity;
            }
        float pos_policy[16], vel_policy[16];
        for (int i = 0; i < 16; i++) {
            pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
            vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
        }
        float gyro[3] = {0, 0, 0}, quat[4] = {1, 0, 0, 0};
        if (imu_ok) {
            imu.GetGyro(gyro[0], gyro[1], gyro[2]);
            imu.GetQuat(quat[0], quat[1], quat[2], quat[3]);
        }
        float obs[64];
        rl::build_observation(gyro, quat, pos_policy, vel_policy, last_action, cmd, step, obs);
        float action[16];
        rl::mlp_forward_clipped(obs, action);
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                int mjx = cp * 4 + (mi - 1);
                int p = rl::CAN_TO_POLICY[mjx];
                if (mi <= 3) {
                    float q = rl::urdf_to_status(rl::leg_pos_target(action[p], p), p);
                    const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                    motor_mgr.SendImpedance(cp, mi, q, 0.0f, rl::LEG_KP, rl::LEG_KD, ip.tau_ff);
                } else {
                    int w = p - rl::NUM_LEG_JOINTS;
                    float tv = rl::WHEEL_VEL_SCALE * action[p];
                    wheel_v_lp[w] += rl::WHEEL_CMD_ALPHA * (tv - wheel_v_lp[w]);
                    float cv = wheel_v_lp[w];
                    // 转向命令（cmd[2]=0.5 > 阈值）放开轮控
                    if (fabsf(cmd[0]) < rl::WHEEL_CMD_MOVE_THR && fabsf(cmd[2]) < rl::WHEEL_CMD_MOVE_THR)
                        cv = 0.0f;
                    motor_mgr.SendSpeed(cp, mi, cv, rl::WHEEL_KVP, rl::WHEEL_KVI);
                }
            }
        for (int i = 0; i < 16; i++) last_action[i] = action[i];
        // 诊断：每 25 步打印轮速 + pgr（对比用）
        if (step % 25 == 0) {
            MotorStatus w0 = motor_mgr.GetStatus(0, 4);
            printf("  [step %4d] cmd(%.1f,%.1f,%.1f) vW0=%.2f pgr_z=%.2f\n",
                   step, cmd[0], cmd[1], cmd[2], w0.velocity, obs[8]);
            fflush(stdout);
        }
        if (obs[8] > -0.34f) { printf("[WARN] 跌倒检测触发 (pgr_z=%.2f)，急停\n", obs[8]); fell = true; break; }
        usleep(1000000 / HZ);
    }
    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);
    printf("[INFO] 转向结束（%d 步%s），趴下...\n", step, fell ? "，中途跌倒" : "");

    // ---- 趴下（12s 缓降到 LIE_DOWN）----
    float lie_q[12];
    for (int leg = 0; leg < 4; leg++) {
        lie_q[leg * 3 + 0] = deg2rad(LIE_DOWN_HIP_DEG);
        lie_q[leg * 3 + 1] = deg2rad(LIE_DOWN_THIGH_DEG);
        lie_q[leg * 3 + 2] = deg2rad(LIE_DOWN_CALF_DEG);
    }
    float cur_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            cur_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    for (int f = 0; f <= 600; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 600;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = cur_pos[cp * 3 + mi - 1]
                          + (lie_q[cp * 3 + mi - 1] - cur_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  趴下 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已趴下，保持 2s...\n");
    sleep(2);

    // ---- 清理 ----
    printf("[INFO] 失能...\n");
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);
    imu.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] 示例52 完成\n");
}

// ================= 示例 56：固定 yaw 转向真机遥测录制（sim2real 对比） =================
// 目的：按 RL 侧 sim2real_recording_spec.md 采集"恒定 yaw 原地转向"真机遥测，供与
//       sim2sim 的 telemetry.npz 逐点对齐，定位原地转向 sim/真机不一致的根源。
// 流程：起立 STAND → 过渡 DEFAULT_POSE → RL 分段：静置(phase0,3s) → 转向 cmd{0,0,+0.5}
//       (phase1,5s) → 停(phase2,1s) → 趴下。全程每步(50Hz)落盘 CSV。
// 坐标系/字段（对齐 sim telemetry，见落盘 meta）：
//   q/qd/q_target = POLICY 序 URDF 约定（16：12 腿 + 4 轮）；tau 经 CONV_A 翻转(thigh=-1)
//   wheel_vel = vel_policy[12..15]（标定+低通轮速）；base_ang_vel = gyro(体坐标，Z_DOWN_X)
//   yaw/roll/pitch = 世界系 ZYX 欧拉（自 quat）；yaw_rate = gyro[2]
// 用法：狗落地、空间足够；跑完自动趴下。Ctrl+C 硬急停(失能)。
// ⚠ wheel tau（SPEED 固件速度环回读）可信度未核，若为 0/乱值按 N/A 处理。
void Example56_FixedYawRecord() {
    printf("\n========== Example 56: 固定 yaw 转向真机遥测录制 ==========\n");
    printf("[INFO] 50Hz RL。时序: 静置3s → yaw=+0.5 转5s → 停1s → 趴下。每步落盘 log/s2r_fixedyaw_*.csv\n");
    printf("[WARN] 狗落地原地转向，需空间足够、地面一致；跑完自动趴下，Ctrl+C 硬急停。\n\n");

    const int HZ = 50;
    const int PRE_STEPS  = 150;   // 静置 3s (cmd 0)
    const int TURN_STEPS = 250;   // 转向 5s (cmd yaw=+0.5)
    const int POST_STEPS = 50;    // 停 1s
    const int TOTAL = PRE_STEPS + TURN_STEPS + POST_STEPS;
    const float TURN_CMD[3] = {0.0f, 0.0f, 0.5f};  // vx=0, vy=0, yaw=+0.5（对齐 sim2sim）
    const float STILL_CMD[3] = {0.0f, 0.0f, 0.0f};

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) { printf("[ERROR] 初始化失败\n"); return; }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // 使能：腿 IMPEDANCE + 轮 SPEED 0 速弱增益（软启动）
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.PreEnableZeroTorque(cp, mi);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    if (!imu_ok) printf("[WARN] IMU 打开失败，gyro/quat 用默认值（数据缺 IMU，务必手动观察）\n");

    // ---- 起立到 STAND（10s）----
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }
    float start_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            start_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    printf("[INFO] 起立中（10s 到 STAND {0,-60,60}°）...\n");
    for (int f = 0; f <= 500; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 500;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = start_pos[cp * 3 + mi - 1]
                          + (stand_q[cp * 3 + mi - 1] - start_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  起立 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    // 过渡 DEFAULT_POSE（1s）
    float dp_q[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            dp_q[leg * 3 + j] = rl::urdf_to_status(rl::DEFAULT_POSE[leg * 3 + j], leg * 3 + j);
    printf("[INFO] 过渡到 DEFAULT_POSE（1s）...\n");
    for (int f = 0; f <= 50; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 50;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = stand_q[cp * 3 + mi - 1]
                          + (dp_q[cp * 3 + mi - 1] - stand_q[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已站立，进入 RL 录制（静置→yaw=0.5→停）...\n");

    // ---- S2R 遥测记录：log/rlrun_<ts>/trace.csv（recorder.begin 建目录 + 表头 + meta）----
    S2RRecorder::inst().begin(
        "Example56 fixed-yaw: vx=0 yaw=+0.5 5s (phase0 静置3s / 1 转向5s / 2 停1s)");

    // ---- RL 录制循环 ----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）
    float last_action[16] = {0.0f};
    float wheel_v_lp[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float cmd[3] = {STILL_CMD[0], STILL_CMD[1], STILL_CMD[2]};
    int step = 0;
    bool fell = false;

    for (step = 0; step < TOTAL && !g_rl_stop; step++) {
        int phase = (step < PRE_STEPS) ? 0 : (step < PRE_STEPS + TURN_STEPS ? 1 : 2);
        const float* cbase = (phase == 1) ? TURN_CMD : STILL_CMD;
        cmd[0] = cbase[0]; cmd[1] = cbase[1]; cmd[2] = cbase[2];
        if (step == PRE_STEPS) printf("[INFO] 进入转向段 yaw=+0.5（5s）...\n");
        if (step == PRE_STEPS + TURN_STEPS) printf("[INFO] 转向结束，停 1s...\n");

        float pos_can[16], vel_can[16], tau_can[16];
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                MotorStatus st = motor_mgr.GetStatus(cp, mi);
                int mjx = cp * 4 + (mi - 1);
                pos_can[mjx] = st.position;
                vel_can[mjx] = st.velocity;
                tau_can[mjx] = st.torque;
            }
        float pos_policy[16], vel_policy[16];
        for (int i = 0; i < 16; i++) {
            pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
            vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
        }
        float gyro[3] = {0, 0, 0}, quat[4] = {1, 0, 0, 0};
        if (imu_ok) {
            imu.GetGyro(gyro[0], gyro[1], gyro[2]);
            imu.GetQuat(quat[0], quat[1], quat[2], quat[3]);
        }
        float obs[64];
        rl::build_observation(gyro, quat, pos_policy, vel_policy, last_action, cmd, step, obs);
        float action[16];
        rl::mlp_forward_clipped(obs, action);

        // 记录每步目标/下发
        float qt[16] = {0.0f}, qtv[16] = {0.0f};   // q_target/qd_target（轮 q_target=0，qtv 承载轮下发速度）
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                int mjx = cp * 4 + (mi - 1);
                int p = rl::CAN_TO_POLICY[mjx];
                if (mi <= 3) {
                    float q_t_urdf = rl::leg_pos_target(action[p], p);
                    qt[mjx] = q_t_urdf;
                    qtv[mjx] = 0.0f;
                    float q = rl::urdf_to_status(q_t_urdf, p);
                    const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                    motor_mgr.SendImpedance(cp, mi, q, 0.0f, rl::LEG_KP, rl::LEG_KD, ip.tau_ff);
                } else {
                    int w = p - rl::NUM_LEG_JOINTS;
                    float tv = rl::WHEEL_VEL_SCALE * action[p];
                    wheel_v_lp[w] += rl::WHEEL_CMD_ALPHA * (tv - wheel_v_lp[w]);
                    float cv = wheel_v_lp[w];
                    if (fabsf(cmd[0]) < rl::WHEEL_CMD_MOVE_THR && fabsf(cmd[2]) < rl::WHEEL_CMD_MOVE_THR)
                        cv = 0.0f;
                    motor_mgr.SendSpeed(cp, mi, cv, rl::WHEEL_KVP, rl::WHEEL_KVI);
                    qtv[mjx] = cv;   // 轮目标速度（记录真实下发值）
                }
            }
        for (int i = 0; i < 16; i++) last_action[i] = action[i];

        // tau → policy 序 URDF（CONV_A；thigh=-1）；wheel 用 GetStatus 扭矩
        float tau_policy[16];
        for (int i = 0; i < 16; i++)
            tau_policy[i] = rl::CONV_A[i] * tau_can[rl::POLICY_TO_CAN[i]];

        // S2R 落盘一行（qt/qtv 从 mjx 序转 policy 序；欧拉在 recorder 内算）
        float qt_p[16], qtv_p[16];
        for (int i = 0; i < 16; i++) {
            qt_p[i]  = qt[rl::POLICY_TO_CAN[i]];
            qtv_p[i] = qtv[rl::POLICY_TO_CAN[i]];
        }
        S2RRecorder::inst().step(step, phase, cmd, qt_p, qtv_p,
                                 pos_policy, vel_policy, tau_policy, quat, gyro);

        // 诊断：每 25 步打印（步内命令/轮0速/pgr 供人工对照）
        if (step % 25 == 0) {
            MotorStatus w0 = motor_mgr.GetStatus(0, 4);
            printf("  [%4d p%d] cmd(%.1f,%.1f,%.1f) vW0=%.2f pgr_z=%.2f\n",
                   step, phase, cmd[0], cmd[1], cmd[2], w0.velocity, obs[8]);
            fflush(stdout);
        }
        if (obs[8] > -0.34f) { printf("[WARN] 跌倒检测触发 (pgr_z=%.2f)，急停\n", obs[8]); fell = true; break; }
        usleep((useconds_t)(1e6f / HZ));
    }
    S2RRecorder::inst().finish();
    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);
    printf("[INFO] 录制结束：%d/%d 步%s，趴下...\n",
           step, TOTAL, fell ? "，中途跌倒" : "");

    // ---- 趴下（12s 缓降到 LIE_DOWN）----
    float lie_q[12];
    for (int leg = 0; leg < 4; leg++) {
        lie_q[leg * 3 + 0] = deg2rad(LIE_DOWN_HIP_DEG);
        lie_q[leg * 3 + 1] = deg2rad(LIE_DOWN_THIGH_DEG);
        lie_q[leg * 3 + 2] = deg2rad(LIE_DOWN_CALF_DEG);
    }
    float cur_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            cur_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    for (int f = 0; f <= 600; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 600;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = cur_pos[cp * 3 + mi - 1]
                          + (lie_q[cp * 3 + mi - 1] - cur_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  趴下 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已趴下，保持 2s...\n");
    sleep(2);

    // ---- 清理 ----
    printf("[INFO] 失能...\n");
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);
    imu.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] 示例56 完成。\n");
}

// ================= 示例 53：RL 站立下重力前馈测量 =================
// 目的：进 RL 站立循环（策略控制腿，实际工作姿态），读各关节稳态 cal_torque，
//       作为 JOINT_IMPEDANCE.tau_ff 的重力前馈标定值。
// 原理：狗静止站立时电机输出扭矩 = 重力负载（动态项≈0），稳态均值即 tau_ff 需求。
//       用 RL 参数（rl::LEG_KP/KD + 当前 tau_ff）由策略控制站立，姿态更真实。
// 流程：起立 STAND → 过渡 DEFAULT_POSE → RL 站立 250 步 → 记录末 150 步(3s)
//       12 关节 cal_torque 稳态均值 → 打印建议 tau_ff → 失能。
// 注意：若狗站不稳（塌/抖），kp×err 会污染读数——需先保证站立稳定再采。
void Example53_MeasureGravityFF() {
    printf("\n========== Example 53: RL 站立下重力前馈测量 ==========\n");
    printf("[INFO] 进 RL 站立循环，记录 12 关节稳态 cal_torque（= 重力前馈需求）。\n\n");
    const int HZ = 50;
    const int WARM_STEPS = 100;   // 热身（让姿态稳定）
    const int REC_STEPS  = 1000;  // 记录 20s（更长采样，均值更稳）

    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    if (!motor_mgr.Initialize(thread_mgr)) { printf("[ERROR] 初始化失败\n"); return; }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);

    // 使能：腿 IMPEDANCE + 轮 SPEED 0 速弱增益
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            motor_mgr.PreEnableZeroTorque(cp, mi);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    if (!imu_ok) printf("[WARN] IMU 打开失败，gyro/quat 用默认值\n");

    // ---- 起立到 STAND（10s）----
    float stand_q[12];
    for (int leg = 0; leg < 4; leg++) {
        stand_q[leg * 3 + 0] = deg2rad(STAND_HIP_DEG);
        stand_q[leg * 3 + 1] = deg2rad(STAND_THIGH_DEG);
        stand_q[leg * 3 + 2] = deg2rad(STAND_CALF_DEG);
    }
    float start_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            start_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    printf("[INFO] 起立中（10s 到 STAND {0,-60,60}°）...\n");
    for (int f = 0; f <= 500; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 500;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = start_pos[cp * 3 + mi - 1]
                          + (stand_q[cp * 3 + mi - 1] - start_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  起立 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    // 过渡 DEFAULT_POSE（1s）
    float dp_q[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            dp_q[leg * 3 + j] = rl::urdf_to_status(rl::DEFAULT_POSE[leg * 3 + j], leg * 3 + j);
    printf("[INFO] 过渡到 DEFAULT_POSE（1s）...\n");
    for (int f = 0; f <= 50; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 50;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = stand_q[cp * 3 + mi - 1]
                          + (dp_q[cp * 3 + mi - 1] - stand_q[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        usleep(1000000 / HZ);
    }

    // ---- RL 站立循环：热身 + 记录 cal_torque ----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);   // 500Hz 摩擦前馈（override，见 examples_common）
    float last_action[16] = {0.0f};
    float wheel_v_lp[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float CMD_BIAS_VX = -0.05f;
    float cmd[3] = {CMD_BIAS_VX, 0.0f, 0.0f};
    float sum_tau[12] = {0.0f};
    int rec_cnt = 0;
    int step = 0;

    for (step = 0; step < WARM_STEPS + REC_STEPS && !g_rl_stop; step++) {
        float pos_can[16], vel_can[16];
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                MotorStatus st = motor_mgr.GetStatus(cp, mi);
                int mjx = cp * 4 + (mi - 1);
                pos_can[mjx] = st.position;
                vel_can[mjx] = st.velocity;
            }
        float pos_policy[16], vel_policy[16];
        for (int i = 0; i < 16; i++) {
            pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
            vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
        }
        float gyro[3] = {0, 0, 0}, quat[4] = {1, 0, 0, 0};
        if (imu_ok) {
            imu.GetGyro(gyro[0], gyro[1], gyro[2]);
            imu.GetQuat(quat[0], quat[1], quat[2], quat[3]);
        }
        float obs[64];
        rl::build_observation(gyro, quat, pos_policy, vel_policy, last_action, cmd, step, obs);
        float action[16];
        rl::mlp_forward_clipped(obs, action);
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 4; mi++) {
                int mjx = cp * 4 + (mi - 1);
                int p = rl::CAN_TO_POLICY[mjx];
                if (mi <= 3) {
                    float q = rl::urdf_to_status(rl::leg_pos_target(action[p], p), p);
                    const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                    motor_mgr.SendImpedance(cp, mi, q, 0.0f, rl::LEG_KP, rl::LEG_KD, ip.tau_ff);
                    // 记录段：累计稳态 cal_torque
                    if (step >= WARM_STEPS) {
                        sum_tau[cp * 3 + mi - 1] += motor_mgr.GetStatus(cp, mi).torque;
                    }
                } else {
                    int w = p - rl::NUM_LEG_JOINTS;
                    float tv = rl::WHEEL_VEL_SCALE * action[p];
                    wheel_v_lp[w] += rl::WHEEL_CMD_ALPHA * (tv - wheel_v_lp[w]);
                    float cv = wheel_v_lp[w];
                    if (fabsf(cmd[0]) < rl::WHEEL_CMD_MOVE_THR && fabsf(cmd[2]) < rl::WHEEL_CMD_MOVE_THR)
                        cv = 0.0f;
                    motor_mgr.SendSpeed(cp, mi, cv, rl::WHEEL_KVP, rl::WHEEL_KVI);
                }
            }
        for (int i = 0; i < 16; i++) last_action[i] = action[i];
        if (obs[8] > -0.34f) { printf("[WARN] 跌倒检测触发，急停\n"); break; }
        if (step >= WARM_STEPS) rec_cnt++;
        usleep(1000000 / HZ);
    }
    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);

    // ---- 打印建议 tau_ff ----
    if (rec_cnt > 0) {
        const char* legname[4] = {"FL", "FR", "RL", "RR"};
        const char* jname[3]   = {"hip", "thigh", "calf"};
        printf("\n=== 重力前馈建议（RL 站立稳态 cal_torque 均值，%d 步）===\n", rec_cnt);
        for (int leg = 0; leg < 4; leg++) {
            printf("  %s: ", legname[leg]);
            for (int j = 0; j < 3; j++) {
                float avg = sum_tau[leg * 3 + j] / rec_cnt;
                printf("%s %+6.1f Nm  ", jname[j], avg);
            }
            printf("\n");
        }
        // 四腿平均建议
        printf("\n  → 建议 JOINT_IMPEDANCE.tau_ff（四腿平均，上层坐标系）:\n");
        float avg_j[3] = {0, 0, 0};
        for (int j = 0; j < 3; j++) {
            float a = 0;
            for (int leg = 0; leg < 4; leg++) a += sum_tau[leg * 3 + j] / rec_cnt;
            a /= 4.0f;
            avg_j[j] = a;
            printf("    %-6s tau_ff %+.1f Nm\n", jname[j], a);
        }
        printf("    （狗站得越稳，读数越接近纯重力；若塌/抖需先稳住再采）\n");

        // ---- 与表内当前值对比并给判定（2026-09-29 新增）----
        // 背景：`include/motor/motor_calibration.h` 的 JOINT_IMPEDANCE[..][THIGH].tau_ff
        //   代码是 +5.0f，而行内注释与 commit 6546688 的提交信息都写 −5，一直未定论。
        //   本段把"实测需要多少"和"表内当前填了什么"并排放出来，
        //   **符号相反时基本可以直接判定表内符号写错了**（这是"抬腿无力/整体下塌"的常见病因）。
        printf("\n  === 与表内当前值对比（差异大 → 优先改表；符号相反 → 表内符号很可能错了）===\n");
        printf("  %-6s %10s %12s %10s   %s\n", "关节", "表内值", "实测建议", "差值", "判定");
        for (int j = 0; j < 3; j++) {
            // 四路表值本来应一致；不一致时取 0 号腿并提示
            const float tab = GetJointImpedance(0, j + 1).tau_ff;
            bool uniform = true;
            for (int leg = 1; leg < 4; leg++)
                if (fabsf(GetJointImpedance(leg, j + 1).tau_ff - tab) > 1e-3f) uniform = false;

            const float diff = avg_j[j] - tab;
            const char* verdict;
            if (fabsf(avg_j[j]) < 1.0f && fabsf(tab) < 1.0f)   verdict = "都在 0 附近，无需改";
            else if (tab * avg_j[j] < 0.0f)                     verdict = "⚠ 符号相反 → 表内符号很可能错";
            else if (fabsf(diff) > 5.0f)                        verdict = "量级偏差较大，建议按实测改";
            else if (fabsf(diff) > 2.0f)                        verdict = "可微调";
            else                                                verdict = "一致，保持";
            printf("  %-6s %+10.1f %+12.1f %+10.1f   %s%s\n", jname[j], tab, avg_j[j], diff,
                   verdict, uniform ? "" : "（四路表值不一致，此处列的是 CAN0）");
        }
        printf("  ⚠ 提醒：改 tau_ff 后请重跑本示例复核（收敛后误差应变小）；\n");
        printf("     若改符号后变差，立即改回 —— 这是真机行为改动，务必人在现场。\n");
    } else {
        printf("[WARN] 未采到记录步（提前中断）\n");
    }

    // ---- 测量结束，趴下（12s 缓降到 LIE_DOWN，轮 0 速弱增益保持）----
    float lie_q[12];
    for (int leg = 0; leg < 4; leg++) {
        lie_q[leg * 3 + 0] = deg2rad(LIE_DOWN_HIP_DEG);
        lie_q[leg * 3 + 1] = deg2rad(LIE_DOWN_THIGH_DEG);
        lie_q[leg * 3 + 2] = deg2rad(LIE_DOWN_CALF_DEG);
    }
    float cur_pos[12];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++)
            cur_pos[cp * 3 + mi - 1] = motor_mgr.GetStatus(cp, mi).position;
    printf("\n[INFO] 测量结束，趴下中（12s 缓降到 LIE_DOWN {%.0f,%.0f,%.0f}°）...\n",
           LIE_DOWN_HIP_DEG, LIE_DOWN_THIGH_DEG, LIE_DOWN_CALF_DEG);
    for (int f = 0; f <= 600; f++) {
        if (g_rl_stop) break;
        float t = (float)f / 600;
        for (int cp = 0; cp < 4; cp++)
            for (int mi = 1; mi <= 3; mi++) {
                float pos = cur_pos[cp * 3 + mi - 1]
                          + (lie_q[cp * 3 + mi - 1] - cur_pos[cp * 3 + mi - 1]) * t;
                motor_mgr.SendImpedance(cp, mi, pos, 0.0f, 200.0f, 20.0f, 0.0f);
            }
        if (f % 100 == 0) printf("  趴下 %4.0f%%\n", t * 100.0f);
        usleep(1000000 / HZ);
    }
    printf("[INFO] 已趴下，保持 2s 稳定...\n");
    sleep(2);

    // ---- 失能 ----
    printf("\n[INFO] 失能...\n");
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            motor_mgr.DisableMotor(cp, mi);
    imu.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] 示例53 完成\n");
}

// =====================================================================
//  示例 61：站立 / 原地转向 专精策略的手柄遥操作（sim2real 对比用）
//
//  策略：运行时强制 standstep_s4 / iteration_10000（2026-10-02）——与全局默认 POLICY_VARIANT 无关
//        训练命令分布**只有两类**：静止站立 [0,0,0] 与原地迈步转向 [0,0,wz]
//        （notes 原文："stop [0,0,0] and turn [0,0,wz] commands only"，
//          对角轻抬腿 + 轮差速偏航，平地）。**不支持 vx 前进**。
//  目的：用同一套手柄操作在真机上做这两个动作，全程录 500 Hz 统一数据集，
//        与 sim2sim（RL_Train/code/src/sim2sim.py --gamepad，或
//        dogurdf_sim2sim_deploy --record）跑同一串命令对比，定位 gap。
//
//  手柄映射（与我方 sim2sim 的 gamepad 约定一致）：
//    右摇杆水平 (right_stick_x) → cmd_wz（左推 = +wz），死区内 → 严格 [0,0,0]
//    A 键按住                    → 强制站立（屏蔽转向，等于命令 [0,0,0]）
//    B / START 键                 → 优雅趴下（12s 缓降；Ctrl+C 仍为硬急停）
//    q 键                         → 优雅退出（失能轮 + 腿回位）
//    左摇杆**不参与**（该策略未见过 vx≠0，喂了属分布外）
// =====================================================================
void Example61_RLStandTurnTeleop() {
    printf("\n========== 示例 61：站立 / 原地转向 手柄遥操作（sim2real 对比）==========\n");

    // 本示例专为 standstep_s4（站立/原地转向，vx 恒 0）而写 → 运行时强制该变体，
    // 与全局默认 POLICY_VARIANT 无关（Example37 走 9754，二者可同进程共存）。
    rl::SetPolicyVariant(rl::POLICY_STANDTURN_10000);
    const rl::PolicyWeights& policy = rl::CurrentPolicy();
    printf("[策略] %s\n", policy.name);

    if (policy.has_forward_vx) {
        printf("[ERROR] 当前策略 %s 支持 vx 前进，本示例专为 standstep_s4 而写。\n", policy.name);
        printf("        若要用旧策略走遥操作，请用 Example37_RLTeleopControl。\n");
        return;
    }

    // ---- 参数（都在训练分布内；要更激进/更保守只改这里）----
    constexpr float TURN_MAX_WZ  = 0.7f;   // 满推转向命令 rad/s（训练范围 ±1.0，这里保守取 0.7）
    constexpr float STAND_DEAD    = 0.15f; // 摇杆死区：小于它 ⇒ 命令严格 [0,0,0] = 站立
    // TURN_LATCH: true ⇒ 一旦越过死区就输出满幅 ±TURN_MAX_WZ（最贴近"只有两个动作"的字面语义）；
    //             false ⇒ 死区外线性映射（策略训练时 wz 是连续采样的，两者都在分布内）。
    constexpr bool TURN_LATCH = false;
    // 数据集默认**开**（本示例的目的就是 gap 对比）；约 420 KB/s，注意磁盘。
    constexpr bool RECORD_DATASET = true;
    constexpr int  HZ = 50;

    // ---- 电机使能：腿阻抗 + 轮速度环（0 速弱增益软启动）----
    MotorManager& motor_mgr = MotorManager::GetInstance();
    ThreadManager thread_mgr;
    motor_mgr.SetTransport(&Usb2CanTransport::GetInstance());
    if (!motor_mgr.Initialize(thread_mgr)) {
        printf("[ERROR] MotorManager 初始化失败\n");
        return;
    }
    thread_mgr.start_thread("motor_receive");
    thread_mgr.start_thread("motor_send");
    sleep(1);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++) motor_mgr.SetControlMode(cp, mi, IMPEDANCE);
    for (int cp = 0; cp < 4; cp++) motor_mgr.SetControlMode(cp, 4, SPEED);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++) motor_mgr.PreEnableZeroTorque(cp, mi);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 3; mi++) motor_mgr.SendImpedance(cp, mi, 0, 0, 0, 0, 0);
    for (int cp = 0; cp < 4; cp++)
        motor_mgr.SendSpeed(cp, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    usleep(100000);
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++) motor_mgr.EnableMotor(cp, mi);
    usleep(200000);

    // ---- IMU（必需：姿态参与观测，且我们要记 gyro 看真实偏航率）----
    ImuDevice imu;
    imu.SetMount(ImuMount::Z_DOWN_X);
    bool imu_ok = imu.Initialize("/dev/ttyUSB0", 115200);
    if (!imu_ok)
        printf("[WARN] IMU 打开失败，gyro/quat 用默认值（机器人会失控，务必急停）\n");

    // ---- 手柄 ----
    XboxController controller;
    bool pad_ok = controller.Initialize();
    if (!pad_ok)
        printf("[WARN] 手柄未连接，命令将恒为站立 [0,0,0]；接入后需重启生效\n");

    // ---- 运控层 ----
    MotionController motion;
    MotionController::Config mcfg;
    mcfg.hz          = HZ;
    mcfg.max_vx      = 0.0f;          // 该策略不支持 vx，必须恒 0
    mcfg.max_wz      = TURN_MAX_WZ;
    mcfg.cmd_bias_vx = 0.0f;          // ⚠ 不要用 Ex37 的 -0.05：那是给前进策略抵轮子偏置的，
                                      //   对"只见过 [0,0,0] / [0,0,wz]"的策略属于分布外输入。
    motion.setConfig(mcfg);
    motion.init(motor_mgr, imu_ok ? &imu : nullptr);

    printf("[INFO] 起立中（10s 到 DEFAULT_POSE）...\n");
    if (!motion.standTo(rl::stand_pose(), 10.0f, []() { return g_rl_stop != 0; })) {
        printf("[WARN] 起立被中止，直接失能退出\n");
        signal(SIGINT, SIG_DFL);
        DisableRlFrictionFF(motor_mgr);
        motion.emergencyStop();
        imu.Shutdown();
        controller.Shutdown();
        thread_mgr.stop_thread("motor_receive");
        thread_mgr.stop_thread("motor_send");
        motor_mgr.Stop();
        printf("[INFO] Example61 完成（起立中止）\n");
        return;
    }
    printf("[INFO] 起立完成，进入 RL 循环\n");

    // ---- RL 主循环 ----
    g_rl_stop = 0;
    signal(SIGINT, rl_signal_handler);
    EnableRlFrictionFF(motor_mgr);

    float cmd[3] = {0.0f, 0.0f, 0.0f};
    motion.beginRL(cmd);

    S2RRecorder::inst().begin("Example61 站立/原地转向（手柄）");
    if (RECORD_DATASET) {
        S2RDataset::inst().Begin("Example61 standturn teleop");
        S2RDataset::inst().Meta("weight", policy.name);
        S2RDataset::inst().Meta("ckpt", policy.ckpt);
        S2RDataset::inst().Meta("example", "Example61_RLStandTurnTeleop");
        S2RDataset::inst().Meta("cmd_kind", "stand [0,0,0] / turn-in-place [0,0,wz]");
        printf("[DATA] 统一数据集已开启 → %s（约 420 KB/s；记得填 ground/负载 meta）\n",
               S2RDataset::inst().path());
    }

    printf("[INFO] RL 循环启动：右摇杆水平=原地转向（左=+wz），松手=A/回中=站立\n");
    printf("[INFO]            B/START=优雅趴下，Y=跑标准对比序列（推摇杆即中止序列）\n");
    printf("[INFO]            键盘（需终端有焦点）：q=退出，x=中止序列\n");
    printf("[INFO] 死区 %.2f，满推 wz=%.2f rad/s，模式=%s\n",
           STAND_DEAD, TURN_MAX_WZ, TURN_LATCH ? "latch(满幅)" : "proportional(线性)");

    // 标准对比序列（可复现的 sim↔real 命令串）：**手柄 Y 键**触发，推摇杆中止
    //   stand 5s → +wz 8s → stand 3s → −wz 8s → stand 3s
    // 选 5/8/3 秒是为了让"站立→转向"的过渡段足够长，便于在 sim/real 上都看清
    // 起动/停止的瞬态（这正是 gap 最明显的地方）。
    constexpr float TURN_SEQ_WZ = 0.5f;   // 序列用的转向命令（保守，训练范围 ±1.0 内）
    static const struct { float wz; float sec; const char* tag; } kSeq[] = {
        { 0.0f,        5.0f, "站立 stand"   },
        { +TURN_SEQ_WZ, 8.0f, "左转 turn +" },
        { 0.0f,        3.0f, "站立 stand"   },
        { -TURN_SEQ_WZ, 8.0f, "右转 turn −" },
        { 0.0f,        3.0f, "站立 stand"   },
    };
    int seq_idx = -1, seq_tick = 0;

    RawTerminal term;
    bool graceful = false, do_lie_down = false;
    bool prev_y = false;          // 手柄 Y 的上升沿检测（防按住连触发序列）
    int  tick = 0;
    LoopPacer pacer(HZ);          // 50Hz 绝对节拍（旧 usleep 会把推理/IO 耗时叠加到周期上）
    while (!g_rl_stop) {
        // 0) 手柄轮询（每拍一次）：序列的启动/中止与手动映射共用同一份状态
        XboxState st{};
        const bool have_pad = pad_ok;
        if (have_pad) { controller.Poll(); st = controller.GetState(); }
        const float stick_raw = have_pad ? -st.right_stick_x : 0.0f;   // 左推 = +wz

        // 0.5) B / START = 优雅趴下（与 Example37 一致；**每拍都查**，序列进行中也能随时退出；
        //      Ctrl+C 仍为硬急停）。放在这里而不是手动分支内，避免跑序列时按键失效。
        if (have_pad && (st.b || st.start)) {
            printf("\n[INFO] 手柄 %s 键：优雅趴下\n", st.b ? "B" : "START");
            do_lie_down = true;
            g_rl_stop = 1;
        }

        // 1) 键盘：q = 优雅退出；x = 中止对比序列（手柄侧用摇杆中止，见第 3 步）
        if (term.ok) {
            unsigned char key;
            while (read(STDIN_FILENO, &key, 1) == 1) {
                if (key == 'q' || key == 'Q') { graceful = true; g_rl_stop = 1; }
                else if (key == 'x' || key == 'X') {
                    if (seq_idx >= 0) printf("\n[SEQ] 序列已中止（键盘 x）→ 回手动\n");
                    seq_idx = -1;
                }
            }
        }

        // 2) **手柄 Y 键 = 启动标准对比序列**（现场不用碰终端：RawTerminal 读的是终端 stdin，
        //    键盘必须终端有焦点；手柄则不受影响）
        //    ⚠ 必须做**上升沿**检测：否则按住 Y 会在序列跑完后立刻重启下一轮。
        const bool y_pressed = have_pad && st.y && !prev_y;
        prev_y = have_pad && st.y;
        if (y_pressed && seq_idx < 0) {
            seq_idx = 0; seq_tick = 0;
            printf("\n[SEQ] 手柄 Y：开始标准对比序列 —— 站立 5s → 左转(%+.2f) 8s → 站立 3s → 右转(%+.2f) 8s → 站立 3s（共 27s）\n",
                   (double)TURN_SEQ_WZ, -(double)TURN_SEQ_WZ);
            printf("[SEQ] 中止方式：推一下摇杆 / 键盘 x（B 或 START 则直接优雅趴下退出）\n");
        }

        // 3) 摇杆推过死区 = 中止序列，立刻交回手动（最直觉的"抢控制权"动作）
        if (seq_idx >= 0 && fabsf(stick_raw) > STAND_DEAD) {
            seq_idx = -1;
            printf("\n[SEQ] 检测到摇杆输入 → 序列中止，回手动控制\n");
        }

        // 4) 标准对比序列：固定命令串 ⇒ 真机与仿真可以跑**同一条命令序列**，
        //    命令本身会写进数据集的 cmd_wz 列，离线按命令分段即可严格对齐。
        if (seq_idx >= 0) {
            const float dur_tick = kSeq[seq_idx].sec * HZ;
            if (seq_tick == 0)
                printf("[SEQ] 第 %d/%d 段：%s  wz=%+.2f（%.0fs）\n",
                       seq_idx + 1, (int)(sizeof(kSeq)/sizeof(kSeq[0])),
                       kSeq[seq_idx].tag, kSeq[seq_idx].wz, kSeq[seq_idx].sec);
            cmd[0] = 0.0f; cmd[1] = 0.0f; cmd[2] = kSeq[seq_idx].wz;
            motion.setCmd(cmd);
            if (++seq_tick >= (int)dur_tick) {
                seq_tick = 0;
                if (++seq_idx >= (int)(sizeof(kSeq)/sizeof(kSeq[0]))) {
                    seq_idx = -1;
                    printf("[SEQ] 序列结束（回站立 [0,0,0]）\n");
                }
            }
        }

        // 5) 手动映射（手柄 → 三通道命令；vx/vy 恒 0，只有 wz 可变）
        else if (have_pad) {
            float wz = 0.0f;
            if (st.a) {
                wz = 0.0f;                          // A：强制站立
            } else if (fabsf(stick_raw) <= STAND_DEAD) {
                wz = 0.0f;                          // 死区内 = 精确 [0,0,0]（站立）
            } else if (TURN_LATCH) {
                wz = (stick_raw > 0.0f ? 1.0f : -1.0f) * TURN_MAX_WZ;
            } else {
                wz = stick_raw * TURN_MAX_WZ;       // 死区外线性映射（与 sim2sim gamepad 一致）
            }
            cmd[0] = 0.0f;
            cmd[1] = 0.0f;
            cmd[2] = wz;
            motion.setCmd(cmd);
        }

        // 3) 注入数据集（命令 + IMU），供 sim2real 对齐
        if (S2RDataset::inst().active()) {
            float g[3], qd[4];
            if (imu_ok) { imu.GetGyro(g[0], g[1], g[2]); imu.GetQuat(qd[0], qd[1], qd[2], qd[3]); }
            else { g[0] = g[1] = g[2] = 0.0f; qd[0] = 1.0f; qd[1] = qd[2] = qd[3] = 0.0f; }
            S2RDataset::inst().SetImu(g, qd);
            S2RDataset::inst().SetCmd(cmd);
        }

        // 4) RL 一步
        if (!motion.rlStep()) {
            printf("[WARN] RL 急停：%s\n", motion.lastFault());
            break;
        }

        // 5) 每秒打印：命令 vs 实测偏航率（现场就能看出"跟不跟得上"）
        if (++tick % HZ == 0) {
            float gz = 0.0f;
            if (imu_ok) { float g[3]; imu.GetGyro(g[0], g[1], g[2]); gz = g[2]; }
            printf("  cmd=[%+.2f %+.2f %+.2f]  gyro_z=%+.3f rad/s  proj_gz=%+.3f\n",
                   cmd[0], cmd[1], cmd[2], gz, motion.lastGravZ());
        }

        pacer.wait();   // 绝对节拍：50Hz 不随推理/IO 耗时漂移
    }

    // ---- 收尾 ----
    if (do_lie_down) {
        printf("[INFO] 优雅趴下（12s 身体缓降）...\n");
        g_rl_stop = 0;
        motion.lieDown(12.0f, []() { return g_rl_stop != 0; });
        sleep(2);
    } else if (graceful) {
        printf("[INFO] 优雅退出：失能轮电机，腿回初始姿态（10s）...\n");
        g_rl_stop = 0;
        motion.returnToStart(10.0f, []() { return g_rl_stop != 0; });
    }

    signal(SIGINT, SIG_DFL);
    DisableRlFrictionFF(motor_mgr);
    S2RRecorder::inst().finish();
    if (S2RDataset::inst().active()) {
        S2RDataset::inst().Finish();
        printf("[DATA] 分析： python3 tool/dataset_health.py %s\n", S2RDataset::inst().path());
        printf("[DATA] 对比： 与 sim2sim 跑同一串命令后 python3 tool/compare_sim2real.py <sim.csv> <real.csv>\n");
    }

    printf("[INFO] 正在失能...\n");
    motion.emergencyStop();
    imu.Shutdown();
    controller.Shutdown();
    thread_mgr.stop_thread("motor_receive");
    thread_mgr.stop_thread("motor_send");
    motor_mgr.Stop();
    printf("[INFO] Example61 完成\n");
}
