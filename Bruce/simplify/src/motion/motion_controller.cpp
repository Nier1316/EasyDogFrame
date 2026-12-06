/**
 * @file    motion_controller.cpp
 * @brief   运控层实现（站立/回位 + RL 下发 + 安全兜底）
 * @details 从 Example36/37 抽取：起立插值、RL 主循环单步、优雅回位、急停。
 *          关节角约定见 rl_controller.h（策略在 URDF 约定，下发转真机指令角）。
 */
#include "motion/motion_controller.h"
#include "motion/robot_calibration.h"   // LIE_DOWN_*_DEG / deg2rad
#include "strategy/rl_controller.h"
#include "strategy/mlp.h"
#include "common/s2r_recorder.h"   // RL 遥测自动记录（Ex37 走 rlStep，在此统一采集）
#include "common/pose_stream.h"    // 姿态流：UDP 发给 tool/pose_view.py（POSE_STREAM=1 才启用）
#include <cstdio>
#include <cmath>
#include <unistd.h>

bool MotionController::init(MotorManager& mm, ImuDevice* imu) {
    mm_  = &mm;
    imu_ = imu;
    return true;
}

void MotionController::setConfig(const Config& cfg) { cfg_ = cfg; }
const MotionController::Config& MotionController::config() const { return cfg_; }

// 插值下发一轮：from/to 为真机指令角 [12]（腿），轮电机 0 速弱增益（SPEED 软启动）
void MotionController::sendInterpFrame(const float* from, const float* to, float t) {
    for (int leg = 0; leg < 4; leg++) {
        for (int j = 0; j < 3; j++) {
            float pos = from[leg * 3 + j] + (to[leg * 3 + j] - from[leg * 3 + j]) * t;
            mm_->SendImpedance(leg, j + 1, pos, 0.0f, cfg_.stand_kp, cfg_.stand_kd, 0.0f);
        }
        // 轮：SPEED 0 速 + 软启动弱增益（固件阻抗忽略 vel_des，轮速度控制走 SPEED 模式）
        mm_->SendSpeed(leg, 4, 0.0f, rl::WHEEL_SOFT_KVP, 0.0f);
    }
}

bool MotionController::standTo(const float target_urdf[12], float duration_s,
                               const std::function<bool()>& is_stopped) {
    // 未 init/依赖缺失时直接失败，避免解引用空指针崩溃（原先只在 emergencyStop 里判空）
    if (!mm_ || !target_urdf) return false;

    // 记录起始腿位（真机指令角），供 returnToStart 回位
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            start_pos_[leg * 3 + j] = mm_->GetStatus(leg, j + 1).position;
    // 目标转真机指令角
    for (int i = 0; i < 12; i++)
        target_urdf_[i] = rl::urdf_to_status(target_urdf[i], i);

    const int hz = cfg_.hz > 0 ? cfg_.hz : 50;   // 防 0 导致除零
    // 至少 1 帧：duration_s*hz 截断为 0 时 (float)f/total 会变成 0/0=NaN 直接下发
    int total = (int)(duration_s * hz);
    if (total < 1) total = 1;
    for (int f = 0; f <= total; f++) {
        if (is_stopped && is_stopped()) return false;
        sendInterpFrame(start_pos_, target_urdf_, (float)f / total);
        usleep(1000000 / hz);
    }
    return true;
}

bool MotionController::returnToStart(float duration_s,
                                     const std::function<bool()>& is_stopped) {
    if (!mm_) return false;
    disableWheels();   // 失能轮，防回位过程被带转

    float cur_pos[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            cur_pos[leg * 3 + j] = mm_->GetStatus(leg, j + 1).position;

    const int hz = cfg_.hz > 0 ? cfg_.hz : 50;
    int total = (int)(duration_s * hz);
    if (total < 1) total = 1;   // 防 0/0 → NaN 目标
    for (int f = 0; f <= total; f++) {
        if (is_stopped && is_stopped()) return false;
        sendInterpFrame(cur_pos, start_pos_, (float)f / total);
        usleep(1000000 / hz);
    }
    return true;
}

bool MotionController::lieDown(float duration_s,
                               const std::function<bool()>& is_stopped) {
    if (!mm_) return false;
    // 记录当前腿位（真机指令角），作为插值起点
    float cur_pos[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            cur_pos[leg * 3 + j] = mm_->GetStatus(leg, j + 1).position;

    // 趴下目标（真机角，LIE_DOWN_* 见 robot_calibration.h）
    float down_pos[12];
    for (int leg = 0; leg < 4; leg++) {
        down_pos[leg * 3 + 0] = deg2rad(LIE_DOWN_HIP_DEG);
        down_pos[leg * 3 + 1] = deg2rad(LIE_DOWN_THIGH_DEG);
        down_pos[leg * 3 + 2] = deg2rad(LIE_DOWN_CALF_DEG);
    }

    // 慢速插值：身体缓降，全程 PD 保持 + 轮子 0 速弱增益（sendInterpFrame 已处理）
    const int hz = cfg_.hz > 0 ? cfg_.hz : 50;
    int total = (int)(duration_s * hz);
    if (total < 1) total = 1;   // 防 0/0 → NaN 目标
    for (int f = 0; f <= total; f++) {
        if (is_stopped && is_stopped()) return false;
        sendInterpFrame(cur_pos, down_pos, (float)f / total);
        usleep(1000000 / hz);
    }
    return true;
}

bool MotionController::blendTo(const float target_urdf[12], float duration_s,
                               const std::function<bool()>& is_stopped) {
    if (!mm_ || !target_urdf) return false;
    // 起点 = 当前实测腿位（真机指令角）；**不碰 start_pos_**，returnToStart 仍回到起立前姿态
    float cur_pos[12], tgt_pos[12];
    for (int leg = 0; leg < 4; leg++)
        for (int j = 0; j < 3; j++)
            cur_pos[leg * 3 + j] = mm_->GetStatus(leg, j + 1).position;
    for (int i = 0; i < 12; i++)
        tgt_pos[i] = rl::urdf_to_status(target_urdf[i], i);

    const int hz = cfg_.hz > 0 ? cfg_.hz : 50;
    int total = (int)(duration_s * hz);
    if (total < 1) total = 1;   // 防 0/0 → NaN 目标
    for (int f = 0; f <= total; f++) {
        if (is_stopped && is_stopped()) return false;
        sendInterpFrame(cur_pos, tgt_pos, (float)f / total);
        usleep(1000000 / hz);
    }
    return true;
}

void MotionController::beginRL(const float init_cmd[3]) {
    for (int i = 0; i < 16; i++) last_action_[i] = 0.0f;
    for (int i = 0; i < 4; i++) wheel_v_lp_[i] = 0.0f;   // 轮速低通从 0 起步（起立期间轮 0 速）
    cmd_[0] = init_cmd[0]; cmd_[1] = init_cmd[1]; cmd_[2] = init_cmd[2];
    him_.reset();          // HIM 帧栈清零（= 训练侧新 episode 的 reset_him_history_on_done）
    fault_[0] = '\0';
    step_      = 0;
    rl_active_ = true;
}

void MotionController::setCmd(const float cmd[3]) {
    cmd_[0] = cmd[0]; cmd_[1] = cmd[1]; cmd_[2] = cmd[2];
}

bool MotionController::rlStep() {
    if (!rl_active_) return true;
    if (!mm_) return false;   // 未 init 依赖，按"不可继续"处理（调用方会走急停收尾）

    // 1) 读 16 电机（CAN 顺序）
    float pos_can[16], vel_can[16], tau_can[16];
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++) {
            MotorStatus st = mm_->GetStatus(cp, mi);
            int mjx = cp * 4 + (mi - 1);
            pos_can[mjx] = st.position;
            vel_can[mjx] = st.velocity;
            tau_can[mjx] = st.torque;   // S2R：torque 采集
        }

    // 2) CAN -> policy -> URDF
    float pos_policy[16], vel_policy[16];
    for (int i = 0; i < 16; i++) {
        pos_policy[i] = rl::status_to_urdf(pos_can[rl::POLICY_TO_CAN[i]], i);
        vel_policy[i] = rl::status_vel_to_urdf(vel_can[rl::POLICY_TO_CAN[i]], i);
    }

    // 3) IMU
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    if (imu_) {
        // 断链保护（2026-12-04）：串口拔线/卡死时 ImuDevice 只会静默保持最后一帧，
        // 姿态冻结 ⇒ 跌倒判据永远不触发。超过 cfg_.imu_timeout_ms 无新四元数即急停。
        const int64_t age = imu_->QuatAgeMs();
        if (cfg_.imu_timeout_ms > 0 && (age < 0 || age > cfg_.imu_timeout_ms)) {
            std::snprintf(fault_, sizeof(fault_), "IMU 断链：%lld ms 无新四元数（阈值 %d ms）",
                          (long long)age, cfg_.imu_timeout_ms);
            return false;
        }
        imu_->GetGyro(gyro[0], gyro[1], gyro[2]);
        imu_->GetQuat(quat[0], quat[1], quat[2], quat[3]);
    }

    // 4) 观测 -> [HIM 写 obs[0:3]] -> 推理 -> 下发
    rl::build_observation(gyro, quat, pos_policy, vel_policy,
                          last_action_, cmd_, step_, last_obs_);
    // HIM 变体：先压入本帧 obs[3:56] 再估计，写回 obs[0:3]（与训练 ppo.py 调用顺序一致）。
    // 旧变体 him == nullptr ⇒ 空操作，obs[0:3] 保持 build_observation 写的 0。
    him_.apply(rl::CurrentPolicy().him, last_obs_);
    float action[16];
    rl::mlp_forward_clipped(last_obs_, action);
    // 非有限值保护：传感器异常/权重损坏导致 NaN 时绝不下发（float_to_uint 对 NaN 是未定义行为）。
    // obs / HIM 估计里的 NaN 会经 MLP 传播到 action，只查 action 即可。
    for (int i = 0; i < 16; i++) {
        if (!std::isfinite(action[i])) {
            std::snprintf(fault_, sizeof(fault_), "策略输出非有限值（a[%d]=%f）", i, action[i]);
            return false;
        }
    }

    float qt_p[16] = {0.0f}, qtv_p[16] = {0.0f};   // S2R：策略目标(urdf policy序) + 轮下发速度
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++) {
            int mjx = cp * 4 + (mi - 1);
            int p = rl::CAN_TO_POLICY[mjx];
            if (mi <= 3) {
                float q_t_urdf = rl::leg_pos_target(action[p], p);
                qt_p[p] = q_t_urdf;                        // S2R 捕获
                float q_target = rl::urdf_to_status(q_t_urdf, p);
                const JointImpedanceParam& ip = GetJointImpedance(cp, mi);
                mm_->SendImpedance(cp, mi, q_target, 0.0f, rl::LEG_KP, rl::LEG_KD, ip.tau_ff);
            } else {
                int w_idx = p - rl::NUM_LEG_JOINTS;
                // 轮子：SPEED 固件速度环（2026-08-29 迁移）。固件阻抗忽略 vel_des 实测轮不动，
                // 速度控制改走 SendSpeed(vel/kvp/ki)，固件内部 1kHz 闭环（无上位机延迟振荡）。
                // 目标速度一阶低通：抑制推杆/松杆 cmd 骤变导致的轮子振荡（τ≈100ms @50Hz）。
                float tv_raw = rl::WHEEL_VEL_SCALE * action[p];
                wheel_v_lp_[w_idx] += rl::WHEEL_CMD_ALPHA * (tv_raw - wheel_v_lp_[w_idx]);
                float cmd_v = wheel_v_lp_[w_idx];
                // 站立门控：无移动指令（cmd vx/vy/wz 均低于阈值）时轮子强制静止（防溜车）。
                // ⚠ 移动时不再削死区：死区 0.5 会削减转向差速 action（target 0.5~1.0），
                //   导致真机转向严重不到位（035837 双开对比实证）。门控已覆盖站立锁轮，
                //   移动时策略轮 action 是真实意图，完整执行。
                if (fabsf(cmd_[0]) < rl::WHEEL_CMD_MOVE_THR
                    && fabsf(cmd_[1]) < rl::WHEEL_CMD_MOVE_THR
                    && fabsf(cmd_[2]) < rl::WHEEL_CMD_MOVE_THR)
                    cmd_v = 0.0f;
                // 轮速目标钳位（防实测轮速越过 WHEEL_ESTOP_VEL 触发自动急停，见 rl_controller.h）
                if (cmd_v >  rl::WHEEL_CMD_LIMIT) cmd_v =  rl::WHEEL_CMD_LIMIT;
                if (cmd_v < -rl::WHEEL_CMD_LIMIT) cmd_v = -rl::WHEEL_CMD_LIMIT;
                mm_->SendSpeed(cp, mi, cmd_v, rl::WHEEL_KVP, rl::WHEEL_KVI);
                qtv_p[p] = cmd_v;                          // S2R 捕获轮下发速度
                tau_wheel_[w_idx] = rl::WHEEL_KD * (cmd_v - vel_policy[p]);  // 诊断：预估速度环扭矩
            }
        }

    // 4.5) S2R 遥测落盘（tau→policy urdf，thigh ×CONV_A(-1)）
    if (S2RRecorder::inst().active()) {
        float tau_policy[16];
        for (int i = 0; i < 16; i++)
            tau_policy[i] = rl::CONV_A[i] * tau_can[rl::POLICY_TO_CAN[i]];
        S2RRecorder::inst().step(step_, 0, cmd_, qt_p, qtv_p,
                                 pos_policy, vel_policy, tau_policy, quat, gyro);
    }

    // 5) last_action
    for (int i = 0; i < 16; i++) last_action_[i] = action[i];

    // 5.5) 姿态流（调试，2026-10-12）：把**实际**姿态 + 指令目标发给 tool/pose_view.py。
    //      未设环境变量 POSE_STREAM 时 send() 只做一次 bool 判断，零开销、零行为变化。
    //      发的是 URDF 坐标 + POLICY 序（MuJoCo 模型期望的那一层），本层不做换算。
    if (pose_stream::instance().enabled()) {
        float q_tgt12[12];
        for (int i = 0; i < 12; i++) q_tgt12[i] = qt_p[i];
        pose_stream::instance().send(pos_policy, quat, gyro, q_tgt12);
    }

    // 6) 跌倒检测：proj_grav_z 正常 ≈ -1（机体水平，重力朝下）；抬升到 > 阈值
    //    （机体严重倾斜/倾倒）判跌倒。正常返回 true 继续，跌倒返回 false。
    bool ok = last_obs_[8] <= cfg_.fall_pgr_z_thr;
    if (!ok)
        std::snprintf(fault_, sizeof(fault_), "跌倒检测：proj_grav_z=%.2f > %.2f",
                      last_obs_[8], cfg_.fall_pgr_z_thr);
    step_++;
    return ok;
}

const char* MotionController::lastFault() const { return fault_; }
const float* MotionController::himVelocity() const { return him_.velocity(); }

void MotionController::emergencyStop() {
    if (!mm_) return;
    for (int cp = 0; cp < 4; cp++)
        for (int mi = 1; mi <= 4; mi++)
            mm_->DisableMotor(cp, mi);
}

void MotionController::disableWheels() {
    if (!mm_) return;
    for (int cp = 0; cp < 4; cp++)
        mm_->DisableMotor(cp, 4);
}

const float* MotionController::lastAction() const { return last_action_; }
const float* MotionController::lastObs() const { return last_obs_; }
const float* MotionController::lastTauWheel() const { return tau_wheel_; }
float MotionController::lastGravZ() const { return last_obs_[8]; }
int   MotionController::step() const { return step_; }
