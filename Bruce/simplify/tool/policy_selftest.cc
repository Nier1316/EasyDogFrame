// ============================================================================
//  tool/policy_selftest.cc —— 策略权重离线数值回归（**不碰 CAN / 不开 USB**）
//
//  为什么单独做一个可执行文件：验证"新策略是否正确部署进框架"只需要 MLP 前向，
//  没必要、也不应该启动真机程序（bin/can_motor_app 会去打开 USB2CAN 设备）。
//  本目标只链接 policy_set.cpp（纯权重数据 + 变体表）与 rl_controller.cpp
//  （纯观测构建，无 CAN/USB 依赖），因此可以在任何没有硬件的时候跑，也适合放进 CI。
//
//  原理：tool/export_policy.py 导出权重时会同时写一份 REF_OBS(64)/REF_ACTION(16)
//  （来自 Python 侧 flax 推理的真实输入/输出）。这里对**每一套**变体跑
//  mlp_forward(REF_OBS)，与 REF_ACTION 逐元素比较，最大绝对误差应 < 1e-3。
//
//  另外做一次 **nominal 站姿离线前向自检**（真实站姿观测 → 动作必须有限、|a|≤1）。
//
//  用法：cmake --build build -j && ./bin/policy_selftest
//  退出码：0 = 全部通过；1 = 有变体超差。
// ============================================================================
#include <cmath>
#include <cstdio>

#include "strategy/mlp.h"
#include "strategy/him_estimator.h"   // HIM 在线前向（header-only）
#include "strategy/policy_set.h"
#include "strategy/rl_controller.h"   // build_observation / DEFAULT_POSE（纯 CPU）

int main() {
    printf("=== 策略权重离线数值回归（不碰 CAN）===\n");
    printf("    mlp 结构 %d -> %d -> %d -> %d -> %d，ELU 隐藏层，输出无激活\n\n",
           rl::ACTOR_DIM, rl::HIDDEN_0, rl::HIDDEN_1, rl::HIDDEN_2, rl::ACTION_DIM);

    bool all_ok = true;
    // 上界取"当前最后一档"。新增策略时只需在这里补一行（否则新变体会被静默跳过）。
    const int last_vid = rl::POLICY_VARIANT_COUNT - 1;
    for (int vid = rl::POLICY_SMALLLIFT_9754; vid <= last_vid; vid++) {
        const rl::PolicyWeights& w = rl::PolicyOf(vid);
        rl::SetPolicyVariant(vid);

        float act[rl::ACTION_DIM];
        rl::mlp_forward(w.ref_obs, act);

        float max_err = 0.0f;
        int   max_idx = -1;
        for (int i = 0; i < rl::ACTION_DIM; i++) {
            const float e = std::fabs(act[i] - w.ref_action[i]);
            if (e > max_err) { max_err = e; max_idx = i; }
        }
        const bool ok = max_err < 1e-3f;
        all_ok = all_ok && ok;

        printf("  [变体 %d] %-36s 最大误差 %.3e  idx=%2d  %s\n",
               vid, w.name, max_err, max_idx, ok ? "✅" : "❌");
        if (!ok)
            for (int i = 0; i < rl::ACTION_DIM; i++)
                printf("        a[%2d]  got=%+.6f  ref=%+.6f\n",
                       i, act[i], w.ref_action[i]);
    }

    // 额外：逐变体 action_clip 路径（2026-12-04：变体 0~8 必须仍是 1.0，HIM 变体 2.5）
    printf("\n  逐变体 action clip（mlp_forward_clipped）：\n");
    for (int vid = 0; vid <= last_vid; vid++) {
        rl::SetPolicyVariant(vid);
        const rl::PolicyWeights& w = rl::PolicyOf(vid);
        const float expect = (w.him != nullptr) ? 2.5f : 1.0f;
        const float c = rl::current_action_clip();
        float raw[rl::ACTION_DIM], act[rl::ACTION_DIM];
        rl::mlp_forward(w.ref_obs, raw);
        rl::mlp_forward_clipped(w.ref_obs, act);
        bool ok = (c == expect);
        for (int i = 0; i < rl::ACTION_DIM; i++) {
            const float e = raw[i] < -c ? -c : (raw[i] > c ? c : raw[i]);
            if (act[i] != e) ok = false;
        }
        printf("    [变体 %2d] clip ±%.2f（期望 ±%.2f）%s\n", vid, c, expect, ok ? "✅" : "❌");
        all_ok = all_ok && ok;
    }

    // 额外：HIM 速度估计器（2026-12-04）。
    //   (a) 单次前向 him_forward(REF_HIM_HIST) vs REF_HIM_VEL；
    //   (b) 闭环序列：REF_SEQ_OBS 逐帧走**真实部署路径** HimEstimator::apply（压栈 + 估计写
    //       obs[0:3]）→ mlp_forward_clipped，逐步对比 REF_SEQ_ACTION。参考由 export_policy.py 用
    //       训练侧 him_runtime.HIMVelocityRuntime + flax actor 交叉验证过，帧栈顺序/压栈时机
    //       任何一处与训练不一致都会在这里超差。
    printf("\n  HIM 速度估计器（velocity_v2 变体）：\n");
    for (int vid = 0; vid <= last_vid; vid++) {
        const rl::PolicyWeights& w = rl::PolicyOf(vid);
        if (!w.him) continue;
        rl::SetPolicyVariant(vid);
        float vel[3];
        rl::him_forward(*w.him, w.him->ref_hist, vel);
        float e1 = 0.0f;
        for (int i = 0; i < 3; i++) e1 = std::fmax(e1, std::fabs(vel[i] - w.him->ref_vel[i]));

        rl::HimEstimator est;
        est.reset();
        float e2 = 0.0f;
        for (int t = 0; t < w.him->ref_seq_len; t++) {
            float obs[rl::ACTOR_DIM];
            for (int i = 0; i < rl::ACTOR_DIM; i++) obs[i] = w.him->ref_seq_obs[t * rl::ACTOR_DIM + i];
            est.apply(w.him, obs);
            float act[rl::ACTION_DIM];
            rl::mlp_forward_clipped(obs, act);
            for (int i = 0; i < rl::ACTION_DIM; i++)
                e2 = std::fmax(e2, std::fabs(act[i] - w.him->ref_seq_action[t * rl::ACTION_DIM + i]));
        }
        const bool ok = e1 < 1e-4f && e2 < 1e-3f;
        printf("    [变体 %2d] %-36s 单次 |Δv|=%.2e  %d 步闭环 |Δa|=%.2e  %s\n",
               vid, w.name, e1, w.him->ref_seq_len, e2, ok ? "✅" : "❌");
        all_ok = all_ok && ok;
    }

    // 额外：**逐变体观测通道**自检（2026-10-28 引入）。
    // 同一组已知输入分别用系数 1.0/1.0（变体 5 = RAW legacy）与 0.25/0.05
    // （变体 6 = pace 缩放通道）走**真实的** build_observation，断言：
    //   · 只有 ang_vel[3..6) 与 joint_vel[21..37) 两段被按比例缩放（含轮速 [33..37)）；
    //   · 其余 48 维**逐位不变**（bitwise）——旧变体的行为必须与改动前完全相同。
    {
        float gyro[3] = {1.0f, -2.0f, 0.5f};
        float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};   // 机身水平
        float pos[rl::NUM_JOINTS], vel[rl::NUM_JOINTS], la[rl::NUM_JOINTS];
        for (int i = 0; i < rl::NUM_JOINTS; i++) {
            pos[i] = rl::DEFAULT_POSE[i] + 0.01f * (float)(i + 1);
            vel[i] = 1.5f + 0.25f * (float)i;       // 腿 1.50..4.25，轮 4.50..5.25
            la[i]  = 0.5f - 0.05f * (float)i;
        }
        float cmd[3] = {0.5f, 0.0f, 0.3f};

        float raw[rl::OBS_DIM], scaled[rl::OBS_DIM];
        rl::SetPolicyVariant(rl::POLICY_DOGURDF_LEGACY_S4_1500);   // 1.0 / 1.0
        rl::build_observation(gyro, quat, pos, vel, la, cmd, 3, raw);
        rl::SetPolicyVariant(rl::POLICY_DOGURDF_PACE_STG4_6503);   // 0.25 / 0.05
        rl::build_observation(gyro, quat, pos, vel, la, cmd, 3, scaled);

        bool untouched_ok = true, ang_ok = true, jvel_ok = true, wheel_ok = true;
        int  first_bad = -1;
        for (int i = 0; i < rl::OBS_DIM; i++) {
            const bool is_ang  = (i >= 3  && i < 6);
            const bool is_jvel = (i >= 21 && i < 37);
            if (!is_ang && !is_jvel) {
                if (scaled[i] != raw[i]) { untouched_ok = false; if (first_bad < 0) first_bad = i; }
            } else if (is_ang) {
                if (scaled[i] != raw[i] * 0.25f) { ang_ok = false; if (first_bad < 0) first_bad = i; }
            } else if (scaled[i] != raw[i] * 0.05f) {
                jvel_ok = false; if (first_bad < 0) first_bad = i;
            }
        }
        // 轮速 4 维（obs[33..37)）单独判一次，防"只乘 12 腿"这个经典错位。
        for (int i = 33; i < 37; i++)
            if (scaled[i] != raw[i] * 0.05f) wheel_ok = false;

        const bool ch_ok = untouched_ok && ang_ok && jvel_ok && wheel_ok;
        printf("\n  逐变体观测通道自检（真实 build_observation：变体 5 = 1.0/1.0 vs 变体 6 = 0.25/0.05）：\n");
        printf("    ang_vel[3..6)      ×0.25 %s（raw[3]=%+.6f → %+.6f）\n",
               ang_ok ? "✅" : "❌", raw[3], scaled[3]);
        printf("    joint_vel[21..37)  ×0.05 %s（raw[21]=%+.6f → %+.6f）\n",
               jvel_ok ? "✅" : "❌", raw[21], scaled[21]);
        printf("    轮速[33..37)       ×0.05 %s（raw[33]=%+.6f → %+.6f）\n",
               wheel_ok ? "✅" : "❌", raw[33], scaled[33]);
        printf("    其余 48 维逐位不变   %s%s\n",
               untouched_ok ? "✅" : "❌",
               first_bad >= 0 ? "（首个不符维度见上）" : "");
        all_ok = all_ok && ch_ok;
    }

    // 额外：**nominal 站姿离线前向自检**（新策略当默认部署场景）。
    // REF_OBS 是 [-1,1] 均匀随机数，只证明"数值链路一致"，不证明"物理上合理"。
    // 这里按 strategy/rl_controller.cpp 的 64 维布局手工构造一个**真实站姿**观测
    // （不链接 rl_controller，保持本目标零依赖）：
    //   base_lin_vel=0 | ang_vel=0 | projected_gravity=[0,0,-1]（机身水平）
    //   joint_pos_rel=0（全部关节正好在 DEFAULT_POSE） | joint_vel=0
    //   last_action=0 | cmd=[0,0,0]（站立） | gait_phase(step=0)=[sin×4, cos×4]
    // 判据：动作全为有限值，且 |a| 不触及该变体的 action_clip（不长期饱和）。
    //   HIM 变体：同一站姿帧连续压栈 6 次（栈满）再估计 obs[0:3]，即真实静立时的输入；
    //   同时打印静立 HIM 速度估计（应接近 0）。
    {
        rl::SetPolicyVariant(last_vid);
        const rl::PolicyWeights& w = rl::PolicyOf(last_vid);

        float obs[rl::ACTOR_DIM] = {0.0f};
        obs[8] = -1.0f;                      // projected_gravity z
        // gait_phase：step=0，offset=(0,0.5,0.5,0)，cycle=0.6s → sin 全 ~0、cos=[1,-1,-1,1]
        obs[56] = 0.0f; obs[57] = 0.0f; obs[58] = 0.0f; obs[59] = 0.0f;
        obs[60] = 1.0f; obs[61] = -1.0f; obs[62] = -1.0f; obs[63] = 1.0f;
        if (w.him) {
            rl::HimEstimator est;
            est.reset();
            for (int k = 0; k < rl::HIM_HISTORY_LEN; k++) est.apply(w.him, obs);
            printf("\n  静立 HIM 速度估计（6 帧相同站姿）：v = (%+.4f, %+.4f, %+.4f) m/s\n",
                   obs[0], obs[1], obs[2]);
        }

        float act[rl::ACTION_DIM];
        rl::mlp_forward(obs, act);

        bool finite = true;
        float amax = 0.0f;
        int   amax_idx = -1;
        for (int i = 0; i < rl::ACTION_DIM; i++) {
            if (!std::isfinite(act[i])) finite = false;
            if (std::fabs(act[i]) > amax) { amax = std::fabs(act[i]); amax_idx = i; }
        }
        const float clip = rl::current_action_clip();
        const bool bounded = amax < clip;
        printf("\n  nominal 站姿前向自检（变体 %d, %s）：\n", last_vid, w.name);
        printf("    obs = 单位四元数 + 全关节在 DEFAULT_POSE + 零速 + 零指令\n");
        for (int i = 0; i < rl::ACTION_DIM; i++)
            printf("    a[%2d] = %+.6f\n", i, act[i]);
        printf("    有限值 %s ；max|a| = %.6f（idx=%d）%s（clip ±%.2f）\n",
               finite ? "✅" : "❌", amax, amax_idx,
               bounded ? "未饱和 ✅" : "触及 clip ❌", clip);
        all_ok = all_ok && finite && bounded;
    }

    printf("\n%s\n", all_ok
        ? "✅ 全部通过：全部权重与网络结构正确，最新策略已正确接入。"
        : "❌ 有变体超差：权重/结构需用 tool/export_policy.py 重新导出。");
    return all_ok ? 0 : 1;
}
