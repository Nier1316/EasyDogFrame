/**
 * @file    him_estimator.h
 * @brief   HIM（Hybrid Internal Model）机体线速度估计器的在线前向（真机部署）
 *
 * 与训练侧逐项一致（RL_Train/code/src/components/subcomponents/him.py、
 * src/him_runtime.py、src/training/ppo.py 的调用顺序）：
 *   - 一帧 = 缩放、clip 之后的 actor obs[3:56]（53 维：ang_vel | gravity | pos_rel |
 *     joint_vel | last_action | command），不含 obs[0:3] 与 gait_phase；
 *   - 6 帧栈，index 0 = 最新帧，展平为 318 维时最新帧在前；
 *   - 每个控制步**先压入当前帧，再估计**，估计结果写回 obs[0:3]，然后才进 actor；
 *   - 进入 RL（新 episode）时栈清零，与训练侧 reset_him_history_on_done 一致。
 * 网络：318 -> 128 -> 64 -> 3，ELU 隐藏层，输出无激活（权重见 PolicyWeights::him）。
 *
 * 零堆分配：栈与中间层都是定长成员数组，50 Hz 下 ~5 万次乘加，可忽略。
 */
#pragma once

#include <cstring>
#include "strategy/mlp.h"          // rl::dense / rl::elu
#include "strategy/policy_set.h"   // rl::HimWeights

namespace rl {

constexpr int HIM_HISTORY_LEN = 6;
constexpr int HIM_ONE_STEP_DIM = 53;          // actor obs[3:56]
constexpr int HIM_ONE_STEP_BEGIN = 3;
constexpr int HIM_IN_DIM = HIM_HISTORY_LEN * HIM_ONE_STEP_DIM;   // 318
constexpr int HIM_HIDDEN_0 = 128;
constexpr int HIM_HIDDEN_1 = 64;
constexpr int HIM_OUT_DIM = 3;

/** 单次前向：hist[318] -> vel[3] */
inline void him_forward(const HimWeights& w, const float* hist, float* vel) {
    float h0[HIM_HIDDEN_0];
    dense(hist, w.w0, w.b0, HIM_IN_DIM, HIM_HIDDEN_0, h0, true);
    float h1[HIM_HIDDEN_1];
    dense(h0, w.w1, w.b1, HIM_HIDDEN_0, HIM_HIDDEN_1, h1, true);
    dense(h1, w.wh, w.bh, HIM_HIDDEN_1, HIM_OUT_DIM, vel, false);
}

class HimEstimator {
public:
    /** 清空帧栈（beginRL / 新 episode 调用） */
    void reset() { std::memset(hist_, 0, sizeof(hist_)); vel_[0] = vel_[1] = vel_[2] = 0.0f; }

    /**
     * 压入 obs[3:56] 为最新帧，估计线速度并写回 obs[0:3]。
     * @param w    当前策略的 HIM 权重（nullptr 时不做任何事，obs[0:3] 保持调用方给的值）
     * @param obs  [64] 已缩放、已 clip 的 actor 观测（原地修改 obs[0:3]）
     */
    void apply(const HimWeights* w, float* obs) {
        if (!w) return;
        // 整体后移一帧（index 0 = 最新）
        std::memmove(hist_ + HIM_ONE_STEP_DIM, hist_,
                     sizeof(float) * (HIM_IN_DIM - HIM_ONE_STEP_DIM));
        std::memcpy(hist_, obs + HIM_ONE_STEP_BEGIN, sizeof(float) * HIM_ONE_STEP_DIM);
        him_forward(*w, hist_, vel_);
        obs[0] = vel_[0];
        obs[1] = vel_[1];
        obs[2] = vel_[2];
    }

    const float* velocity() const { return vel_; }   // 最近一次估计 [3]（日志用）

private:
    float hist_[HIM_IN_DIM] = {0.0f};
    float vel_[3] = {0.0f, 0.0f, 0.0f};
};

} // namespace rl
