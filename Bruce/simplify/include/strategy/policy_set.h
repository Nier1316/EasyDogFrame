#pragma once
// ============================================================================
//  运行时策略变体选择
//
//  九套 actor 权重（9754 / 10000 / 5350 / 8001 / 9002 / 1500_legacy / pace_6503 /
//  pace_s45_6800 / demo45x2_s45_8650）同时编译进程序（见 src/strategy/policy_set.cpp），
//  由本模块在运行时按 id 选择。
//
//  默认变体 = policy_variant.h 的 POLICY_VARIANT；示例可在进入 RL 循环前覆盖，例如：
//      rl::SetPolicyVariant(rl::POLICY_H52S45_V4_5350);           // 演示稳定（可前进）
//      rl::SetPolicyVariant(rl::POLICY_RW9_PLAIN_V11_S4_8001);    // 上一版平地策略（可前进）
//      rl::SetPolicyVariant(rl::POLICY_RW9_PLAIN_V12_S4_HIPY25_9002);  // 最新平地策略（可前进）
//      rl::SetPolicyVariant(rl::POLICY_DOGURDF_LEGACY_S4_1500);   // stage-4 legacy（RAW 观测）速度策略
//      rl::SetPolicyVariant(rl::POLICY_DOGURDF_PACE_STG4_6503);   // stage-4 pace（缩放观测 0.25/0.05）速度策略
//      rl::SetPolicyVariant(rl::POLICY_DOGURDF_PACE_S45_6800);    // stage-4.5 pace 续训（缩放观测 0.25/0.05）
//      rl::SetPolicyVariant(rl::POLICY_DOGURDF_DEMO45X2_S45_8650);  // 部署 demo 链终点（stage-4.5，缩放观测 0.25/0.05）
//      rl::SetPolicyVariant(rl::POLICY_STANDTURN_10000);          // 站立/原地转向
//      rl::SetPolicyVariant(rl::POLICY_VELOCITY_V2_S45_5000);     // velocity_v2 全向速度基线（HIM）
//      rl::SetPolicyVariant(rl::POLICY_VELOCITY_V2_S52_7350);     // Stage 5.2 上下台阶历史基线（HIM）
//      rl::SetPolicyVariant(rl::POLICY_VELOCITY_V2_S53_7500);     // Stage 5.3 真机链路对齐上下台阶（HIM，旧）
//      rl::SetPolicyVariant(rl::POLICY_VELOCITY_V2_S53I_7621);    // Stage 5.3.1 平顺上台真机链路上下台阶（HIM）
//      rl::SetPolicyVariant(rl::POLICY_VELOCITY_V2_S45_YAWFIX_5352);  // 平地/崎岖全向 + 小幅 Yaw 迈步防内外八（HIM，推荐）
//      rl::SetPolicyVariant(rl::POLICY_VELOCITY_V2_S53J_YAWFIX_7822); // Stage 5.3.2 上下台阶 + 小幅 Yaw 迈步防内外八（HIM，推荐）
//
//  ⚠ 只在进入 RL 循环**之前**调用一次；运行中切换会让动作不连续。
// ============================================================================

#include "strategy/policy_variant.h"   // 默认变体 POLICY_VARIANT

namespace rl {

enum PolicyVariantId : int {
    POLICY_SMALLLIFT_9754  = 0,   // iteration_9754：可前进 + 转向
    POLICY_STANDTURN_10000 = 1,   // iteration_10000：站立 / 原地转向（不支持前进）
    POLICY_H52S45_V4_5350  = 2,   // iteration_5350：h52_s45_v4，宽摩擦 DR / 地形适应（可前进）
    POLICY_RW9_PLAIN_V11_S4_8001 = 3,  // iteration_8001：rw9_plain_v1.1_s4，平地速度策略
    POLICY_RW9_PLAIN_V12_S4_HIPY25_9002 = 4,  // iteration_9002：rw9_plain_v1.2_s4_hipy25，平地速度（最新）
    POLICY_DOGURDF_LEGACY_S4_1500 = 5,  // iteration_1500：repro_s4_legacy，stage-4 + **RAW 观测**速度策略
    POLICY_DOGURDF_PACE_STG4_6503 = 6,  // iteration_6503：pace stg4，stage-4 + **缩放观测（0.25/0.05）**速度策略
    POLICY_DOGURDF_PACE_S45_6800 = 7,   // iteration_6800：pace_s45（6503 续训到 stage-4.5 崎岖地），**缩放观测（0.25/0.05）**
    POLICY_DOGURDF_DEMO45X2_S45_8650 = 8,  // iteration_8650：demo45x2 部署链终点（stance_s1_v1 → stg2/3/4/4.5），**缩放观测（0.25/0.05）**
    // ---- 2026-12-04：velocity_v2 + HIM 速度估计器（obs[0:3] = 估计线速度，不再恒 0）----
    POLICY_VELOCITY_V2_S45_5000 = 9,    // velocity_v2_s45_v1/iteration_5000：全向速度基线（平地/崎岖地，HIM，clip 2.5）
    POLICY_VELOCITY_V2_S52_7350 = 10,   // velocity_v2_s52_v1/iteration_7350：Stage 5.2 上下台阶历史基线（HIM，clip 2.5）
    POLICY_VELOCITY_V2_S53_7500 = 11,   // velocity_v2_s53_v1/iteration_7500：Stage 5.3 真机链路对齐上下台阶（HIM，clip 2.5）
    POLICY_VELOCITY_V2_S53I_7621 = 12,  // velocity_v2_s53i_v1/iteration_7621：Stage 5.3.1 平顺上台真机链路上下台阶（HIM，clip 2.5）
    POLICY_VELOCITY_V2_S45_YAWFIX_5352 = 13,   // velocity_v2_s45_yawfix2/iteration_5352：平地/崎岖全向 + 小幅 Yaw 迈步防内外八（HIM，clip 2.5）
    POLICY_VELOCITY_V2_S53J_YAWFIX_7822 = 14,  // velocity_v2_s53j_yawfix2/iteration_7822：Stage 5.3.2 上下台阶 + 小幅 Yaw 迈步防内外八（HIM，clip 2.5）
};

constexpr int POLICY_VARIANT_COUNT = 15;   // 合法 id = 0 .. POLICY_VARIANT_COUNT-1

/**
 * HIM（Hybrid Internal Model）速度估计器权重：318 -> 128 -> 64 -> 3，ELU 隐藏层。
 * 输入 = 6 帧 actor obs[3:56]（53 维/帧，index 0 = 最新帧，最新帧在前展平）；
 * 输出 = 机体系线速度估计，写回 obs[0:3]（见 strategy/him_estimator.h）。
 * 训练侧 encoder head 输出 3+16 维，latent 无人消费，导出时只保留前 3 列。
 */
struct HimWeights {
    const float* w0; const float* b0;   // 318 -> 128
    const float* w1; const float* b1;   // 128 -> 64
    const float* wh; const float* bh;   // 64  -> 3
    const float* ref_hist;              // [318] 离线回归输入
    const float* ref_vel;               // [3]   离线回归期望输出
    int          ref_seq_len;           // 闭环序列参考长度
    const float* ref_seq_obs;           // [ref_seq_len][64] 原始观测（obs[0:3]=0）
    const float* ref_seq_action;        // [ref_seq_len][16] HIM + actor + clip 后的期望动作
};

/** 一套完整的策略权重 + 元数据（不拥有内存，指向编译进程序的静态数组） */
struct PolicyWeights {
    // actor 网络：64 -> 512 -> 256 -> 128 -> 16；W 形状 [in][out]（row-major）
    // 字段用小写：避开 <termios.h> 的 B0（波特率宏）等宏名冲突
    const float* w0; const float* b0;   // 64  -> 512
    const float* w1; const float* b1;   // 512 -> 256
    const float* w2; const float* b2;   // 256 -> 128
    const float* wo; const float* bo;   // 128 -> 16
    const float* ref_obs;               // [64] 离线回归输入
    const float* ref_action;            // [16] 离线回归期望输出
    const char*  name;                  // 显示名（如 smalllift_s45/iteration_9754）
    const char*  ckpt;                  // 训练侧 checkpoint 相对路径
    bool         has_forward_vx;        // 该策略是否支持 vx 前进
    bool         terrain_trained;       // 该策略是否训练过地形（false=只能平地）

    // ---- 观测通道系数（逐变体，2026-10-28 引入）----
    // 训练侧 build_velocity_observation 把 actor obs 的 ang_vel(3) 与 joint_vel(16：
    // 12 腿 + 4 轮**一起**) 各乘一个常数（velocity/observations.py:129-130 缺省值、
    // :203/:206 施加；velocity/__init__.py:255-260 注入）。2026-10-22 起这两个系数是
    // 0.25 / 0.05；**该日期之前**的 checkpoint 训练时是 RAW（1.0 / 1.0）。
    // build_observation 先乘系数、再统一 clip ±100 —— 与训练侧同序。
    float        obs_ang_vel_scale;     // 1.0 = RAW（旧约定）；0.25 = 2026-10-22 后的缩放通道
    float        obs_joint_vel_scale;   // 1.0 = RAW；0.05 = 缩放通道（12 腿 + 4 轮全乘）

    // ---- 2026-12-04 引入（变体 0~8 = nullptr / 1.0，行为逐位不变）----
    // him：非空 = 该策略训练时 obs[0:3] 由 HIM 估计器写入（velocity_v2 --him），部署必须同样写入，
    //      否则 actor 首层 obs[0:3] 那三列看到的是训练中从未出现的恒 0（13~15 cm 搭台后停推）。
    // action_clip：部署时对策略输出的截断幅度。训练批路径只做 ±100 宽截断；sim2sim/探针
    //      以 --action_limit 2.5 验收（腿偏置 ±0.625 rad，轮速 ±31.25 rad/s 再由轮速钳位兜底）。
    //      旧变体按历史部署约定保持 1.0。
    const HimWeights* him;
    float        action_clip;
};

/** 取指定变体的权重表（id 越界时返回默认变体） */
const PolicyWeights& PolicyOf(int id);

/** 当前运行时变体 id / 切换 / 当前权重表 */
int  PolicyVariant();
void SetPolicyVariant(int id);
const PolicyWeights& CurrentPolicy();

} // namespace rl
