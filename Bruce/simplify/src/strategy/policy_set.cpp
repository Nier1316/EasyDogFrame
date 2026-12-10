// ============================================================================
//  运行时策略变体：多套 actor 权重同时编译进程序
//
//  各权重头文件的符号名完全相同（ACTOR_W0/…/ACTOR_BO 与 REF_OBS/REF_ACTION），
//  因此必须各自包进独立命名空间；`#pragma once` 按“文件”去重，不同文件
//  都能正常展开，不会互相顶掉。
//
//  权重来源（由 tool/export_policy.py 从 weights/*.pkl 导出，勿手改权重头）：
//    wt_smalllift       : weights/iteration_9754.pkl   （smalllift_s45 stage4.5，可前进）
//    wt_standturn       : iteration_10000.pkl          （standstep_s4，站立/原地转向）
//    wt_5350            : weights/iteration_5350.pkl   （h52_s45_v4，演示稳定）
//    wt_rw9_plain_v11_s4: weights/iteration_8001.pkl（rw9_plain_v1.1_s4，上一版平地速度）
//    wt_rw9_plain_v12_s4_hipy25: weights/iteration_9002.pkl（rw9_plain_v1.2_s4_hipy25，最新平地速度）
//    wt_dogurdf_legacy_s4_it1500: weights/dogurdf_legacy_s4_it1500.pkl
//                                 （repro_s4_legacy / iteration_1500，stage-4 + **RAW 观测**）
//    wt_dogurdf_pace_stg4_it6503: weights/dogurdf_pace_stg4_it6503.pkl
//                                 （pace stg4 / iteration_6503，stage-4 + **缩放观测 0.25/0.05**）
//    wt_dogurdf_pace_s45_it6800:  weights/dogurdf_pace_s45_it6800.pkl
//                                 （pace_s45 / iteration_6800，6503 续训到 stage-4.5，缩放观测 0.25/0.05）
//    wt_dogurdf_demo45x2_s45_it8650: weights/dogurdf_demo45x2_s45_it8650.pkl
//                                 （stg4.5_demo45x2 / iteration_8650，部署 demo 链终点，缩放观测 0.25/0.05）
// ============================================================================
#include "strategy/policy_set.h"

namespace rl { namespace wt_smalllift {
#include "strategy/policy_weights.h"
#include "strategy/policy_test_ref.h"
} }  // namespace rl::wt_smalllift

namespace rl { namespace wt_standturn {
#include "strategy/policy_weights_standturn.h"
#include "strategy/policy_test_ref_standturn.h"
} }  // namespace rl::wt_standturn

namespace rl { namespace wt_5350 {
#include "strategy/policy_weights_5350.h"
#include "strategy/policy_test_ref_5350.h"
} }  // namespace rl::wt_5350

namespace rl { namespace wt_rw9_plain_v11_s4 {
#include "strategy/policy_weights_rw9_plain_v11_s4.h"
#include "strategy/policy_test_ref_rw9_plain_v11_s4.h"
} }  // namespace rl::wt_rw9_plain_v11_s4

namespace rl { namespace wt_rw9_plain_v12_s4_hipy25 {
#include "strategy/policy_weights_rw9_plain_v12_s4_hipy25.h"
#include "strategy/policy_test_ref_rw9_plain_v12_s4_hipy25.h"
} }  // namespace rl::wt_rw9_plain_v12_s4_hipy25

namespace rl { namespace wt_dogurdf_legacy_s4_it1500 {
#include "strategy/policy_weights_dogurdf_legacy_s4_it1500.h"
#include "strategy/policy_test_ref_dogurdf_legacy_s4_it1500.h"
} }  // namespace rl::wt_dogurdf_legacy_s4_it1500

namespace rl { namespace wt_dogurdf_pace_stg4_it6503 {
#include "strategy/policy_weights_dogurdf_pace_stg4_it6503.h"
#include "strategy/policy_test_ref_dogurdf_pace_stg4_it6503.h"
} }  // namespace rl::wt_dogurdf_pace_stg4_it6503

namespace rl { namespace wt_dogurdf_pace_s45_it6800 {
#include "strategy/policy_weights_dogurdf_pace_s45_it6800.h"
#include "strategy/policy_test_ref_dogurdf_pace_s45_it6800.h"
} }  // namespace rl::wt_dogurdf_pace_s45_it6800

namespace rl { namespace wt_dogurdf_demo45x2_s45_it8650 {
#include "strategy/policy_weights_dogurdf_demo45x2_s45_it8650.h"
#include "strategy/policy_test_ref_dogurdf_demo45x2_s45_it8650.h"
} }  // namespace rl::wt_dogurdf_demo45x2_s45_it8650

namespace rl { namespace wt_velocity_v2_s45_it5000 {
#include "strategy/policy_weights_velocity_v2_s45_it5000.h"
#include "strategy/policy_test_ref_velocity_v2_s45_it5000.h"
} }  // namespace rl::wt_velocity_v2_s45_it5000

namespace rl { namespace wt_velocity_v2_s52_it7350 {
#include "strategy/policy_weights_velocity_v2_s52_it7350.h"
#include "strategy/policy_test_ref_velocity_v2_s52_it7350.h"
} }  // namespace rl::wt_velocity_v2_s52_it7350

namespace rl { namespace wt_velocity_v2_s53_it7500 {
#include "strategy/policy_weights_velocity_v2_s53_it7500.h"
#include "strategy/policy_test_ref_velocity_v2_s53_it7500.h"
} }  // namespace rl::wt_velocity_v2_s53_it7500

namespace rl { namespace wt_velocity_v2_s53i_it7621 {
#include "strategy/policy_weights_velocity_v2_s53i_it7621.h"
#include "strategy/policy_test_ref_velocity_v2_s53i_it7621.h"
} }  // namespace rl::wt_velocity_v2_s53i_it7621

namespace rl { namespace wt_velocity_v2_s45_yawfix2_it5352 {
#include "strategy/policy_weights_velocity_v2_s45_yawfix2_it5352.h"
#include "strategy/policy_test_ref_velocity_v2_s45_yawfix2_it5352.h"
} }  // namespace rl::wt_velocity_v2_s45_yawfix2_it5352

namespace rl { namespace wt_velocity_v2_s53j_yawfix2_it7822 {
#include "strategy/policy_weights_velocity_v2_s53j_yawfix2_it7822.h"
#include "strategy/policy_test_ref_velocity_v2_s53j_yawfix2_it7822.h"
} }  // namespace rl::wt_velocity_v2_s53j_yawfix2_it7822

namespace rl {

static const PolicyWeights kSmalllift = {
    wt_smalllift::ACTOR_W0, wt_smalllift::ACTOR_B0,
    wt_smalllift::ACTOR_W1, wt_smalllift::ACTOR_B1,
    wt_smalllift::ACTOR_W2, wt_smalllift::ACTOR_B2,
    wt_smalllift::ACTOR_WO, wt_smalllift::ACTOR_BO,
    wt_smalllift::REF_OBS,  wt_smalllift::REF_ACTION,
    "smalllift_s45/iteration_9754",
    "checkpoints_20260919_115617_smalllift_s45/iteration_9754.pkl",
    true, false,
    1.0f, 1.0f,   // 观测通道 = RAW（训练时 ang_vel/joint_vel 未缩放）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// iteration_5350 = h52_s45_v4（宽摩擦 DR / 地形适应）—— 当前演示/稳定策略。
// checkpoint 2026-09-29 清理时删除，2026-10-06 由 git 历史 0d0257c 恢复（blob 逐字节一致）。
static const PolicyWeights k5350 = {
    wt_5350::ACTOR_W0, wt_5350::ACTOR_B0,
    wt_5350::ACTOR_W1, wt_5350::ACTOR_B1,
    wt_5350::ACTOR_W2, wt_5350::ACTOR_B2,
    wt_5350::ACTOR_WO, wt_5350::ACTOR_BO,
    wt_5350::REF_OBS,  wt_5350::REF_ACTION,
    "h52_s45_v4/iteration_5350",
    "checkpoints_20260917_193400_h52_s45_v4/iteration_5350.pkl",
    true, true,
    1.0f, 1.0f,   // 观测通道 = RAW（训练时 ang_vel/joint_vel 未缩放）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

static const PolicyWeights kStandturn = {
    wt_standturn::ACTOR_W0, wt_standturn::ACTOR_B0,
    wt_standturn::ACTOR_W1, wt_standturn::ACTOR_B1,
    wt_standturn::ACTOR_W2, wt_standturn::ACTOR_B2,
    wt_standturn::ACTOR_WO, wt_standturn::ACTOR_BO,
    wt_standturn::REF_OBS,  wt_standturn::REF_ACTION,
    "standstep_s4/iteration_10000",
    "checkpoints_20261002_110719_standstep_s4/iteration_10000.pkl",
    false, false,
    1.0f, 1.0f,   // 观测通道 = RAW（训练时 ang_vel/joint_vel 未缩放）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// rw9_plain_v1.1_s4 / iteration_8001：上一版平地速度策略（plain，不含 HIM 估计器）。
// obs 64 / action 16，训练时 base_lin_vel 恒 0；仅训练过平地，不得用于楼梯/崎岖地面。
// 推理必须用动作均值（deterministic，不采样；std 仅约 0.36）。
static const PolicyWeights kRw9PlainV11S4 = {
    wt_rw9_plain_v11_s4::ACTOR_W0, wt_rw9_plain_v11_s4::ACTOR_B0,
    wt_rw9_plain_v11_s4::ACTOR_W1, wt_rw9_plain_v11_s4::ACTOR_B1,
    wt_rw9_plain_v11_s4::ACTOR_W2, wt_rw9_plain_v11_s4::ACTOR_B2,
    wt_rw9_plain_v11_s4::ACTOR_WO, wt_rw9_plain_v11_s4::ACTOR_BO,
    wt_rw9_plain_v11_s4::REF_OBS,  wt_rw9_plain_v11_s4::REF_ACTION,
    "rw9_plain_v1.1_s4/iteration_8001",
    "checkpoints_20261015_181212_rw9_plain_v1.1_s4/iteration_8001.pkl",
    true, false,
    1.0f, 1.0f,   // 观测通道 = RAW（训练时 ang_vel/joint_vel 未缩放）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// rw9_plain_v1.2_s4_hipy25 / iteration_9002：最新平地速度策略（plain，不含 HIM 估计器）。
// obs 64 / action 16，训练时 base_lin_vel 恒 0；仅训练过平地，不得用于楼梯/崎岖地面。
// 推理必须用动作均值（deterministic，不采样；std 仅约 0.35）。
static const PolicyWeights kRw9PlainV12S4Hipy25 = {
    wt_rw9_plain_v12_s4_hipy25::ACTOR_W0, wt_rw9_plain_v12_s4_hipy25::ACTOR_B0,
    wt_rw9_plain_v12_s4_hipy25::ACTOR_W1, wt_rw9_plain_v12_s4_hipy25::ACTOR_B1,
    wt_rw9_plain_v12_s4_hipy25::ACTOR_W2, wt_rw9_plain_v12_s4_hipy25::ACTOR_B2,
    wt_rw9_plain_v12_s4_hipy25::ACTOR_WO, wt_rw9_plain_v12_s4_hipy25::ACTOR_BO,
    wt_rw9_plain_v12_s4_hipy25::REF_OBS,  wt_rw9_plain_v12_s4_hipy25::REF_ACTION,
    "rw9_plain_v1.2_s4_hipy25/iteration_9002",
    "checkpoints_20261018_104932_rw9_plain_v1.2_s4_hipy25/iteration_9002.pkl",
    true, false,
    1.0f, 1.0f,   // 观测通道 = RAW（训练时 ang_vel/joint_vel 未缩放）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// dogurdf_legacy_s4 / iteration_1500：2026-10-27 的 repro_s4_legacy 重现 run（stage 4 DR）。
// plain actor（不含 HIM 估计器），obs 64 / action 16，训练时 base_lin_vel 恒 0。
// ⚠ 观测约定 = **RAW**（ang_vel / joint_vel 通道不乘 0.25 / 0.05）——该 run 以
//   --obs_ang_vel_scale 1.0 --obs_joint_vel_scale 1.0 训练，即 2026-10-22 之前的通道约定；
//   本框架的 build_observation 一直是 RAW，两者一致（用缩放通道会把原地转打成 200%+）。
// 仅在平地/stage-4 DR 下训练，不得用于楼梯/崎岖地面。推理用动作均值（deterministic）。
// 训练侧 nominal 姿态与 PD 增益和框架完全一致：hip/thigh/calf = 0/−0.03/−0.116、
// Kp/Kd = 250/4、action_scale 0.25、wheel_vel_scale 12.5。
static const PolicyWeights kDogurdfLegacyS4It1500 = {
    wt_dogurdf_legacy_s4_it1500::ACTOR_W0, wt_dogurdf_legacy_s4_it1500::ACTOR_B0,
    wt_dogurdf_legacy_s4_it1500::ACTOR_W1, wt_dogurdf_legacy_s4_it1500::ACTOR_B1,
    wt_dogurdf_legacy_s4_it1500::ACTOR_W2, wt_dogurdf_legacy_s4_it1500::ACTOR_B2,
    wt_dogurdf_legacy_s4_it1500::ACTOR_WO, wt_dogurdf_legacy_s4_it1500::ACTOR_BO,
    wt_dogurdf_legacy_s4_it1500::REF_OBS,  wt_dogurdf_legacy_s4_it1500::REF_ACTION,
    "dogurdf_legacy_s4/iteration_1500",
    "checkpoints_20261027_195149_repro_s4_legacy/iteration_1500.pkl",
    true, false,
    1.0f, 1.0f,   // 观测通道 = RAW（训练时 ang_vel/joint_vel 未缩放）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// dogurdf_pace_stg4 / iteration_6503：2026-10-28 的 PACE 分阶段链（stage 1→4）终点。
// plain actor（不含 HIM 估计器），obs 64 / action 16，训练时 obs[0:3] 恒零。
// ⚠ 观测通道 = **缩放**（ang_vel ×0.25、joint_vel ×0.05，joint_vel 是 12 腿 + 4 轮
//   共 16 维一起乘）—— 即 2026-10-22 之后的 Table-I 约定。依据：
//     · src/components/tasks/velocity/observations.py:129-130（缺省 0.25 / 0.05）
//       与 :203 `his_ang_vel * ang_vel_scale`、:206 `his_dof_vel * joint_vel_scale`；
//     · src/components/tasks/velocity/__init__.py:255-260 从 config 注入（缺省同上）；
//     · src/cfg/dogurdf_config.py 未设置 obs_ang_vel_scale / obs_joint_vel_scale；
//     · 该 run 由 scripts/train_stage_chain.sh:72-74 启动，未传 --obs_* 覆盖。
//   反向佐证：该链从 RAW 的 legacy it1500 续训，切到 pace_s1_warm it1500 时 actor
//   首层 ang_vel 输入行 |W| ×2.43、joint_vel 行 ×8.29，其余行持平 —— 正是输入被
//   0.25/0.05 缩放后的补偿方向（理想 ×4 / ×20，1500 iter 仅部分重拟合）。
// 训练边界：平地 + stage-4 参数 DR，带 PACE 辨识的 6.25 ms 力矩延迟与关节阻尼；
// 不得用于楼梯/崎岖地面。推理必须用动作均值（deterministic，std≈0.369）。
// 训练侧 nominal 姿态与 PD 增益和框架完全一致：hip/thigh/calf = 0/−0.03/−0.116、
// Kp/Kd = 250/4、action_scale 0.25、wheel_vel_scale 12.5、action_clip 1.0。
static const PolicyWeights kDogurdfPaceStg4It6503 = {
    wt_dogurdf_pace_stg4_it6503::ACTOR_W0, wt_dogurdf_pace_stg4_it6503::ACTOR_B0,
    wt_dogurdf_pace_stg4_it6503::ACTOR_W1, wt_dogurdf_pace_stg4_it6503::ACTOR_B1,
    wt_dogurdf_pace_stg4_it6503::ACTOR_W2, wt_dogurdf_pace_stg4_it6503::ACTOR_B2,
    wt_dogurdf_pace_stg4_it6503::ACTOR_WO, wt_dogurdf_pace_stg4_it6503::ACTOR_BO,
    wt_dogurdf_pace_stg4_it6503::REF_OBS,  wt_dogurdf_pace_stg4_it6503::REF_ACTION,
    "dogurdf_pace_stg4/iteration_6503",
    "checkpoints_20261028_071627_stg4_pace/iteration_6503.pkl",
    true, false,
    0.25f, 0.05f,   // 缩放观测通道（2026-10-22 之后的训练约定）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// dogurdf_pace_s45 / iteration_6800：**从上面的 pace_stg4/6503 直接续训**的 run
// （2026-10-28 16:29 启动，iteration 6504→6800，随后停在 6800；训练侧 run 名 pace_s45）。
// plain actor（不含 HIM），obs 64 / action 16 / critic 88，训练时 obs[0:3] 恒零。
// ⚠ 观测通道 = **缩放**（ang_vel ×0.25、joint_vel ×0.05，12 腿 + 4 轮共 16 维一起乘），
//   与变体 6 相同。依据：
//     · 该 run 未由任何脚本启动（scripts/ 下无 pace_s45 引用），也没有传 --obs_*；
//     · src/train.py:244-261 的 --obs_ang_vel_scale/--obs_joint_vel_scale 缺省 None
//       ⇒ 落到 src/components/tasks/velocity/__init__.py:255-260 的 config 注入，
//       config 无该键 ⇒ observations.py:129-130 的缺省 0.25 / 0.05；
//     · src/cfg/dogurdf_config.py 只设 config.obs_scales.*（=1.0，另一套旧缩放字段），
//       **没有** obs_ang_vel_scale / obs_joint_vel_scale；
//     · 旁证（首层 actor 权重行 |W| 均值，6503 → 6800）：ang_vel 行 5.2251 → 5.2297（×1.001）、
//       12 腿 joint_vel 行 8.3547 → 8.3070（×0.994）、轮速行 4.0730 → 3.8064（×0.935），
//       而 legacy RAW → 6503 是 ×2.64 / ×8.49 / ×10.16 —— 6800 与 6503 同一通道，
//       若它改用 RAW，297 iter 内不可能把这三行的量级保持不动。
// 训练边界：stage 4.5 = stage-4 参数 DR **+ 整图连续 Perlin 崎岖地**
//   （dogurdf_config.py:344-347 与 get_dr_stage_overrides 的 4.5 分支：mesh_type=hfield、
//   all_rough=True、rough_range=0.075，run 日志里也确有 hfield/allrough npy 加载行）。
//   与变体 6 的区别：6 是平地（stage 4），7 是崎岖地续训；**台阶/楼梯仍未训练**。
//   带 PACE 辨识的 6.25 ms 力矩延迟与关节阻尼。推理必须用动作均值（deterministic）。
// 训练侧 nominal 姿态与 PD 增益和框架完全一致：hip/thigh/calf = 0/−0.03/−0.116、
// Kp/Kd = 250/4、action_scale 0.25、wheel_vel_scale 12.5、action_clip 1.0。
static const PolicyWeights kDogurdfPaceS45It6800 = {
    wt_dogurdf_pace_s45_it6800::ACTOR_W0, wt_dogurdf_pace_s45_it6800::ACTOR_B0,
    wt_dogurdf_pace_s45_it6800::ACTOR_W1, wt_dogurdf_pace_s45_it6800::ACTOR_B1,
    wt_dogurdf_pace_s45_it6800::ACTOR_W2, wt_dogurdf_pace_s45_it6800::ACTOR_B2,
    wt_dogurdf_pace_s45_it6800::ACTOR_WO, wt_dogurdf_pace_s45_it6800::ACTOR_BO,
    wt_dogurdf_pace_s45_it6800::REF_OBS,  wt_dogurdf_pace_s45_it6800::REF_ACTION,
    "dogurdf_pace_s45/iteration_6800",
    "checkpoints_20261028_162903_pace_s45/iteration_6800.pkl",
    true, true,
    0.25f, 0.05f,   // 缩放观测通道（2026-10-22 之后的训练约定，与变体 6 相同）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// dogurdf_demo45x2_s45 / iteration_8650：2026-11-24 的**部署 demo 链**
// （scripts/train_demo_stage45.sh，RUN_PREFIX=demo45x2）stage 2→3→4→4.5 的终点。
// 种子 = checkpoints/baselines/stance_s1_v1/iteration_1500.pkl（Stable c214ef3 的用户
// 验收侧移基线，stage 1 已在其中完成）；每阶段从上一阶段最后一个 ckpt 续训：
//   stg2 1501→3101 / stg3 3102→4702 / stg4 4703→6703 / stg4.5 6704→8704（本 ckpt = 8650）。
// run 名里的 demo45 = demo 链跑到 stage 4.**5**（不是 45° 姿态）；x2 = 该配方的第二次运行
// （2026-11-24 01:48:39 提交 bada6d5 把轮数二次翻倍为 1600/1600/2000/2000，01:50:40 起跑）。
// plain actor（不含 HIM 估计器），obs 64 / action 16 / critic 88，训练时 obs[0:3] 恒零。
// ⚠ 观测通道 = **缩放**（ang_vel ×0.25、joint_vel 12 腿 + 4 轮共 16 维一起 ×0.05），
//   与变体 6/7 相同。依据：
//     · 启动链 scripts/train_stage_chain.sh:157-159 只传 --exp/--stage/--num_envs/
//       --max_iteration/--run_name 与 $RESUME_ARG $EXTRA，而 $EXTRA 在本脚本内**从未赋值**
//       （只有 :111 的 echo 与 :159 的引用）⇒ 不存在任何 --obs_* 覆盖；
//     · src/train.py:463-480 的 --obs_ang_vel_scale / --obs_joint_vel_scale 缺省 None
//       ⇒ velocity/__init__.py:255-260 从 config 注入；dogurdf_config.py 未设
//       obs_ang_vel_scale / obs_joint_vel_scale（只设旧的 config.obs_scales.*=1.0，
//       那是另一套字段）⇒ 落到 observations.py:129-130 的缺省 0.25 / 0.05，:203/:206 施加；
//     · run 日志 logs/chain_20261124_015040_stg4.5_demo45x2.log 里 grep --obs_ / obs_scale 无命中。
//   旁证（actor 首层对应行 |W| 均值，先按 gravity 行归一化以消掉整体权重尺度）：
//     通道               RAW legacy it1500   v6/6503   v7/6800   **本次 8650**
//     ang_vel/gravity          0.208          0.492     0.505     **0.498**
//     joint_vel/gravity        0.085          0.678     0.679     **0.578**
//     轮速行 |W|               0.0139         0.1234    0.1115    **0.0927**
//   ⇒ 与 v7 同一量级（ang_vel ×0.99、joint_vel ×0.85），远离 RAW 的 0.208 / 0.085；若
//   这个 run 切到了 RAW，这两段必须出现 ×4 / ×20 的局部跃变，但实测所有输入组是均匀
//   ×1.2~1.5（gravity ×1.45、command ×1.45、action ×1.40、pos_rel ×1.19、phase ×1.22），
//   即续训后的整体权重增长，不是通道切换。
// 训练边界：stage 4.5 = stage-4 全部参数 DR（action delay/noise、摩擦、Kp/Kd、质量、阻尼）
//   **+ 整图连续 Perlin 崎岖地**（dogurdf_config.py:1455-1505：mesh_type=hfield、
//   all_rough=True、rough_style=perlin、rough_range=0.075、rough_base_grid=16、
//   nrow/ncol=128、edge_taper=1.0、spawn_margin=1.5、min_clearance=0.35、straight_stance=0），
//   run 日志确有 hfield/allrough npy 加载行。**台阶/楼梯仍未训练**（4.6/4.7 没跑）。
//   与变体 6 的区别：6 是平地（stage 4）。与变体 7 的区别：7 是 pace_s45 从 6503 只续训
//   297 iter；本变体是 demo 链从 stance_s1_v1 走完 2→3→4→4.5 全阶梯（累计 7204 iter），
//   地形/DR 档次相同而预算与起点不同。推理必须用动作均值（deterministic，不采样）。
// 训练侧 nominal 姿态与 PD 增益和框架完全一致：hip/thigh/calf = 0/−0.03/−0.116、
// Kp/Kd = 250/4、action_scale 0.25、wheel_vel_scale 12.5、action_clip 1.0。
static const PolicyWeights kDogurdfDemo45X2S45It8650 = {
    wt_dogurdf_demo45x2_s45_it8650::ACTOR_W0, wt_dogurdf_demo45x2_s45_it8650::ACTOR_B0,
    wt_dogurdf_demo45x2_s45_it8650::ACTOR_W1, wt_dogurdf_demo45x2_s45_it8650::ACTOR_B1,
    wt_dogurdf_demo45x2_s45_it8650::ACTOR_W2, wt_dogurdf_demo45x2_s45_it8650::ACTOR_B2,
    wt_dogurdf_demo45x2_s45_it8650::ACTOR_WO, wt_dogurdf_demo45x2_s45_it8650::ACTOR_BO,
    wt_dogurdf_demo45x2_s45_it8650::REF_OBS,  wt_dogurdf_demo45x2_s45_it8650::REF_ACTION,
    "dogurdf_demo45x2_s45/iteration_8650",
    "checkpoints_20261124_062358_stg4.5_demo45x2/iteration_8650.pkl",
    true, true,
    0.25f, 0.05f,   // 缩放观测通道（2026-10-22 之后的训练约定，与变体 6/7 相同）
    nullptr, 1.0f,   // 无 HIM（obs[0:3] 恒 0）；部署 action clip 1.0（历史约定）
};

// ============================================================================
//  velocity_v2 + HIM（2026-12-03/04，RL_Train Stable 基线）
//  共同约定（RL_Train/code/baselines/velocity_v2_s4{5,52}_v1.json）：
//   · actor obs 64 / action 16，缩放观测通道 0.25 / 0.05（与变体 6~8 相同）；
//   · **HIM 6×53 速度估计器写 obs[0:3]**（训练 --him），部署由 MotionController 在线前向；
//   · nominal 0/−0.03/−0.116、Kp/Kd 250/4、action_scale 0.25、wheel_vel_scale 12.5；
//   · 部署 action clip 2.5（= sim2sim / 物理探针 --action_limit 2.5 验收条件）；
//   · 零指令驻停训练过（零指令漂移 ~0.01~0.03 m/s）⇒ 不需要 -0.05 的 cmd_bias_vx。
//  权重由 tool/export_policy.py 从 weights/velocity_v2_*.pkl 导出（含 HIM 与闭环序列参考），
//  导出时已与训练侧 him_runtime.HIMVelocityRuntime + flax actor 逐步比对（误差 < 1e-5）。
// ============================================================================

#define RL_HIM_WEIGHTS(NS)                                                   \
    { NS::HIM_W0, NS::HIM_B0, NS::HIM_W1, NS::HIM_B1, NS::HIM_WH, NS::HIM_BH, \
      NS::REF_HIM_HIST, NS::REF_HIM_VEL, NS::REF_SEQ_LEN,                     \
      NS::REF_SEQ_OBS, NS::REF_SEQ_ACTION }

static const HimWeights kHimVelocityV2S45It5000 = RL_HIM_WEIGHTS(wt_velocity_v2_s45_it5000);
static const HimWeights kHimVelocityV2S52It7350 = RL_HIM_WEIGHTS(wt_velocity_v2_s52_it7350);
static const HimWeights kHimVelocityV2S53It7500 = RL_HIM_WEIGHTS(wt_velocity_v2_s53_it7500);
static const HimWeights kHimVelocityV2S53IIt7621 = RL_HIM_WEIGHTS(wt_velocity_v2_s53i_it7621);
static const HimWeights kHimVelocityV2S45Yawfix2It5352 = RL_HIM_WEIGHTS(wt_velocity_v2_s45_yawfix2_it5352);
static const HimWeights kHimVelocityV2S53JYawfix2It7822 = RL_HIM_WEIGHTS(wt_velocity_v2_s53j_yawfix2_it7822);

// 变体 9：velocity_v2_s45_v1 / iteration_5000（Stage 1→4.5 全向速度，平地 + Perlin 崎岖地 + 全套 DR）。
//   17 指令探针：平地 RMSE (vx,vy,wz) = (0.041, 0.020, 0.030)，崎岖地 17/17 存活。**未训练台阶**。
//   SHA256 04b3d7bb…629eee（weights/velocity_v2_s45_v1_it5000.pkl）。
static const PolicyWeights kVelocityV2S45It5000 = {
    wt_velocity_v2_s45_it5000::ACTOR_W0, wt_velocity_v2_s45_it5000::ACTOR_B0,
    wt_velocity_v2_s45_it5000::ACTOR_W1, wt_velocity_v2_s45_it5000::ACTOR_B1,
    wt_velocity_v2_s45_it5000::ACTOR_W2, wt_velocity_v2_s45_it5000::ACTOR_B2,
    wt_velocity_v2_s45_it5000::ACTOR_WO, wt_velocity_v2_s45_it5000::ACTOR_BO,
    wt_velocity_v2_s45_it5000::REF_OBS,  wt_velocity_v2_s45_it5000::REF_ACTION,
    "velocity_v2_s45_v1/iteration_5000",
    "checkpoints_20261203_020329_velocity_v2_s45/iteration_5000.pkl",
    true, true,
    0.25f, 0.05f,
    &kHimVelocityV2S45It5000, 2.5f,
};

// 变体 10：velocity_v2_s52_v1 / iteration_7350（Stage 5.2：0~15 cm 上台 + 台面驻停 + 平稳下台，17 cm 裕度）。
//   严格探针（500 Hz 原生 MuJoCo + 全套 DR）：≤15 cm 18/20，≤17 cm 19/24，通过项非轮接触 0 N。
//   上 13~15 cm 推 vx 0.50~0.60 m/s 最顺；下台 0.30~0.60 m/s。
//   ⚠ 上述探针每场景只跑 1 个 DR 种子；8 种子 sim2sim 复测（含部署链路仿真：腿速反馈 ±3 rad/s
//     饱和、轮速低通/钳位）15 cm 上下台仅 0~4/8 成功，下台仍会前大腿跪地
//     （RL_Train/code/reports/stage52_7350_multiseed_robustness.json）⇒ 仅供吊绳/扶持下试验。
//   ⚠ 平地全向跟踪弱于变体 9：wz=0.5 rad/s 实测仅 ~0.06 rad/s（小角速度偏航死区），
//     vx=-0.5 实测 -0.34 m/s；不需要上台阶时用变体 9。
//   SHA256 307b4996…1d57f0（weights/velocity_v2_s52_v1_it7350.pkl）。
static const PolicyWeights kVelocityV2S52It7350 = {
    wt_velocity_v2_s52_it7350::ACTOR_W0, wt_velocity_v2_s52_it7350::ACTOR_B0,
    wt_velocity_v2_s52_it7350::ACTOR_W1, wt_velocity_v2_s52_it7350::ACTOR_B1,
    wt_velocity_v2_s52_it7350::ACTOR_W2, wt_velocity_v2_s52_it7350::ACTOR_B2,
    wt_velocity_v2_s52_it7350::ACTOR_WO, wt_velocity_v2_s52_it7350::ACTOR_BO,
    wt_velocity_v2_s52_it7350::REF_OBS,  wt_velocity_v2_s52_it7350::REF_ACTION,
    "velocity_v2_s52_v1/iteration_7350",
    "checkpoints_20261204_134254_velocity_v2_s52_uniform/iteration_7350.pkl",
    true, true,
    0.25f, 0.05f,
    &kHimVelocityV2S52It7350, 2.5f,
};

// 变体 11：velocity_v2_s53_v1 / iteration_7500（Stage 5.3 真机链路对齐上下台阶 0~15 cm，17 cm 裕度）。
//   训练侧全程镜像真机腿速反馈 ±3 rad/s 饱和、轮速低通 alpha∈[0.18,0.45]、站立锁轮门控 0.1、
//   轮速钳位 ±13.5 rad/s 与 action_clip 2.5。
//   8 种子严格对照（RL_Train/code/reports/stage53d_8seed_{plain,emu}_7500.json）：
//   · 纯原生 MuJoCo (plain)：<=15 cm 131/160（s52 为 123/160），摔倒 3/160（s52 为 17/160，降 5.7 倍）；
//   · 真机链路仿真 (deploy_emulation)：15 cm 专职下台 8/8（5..15 cm 40/40），15 cm 爬台 6/24
//     （s52 为 2/24），15 cm 总通过 14/32（s52 为 9/32）；Stage 4.5 崎岖地 17/17 存活（s52 16/17）。
//   ⚠ 15 cm 爬坡后轮挂边仍可能发生（6/24），实车 13~15 cm 台阶仍需吊绳/护栏；纯平地/崎岖地用变体 9。
//   SHA256 e52c7a8f…1eb8cdc（weights/velocity_v2_s53_v1_it7500.pkl）。
static const PolicyWeights kVelocityV2S53It7500 = {
    wt_velocity_v2_s53_it7500::ACTOR_W0, wt_velocity_v2_s53_it7500::ACTOR_B0,
    wt_velocity_v2_s53_it7500::ACTOR_W1, wt_velocity_v2_s53_it7500::ACTOR_B1,
    wt_velocity_v2_s53_it7500::ACTOR_W2, wt_velocity_v2_s53_it7500::ACTOR_B2,
    wt_velocity_v2_s53_it7500::ACTOR_WO, wt_velocity_v2_s53_it7500::ACTOR_BO,
    wt_velocity_v2_s53_it7500::REF_OBS,  wt_velocity_v2_s53_it7500::REF_ACTION,
    "velocity_v2_s53_v1/iteration_7500",
    "checkpoints_20261206_225821_velocity_v2_s53d/iteration_7500.pkl",
    true, true,
    0.25f, 0.05f,
    &kHimVelocityV2S53It7500, 2.5f,
};

// 变体 12：velocity_v2_s53i_v1 / iteration_7621（Stage 5.3.1 平顺上台真机链路上下台阶 0~15 cm，17 cm 裕度）。
//   消除变体 11 的全高度上台阶踉跄：sim2sim 真机链路仿真下 08/11/13 cm 上台峰值倾角降至 8.4/8.4/8.2 度，
//   8 种子真机链路 <=15 cm 140/160（变体 11 为 124/160），15 cm 爬台 13/24（6/24）、下台 8/8；
//   纯原生 MuJoCo <=15 cm 144/160（131/160）、摔倒 1/160。
//   SHA256 2e53106b…fa1681fb（weights/velocity_v2_s53i_v1_it7621.pkl）。
static const PolicyWeights kVelocityV2S53IIt7621 = {
    wt_velocity_v2_s53i_it7621::ACTOR_W0, wt_velocity_v2_s53i_it7621::ACTOR_B0,
    wt_velocity_v2_s53i_it7621::ACTOR_W1, wt_velocity_v2_s53i_it7621::ACTOR_B1,
    wt_velocity_v2_s53i_it7621::ACTOR_W2, wt_velocity_v2_s53i_it7621::ACTOR_B2,
    wt_velocity_v2_s53i_it7621::ACTOR_WO, wt_velocity_v2_s53i_it7621::ACTOR_BO,
    wt_velocity_v2_s53i_it7621::REF_OBS,  wt_velocity_v2_s53i_it7621::REF_ACTION,
    "velocity_v2_s53i_v1/iteration_7621",
    "checkpoints_20261207_062625_velocity_v2_s53i/iteration_7621.pkl",
    true, true,
    0.25f, 0.05f,
    &kHimVelocityV2S53IIt7621, 2.5f,
};

// 变体 13：velocity_v2_s45_yawfix2 / iteration_5352（Stage 4.5 平地/崎岖全向 + 小幅 Yaw 对角微步防内外八 + 真机链路对齐）。
//   解决变体 9 在 |wz|=0.15..0.50 rad/s 及慢速转向时四轮贴地扭身内外八的问题：
//   · yaw=±0.18 rad/s 四轮贴地死锁率 100%→0~1%（10.3 Hz 对角小步、达成率 81~85%、前后横向错切 6.2~7.3 mm）；
//   · yaw=+0.50 rad/s（deploy_emulation）达成率 25%→103%、外倾角 p95 34.5°→5.6°、错切 261.5 mm→9.8 mm；
//   · 平地与 Stage 4.5 崎岖地 17 指令均 17/17 存活（崎岖 RMSE 0.0789/0.0340/0.0660 优于变体 9）。
//   SHA256 97cf2896…3eaeb5f（weights/velocity_v2_s45_yawfix2_it5352.pkl）。
static const PolicyWeights kVelocityV2S45Yawfix2It5352 = {
    wt_velocity_v2_s45_yawfix2_it5352::ACTOR_W0, wt_velocity_v2_s45_yawfix2_it5352::ACTOR_B0,
    wt_velocity_v2_s45_yawfix2_it5352::ACTOR_W1, wt_velocity_v2_s45_yawfix2_it5352::ACTOR_B1,
    wt_velocity_v2_s45_yawfix2_it5352::ACTOR_W2, wt_velocity_v2_s45_yawfix2_it5352::ACTOR_B2,
    wt_velocity_v2_s45_yawfix2_it5352::ACTOR_WO, wt_velocity_v2_s45_yawfix2_it5352::ACTOR_BO,
    wt_velocity_v2_s45_yawfix2_it5352::REF_OBS,  wt_velocity_v2_s45_yawfix2_it5352::REF_ACTION,
    "velocity_v2_s45_yawfix2/iteration_5352",
    "checkpoints_20261209_144225_velocity_v2_s45_yawfix2/iteration_5352.pkl",
    true, true,
    0.25f, 0.05f,
    &kHimVelocityV2S45Yawfix2It5352, 2.5f,
};

// 变体 14：velocity_v2_s53j_yawfix2 / iteration_7822（Stage 5.3.2 上下台阶 + 小幅 Yaw 对角微步防内外八）。
//   从变体 12（s53i@7621）微调，消除 |wz|=0.18..0.50 rad/s 四轮贴地扭身死区（前后错切 55~216 mm 降至 11~23 mm，
//   6.4~14.7 Hz 对角迈步），同时保持 8 种子真机链路 <=15 cm 133/160（83.1%）、15 cm 专职下台 8/8（100%）。
//   SHA256 28796aed…16234bd8（weights/velocity_v2_s53j_yawfix2_it7822.pkl）。
static const PolicyWeights kVelocityV2S53JYawfix2It7822 = {
    wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_W0, wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_B0,
    wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_W1, wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_B1,
    wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_W2, wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_B2,
    wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_WO, wt_velocity_v2_s53j_yawfix2_it7822::ACTOR_BO,
    wt_velocity_v2_s53j_yawfix2_it7822::REF_OBS,  wt_velocity_v2_s53j_yawfix2_it7822::REF_ACTION,
    "velocity_v2_s53j_yawfix2/iteration_7822",
    "checkpoints_20261209_145809_velocity_v2_s53j_yawfix2/iteration_7822.pkl",
    true, true,
    0.25f, 0.05f,
    &kHimVelocityV2S53JYawfix2It7822, 2.5f,
};

#undef RL_HIM_WEIGHTS

const PolicyWeights& PolicyOf(int id) {
    switch (id) {
        case POLICY_SMALLLIFT_9754:        return kSmalllift;
        case POLICY_STANDTURN_10000:       return kStandturn;
        case POLICY_H52S45_V4_5350:        return k5350;
        case POLICY_RW9_PLAIN_V11_S4_8001:        return kRw9PlainV11S4;
        case POLICY_RW9_PLAIN_V12_S4_HIPY25_9002: return kRw9PlainV12S4Hipy25;
        case POLICY_DOGURDF_LEGACY_S4_1500:       return kDogurdfLegacyS4It1500;
        case POLICY_DOGURDF_PACE_STG4_6503:       return kDogurdfPaceStg4It6503;
        case POLICY_DOGURDF_PACE_S45_6800:        return kDogurdfPaceS45It6800;
        case POLICY_DOGURDF_DEMO45X2_S45_8650:    return kDogurdfDemo45X2S45It8650;
        case POLICY_VELOCITY_V2_S45_5000:         return kVelocityV2S45It5000;
        case POLICY_VELOCITY_V2_S52_7350:         return kVelocityV2S52It7350;
        case POLICY_VELOCITY_V2_S53_7500:         return kVelocityV2S53It7500;
        case POLICY_VELOCITY_V2_S53I_7621:        return kVelocityV2S53IIt7621;
        case POLICY_VELOCITY_V2_S45_YAWFIX_5352:  return kVelocityV2S45Yawfix2It5352;
        case POLICY_VELOCITY_V2_S53J_YAWFIX_7822: return kVelocityV2S53JYawfix2It7822;
        default:                                  return PolicyOf(POLICY_VARIANT);   // 越界 → 编译期默认
    }
}

static int g_variant = POLICY_VARIANT;   // 默认 = 编译期设置（policy_variant.h）

int PolicyVariant() { return g_variant; }

void SetPolicyVariant(int id) {
    if (id >= 0 && id < POLICY_VARIANT_COUNT)
        g_variant = id;
}

const PolicyWeights& CurrentPolicy() { return PolicyOf(g_variant); }

} // namespace rl
