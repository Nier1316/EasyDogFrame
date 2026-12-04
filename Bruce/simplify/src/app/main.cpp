#include <stdio.h>
#include <stdlib.h>   // getenv/atoi（运行时示例选择）
#include <string.h>   // strcmp
#include <unistd.h>   // sleep
#include <dlfcn.h>   // dlsym：自检 LD_PRELOAD 垫片（tool/libusb_fastpoll.c）是否已加载
#include "app/examples.h"

// =====================================================================
//  示例切换说明
//  = 只运行一个示例：目标示例的 3 行取消注释、其余保持注释即可。
//  = Example1-16 已清理（早期实验），现存 17~62（共 45 个；55 从未实现，已删除）。
//  = 当前启用：Example63（被动姿态监视，不使能电机；需先架起/吊起）。
//    RL 遥操作等 RL 示例在进入 RL 前用 rl::SetPolicyVariant() 选策略；
//    编译期默认 = rw9_plain_v1.2_s4_hipy25/iteration_9002
//    （五套权重 9754 / 10000 / 5350 / 8001 / 9002 同时编译进程序，见 include/strategy/policy_set.h）。
//
//  ⚠ 2026-09-29：原先此处用 `signal(SIGINT, signal_handler)` 装了一个只把
//    `static volatile bool g_running` 置 false 的处理器，而该变量**从未被读取**：
//    对没有自己装 SIGINT 处理的示例，Ctrl+C 会被这个空处理器吞掉、程序不退出，
//    电机一直使能——比默认行为更危险。现已移除：未自行处理的示例回归默认终止语义。
//    实测（2026-09-29 grep 统计）：40 个示例中 27 个会调用 EnableMotor/PreEnableZeroTorque，
//    其中 11 个自己装了 SIGINT 处理 —— Ex25/34/35/36/37/38/51/52/53/54/56；
//    另有 16 个会发使能帧但没有 SIGINT 保护 —— Ex18/19/20/21/22/23/29/32/41/44/45/46/47/48/49/57，
//    这些示例中断只能靠固件 CAN_Timeout 兜底，使用前务必确认急停手段（电源开关）。
//  =====================================================================
// =====================================================================
//  运行时示例选择（2026-10-18，便于 VS Code 快捷键 / 脚本一键启动）
//
//  为什么需要：工程原本靠"改 main.cpp 注释 + 重编译"切换示例（无命令行参数）。
//  这对现场频繁切换（Ex63 被动核对 / Ex62 PACE 采集 / Ex37 遥操作）很不方便，
//  而且多次出现"HEAD 的激活状态与现场不一致"。
//
//  用法：  ./run.sh 63        或   EXAMPLE=63 ./run.sh
//          ./bin/can_motor_app --list
//  ⚠ 白名单只含**明确安全**的示例；未列入的示例仍走编译期注释那套（保持原行为）。
//  ⚠ 远程/无人值守时不要用会**使能电机**的编号（25/36/37/62...）。
// =====================================================================
static bool RunExampleByNumber(int n) {
    switch (n) {
        case 24: Example24_ReadMotorParams();        return true;   // 只读固件参数
        case 25: Example25_RLPolicyControl();        return true;   // RL（使能电机）
        case 30: Example30_RLPolicyLinkTest();       return true;   // 离线策略链路（不碰 CAN）
        case 36: Example36_RLStandLoop();            return true;   // RL 站立（使能电机）
        case 37: Example37_RLTeleopControl();        return true;   // RL 遥操作（使能电机）
        case 42: Example42_Usb2CanRateTest();        return true;   // USB2CAN 发送吞吐
        case 57: Example57_SingleLegZeroAlign();     return true;   // 单腿零位对照
        case 62: Example62_PaceChirpCollect();       return true;   // PACE chirp（使能电机）
        case 63: Example63_PassivePoseMonitor();     return true;   // 被动姿态（不使能）
        case 64: Example64_FeedbackRateDiag();       return true;   // 反馈率诊断（不使能）
        default: return false;
    }
}

static void PrintExampleList() {
    printf("可用示例号（运行时选择）：\n");
    printf("  24  只读固件参数            （不使能、安全）\n");
    printf("  30  离线策略链路回归        （不碰 CAN，安全）\n");
    printf("  42  USB2CAN 发送吞吐        （不使能、安全）\n");
    printf("  57  单腿零位对照            （低增益，摆腿）\n");
    printf("  63  被动姿态监视            （不使能、安全）\n");
    printf("  64  反馈链路诊断            （不使能、安全）\n");
    printf("  25  RL 策略控制             （⚠ 使能电机）\n");
    printf("  36  RL 站立循环             （⚠ 使能电机）\n");
    printf("  37  RL 遥操作               （⚠ 使能电机）\n");
    printf("  62  PACE chirp 采集         （⚠ 使能电机，狗需固定/腿悬空）\n");
}

int main(int argc, char** argv) {
    // ------------------------------------------------------------------
    // libusb 垫片自检（2026-10-08 加，2026-10-17 更正）
    // 历史：达妙 SDK 的 usb_handle_thread_func() 把 libusb 事件收割超时写死成 100 ms。
    // ⚠ 2026-10-17 实测（tool/libusb_xferprobe.c + Example64）：该垫片对真机**无效果**
    //   —— 攒批不在这个超时上，而在 SDK 入站派发层（帧几十 µs 就到 libusb 回调，
    //   却每 ~77~100 ms 才交 ~50 帧给 onRecv）。F5 / 直接跑 bin/can_motor_app
    //   **不加载它是正常的**，故不再打印任何告警（过去的红色"未加载"易被误当成报错）。
    // ------------------------------------------------------------------
    {
        const char* (*marker)() =
            (const char* (*)())dlsym(RTLD_DEFAULT, "dsh_libusb_fastpoll_marker");
        if (marker)
            printf("[INFO] libusb 回帧垫片: 已加载（%s；实测对本 SDK 无效，可忽略）\n", marker());
    }

    // ------------------------------------------------------------------
    // 运行时示例选择（优先于下面的编译期注释）
    // ------------------------------------------------------------------
    {
        const char* sel = (argc > 1) ? argv[1] : getenv("EXAMPLE");
        if (sel && *sel) {
            if (strcmp(sel, "--list") == 0 || strcmp(sel, "-l") == 0) {
                PrintExampleList();
                return 0;
            }
            const int n = atoi(sel);
            // 安全闸：会使能电机的示例先给 3 秒反悔窗口（热键误触/看错编号时能救回来）。
            //   跳过：EXAMPLE_YES=1；远程/自动化场景请显式设置。
            const bool motor_enabling = (n == 25 || n == 36 || n == 37 || n == 62);
            // 2026-12-04：RL 示例检查 dmcan_fastdispatch 垫片（run.sh 自动 LD_PRELOAD）。
            //   未加载时 SDK 每 ~77~100 ms 才批量投递一次回帧（~13 Hz），50 Hz 观测里
            //   关节状态大多是陈旧帧，HIM 6 帧速度估计与爬台动态都会失真。
            if (motor_enabling && n != 62) {
                const char* (*dmcan_marker)() =
                    (const char* (*)())dlsym(RTLD_DEFAULT, "dsh_dmcan_fastdispatch_marker");
                if (!dmcan_marker)
                    printf("\033[1;33m[⚠ 警告] 未加载 bin/dmcan_fastdispatch.so：CAN 回帧会退化为"
                           " ~13 Hz 攒批，RL 观测/HIM 速度估计失真。请用 ./run.sh %d 启动。\033[0m\n", n);
            }
            if (motor_enabling && !getenv("EXAMPLE_YES")) {
                printf("[⚠ 安全] Example%d 会**使能电机**，3 秒后开始 —— Ctrl+C 可取消"
                       "（自动场景设 EXAMPLE_YES=1 跳过）\n", n);
                fflush(stdout);
                sleep(3);
            }
            if (RunExampleByNumber(n)) {
                printf("[INFO] Example%d 完成（运行时选择）\n", n);
                return 0;
            }
            printf("[ERROR] 未知示例号 \"%s\"。用 --list 查看可用编号。\n", sel);
            return 2;
        }
    }

    // 运行示例17 - SimSync 仿真集成
    // printf("[INFO] Running Example17_SimSyncIntegration...\n");
    // Example17_SimSyncIntegration();
    // printf("[INFO] Example17 completed.\n");

    // 运行示例18 - LEG IK Control
    // printf("[INFO] Running Example18_LegIKControl...\n");
    // Example18_LegIKControl();
    // printf("[INFO] Example18 completed.\n");

    // 运行示例19 - 读取当前姿态并缓慢移动到站立
    // printf("[INFO] Running Example19_ReadAndStand...\n");
    // Example19_ReadAndStand();
    // printf("[INFO] Example19 completed.\n");

    // 运行示例20 - 选择电机移动到物理零位
    // printf("[INFO] Running Example20_MoveToPhysicalZero...\n");
    // Example20_MoveToPhysicalZero();
    // printf("[INFO] Example20 completed.\n");

    // 运行示例21 - Xbox 手柄控制（普通 PD 站立，对照底层扭矩）
    // printf("[INFO] Running Example21_XboxControllerControl...\n");
    // Example21_XboxControllerControl();
    // printf("[INFO] Example21 completed.\n");

    // 运行示例22 - 起立 + 轮子阻抗模式测试
    // printf("[INFO] Running Example22_StandAndWheelTest...\n");
    // Example22_StandAndWheelTest();
    // printf("[INFO] Example22 completed.\n");

    // 运行示例23 - 单路 CAN 键盘控制（选路 + 站立 + ↑↓高度 + ←→轮子）
    // printf("[INFO] Running Example23_SingleCanKeyboardControl...\n");
    // Example23_SingleCanKeyboardControl();
    // printf("[INFO] Example23 completed.\n");

    // 运行示例24 - 只读固件参数诊断（不使能电机，安全）
    // printf("[INFO] Running Example24_ReadMotorParams...\n");
    // Example24_ReadMotorParams();
    // printf("[INFO] Example24 completed.\n");

    // 运行示例25 - RL 策略控制（dogurdf sim2real 部署）
    // printf("[INFO] Running Example25_RLPolicyControl...\n");
    // Example25_RLPolicyControl();
    // printf("[INFO] Example25 completed.\n");

    // 运行示例26 - 键盘输入接收测试（纯诊断，不碰电机）
    // printf("[INFO] Running Example26_KeyboardInputTest...\n");
    // Example26_KeyboardInputTest();
    // printf("[INFO] Example26 completed.\n");

    // 运行示例27 - CANET 接收频率探针（纯读取，不使能电机）
    // printf("[INFO] Running Example27_CANetFrequencyProbe...\n");
    // Example27_CANetFrequencyProbe();
    // printf("[INFO] Example27 completed.\n");

    // 运行示例28 - CANET 批量发送探针（电机下电，不使能电机）
    // printf("[INFO] Running Example28_CANetBatchProbe...\n");
    // Example28_CANetBatchProbe();
    // printf("[INFO] Example28 completed.\n");

    // 运行示例29 - 控制环频率测试
    // printf("[INFO] Running Example29_MainLoopCadenceTest...\n");
    // Example29_MainLoopCadenceTest();
    // printf("[INFO] Example29 completed.\n");

    // 运行示例30 - RL 策略链路离线验证（不碰 CAN）——换权重后的回归门
    // printf("[INFO] Running Example30_RLPolicyLinkTest...\n");
    // Example30_RLPolicyLinkTest();
    // printf("[INFO] Example30 completed.\n");

    // 运行示例31 - RL 零位对齐（摆腿读角，不使能电机）
    // printf("[INFO] Running Example31_RLZeroAlign...\n");
    // Example31_RLZeroAlign();
    // printf("[INFO] Example31 completed.\n");

    // 运行示例32 - RL 默认姿态验证（命令到 DEFAULT_POSE，低增益）
    // printf("[INFO] Running Example32_RLPoseCheck...\n");
    // Example32_RLPoseCheck();
    // printf("[INFO] Example32 completed.\n");

    // 运行示例33 - IMU 链路验证（只读，不碰电机）
    // printf("[INFO] Running Example33_IMUCheck...\n");
    // Example33_IMUCheck();
    // printf("[INFO] Example33 completed.\n");

    // 运行示例34 - 轮子方向诊断（扭矩测向，起立悬空 ±1.0 Nm）
    // printf("[INFO] Running Example34_WheelDirectionCheck...\n");
    // Example34_WheelDirectionCheck();
    // printf("[INFO] Example34 completed.\n");

    // 运行示例35 - 轮电机前馈标定（起立悬空 + 键盘调扭矩）
    // printf("[INFO] Running Example35_WheelFFCalibrate...\n");
    // Example35_WheelFFCalibrate();
    // printf("[INFO] Example35 completed.\n");

    // 运行示例36 - RL 站立循环（USB2CAN 4 路，无手柄）
    // printf("[INFO] Running Example36_RLStandLoop...\n");
    // Example36_RLStandLoop();
    // printf("[INFO] Example36 completed.\n");

    // 运行示例37 - RL 遥操作（手柄前进/后退 + 转向，USB2CAN 4 路）★编译期默认激活
    printf("[INFO] Running Example37_RLTeleopControl...\n");
    Example37_RLTeleopControl();
    printf("[INFO] Example37 completed.\n");


    // 运行示例38 - 执行器延迟辨识（扫频测 Action Delay，定 action_delay_steps）
    // printf("[INFO] Running Example38_ActionDelayMeasure...\n");
    // Example38_ActionDelayMeasure();
    // printf("[INFO] Example38 completed.\n");

    // 运行示例39 - USB2CAN 传输链路验证（走 CanTransport 接口测达妙模块）
    // printf("[INFO] Running Example39_Usb2CanProbe...\n");
    // Example39_Usb2CanProbe();
    // printf("[INFO] Example39 completed.\n");

    // 运行示例40 - USB2CAN 读电机姿态（4 路诊断寄存器，走完整 MotorManager 链路）
    // printf("[INFO] Running Example40_Usb2CanReadStatus...\n");
    // Example40_Usb2CanReadStatus();
    // printf("[INFO] Example40 completed.\n");

    // 运行示例41 - CAN1 三关节 500Hz 插值回站立
    // printf("[INFO] Running Example41_CAN1_500HzStand...\n");
    // Example41_CAN1_500HzStand();
    // printf("[INFO] Example41 completed.\n");

    // 运行示例42 - USB2CAN 控制频率测试
    // printf("[INFO] Running Example42_Usb2CanRateTest...\n");
    // Example42_Usb2CanRateTest();
    // printf("[INFO] Example42 completed.\n");

    // 运行示例43 - 4 路 USB2CAN CAN 顺序标定（摆腿检测）
    // printf("[INFO] Running Example43_CANOrderCalibrate...\n");
    // Example43_CANOrderCalibrate();
    // printf("[INFO] Example43 completed.\n");

    // 运行示例44 - Xbox 手柄控制（USB2CAN 4 路；轮子走固件 SPEED 速度环）
    // printf("[INFO] Running Example44_USB2CanXboxControl...\n");
    // Example44_USB2CanXboxControl();
    // printf("[INFO] Example44 completed.\n");

    // 运行示例54 - 吊装摩擦辨识（重力标定 + 前馈恒速 + 双向配对，数据落盘 log/fric_id/）
    // ⚠ 2026-10-26 合并修正：远端激活 Ex62 时漏了 Ex54，导致 Ex62 之前会先跑 Ex54（使能电机做摩擦辨识）
    //   本工程约定"编译期只有一个激活示例"，这里把 Ex54 注释掉，保持 Ex62 为唯一激活。
    // printf("[INFO] Running Example54_FrictionSysId...\n");
    // Example54_FrictionSysId();
    // printf("[INFO] Example54 completed.\n");

    // 运行示例45 - 选择电机移动到物理零位（USB2CAN）
    // printf("[INFO] Running Example45_USB2CanMoveToZero...\n");
    // Example45_USB2CanMoveToZero();
    // printf("[INFO] Example45 completed.\n");

    // 运行示例46 - USB2CAN 单电机阶跃响应测试（A/B 区分批量发送 vs 链路问题）
    // printf("[INFO] Running Example46_USB2CanSingleMotorStep...\n");
    // Example46_USB2CanSingleMotorStep();
    // printf("[INFO] Example46 completed.\n");

    // 运行示例47 - 悬空 chirp 扫频 + 最小二乘参数辨识（12 关节扫描 J/B/f_c/K_g/b）
    // printf("[INFO] Running Example47_ChirpSysId...\n");
    // Example47_ChirpSysId();
    // printf("[INFO] Example47 completed.\n");

    // 运行示例58 - 力矩通道校验（零偏/增益/符号/线性度；触地检测的前提件）
    // printf("[INFO] Running Example58_TorqueChannelCheck...\n");
    // Example58_TorqueChannelCheck();
    // printf("[INFO] Example58 completed.\n");

    // 运行示例59 - 重力矩系数 G=m·g·d 与质量-质心辨识（填 LINK_DYNAMICS/BODY_MASS）
    // printf("[INFO] Running Example59_GravityMassIdentify...\n");
    // Example59_GravityMassIdentify();
    // printf("[INFO] Example59 completed.\n");

    // 运行示例60 - 真机激励探针（悬空 + 500Hz 数据集录制：延迟/轮速伺服/执行器辨识）
    // printf("[INFO] Running Example60_SysIdProbe...\n");
    // Example60_SysIdProbe();
    // printf("[INFO] Example60 completed.\n");

    // 运行示例62 - PACE 式真机辨识采集（12 腿关节同时位置 chirp，0.1→10Hz/20s/400Hz，写 PACE 兼容 CSV）
    // 2026-10-28：编译期默认改回 Ex37（部署默认）。PACE 采集请用 F7 或 ./run.sh 62。
    // printf("[INFO] Running Example62_PaceChirpCollect...\n");
    // Example62_PaceChirpCollect();
    // printf("[INFO] Example62 completed.\n");

    // 运行示例63 - 被动姿态监视（**不使能电机**，只读 0x0F 角度 + IMU → UDP 姿态流给 pose_view）
    //   ⚠️ 不使能 ⇒ 无保持力矩，狗会软掉：运行前必须架起/吊起，或它本来就趴着。
    //   配 tool/pose_view.py --udp 看实时三维姿态（本身不改任何电机状态，不会动）
    // printf("[INFO] Running Example63_PassivePoseMonitor...\n");
    // Example63_PassivePoseMonitor();
    // printf("[INFO] Example63 completed.\n");

    // 运行示例64 - 反馈链路诊断（**不使能电机**，全速参数读制造 RL 级入站流量，
    //   统计 GetStatus() 的应用可见更新率）。配 tool/libusb_xferprobe.so / DMCAN_XFER_BYTES 做 A/B
    //   env: FB_POLL_US（每轮休眠 µs，0=全速）/ FB_SECS（时长，默认 12）
    // printf("[INFO] Running Example64_FeedbackRateDiag...\n");
    // Example64_FeedbackRateDiag();
    // printf("[INFO] Example64 completed.\n");

    // 运行示例61 - 站立/原地转向 专精策略手柄遥操作（右摇杆转向、A站立、B/START趴下；默认录 500Hz 数据集）
    // printf("[INFO] Running Example61_RLStandTurnTeleop...\n");
    // Example61_RLStandTurnTeleop();
    // printf("[INFO] Example61 completed.\n");

    // 运行示例48 - 轮子扭矩方向安全验证（单轮开环测向，无 RL 失控风险）
    // printf("[INFO] Running Example48_WheelDirectionVerify...\n");
    // Example48_WheelDirectionVerify();
    // printf("[INFO] Example48 completed.\n");



    // 运行示例50 - 趴下姿态手动标定（不使能电机，摆腿回车记录，标定 LIE_DOWN_*）
    // printf("[INFO] Running Example50_LieDownAngleRecord...\n");
    // Example50_LieDownAngleRecord();
    // printf("[INFO] Example50 completed.\n");

    // 运行示例51 - 起立 → RL 站立循环 → 回车缓慢趴下（完整流程）
    // printf("[INFO] Running Example51_StandRLThenLieDown...\n");
    // Example51_StandRLThenLieDown();
    // printf("[INFO] Example51 completed.\n");

    // 运行示例52 - 固定转向命令 RL（yaw=0.5，5s，sim2real 对比数据采集）
    // printf("[INFO] Running Example52_FixedCmdYaw...\n");
    // Example52_FixedCmdYaw();
    // printf("[INFO] Example52 completed.\n");

    // 运行示例53 - RL 站立下重力前馈测量（读稳态 cal_torque，标定 tau_ff）
    // printf("[INFO] Running Example53_MeasureGravityFF...\n");
    // Example53_MeasureGravityFF();
    // printf("[INFO] Example53 completed.\n");

    // 运行示例49 - 整狗站立 + 单轮 SPEED 模式速度环测试（软启动 + kvp 扫描）
    // printf("[INFO] Running Example49_StandAndWheelSpeedLoopTest...\n");
    // Example49_StandAndWheelSpeedLoopTest();
    // printf("[INFO] Example49 completed.\n");

    // 运行示例37 - RL 遥操作（手柄前进/后退 + 转向，USB2CAN 4 路）
    // printf("[INFO] Running Example37_RLTeleopControl...\n");
    // Example37_RLTeleopControl();
    // printf("[INFO] Example37 completed.\n");

    // 运行示例56 - 固定 yaw 转向真机遥测录制（sim2real 原地转向对比，落盘 log/s2r_fixedyaw_*.csv）
    // printf("[INFO] Running Example56_FixedYawRecord...\n");
    // Example56_FixedYawRecord();
    // printf("[INFO] Example56 completed.\n");

    // 运行示例57 - 单腿三关节移到 motor_calib 零位 → 读 RL(URDF) 对照（验证 CONV_A/B 零位标定）
    // printf("[INFO] Running Example57_SingleLegZeroAlign...\n");
    // Example57_SingleLegZeroAlign();
    // printf("[INFO] Example57 completed.\n");


    return 0;
}
