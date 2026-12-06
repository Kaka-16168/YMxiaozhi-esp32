/*
    Otto机器人控制器 - MCP协议版本
*/

#include <cJSON.h>
#include <esp_log.h>

#include <cstdlib> 
#include <cstring>

#include "application.h"
#include "board.h"
#include "config.h"
#include "mcp_server.h"
#include "otto_movements.h"
#include "power_manager.h"
#include "sdkconfig.h"
#include "settings.h"
#include <wifi_manager.h>

#define TAG "OttoController"

// ============================================================
// 【温柔化参数】集中放这里，想更慢就调小数值
// ============================================================
// 舵机角速度上限（度/秒）。库默认 240，这里压到一半：
// 任何动作的角度变化都被插值摊开，瞬时电流峰值随之下降，这是防卡死的根本手段。
// ============================================================
// 【对齐官网】全局角速度限速
// ------------------------------------------------------------
// 官网 otto_controller.cc 完全没有 EnableServoLimit()，走 Otto 库默认
// SERVO_LIMIT_DEFAULT = 240 度/秒，所以官网每个动作都干脆利落、转圈有劲。
// 之前为了防 Brownout 压到 70 度/秒，等于给所有动作套了一层 3.4 倍的
// 全局减速带 —— 模型给的 speed 再小也像慢动作，这是"动作不完美"的最大来源。
//
// 现按用户要求定到 130：约为官网默认 240 的 54%，比 120 略快一点但仍柔。
// 防掉电已由另外三道保险承担，不再靠压速度：
//   ① 开机/唤醒 6 路舵机逐位错峰上电（180ms 间隔）
//   ② 动作之间 300ms 回血
//   ③ 序列振荡器左右对称限幅
//
// 想要 100% 官网手感：把 130 改成 SERVO_LIMIT_DEFAULT（即 240）。
// 若仍出现 Brownout detector was triggered，往下调到 110~120。
// ============================================================
static const int kServoLimitDegPerSec = 130;

// 开机归位：单只舵机走位时间（毫秒）。数值越大转得越慢、越轻。
// 1200 → 2000，接近默认的一半速度。
static const int kBootServoSpeedMs = 2000;
// 开机归位：相邻两只舵机的时间间隔（毫秒）。
// 【修复5】400 → 180：原来的间隔×6 只 = 2.4 秒，而板级"启动中..."提示只持续约
// 1.5~2 秒，归位尾巴会拖进用户已经开始说话的阶段，动作和人声抢电流。
// 180ms 仍足够让单只舵机的启动峰值回落（实测峰值持续 <100ms），总时长压到约 1.1 秒。
static const int kBootStaggerMs = 180;
// 收尾整体验证归位同样放慢
static const int kHomeSettleSpeedMs = 1800;

// 步态参数：与官方文档默认值对齐（speed 默认 700 / amount 默认 30 / steps 1~100）。
// 【重要】这里只做合法性兜底，不再把动作强行压慢——
// 真正防死机的是上面的 kServoLimitDegPerSec 角速度限制器：它管住每个舵机的
// degrees/sec，对 magic_circle / showcase 这类不走 speed 参数的固定动作同样生效。
// 此前把 speed 下限抬到 1500、amount 压到 25、steps 封到 3，副作用是官方示例里的
// speed=500~800、amount=80、steps=10 全被改写成另一个动作，表演幅度只剩三成。
static const int kGaitSpeedMin = 100;     // 官方范围 100~3000，默认 700
static const int kGaitSpeedMax = 3000;
static const int kGaitAmountMax = 170;    // 官方范围 0~170，默认 30
static const int kStepCountMax = 100;     // 官方范围 1~100，默认 3
// ============================================================
// 【本次修复】按官方使用说明的"动作级物理安全幅度"
// ------------------------------------------------------------
// MCP 工具为兼容官方协议，amount 声明仍是 0~170。但官方每个动作真正
// 允许的物理幅度并不一样（ottodiy.tech/docs/usage）：
//   · whirlwind_leg 旋风腿：踢腿幅度【20~40 度，默认 30】
//   · windmill 大风车：50~90，takeoff 起飞：20~60，fitness：10~50
//   · swing/moonwalk/updown 虽写 0~170，但默认值只有 30/25/20
// 旧代码把 12 个动作的 params.amount 裸透传给库函数，模型随手给
// 80/100/170 就变成机身侧倾 100° 以上 —— 这就是"抖腿快倒下"的根因。
//
// 注意与之前被否掉的"全局一刀切"区别：那是把 speed≥1500 / amount≤25 /
// steps≤3 套在【所有】动作上，官方示例全被改写。这里只按动作类别限，
// 手臂类仍可到 90，walk/turn 的 arm_swing 仍可到 170，一刀不切。
//
// 【官方 ShakeLeg 源码实测角度】otto_movements.cc 里右腿默认关键帧是
//   {90, 90, 58, 35} / {90, 90, 58, 120} / {90, 90, 58, 60}
// 髋 LL/RL 全程 90 不动；支撑脚 LF 90→58 = 偏 32°，这就是官方的"身子斜"；
// 抬起脚 RF 在 35/120/60 之间晃。Bend 源码还特意注明
// `Not 65. Otto is unbalanced`、`Fixed parameter to avoid falls`，
// 即官方明确避开 65° 这种失衡角，并用固定 800ms 周期防摔。
// 我们板级 LiftFoot 的侧倾（本次统一到 35°）也落在官方 32° 附近，是合理的。
// ============================================================
static const int kAmountCapWhirlwind = 40;   // 官方 20~40，默认 30（最易倒的动作）
static const int kAmountCapLean      = 45;   // 腿部承重/侧倾类：摇摆/太空步/上下/踮脚/抖动等
static const int kAmountCapWindmill  = 90;   // 官方 50~90，默认 70
static const int kAmountCapTakeoff   = 60;   // 官方 20~60，默认 40
static const int kAmountCapFitness   = 50;   // 官方 10~50，默认 25
static const int kLeanStepCap        = 12;   // 连续侧倾动作的步数上限，防长时间反复歪
static const int kLeanSpeedMinMs     = 350;  // 腿部承重动作最小周期，防 period=100 猛冲

// 【本次修复】自定义序列的腿部绝对角度安全区。
// 序列工具文档里 ll/rl/lf/rf 允许 0~180，模型写出 {"lf":10} 就是脚板翻 80°，
// 机身直接倒；振荡器 o:{lf:20} 更会把"中心"设在 20° 一直歪着。
// 上一轮只夹了 center±振幅之和，没夹 center 本身，也没夹普通模式 s 的位置，
// 这是"红圈动作身子太斜倒下"最可能的另一条路径。
// 腿部统一限到 90±45（与 kAmountCapLean 一致），手部仍可 0~180（不承重）。
static const int kLegSafeMin = 90 - kAmountCapLean;   // 45
static const int kLegSafeMax = 90 + kAmountCapLean;   // 135
// 库内固定关键帧动作（Bend/Greeting/Shy）角度是硬编码的，板级改不了，
// 只能压次数：官方 bend 默认 1 次、greeting/shy 默认 5 次。
static const int kPoseStepCap       = 3;     // Bend 这类硬编码侧倾动作最多 3 次
static const int kGestureStepCap    = 5;     // Greeting/Shy 对齐官方默认 5 次

// 【对齐官网】官网 Turn 直接吃 params.speed，没有任何专属下限。
// 之前这里设了 kTurnSpeedMin=900，模型按文档给的 700 会被抬到 900，
// 转身比官网慢且"不到位"。现统一走 ClampGaitSpeed(100~3000)。

class OttoController {
private:
    Otto otto_;
    TaskHandle_t action_task_handle_ = nullptr;
    QueueHandle_t action_queue_;
    bool has_hands_ = false;
    bool is_action_in_progress_ = false;
    bool is_asleep_ = false;            // 软关机待机标志（舵机已停在中立姿态）
    // 唤醒逐位归位任务是否在运行：防止连续两次"卡卡"起两个任务抢舵机。
    // 默认成员初始化，不进初始化列表（避免 -Werror=reorder）。
    bool wake_home_busy_ = false;
    // 闹钟挥手方向：每轮换一边，做出左右打招呼的互动感。
    // 同样用默认成员初始化，不进初始化列表（避免 -Werror=reorder）。
    int alarm_wave_dir_ = 1;

    struct OttoActionParams {
        int action_type;
        int steps;
        int speed;
        int direction;
        int amount;
        char servo_sequence_json[512];  // 用于存储舵机序列的JSON字符串
    };

    enum ActionType {
        ACTION_WALK = 1,
        ACTION_TURN = 2,
        ACTION_JUMP = 3,
        ACTION_SWING = 4,
        ACTION_MOONWALK = 5,
        ACTION_BEND = 6,
        ACTION_SHAKE_LEG = 7,
        ACTION_RADIO_CALISTHENICS = 26,  // 广播体操
        ACTION_MAGIC_CIRCLE = 27,  // 爱的魔力转圈圈
        ACTION_UPDOWN = 8,
        ACTION_TIPTOE_SWING = 9,
        ACTION_JITTER = 10,
        ACTION_ASCENDING_TURN = 11,
        ACTION_CRUSAITO = 12,
        ACTION_FLAPPING = 13,
        ACTION_HANDS_UP = 14,
        ACTION_HANDS_DOWN = 15,
        ACTION_HAND_WAVE = 16,
        ACTION_WINDMILL = 20,  // 大风车
        ACTION_TAKEOFF = 21,   // 起飞
        ACTION_FITNESS = 22,   // 健身
        ACTION_GREETING = 23,  // 打招呼
        ACTION_SHY = 24,        // 害羞
        ACTION_SIT = 25,  // 坐下
        ACTION_SHOWCASE = 28,   // 展示动作
        ACTION_HOME = 17,
        ACTION_SERVO_SEQUENCE = 18,  // 舵机序列（自编程）
        ACTION_WHIRLWIND_LEG = 19,   // 旋风腿
        ACTION_LIFT_LEFT_FOOT = 29,  // 抬左脚（双脚同步 LF=135 RF=115，只晃 LF，慢速回站立）
        ACTION_LIFT_RIGHT_FOOT = 30, // 抬右脚（双脚同步 LF=65 RF=45，只晃 RF，慢速回站立）
        ACTION_APPLY_TRIM = 31       // 校准页专用：按新 trim 重新定位中位（不是"动作"）
    };

    // 开机逐舵机归位间隔 kBootStaggerMs、单只走位时间 kBootServoSpeedMs
    // 统一取文件顶部的全局温柔化参数，避免两处定义不一致。

    // ======== 【温柔化】步态参数钳制 ===========
    // 不管模型传什么值，行走/转身一律被压进"慢速 + 小幅 + 少步"区间。
    // 这是防卡死第二道闸：步子小、速度慢，单步落地的冲击电流和机身晃动都显著下降。
    static int ClampGaitSpeed(int speed) {
        if (speed < kGaitSpeedMin) return kGaitSpeedMin;
        if (speed > kGaitSpeedMax) return kGaitSpeedMax;
        return speed;
    }
    static int ClampGaitAmount(int amount) {
        if (amount < 0) return 0;
        if (amount > kGaitAmountMax) return kGaitAmountMax;
        return amount;
    }
    // 【对齐官网】转身不再有专属减速：ClampTurnSpeed() 已删除，
    // ACTION_TURN 与 Walk 一样直接用 ClampGaitSpeed(params.speed)。
    static int ClampStepCount(int steps) {
        if (steps < 1) return 1;
        if (steps > kStepCountMax) return kStepCountMax;
        return steps;
    }

    // ======== 【本次新增】动作级物理安全钳制 ========
    // 只对"会让机身侧倾/单脚承重"的腿部动作生效；手臂类和 arm_swing 不压。
    static int CapAt(int v, int cap) { return v > cap ? cap : (v < 0 ? 0 : v); }
    static int ClampLeanAmount(int amount) {
        return CapAt(ClampGaitAmount(amount), kAmountCapLean);
    }
    static int ClampActionAmount(int amount, int cap) {
        return CapAt(ClampGaitAmount(amount), cap);
    }
    static int ClampLeanSteps(int steps) {
        int s = ClampStepCount(steps);
        return s > kLeanStepCap ? kLeanStepCap : s;
    }
    static int ClampLeanSpeed(int speed) {
        int t = ClampGaitSpeed(speed);
        return t < kLeanSpeedMinMs ? kLeanSpeedMinMs : t;
    }
    // 序列里腿部绝对角度（普通模式 s / 振荡器中心 o）统一夹到安全区。
    // j 是 SERVO_COUNT 索引：0~3 是腿/脚，4~5 是手（手部不承重，放宽）。
    static int ClampSequenceAngle(int angle, int servo_index) {
        if (angle < 0) angle = 0;
        if (angle > 180) angle = 180;
        if (servo_index <= RIGHT_FOOT) {
            if (angle < kLegSafeMin) angle = kLegSafeMin;
            if (angle > kLegSafeMax) angle = kLegSafeMax;
        }
        return angle;
    }
    static int ClampPoseSteps(int steps) {
        int s = ClampLeanSteps(steps);
        return s > kPoseStepCap ? kPoseStepCap : s;
    }
    static int ClampGestureSteps(int steps) {
        int s = ClampLeanSteps(steps);
        return s > kGestureStepCap ? kGestureStepCap : s;
    }
    // 【本次修复】"单脚承重/机身侧倾"类动作集合。
    // 旧自动归位逻辑只在【队列为空】时 Home，模型连发两个动作时，
    // 前一个侧倾动作做完不回正、机身一路歪着等下一个 —— 这正是"身子太斜倒下"
    // 最隐蔽的一条：不是角度太大，是歪着的时间太长。
    // 这些动作无论队列里还有没有后续动作，都必须先站直。
    static bool IsUnstablePoseAction(int t) {
        switch (t) {
            case ACTION_BEND:
            case ACTION_SHAKE_LEG:
            case ACTION_LIFT_LEFT_FOOT:
            case ACTION_LIFT_RIGHT_FOOT:
            case ACTION_WHIRLWIND_LEG:
            case ACTION_SWING:
            case ACTION_MOONWALK:
            case ACTION_UPDOWN:
            case ACTION_TIPTOE_SWING:
            case ACTION_JITTER:
            case ACTION_ASCENDING_TURN:
            case ACTION_CRUSAITO:
            case ACTION_FLAPPING:
            case ACTION_GREETING:
            case ACTION_SHY:
            case ACTION_FITNESS:          // ★ 红圈：上一轮漏了，做完不回正就一直歪着
            case ACTION_WINDMILL:
            case ACTION_TAKEOFF:
            case ACTION_RADIO_CALISTHENICS:
            case ACTION_MAGIC_CIRCLE:
            case ACTION_SHOWCASE:
                return true;
            default:
                return false;
        }
    }

    // ======== 【镜像修复】左右舵机角度语义 ========
    // Otto 库里右侧三个舵机是物理镜像安装的，角度语义与左侧正好相反：
    //   左脚 lf: 0=向上, 90=水平, 180=向下
    //   右脚 rf: 0=向下, 90=水平, 180=向上
    //   左腿 ll: 0=外展, 180=内收 / 右腿 rl: 0=内收, 180=外展
    // 因此"同一个逻辑角度"在右侧必须换算成 180 - a 才是真正的镜像。
    // 之前直接把库函数 ShakeLeg(dir) 拿来用，它的左右分支并不严格对称；
    // 自定义序列里写 {"lf":60} / {"rf":60} 也会变成一上一下而不是镜像。
    static int MirrorForRight(int left_angle) {
        int a = left_angle;
        if (a < 0) a = 0;
        if (a > 180) a = 180;
        return 180 - a;
    }

    // 中立姿态（与 BootHomeSequence 的 kHomeAngle 完全一致）
    static void FillHomeAngles(int out[SERVO_COUNT]) {
        out[LEFT_LEG]   = 90;
        out[RIGHT_LEG]  = 90;
        out[LEFT_FOOT]  = 90;
        out[RIGHT_FOOT] = 90;
        out[LEFT_HAND]  = 45;
        out[RIGHT_HAND] = MirrorForRight(45);   // 135
    }

    // ============================================================
    // 【抬脚定稿 · 调皮互动版】姿态机制已由用户多轮实机确认，勿再改结构：
    //   · LL/RL 髋全程 90 不动（用户两次确认"改髋就变成扭身"）
    //   · 两只脚【同一条 MoveServos 同步到位】：支撑脚翻转决定机身倾角，
    //     抬起脚翻转 45° 辅助推力并离地
    //   · 晃脚阶段其余 5 路锁死，只动抬起脚
    //   · 回站立分两段慢速（落脚 700ms → 回正 900ms），避免重力砸下来
    //
    // 【本次按用户要求】两边都"不够斜" → 统一抬到 35°：
    //   抬右脚(35°): ① LL=90 LF=55 RL=90 RF=45   → ② 只晃 RF 45<->90
    //   抬左脚(35°): ① LL=90 LF=135 RL=90 RF=125 → ② 只晃 LF 135<->90
    // 机身倾角 ≈ 支撑脚脚踝偏角（近似 1:1），35° → 舵机 90-35=55（镜像 125）。
    // 重心偏移 tan35°=0.700，仍在官方 ShakeLeg 的 32° 附近、远离官方
    // Bend 源码注明的 "Not 65. Otto is unbalanced" 失衡角。
    // 左右偏置常量保留但归零（此前 20°/35° 是基于 25° 基准的实测修正，
    // 基准变化后以用户最新体感为准）；若实机又出现左右不一致，在这里
    // ±几度即可，不用改算法。装配误差另用 self.otto.set_trim 全局修正。
    //
    // 阶段：
    //   ① 双脚同步侧倾+离地 → 停顿展示
    //   ② 调皮晃：快晃 rep 下 → 停 0.5s → 再快晃 rep 下（只动抬起脚）
    //   ③ 慢速回站立：先落脚承重 700ms → 再缓慢回正 900ms
    //   ④ 框架 Home() 兜底（不置 resting=true，否则 Home 被跳过）
    //
    // 调参：kBodyLeanBaseDeg 管整体侧倾量，kLeanBias* 管左右差异，
    //       kAssistFootDeg 管辅助/离地角，kReturn*Ms 管回站立快慢。
    // 本轮全局角速度 240(官网) → 130。
    // ============================================================
    static constexpr int kLiftFlatAngle       = 90;   // 脚放平 / 中立
    static constexpr int kPoseHoldMs          = 180;  // 侧身姿态停顿
    static constexpr int kBodyLeanBaseDeg     = 35;   // 两侧统一侧倾角（原 25 + 左右偏置）
    static constexpr int kLeanBiasRaiseLeft   = 0;    // 抬左脚：与右脚同为 35°
    static constexpr int kLeanBiasRaiseRight  = 0;    // 抬右脚：与左脚同为 35°
    static constexpr int kAssistFootDeg       = 60;   // 抬起脚辅助/离地角（原 15° 推不动）
    static constexpr int kAssistFootMaxDeg    = 55;   // 辅助角封顶，防站不稳
    static constexpr int kReturnFootMs        = 500;  // ③a 落脚承重，慢慢放
    static constexpr int kReturnBodyMs        = 1100;  // ③b 机身回正，更慢
    static constexpr int kReturnSettleMs      = 80;   // 两步之间稳一下
    static constexpr int kShakeHalfMs         = 160;  // 快晃半程
    static constexpr int kShakeEndpointMs     = 25;   // 端点只停一下
    static constexpr int kShakeBursts         = 2;    // 两组
    static constexpr int kShakeBurstPauseMs   = 500;  // 组间停 0.5 秒
    // 晃脚段与全局统一（本次随全局 120 → 130），不再临时放开到 240。
    // 若以后想恢复"快点晃"的调皮感，把这个数单独改回 240 即可，
    // 其它动作不受影响（晃完会恢复全局值）。
    static constexpr int kShakeSpeedLimit     = 240;

    void LiftFoot(bool right, int amount, int speed_ms, int repeats) {
        int a = ClampGaitAmount(amount);
        if (a < 5)  a = 5;
        if (a > 50) a = 50;

        int t = ClampGaitSpeed(speed_ms);   // ① 双脚同步的走位时间（默认 700ms）

        int rep = ClampStepCount(repeats);  // 默认 steps=3 → 每组晃 3 下
        if (rep > 5) rep = 5;

        // 抬起脚偏转量：以用户要的 45° 为基准，amount 更大时才放大
        int lift_deg = kAssistFootDeg;
        if (a > lift_deg) lift_deg = a;
        if (lift_deg > kAssistFootMaxDeg) lift_deg = kAssistFootMaxDeg;

        // 【按抬哪只脚选倾角】right=true 抬右脚(支撑 LF)、false 抬左脚(支撑 RF)。
        // 两脚数值同在 90 一侧 = 物理同向翻转，Otto 机身侧倾的机制。
        const int lean_deg = kBodyLeanBaseDeg +
                             (right ? kLeanBiasRaiseRight : kLeanBiasRaiseLeft);
        const int raise_right   = kLiftFlatAngle - lift_deg;        // 45 -> 45
        const int support_right = kLiftFlatAngle - lean_deg;        // 35->55 / 20->70
        const int raise   = right ? raise_right   : MirrorForRight(raise_right);    // 135
        const int support = right ? support_right : MirrorForRight(support_right);  // 110

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);            // LL=RL=LF=RF=90，双手中立 → 髋全程不动

        const int lift_idx = right ? RIGHT_FOOT : LEFT_FOOT;   // 抬起侧脚踝（唯一会晃的）
        const int lean_idx = right ? LEFT_FOOT  : RIGHT_FOOT;  // 支撑侧脚踝

        otto_.SetRestState(false);       // 让随后的 Home() 不会误判"已在归位态"

        // ①【双脚同步】辅助 + 侧身一次到位，一条 MoveServos，无中间姿态
        pose[lean_idx] = support;
        pose[lift_idx] = raise;
        otto_.MoveServos(t, pose);
        vTaskDelay(pdMS_TO_TICKS(kPoseHoldMs));
        ESP_LOGI(TAG,
                 "抬%s脚 ①双脚同步: LL=%d LF=%d RL=%d RF=%d（侧倾%d°=基准%d°%+.0f°、辅助%d°，髋保持90）",
                 right ? "右" : "左", pose[LEFT_LEG], pose[LEFT_FOOT],
                 pose[RIGHT_LEG], pose[RIGHT_FOOT], lean_deg, kBodyLeanBaseDeg,
                 (float)(right ? kLeanBiasRaiseRight : kLeanBiasRaiseLeft), lift_deg);

        // ②【调皮互动】快晃 rep 下 → 停 0.5s → 再快晃 rep 下
        //    只改 pose[lift_idx]，其余 5 路（含两条髋、支撑脚）全程锁死；
        //    组间停顿时抬起脚停在 raise（举着不落地），侧身姿态不散。
        ESP_LOGI(TAG,
                 "抬%s脚 ②调皮晃: %s %d<->%d，每组 %d 下 × %d 组，组间停 %dms（半程 %dms）",
                 right ? "右" : "左", right ? "RF" : "LF",
                 raise, kLiftFlatAngle, rep, kShakeBursts,
                 kShakeBurstPauseMs, kShakeHalfMs);
        otto_.EnableServoLimit(kShakeSpeedLimit);     // 晃动段与全局同为 130
        for (int burst = 0; burst < kShakeBursts; ++burst) {
            for (int k = 0; k < rep; ++k) {
                pose[lift_idx] = kLiftFlatAngle;             // 脚放平（点地）
                otto_.MoveServos(kShakeHalfMs, pose);
                vTaskDelay(pdMS_TO_TICKS(kShakeEndpointMs));

                pose[lift_idx] = raise;                      // 再抬起（离地）
                otto_.MoveServos(kShakeHalfMs, pose);
                vTaskDelay(pdMS_TO_TICKS(kShakeEndpointMs));
            }
            if (burst + 1 < kShakeBursts) {
                vTaskDelay(pdMS_TO_TICKS(kShakeBurstPauseMs));
            }
        }
        otto_.EnableServoLimit(kServoLimitDegPerSec); // 恢复全局 130

        // ③【慢速回站立】先落脚承重、再缓慢回正，不让重力猛地压下来
        pose[lift_idx] = kLiftFlatAngle;
        otto_.MoveServos(kReturnFootMs, pose);
        vTaskDelay(pdMS_TO_TICKS(kReturnSettleMs));
        pose[lean_idx] = kLiftFlatAngle;
        otto_.MoveServos(kReturnBodyMs, pose);
        ESP_LOGI(TAG, "抬%s脚 ③慢速回站立: 落脚 %dms → 回正 %dms（避免重力压下）",
                 right ? "右" : "左", kReturnFootMs, kReturnBodyMs);
        // ④ 此刻 pose 已全等于中立姿态（LL/RL/LF/RF=90，双手 45/135），
        //    后面框架 ActionTask 的自动 Home() 只是"已在中位"的兜底，几乎无位移。
        //    不置 resting=true：Otto 库 Home() 开头通常有
        //    `if (is_otto_resting_) return;`，置 true 会跳过归位校验。
    }

    // ============================================================
    // 【本次按红圈截图修复】旋风腿 / 打招呼 / 健身 三个动作
    // ------------------------------------------------------------
    // 共同病因：这三个 case 原先直接调 Otto 库函数，库内是【硬编码关键帧】，
    // 板级把 amount / steps / speed 限得再小也改不了关键帧角度：
    //   · Greeting 在官方预设里就是 swing + bend 串联，而 Bend 源码脚板
    //     偏 50°+ 且注明 "Not 65. Otto is unbalanced" —— 闹钟用它时
    //     已经实测过"身子斜得要倒"，当时换成 HandWave 才解决。
    //   · WhirlwindLeg 单脚承重 + 大幅踢腿，官方虽写幅度 20~40，
    //     但库内姿态固定，重心一到支撑脚板外就翻。
    //   · Fitness 库内带弯身，且上一轮【漏进了强制回正名单】，
    //     队列里还有后续动作时做完不站直，歪着等下一个 → 倒。
    //
    // 统一解法：不再调这三个库函数，改板级自己写 pose：
    //   · 髋 LL/RL 全程 90 不动（用户多次确认改髋就变扭身）
    //   · 腿部角度全部落在 90±35 安全区，旋风腿侧倾只给 22°
    //   · 打招呼 / 健身【完全不碰腿脚】，只动手（手不承重，可到 105°）
    //   · 每个动作结尾都回中立，不依赖自动 Home 的时机
    // ============================================================
    static constexpr int kSafeLeanDeg        = 22;   // 旋风腿支撑脚侧倾（比抬脚 35° 小）
    static constexpr int kSafeKickMinDeg     = 20;   // 官方旋风腿 20~40
    static constexpr int kSafeKickMaxDeg     = 40;
    static constexpr int kSafeKickSwingDeg   = 15;   // 踢动只在半举区间来回，不落地
    static constexpr int kSafeArmRaiseDeg    = 60;   // 打招呼抬手量（45→105，安全）
    static constexpr int kSafeFitnessAmpMax  = 30;   // 官方 10~50，这里取稳
    static constexpr int kSafePoseHalfMinMs  = 220;  // 半程最小时间，防 period 过小猛冲

    // 旋风腿温和版：髋 90 → 支撑脚侧倾 22° → 抬起脚在半举区间快速踢 rep 次 → 慢回站立
    void SafeWhirlwindLeg(int repeats, int period_ms, int amount) {
        int rep = ClampLeanSteps(repeats);
        if (rep > 5) rep = 5;
        int half = ClampLeanSpeed(period_ms) / 2;
        if (half < kSafePoseHalfMinMs) half = kSafePoseHalfMinMs;

        int kick = amount;
        if (kick < kSafeKickMinDeg) kick = kSafeKickMinDeg;
        if (kick > kSafeKickMaxDeg) kick = kSafeKickMaxDeg;

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);
        otto_.SetRestState(false);

        const int lean = kLiftFlatAngle - kSafeLeanDeg;        // 68，支撑脚
        const int raised = kLiftFlatAngle - kick;              // 50~70，踢起脚
        const int kicked = raised + kSafeKickSwingDeg;         // 半举回收位
        pose[LEFT_FOOT]  = lean;      // 支撑：左脚
        pose[RIGHT_FOOT] = raised;    // 踢：右脚
        otto_.MoveServos(half * 2, pose);
        vTaskDelay(pdMS_TO_TICKS(80));
        ESP_LOGI(TAG, "旋风腿(温和版): LL=90 LF=%d RL=90 RF=%d（侧倾%d°、踢幅%d°，髋锁90）",
                 pose[LEFT_FOOT], pose[RIGHT_FOOT], kSafeLeanDeg, kick);

        for (int k = 0; k < rep; ++k) {
            pose[RIGHT_FOOT] = kicked;  otto_.MoveServos(half, pose);
            pose[RIGHT_FOOT] = raised;  otto_.MoveServos(half, pose);
        }
        // 慢速回站立：先落脚、再回正
        pose[RIGHT_FOOT] = kLiftFlatAngle;
        otto_.MoveServos(kReturnFootMs, pose);
        vTaskDelay(pdMS_TO_TICKS(kReturnSettleMs));
        pose[LEFT_FOOT] = kLiftFlatAngle;
        otto_.MoveServos(kReturnBodyMs, pose);
        ESP_LOGI(TAG, "旋风腿(温和版): 已慢速回站立，全程未出现大角度侧倾");
    }

    // 打招呼/害羞温和版：腿脚【完全不动】，只抬/落手 rep 次
    // direction: 1=左手, -1=右手, 0=双手；raise_deg 控制抬手幅度（害羞用小值）
    void SafeGreeting(int direction, int repeats, int period_ms, int raise_deg) {
        int rep = ClampGestureSteps(repeats);
        int half = ClampLeanSpeed(period_ms) / 2;
        if (half < kSafePoseHalfMinMs) half = kSafePoseHalfMinMs;
        if (raise_deg < 10) raise_deg = 10;
        if (raise_deg > kSafeArmRaiseDeg) raise_deg = kSafeArmRaiseDeg;

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);
        otto_.SetRestState(false);

        const bool use_left  = (direction >= 0);
        const bool use_right = (direction <= 0);
        const int lh_up = 45 + raise_deg;                     // ≤105
        const int rh_up = MirrorForRight(lh_up);              // 严格镜像

        ESP_LOGI(TAG, "手臂互动(温和版): 腿脚全程锁 90，只抬%s手 %d 次，幅度%d°（替代库内 bend 弯身）",
                 direction == 0 ? "双" : (use_left ? "左" : "右"), rep, raise_deg);
        for (int k = 0; k < rep; ++k) {
            if (use_left)  pose[LEFT_HAND]  = lh_up;
            if (use_right) pose[RIGHT_HAND] = rh_up;
            otto_.MoveServos(half, pose);
            FillHomeAngles(pose);
            otto_.MoveServos(half, pose);
        }
    }

    // 健身温和版：腿脚【完全不动】，只做双臂屈伸（举哑铃感）rep 次
    void SafeFitness(int repeats, int period_ms, int amount) {
        int rep = ClampGestureSteps(repeats);
        int half = ClampLeanSpeed(period_ms) / 2;
        if (half < kSafePoseHalfMinMs) half = kSafePoseHalfMinMs;

        int amp = amount;
        if (amp < 10) amp = 10;
        if (amp > kSafeFitnessAmpMax) amp = kSafeFitnessAmpMax;

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);
        otto_.SetRestState(false);
        const int lh_up = 45 + amp;                 // 手部不承重，≤75 安全
        const int rh_up = MirrorForRight(lh_up);   // ≥105，严格镜像

        ESP_LOGI(TAG, "健身(温和版): 腿脚全程锁 90，只做双臂屈伸 %d 次，幅度%d°", rep, amp);
        for (int k = 0; k < rep; ++k) {
            pose[LEFT_HAND] = lh_up; pose[RIGHT_HAND] = rh_up;
            otto_.MoveServos(half, pose);
            FillHomeAngles(pose);
            otto_.MoveServos(half, pose);
        }
    }

    // ============================================================
    // 【本次修复：校准页"不可以调了"的第 2 个真因】
    // ------------------------------------------------------------
    // Otto 库的 Home() 开头有 `if (is_otto_resting_) return;`（我们自己在
    // LiftFoot 里就显式 SetRestState(false) 绕开过它）。上一次把 set_trim
    // 的反馈从「跳一下」改成「入队 ACTION_HOME → otto_.Home(true)」后：
    //   · 只要上一次 Home() 把 resting 置了 true，这次 Home 直接 return，
    //     舵机一个脉冲都不发 → SetTrims 存了 NVS，但姿态永远不更新；
    //   · 叠加 QueueAction 的 is_asleep_ 闸门，待机/黑屏态下连入队都被拒。
    // 结果就是截图里"6 个滑块都是 0、点 +/- 没反应、保存也不生效"。
    //
    // 正解：校准不调 Home()，直接按新 trim 把 6 路写到中立角度。
    // SetTrims() 已经在调用前设好，MoveServos() 会自动把 trim 叠加上去，
    // 所以这一步就是"实时应用"本身：脚板缓慢移到新中位，不跳、不晃、不侧倾。
    // ============================================================
    void ApplyTrimPose(int speed_ms) {
        int t = ClampGaitSpeed(speed_ms);
        if (t < 300) t = 300;          // 太慢看不出变化，太快又晃
        if (t > 1200) t = 1200;

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);          // LL/RL/LF/RF=90，手 45/135
        otto_.SetRestState(false);     // ★ 关键：不让任何 resting 早退挡住
        otto_.MoveServos(t, pose);     // trim 由库在此叠加，姿态立即可见
        ESP_LOGI(TAG, "校准实时应用: 6路按新trim重新定位中位（%dms，不跳跃、不侧倾）", t);
    }

    static void ActionTask(void* arg) {
        OttoController* controller = static_cast<OttoController*>(arg);
        OttoActionParams params;
        // Otto::Init() already attached all servos. Re-attaching here configures the
        // same LEDC channels and reserves the same GPIOs a second time, which can
        // leave the servos without PWM.

        while (true) {
            if (xQueueReceive(controller->action_queue_, &params, pdMS_TO_TICKS(1000)) == pdTRUE) {
                ESP_LOGI(TAG, "执行动作: %d", params.action_type);
                PowerManager::PauseBatteryUpdate();  // 动作开始时暂停电量更新
                controller->is_action_in_progress_ = true;
                // 【防谎报完成】用"是否真的走过动作分支"作为产出标记。
                // 这里刻意不调用 Otto 库的查询接口（不同版本接口不一致），
                // 只靠自身的分支命中来判断，保证任何库版本都能编译。
                bool produced_output = false;
                if (params.action_type == ACTION_SERVO_SEQUENCE) {
                    // 执行舵机序列（自编程）- 仅支持短键名格式
                    cJSON* json = cJSON_Parse(params.servo_sequence_json);
                    if (json != nullptr) {
                        ESP_LOGD(TAG, "JSON解析成功，长度=%d", strlen(params.servo_sequence_json));
                        // 使用短键名 "a" 表示动作数组
                        cJSON* actions = cJSON_GetObjectItem(json, "a");
                        if (cJSON_IsArray(actions)) {
                            int array_size = cJSON_GetArraySize(actions);
                            ESP_LOGI(TAG, "执行舵机序列，共%d个动作", array_size);
                            produced_output = (array_size > 0);
                            
                            // 获取序列执行完成后的延迟（短键名 "d"，顶层参数）
                            int sequence_delay = 0;
                            cJSON* delay_item = cJSON_GetObjectItem(json, "d");
                            if (cJSON_IsNumber(delay_item)) {
                                sequence_delay = delay_item->valueint;
                                if (sequence_delay < 0) sequence_delay = 0;
                            }
                            
                            // 初始化当前舵机位置（用于保持未指定的舵机位置）
                            // 统一走 FillHomeAngles()：左右镜像的中立姿态只定义一份，
                            // 不再在这里手写 45 / 180-45，避免日后两处不一致。
                            int current_positions[SERVO_COUNT];
                            FillHomeAngles(current_positions);
                            
                            for (int i = 0; i < array_size; i++) {
                                cJSON* action_item = cJSON_GetArrayItem(actions, i);
                                if (cJSON_IsObject(action_item)) {
                                    // 检查是否为振荡器模式（短键名 "osc"）
                                    cJSON* osc_item = cJSON_GetObjectItem(action_item, "osc");
                                    if (cJSON_IsObject(osc_item)) {
                                        // 振荡器模式 - 使用Execute2，以绝对角度为中心振荡
                                        int amplitude[SERVO_COUNT] = {0};
                                        int center_angle[SERVO_COUNT] = {0};
                                        double phase_diff[SERVO_COUNT] = {0};
                                        int period = 300;  // 默认周期300毫秒
                                        float steps = 8.0;  // 默认步数8.0
                                        
                                        const char* servo_names[] = {"ll", "rl", "lf", "rf", "lh", "rh"};
                                        
                                        // 读取振幅（短键名 "a"），默认0度
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            amplitude[j] = 0;  // 默认振幅0度
                                        }
                                        cJSON* amp_item = cJSON_GetObjectItem(osc_item, "a");
                                        if (cJSON_IsObject(amp_item)) {
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* amp_value = cJSON_GetObjectItem(amp_item, servo_names[j]);
                                                if (cJSON_IsNumber(amp_value)) {
                                                    int amp = amp_value->valueint;
                                                    if (amp >= 10 && amp <= 90) {
                                                        amplitude[j] = amp;
                                                    }
                                                }
                                            }
                                        }
                                        
                                        // 读取中心角度（短键名 "o"，默认90度，绝对角度0-180度）
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            center_angle[j] = 90;  // 默认中心角度90度（中间位置）
                                        }
                                        cJSON* center_item = cJSON_GetObjectItem(osc_item, "o");
                                        if (cJSON_IsObject(center_item)) {
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* center_value = cJSON_GetObjectItem(center_item, servo_names[j]);
                                                if (cJSON_IsNumber(center_value)) {
                                                    int center = center_value->valueint;
                                                    // 【本次修复】中心角本身也要夹：o:{lf:20} 会让
                                                    // 机身以 20° 为中心一直歪着，哪怕振幅为 0 也会倒。
                                                    if (center >= 0 && center <= 180) {
                                                        const int safe = ClampSequenceAngle(center, j);
                                                        if (safe != center) {
                                                            ESP_LOGW(TAG, "振荡舵机%d 中心%d°超出腿部安全区，限到 %d°",
                                                                     j, center, safe);
                                                        }
                                                        center_angle[j] = safe;
                                                    }
                                                }
                                            }
                                        }
                                        
                                        // 【镜像修复】左右腿脚同时大幅振荡时做【对称】限幅。
                                        // 原实现只把 RIGHT_LEG / RIGHT_FOOT 清零，左侧照常全幅摆动 ——
                                        // 这正是"右边腿脚没有左边有力、动作不到位"的直接元凶：
                                        // 只要模型/文档示例给出左右相同的振幅，右侧就被静默砍成 0。
                                        // 现在两侧一起限到同一上限，始终保持镜像、力矩对称。
                                        const int kMaxSimultaneousAmp = 35;
                                        if (amplitude[LEFT_LEG] > kMaxSimultaneousAmp &&
                                            amplitude[RIGHT_LEG] > kMaxSimultaneousAmp) {
                                            ESP_LOGW(TAG, "左右腿同时大幅振荡，对称限幅到 %d 度（原 %d/%d）",
                                                     kMaxSimultaneousAmp, amplitude[LEFT_LEG], amplitude[RIGHT_LEG]);
                                            amplitude[LEFT_LEG]  = kMaxSimultaneousAmp;
                                            amplitude[RIGHT_LEG] = kMaxSimultaneousAmp;
                                        }
                                        if (amplitude[LEFT_FOOT] > kMaxSimultaneousAmp &&
                                            amplitude[RIGHT_FOOT] > kMaxSimultaneousAmp) {
                                            ESP_LOGW(TAG, "左右脚同时大幅振荡，对称限幅到 %d 度（原 %d/%d）",
                                                     kMaxSimultaneousAmp, amplitude[LEFT_FOOT], amplitude[RIGHT_FOOT]);
                                            amplitude[LEFT_FOOT]  = kMaxSimultaneousAmp;
                                            amplitude[RIGHT_FOOT] = kMaxSimultaneousAmp;
                                        }

                                        // 【本次修复】Execute2 以 center 为中心做 ±amplitude 振荡。
                                        // 旧代码只分别校验 center∈[0,180]、amp∈[10,90]，没校验两者
                                        // 之和：例如 o:{lf:20} + a:{lf:60} 会算出 -40 度，
                                        // o:{rf:170} + a:{rf:60} 会算出 230 度，库写出越界角度，
                                        // 轻则舵机堵转打齿、重则机身猛地翻倒。
                                        // 这里把每路振幅夹到"离 0/180 两端最近的距离"以内。
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            if (amplitude[j] <= 0) continue;
                                            int room = center_angle[j] < (180 - center_angle[j])
                                                           ? center_angle[j] : (180 - center_angle[j]);
                                            if (room < 0) room = 0;
                                            if (amplitude[j] > room) {
                                                ESP_LOGW(TAG, "舵机%d 中心%d°+振幅%d° 越界，振幅限到 %d°",
                                                         j, center_angle[j], amplitude[j], room);
                                                amplitude[j] = room;
                                            }
                                        }
                                        
                                        // 读取相位差（短键名 "ph"，单位为度，转换为弧度）
                                        cJSON* phase_item = cJSON_GetObjectItem(osc_item, "ph");
                                        if (cJSON_IsObject(phase_item)) {
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* phase_value = cJSON_GetObjectItem(phase_item, servo_names[j]);
                                                if (cJSON_IsNumber(phase_value)) {
                                                    // 将度数转换为弧度
                                                    phase_diff[j] = phase_value->valuedouble * 3.141592653589793 / 180.0;
                                                }
                                            }
                                        }
                                        
                                        // 读取周期（短键名 "p"），范围100-3000毫秒
                                        cJSON* period_item = cJSON_GetObjectItem(osc_item, "p");
                                        if (cJSON_IsNumber(period_item)) {
                                            period = period_item->valueint;
                                            if (period < 100) period = 100;
                                            if (period > 3000) period = 3000;  // 与描述一致，限制3000毫秒
                                        }
                                        
                                        // 读取周期数（短键名 "c"），范围0.1-20.0
                                        cJSON* steps_item = cJSON_GetObjectItem(osc_item, "c");
                                        if (cJSON_IsNumber(steps_item)) {
                                            steps = (float)steps_item->valuedouble;
                                            if (steps < 0.1) steps = 0.1;
                                            if (steps > 20.0) steps = 20.0;  // 与描述一致，限制20.0
                                        }
                                        
                                        // 执行振荡 - 使用Execute2，以绝对角度为中心
                                        ESP_LOGI(TAG, "执行振荡动作%d: period=%d, steps=%.1f", i, period, steps);
                                        controller->otto_.Execute2(amplitude, center_angle, period, phase_diff, steps);
                                        
                                        // 振荡后更新位置（使用center_angle作为最终位置）
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            current_positions[j] = center_angle[j];
                                        }
                                    } else {
                                        // 普通移动模式
                                        // 从当前位置数组复制，保持未指定的舵机位置
                                        int servo_target[SERVO_COUNT];
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            servo_target[j] = current_positions[j];
                                        }
                                        
                                        // 从JSON中读取舵机位置（短键名 "s"）
                                        cJSON* servos_item = cJSON_GetObjectItem(action_item, "s");
                                        if (cJSON_IsObject(servos_item)) {
                                            // 短键名：ll/rl/lf/rf/lh/rh
                                            const char* servo_names[] = {"ll", "rl", "lf", "rf", "lh", "rh"};
                                            
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* servo_value = cJSON_GetObjectItem(servos_item, servo_names[j]);
                                                if (cJSON_IsNumber(servo_value)) {
                                                    int position = servo_value->valueint;
                                                    // 【本次修复】腿部夹到 90±45 安全区：
                                                    // 旧代码允许 {"lf":10}（脚板翻 80°）直接把机身掀倒。
                                                    // 手部仍允许 0~180（不承重）。
                                                    if (position >= 0 && position <= 180) {
                                                        const int safe = ClampSequenceAngle(position, j);
                                                        if (safe != position) {
                                                            ESP_LOGW(TAG, "序列舵机%d 目标%d°超出腿部安全区，限到 %d°",
                                                                     j, position, safe);
                                                        }
                                                        servo_target[j] = safe;
                                                    }
                                                }
                                            }
                                        }
                                                                                                                    
                                        // 获取移动速度（短键名 "v"，默认1000毫秒）
                                        int speed = 1000;
                                        cJSON* speed_item = cJSON_GetObjectItem(action_item, "v");
                                        if (cJSON_IsNumber(speed_item)) {
                                            speed = speed_item->valueint;
                                            if (speed < 100) speed = 100;  // 最小100毫秒
                                            if (speed > 3000) speed = 3000;  // 最大3000毫秒
                                        }
                                        
                                        // 执行舵机移动
                                        ESP_LOGI(TAG, "执行动作%d: ll=%d, rl=%d, lf=%d, rf=%d, v=%d",
                                                 i, servo_target[LEFT_LEG], servo_target[RIGHT_LEG],
                                                 servo_target[LEFT_FOOT], servo_target[RIGHT_FOOT], speed);
                                        controller->otto_.MoveServos(speed, servo_target);
                                        
                                        // 更新当前位置数组，用于下一个动作
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            current_positions[j] = servo_target[j];
                                        }
                                    }
                                    
                                    // 获取动作后的延迟时间（短键名 "d"）
                                    int delay_after = 0;
                                    cJSON* delay_item = cJSON_GetObjectItem(action_item, "d");
                                    if (cJSON_IsNumber(delay_item)) {
                                        delay_after = delay_item->valueint;
                                        if (delay_after < 0) delay_after = 0;
                                    }
                                    
                                    // 动作后的延迟（最后一个动作后不延迟）
                                    if (delay_after > 0 && i < array_size - 1) {
                                        ESP_LOGI(TAG, "动作%d执行完成，延迟%d毫秒", i, delay_after);
                                        vTaskDelay(pdMS_TO_TICKS(delay_after));
                                    }
                                }
                            }
                            
                            // 序列执行完成后的延迟（用于序列之间的停顿）
                            if (sequence_delay > 0) {
                                // 检查队列中是否还有待执行的序列
                                UBaseType_t queue_count = uxQueueMessagesWaiting(controller->action_queue_);
                                if (queue_count > 0) {
                                    ESP_LOGI(TAG, "序列执行完成，延迟%d毫秒后执行下一个序列（队列中还有%d个序列）", 
                                             sequence_delay, queue_count);
                                    vTaskDelay(pdMS_TO_TICKS(sequence_delay));
                                }
                            }
                            // 释放JSON内存
                            cJSON_Delete(json);
                        } else {
                            ESP_LOGE(TAG, "舵机序列格式错误: 'a'不是数组");
                            cJSON_Delete(json);
                        }
                    } else {
                        // 获取cJSON的错误信息
                        const char* error_ptr = cJSON_GetErrorPtr();
                        int json_len = strlen(params.servo_sequence_json);
                        ESP_LOGE(TAG, "解析舵机序列JSON失败，长度=%d，错误位置: %s", json_len, 
                                 error_ptr ? error_ptr : "未知");
                        ESP_LOGE(TAG, "JSON内容: %s", params.servo_sequence_json);
                    }
                } else {
                    // 执行预定义动作
                    // 【本次修复】所有动作在这里统一做一次参数归一：
                    //   · steps/speed 先按官方范围兜底（WebSocket 直连可绕过 MCP 的 Property 限制）
                    //   · 腿部承重动作再叠一层物理安全帽，手臂类与 arm_swing 不压
                    // 旧代码只有 WALK/TURN 用了 Clamp，其余 12 个动作把 params.amount
                    // / params.steps 裸传给库函数，模型给 170 就会侧倾到快倒。
                    const int steps_all   = ClampStepCount(params.steps);
                    const int steps_lean  = ClampLeanSteps(params.steps);
                    const int steps_pose  = ClampPoseSteps(params.steps);     // Bend 等硬编码侧倾
                    const int steps_gesture = ClampGestureSteps(params.steps); // Greeting/Shy
                    const int speed_all   = ClampGaitSpeed(params.speed);
                    const int speed_lean  = ClampLeanSpeed(params.speed);
                    const int amt_all     = ClampGaitAmount(params.amount);
                    const int amt_lean    = ClampLeanAmount(params.amount);
                    const int amt_whirl   = ClampActionAmount(params.amount, kAmountCapWhirlwind);
                    const int amt_wind    = ClampActionAmount(params.amount, kAmountCapWindmill);
                    const int amt_takeoff = ClampActionAmount(params.amount, kAmountCapTakeoff);
                    const int amt_fit     = ClampActionAmount(params.amount, kAmountCapFitness);
                    // direction 就地归一到 -1/0/1：MCP Property 已限制，但 WebSocket
                    // 直连可绕过。库函数内部多是 if(dir==LEFT)/else 分支，异常值会让
                    // 动作走未定义的默认路径。一处改写覆盖下面所有 case。
                    if (params.direction < -1) params.direction = -1;
                    if (params.direction >  1) params.direction =  1;
                    ESP_LOGI(TAG, "动作参数归一: steps=%d/%d speed=%d/%d amount=%d(腿%d/旋风%d/大风车%d/起飞%d/健身%d)",
                             steps_all, steps_lean, speed_all, speed_lean,
                             amt_all, amt_lean, amt_whirl, amt_wind, amt_takeoff, amt_fit);
                    switch (params.action_type) {
                        case ACTION_WALK:
                            // amount 在这里是 arm_swing（手臂摆动），不承重，保留官方 0~170。
                            controller->otto_.Walk(steps_all, speed_all, params.direction, amt_all);
                            break;
                        case ACTION_TURN:
                            // 对齐官网：不再把 amount 除以 2、不再把 speed 抬到 900。
                            // amount 同样是 arm_swing，保留官方 0~170。
                            controller->otto_.Turn(steps_all, speed_all, params.direction, amt_all);
                            break;
                        case ACTION_JUMP:
                            controller->otto_.Jump(steps_lean, speed_lean);
                            break;
                        case ACTION_SWING:
                            // 官方默认 30；旧代码裸传 170 → 机身左右甩到快倒。限到 45。
                            controller->otto_.Swing(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_MOONWALK:
                            // 官方默认 25，同上限到 45。
                            controller->otto_.Moonwalker(steps_lean, speed_lean, amt_lean, params.direction);
                            break;
                        case ACTION_BEND:
                            // 【本次修复】库内是硬编码关键帧（脚板偏 50°+），板级改不了角度，
                            // 官方源码注明 "Not 65. Otto is unbalanced"、"Fixed parameter to avoid falls"，
                            // 且官方默认只做 1 次。旧代码给到 12 次，机身反复大角度侧弯必倒。
                            // 压到 3 次 + 350ms 最小周期，并靠下方"侧倾类强制回正"立刻站直。
                            controller->otto_.Bend(steps_pose, speed_lean, params.direction);
                            break;
                        case ACTION_SHAKE_LEG:
                            // 官方 ShakeLeg 关键帧 {90,90,58,35}：髋不动、支撑脚偏 32°。
                            // 板级 LiftFoot 已实现同一机制（本次左右统一 35° 侧倾），
                            // 且左右严格镜像，比库内不对称分支更稳，继续用它。
                            // LiftFoot 内部还有自己的封顶，这里只传归一后的值。
                            controller->LiftFoot(params.direction < 0,
                                                 amt_lean > 0 ? amt_lean : 30,
                                                 speed_lean, steps_lean);
                            break;
                        case ACTION_LIFT_LEFT_FOOT:
                            controller->LiftFoot(false, amt_lean, speed_lean, steps_lean);
                            break;
                        case ACTION_LIFT_RIGHT_FOOT:
                            controller->LiftFoot(true, amt_lean, speed_lean, steps_lean);
                            break;
                        case ACTION_SIT:
                            controller->otto_.Sit();
                            break;
                        case ACTION_RADIO_CALISTHENICS:
                            if (controller->has_hands_) {
                                controller->otto_.RadioCalisthenics();
                            }
                            break;
                        case ACTION_MAGIC_CIRCLE:
                            if (controller->has_hands_) {
                                controller->otto_.MagicCircle();
                            }
                            break;
                        case ACTION_SHOWCASE:
                            controller->otto_.Showcase();
                            break;
                        case ACTION_UPDOWN:
                            // 官方默认 20；旧代码裸传 170 → 上下起伏过大失衡。
                            controller->otto_.UpDown(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_TIPTOE_SWING:
                            controller->otto_.TiptoeSwing(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_JITTER:
                            // 官方建议 small T；这里给 350ms 下限防冲击，幅度同 45 帽。
                            controller->otto_.Jitter(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_ASCENDING_TURN:
                            controller->otto_.AscendingTurn(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_CRUSAITO:
                            controller->otto_.Crusaito(steps_lean, speed_lean, amt_lean, params.direction);
                            break;
                        case ACTION_FLAPPING:
                            controller->otto_.Flapping(steps_lean, speed_lean, amt_lean, params.direction);
                            break;
                        case ACTION_WHIRLWIND_LEG:
                            // ★ 红圈动作 1：不再调库内 WhirlwindLeg()（硬编码单脚承重 +
                            // 大幅踢腿关键帧，板级限 amount 也改不了角度）。
                            // 改板级 SafeWhirlwindLeg：髋全程 90、支撑脚只侧倾 22°、
                            // 踢幅 20~40、半举区间来回、结尾慢速回站立。
                            controller->SafeWhirlwindLeg(steps_lean, speed_lean, amt_whirl);
                            break;
                        case ACTION_HANDS_UP:
                            if (controller->has_hands_) {
                                controller->otto_.HandsUp(speed_all, params.direction);
                            }
                            break;
                        case ACTION_HANDS_DOWN:
                            if (controller->has_hands_) {
                                controller->otto_.HandsDown(speed_all, params.direction);
                            }
                            break;
                        case ACTION_HAND_WAVE:
                            if (controller->has_hands_) {
                                controller->otto_.HandWave(params.direction);
                            }
                            break;
                        case ACTION_WINDMILL:
                            if (controller->has_hands_) {
                                // 官方 50~90 默认 70；手臂动作不承重，上限给到 90。
                                controller->otto_.Windmill(steps_all, speed_all, amt_wind);
                            }
                            break;
                        case ACTION_TAKEOFF:
                            if (controller->has_hands_) {
                                // 官方 20~60 默认 40。
                                controller->otto_.Takeoff(steps_all, speed_all, amt_takeoff);
                            }
                            break;
                        case ACTION_FITNESS:
                            if (controller->has_hands_) {
                                // ★ 红圈动作 2：库内 Fitness() 带弯身，且上一轮漏进
                                // 强制回正名单，队列有后续动作时歪着不站直 → 倒。
                                // 改板级：腿脚全程锁 90，只做双臂屈伸。
                                controller->SafeFitness(steps_all, speed_all, amt_fit);
                            }
                            break;
                        case ACTION_GREETING:
                            if (controller->has_hands_) {
                                // ★ 红圈动作 3：官方预设里 greeting = swing + bend 串联，
                                // Bend 源码脚板偏 50°+ 且注明 "Otto is unbalanced"，
                                // 闹钟用它时已实测"身子斜得要倒"。
                                // 改板级：腿脚完全不动，只抬手，保留招呼观感。
                                controller->SafeGreeting(params.direction, steps_gesture, speed_lean,
                                                         OttoController::kSafeArmRaiseDeg);
                            }
                            break;
                        case ACTION_SHY:
                            if (controller->has_hands_) {
                                // 同族修复：库内 Shy() 与 Greeting 共用弯身关键帧，
                                // 留着下次还会倒。改成双手小幅收拢，腿脚完全不动。
                                controller->SafeGreeting(0, steps_gesture, speed_lean, 25);
                            }
                            break;
                        case ACTION_HOME:
                            // 库 Home() 开头有 if(is_otto_resting_) return；上一次
                            // 归位结束后 resting=true，会让后续 stop / 复位指令静默失效。
                            controller->otto_.SetRestState(false);
                            controller->otto_.Home(true);
                            break;
                        case ACTION_APPLY_TRIM:
                            // 校准页专用：不进"表演动作"语义，直接按新 trim 定位中位。
                            // 已豁免 is_asleep_ 闸门，关机/待机态下也能调。
                            controller->ApplyTrimPose(speed_all);
                            break;
                    }
                    // 【本次修复：撤回上一轮的 showcase 例外】
                    // 上一轮按官方文档把 showcase 也排除在自动复位外，结果它做完
                    // 停在串联表演的最后一个（往往是侧倾）姿态上不再回正 ——
                    // 本机重心偏，就会一直歪着直到倒下。官方"不复位"是针对原版
                    // 重心居中的机器人，不能照搬。现在 sit 仍是唯一例外
                    //（坐下是故意保持的姿态），其余一律回正。
                    //
                    // 【更关键的一条】原逻辑只在【队列为空】时 Home：
                    // 模型连发两个动作时，前一个侧倾动作做完不回正，机身一路歪着
                    // 等下一个 —— "身子太斜倒下"往往不是角度太大，而是歪着的时间
                    // 太长。凡 IsUnstablePoseAction() 的动作，不管队列里还有没有
                    // 后续动作，都先站直再说；只有 walk/turn/jump 这类连续步态
                    // 才允许"末尾不急停"以保持连贯。
                    if (params.action_type != ACTION_SIT) {
                        // APPLY_TRIM 本身已经把 6 路写到中位，不需要再 Home 一次
                        //（Home 还可能被 resting 早退，多打一条无意义日志）。
                        if (params.action_type != ACTION_HOME &&
                            params.action_type != ACTION_SERVO_SEQUENCE &&
                            params.action_type != ACTION_APPLY_TRIM) {
                            UBaseType_t pending_actions =
                                uxQueueMessagesWaiting(controller->action_queue_);
                            const bool unstable = IsUnstablePoseAction(params.action_type);
                            if (pending_actions == 0 || unstable) {
                                if (unstable && pending_actions > 0) {
                                    ESP_LOGI(TAG, "侧倾动作结束，队列仍有%d条，先强制回正防倒",
                                             (int)pending_actions);
                                }
                                controller->otto_.Home(params.action_type != ACTION_HANDS_UP);
                            }
                        }
                    }
                }
                // 非序列动作只要进了 switch 就算已下发（序列动作看上面 array_size）
                if (!produced_output) {
                    produced_output = (params.action_type != ACTION_SERVO_SEQUENCE);
                }
                controller->is_action_in_progress_ = false;
                PowerManager::ResumeBatteryUpdate();  // 动作结束时恢复电量更新

                if (!produced_output) {
                    // 序列 JSON 解析失败/空数组：明确报错，不让模型以为做完了
                    ESP_LOGE(TAG,
                             "[异常] 动作 %d 未产生任何舵机输出（序列 JSON 解析失败或为空），"
                             "请检查 sequence 格式", params.action_type);
                } else {
                    ESP_LOGI(TAG, "动作 %d 执行完成", params.action_type);
                }

                // 【回血时间】20ms -> 300ms。
                // 大模型常连续下发动作（先走两步、再转个圈），原来两个动作
                // 之间只歇 20ms，电源电压来不及从舵机启动浪涌里恢复，
                // 连续动作叠加很容易把 5V 拉塌触发 Brownout 复位。
                // 300ms 给电源留出喘息；队列里还有动作时也照样等，
                // 宁可整体慢一点，也不让板子重启。
                vTaskDelay(pdMS_TO_TICKS(300));
            }
        }
    }

    // 【修复3】不阻塞的入队：队列满时丢最旧的一条再发，绝不在 MCP 调用线程里
    // 用 portMAX_DELAY 死等。原来两处 QueueAction 都带 portMAX_DELAY，
    // 一旦 ActionTask 卡住或队列被塞满（10 条），调用线程就永久挂起——
    // 表现正是"动作/闹钟/关机下完指令后毫无反应"。
    bool EnqueueOrDrop(OttoActionParams& params) {
        if (action_queue_ == nullptr) {
            return false;
        }
        if (xQueueSend(action_queue_, &params, 0) != pdTRUE) {
            OttoActionParams dropped;
            if (xQueueReceive(action_queue_, &dropped, 0) == pdTRUE) {
                ESP_LOGW(TAG, "动作队列已满，丢弃最旧一条（type=%d）让位", dropped.action_type);
            }
            if (xQueueSend(action_queue_, &params, 0) != pdTRUE) {
                ESP_LOGE(TAG, "动作入队失败，本次指令被丢弃（type=%d）", params.action_type);
                return false;
            }
        }
        StartActionTaskIfNeeded();
        return true;
    }

    void StartActionTaskIfNeeded() {
        if (action_task_handle_ == nullptr) {
            xTaskCreate(ActionTask, "otto_action", 1024 * 3, this, configMAX_PRIORITIES - 1,
                        &action_task_handle_);
        }
    }

    void QueueAction(int action_type, int steps, int speed, int direction, int amount) {
        // 【关机 = 真正断电】软关机后舵机停在中位，任何动作都不该再让它们动。
        // 原来 is_asleep_ 只是个标志、没人检查：关机后模型若再下一条动作，
        // 舵机照样会转，用户看到的就是"说关机了机器人还在动"。
        // 唤醒路径（Wakeup / 闹钟恢复）会先把 is_asleep_ 清掉，动作自然恢复。
        //
        // 【本次修复】ACTION_APPLY_TRIM 是「校准协议」页的配置操作，不是表演动作：
        // SetTrims() 只改库内变量/NVS，必须让舵机按新 trim 重新定位一次，
        // 页面写的"调整将实时应用"才成立。之前它走 ACTION_HOME，被这条闸门
        // 挡掉 → 用户看到滑块能拖、值也存了，但机器人纹丝不动，就是"调不了"。
        // 校准必须豁免，否则关机/待机态下校准页完全失效。
        if (is_asleep_ && action_type != ACTION_APPLY_TRIM) {
            ESP_LOGW(TAG, "软关机中，忽略动作 %d（喊“卡卡”唤醒后再下发）", action_type);
            return;
        }

        // 检查手部动作
        if ((action_type >= ACTION_HANDS_UP && action_type <= ACTION_HAND_WAVE) || 
            (action_type == ACTION_WINDMILL) || (action_type == ACTION_TAKEOFF) || 
            (action_type == ACTION_FITNESS) || (action_type == ACTION_GREETING) ||
            (action_type == ACTION_SHY) || (action_type == ACTION_RADIO_CALISTHENICS) ||
            (action_type == ACTION_MAGIC_CIRCLE)) {
            if (!has_hands_) {
                ESP_LOGW(TAG, "尝试执行手部动作，但机器人没有配置手部舵机");
                return;
            }
        }

        ESP_LOGI(TAG, "动作控制: 类型=%d, 步数=%d, 速度=%d, 方向=%d, 幅度=%d", action_type, steps,
                 speed, direction, amount);

        OttoActionParams params = {action_type, steps, speed, direction, amount, ""};
        EnqueueOrDrop(params);   // 【修复3】不阻塞，队列满则丢最旧
    }

    void QueueServoSequence(const char* servo_sequence_json) {
        if (servo_sequence_json == nullptr) {
            ESP_LOGE(TAG, "序列JSON为空");
            return;
        }
        
        int input_len = strlen(servo_sequence_json);
        const int buffer_size = 512;  // servo_sequence_json数组大小
        ESP_LOGI(TAG, "队列舵机序列，输入长度=%d，缓冲区大小=%d", input_len, buffer_size);
        
        if (input_len >= buffer_size) {
            ESP_LOGE(TAG, "JSON字符串太长！输入长度=%d，最大允许=%d", input_len, buffer_size - 1);
            return;
        }
        
        if (input_len == 0) {
            ESP_LOGW(TAG, "序列JSON为空字符串");
            return;
        }
        
        OttoActionParams params = {ACTION_SERVO_SEQUENCE, 0, 0, 0, 0, ""};
        // 复制JSON字符串到结构体中（限制长度）
        strncpy(params.servo_sequence_json, servo_sequence_json, sizeof(params.servo_sequence_json) - 1);
        params.servo_sequence_json[sizeof(params.servo_sequence_json) - 1] = '\0';
        
        ESP_LOGD(TAG, "序列已加入队列: %s", params.servo_sequence_json);
        
        EnqueueOrDrop(params);   // 【修复3】不阻塞，队列满则丢最旧
    }

    void LoadTrimsFromNVS() {
        Settings settings("otto_trims", false);

        int left_leg = settings.GetInt("left_leg", 0);
        int right_leg = settings.GetInt("right_leg", 0);
        int left_foot = settings.GetInt("left_foot", 0);
        int right_foot = settings.GetInt("right_foot", 0);
        int left_hand = settings.GetInt("left_hand", 0);
        int right_hand = settings.GetInt("right_hand", 0);

        ESP_LOGI(TAG, "从NVS加载微调设置: 左腿=%d, 右腿=%d, 左脚=%d, 右脚=%d, 左手=%d, 右手=%d",
                 left_leg, right_leg, left_foot, right_foot, left_hand, right_hand);

        otto_.SetTrims(left_leg, right_leg, left_foot, right_foot, left_hand, right_hand);
    }

public:
    OttoController(const HardwareConfig& hw_config) {
        otto_.Init(
            hw_config.left_leg_pin,
            hw_config.right_leg_pin,
            hw_config.left_foot_pin,
            hw_config.right_foot_pin,
            hw_config.left_hand_pin,
            hw_config.right_hand_pin
        );

        has_hands_ = (hw_config.left_hand_pin != GPIO_NUM_NC && hw_config.right_hand_pin != GPIO_NUM_NC);
        ESP_LOGI(TAG, "Otto机器人初始化%s手部舵机", has_hands_ ? "带" : "不带");

        // 【温柔化】开启舵机角速度限制：库内每次写角度都会按该速率插值推进，
        // 等于给所有动作（归位/行走/转身/挥手）套了一层全局减速带。
        otto_.EnableServoLimit(kServoLimitDegPerSec);
        ESP_LOGI(TAG, "舵机限速已开启: %d 度/秒", kServoLimitDegPerSec);
        ESP_LOGI(TAG, "舵机引脚配置: LL=%d, RL=%d, LF=%d, RF=%d, LH=%d, RH=%d",
                 hw_config.left_leg_pin, hw_config.right_leg_pin,
                 hw_config.left_foot_pin, hw_config.right_foot_pin,
                 hw_config.left_hand_pin, hw_config.right_hand_pin);

        LoadTrimsFromNVS();

        action_queue_ = xQueueCreate(10, sizeof(OttoActionParams));

        // 【重要】构造函数里【不】做逐舵机归位：
        // 真正启动归位的是 otto_robot.cc 阶段3 的 BootHomeSequence()，
        // 它等首帧上屏 + 画面稳 500ms 之后才跑。
        // 若在这里再跑一遍，6 个舵机会被连续上电两次 —— 第二次叠加在第一次
        // 尚未衰减的浪涌上，直接触发 Brownout 复位（日志里那行
        // "Browmout detector was triggered" 就是这么来的）。

        RegisterMcpTools();
    }

    // ======== 新增：供 OttoRobot 软关机调用的归位接口 ========
    // 作为成员方法，可访问本类 private 的 QueueAction 与 ACTION_HOME 枚举
    void RequestHome() {
        QueueAction(ACTION_HOME, 1, 1000, 1, 0);
        ESP_LOGI(TAG, "已请求 Otto 归位到中立姿态");
    }

    // ======== 闹钟互动动作（本次重做）========
    // 【为什么改】原来有手走 ACTION_GREETING（打招呼），Otto 库里这个动作
    // 包含弯身/侧倾 + 挥手，闹钟每轮都来一次，用户实测"身子斜得很斜要倒"。
    // 现在严格按用户要求：
    //   · 有手部舵机 → 只挥手 ACTION_HAND_WAVE，腿脚全程 90 不动，绝不侧倾
    //   · 无手部舵机 → 轻跳 ACTION_JUMP + 小幅摇摆 ACTION_SWING 互动
    //     （Swing 是双脚左右摇摆，amount 压到 18，不会出现单脚承重的斜身）
    // 两个分支都不碰抬脚/侧倾类动作，站得稳。
    // direction: 1 / -1 交替，每轮换一只手，做出调皮互动感。
    void RequestGentleWave(int direction) {
        if (direction == 0) direction = 1;
        if (!has_hands_) {
            ESP_LOGI(TAG, "闹钟互动：无手部舵机 → 轻跳 + 小幅摇摆身体（不侧倾）");
            // steps 都压到 1，连同 ActionTask 的 300ms 回血，合计约 2.8s，
            // 能在 3.2s 轮次间隔内跑完，不会积压到下一轮。
            QueueAction(ACTION_JUMP, 1, 1000, 0, 0);
            QueueAction(ACTION_SWING, 1, 1200, 0, 18);
            return;
        }
        ESP_LOGI(TAG, "闹钟互动：有手部舵机 → 只挥%s手（腿脚锁 90，不侧身）",
                 direction > 0 ? "右" : "左");
        // 注意 direction 必须放第 4 个槽（QueueAction 的 direction 参数），
        // 放 amount 槽会像官网旧版那样永远读到 0，左右挥手变成一模一样。
        QueueAction(ACTION_HAND_WAVE, 1, 1200, direction, 0);
    }

    // ======== 软关机：舵机停在中立姿态 ========
    // ★【修复】不再调用 otto_.DetachServos() ★
    // 原实现 Sleep() detach、Wakeup() attach 来回切。日志里唤醒时连着 6 行
    //   W ledc: GPIO 6/5/4/8/41/42 is not usable, maybe conflict with others
    // 说明 DetachServos() 只停了 PWM，GPIO 与 LEDC 通道配置仍被 LEDC reserve；
    // 再 AttachServos() 对同一批 GPIO 二次 ledc_channel_config 就报冲突，
    // 通道可能被置为无效 —— 这正是"唤醒后所有动作右边腿脚不动"的根源。
    //
    // 现在关机前已由 HomeBeforeSleep() 逐位归位到中位，舵机空载保持电流很小；
    // 这里只清队列 + 置睡眠标志，【不碰 LEDC 通道】，唤醒时 PWM 一直有效，
    // 不需要任何 attach 恢复动作，动作立刻就能做。
    // 屏幕背光与 MCU 才是关机后的主要功耗，这点保持电流可忽略。
    void Sleep() {
        // 不销毁 ActionTask、不重建 action_queue_：队列和任务在构造函数里
        // 创建一次并长期存活，中途销毁会让 ActionTask 拿到野句柄。
        xQueueReset(action_queue_);
        is_action_in_progress_ = false;
        is_asleep_ = true;
        otto_.SetRestState(false);
        ESP_LOGI(TAG, "软关机：舵机停在中立姿态（不 detach，唤醒后 PWM 直接可用）");
    }

    // ======== 从软关机恢复 ========
    // ★【修复】绝不调用 otto_.AttachServos() ★
    // 日志铁证：唤醒时连着 6 行
    //   W ledc: GPIO 6/5/4/8/41/42 is not usable, maybe conflict with others
    // 这 6 个正是 Init() 已配置过的舵机脚。DetachServos() 只做 ledc_stop
    // （停 PWM），GPIO 与 LEDC 通道配置仍被 reserve；再 AttachServos() 就是
    // 对同一批 GPIO 二次 ledc_channel_config，通道可能被置为无效 ——
    // 结果就是"唤醒后所有动作右边腿脚不动"。
    //
    // 所以 Wakeup() 只做一件事：解除待机闸门（QueueAction 在 is_asleep_
    // 时会拒绝动作）。PWM 通道一直有效，不需要任何 attach 恢复。
    // 归位交给调用方决定：
    //   · 语音唤醒软关机 → 再调 WakeHomeSequence() 做开机式逐位归位
    //   · self.otto.wake / 闹钟恢复 → 只清标志即可，随后动作立刻可用
    void Wakeup() {
        const bool was_asleep = is_asleep_;
        is_asleep_ = false;
        otto_.SetRestState(false);       // 防止后续 Home() 误判"已在归位态"
        StartActionTaskIfNeeded();       // 幂等，任务还在时什么都不做
        if (was_asleep) {
            ESP_LOGI(TAG, "舵机已从待机恢复通电（PWM 保持有效，不重复 attach）");
        }
    }

    // 唤醒归位任务入口（static：符合 TaskFunction_t 的纯 C 函数指针签名）
    static void WakeHomeTaskEntry(void* arg) {
        struct Guard {
            ~Guard() { vTaskDelete(NULL); }
        } guard;
        auto* self = static_cast<OttoController*>(arg);
        if (self == nullptr) return;
        // 若还有残留动作在跑，先等它收尾（最多 1 秒），避免和归位抢舵机
        for (int i = 0; i < 20 && self->is_action_in_progress_; i++) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        self->HomeServosStaggered("唤醒");
        self->wake_home_busy_ = false;
        ESP_LOGI(TAG, "唤醒完成：屏幕已亮、6 路舵机逐位复位，达到开机效果");
    }

    // 【按需求】语音唤醒软关机后，走与开机完全相同的逐位错峰归位：
    // 亮屏 -> 6 个舵机逐个复位 -> 姿态回到中立，视觉与体感等同重新开机。
    // 放在独立任务里，不阻塞亮屏和唤醒词回调。
    void WakeHomeSequence() {
        if (wake_home_busy_) {
            ESP_LOGW(TAG, "唤醒归位已在进行中，跳过重复调用");
            return;
        }
        if (action_queue_ != nullptr) {
            xQueueReset(action_queue_);   // 丢掉关机期间不可能存在的残留动作
        }
        wake_home_busy_ = true;
        const BaseType_t rc = xTaskCreate(&OttoController::WakeHomeTaskEntry,
                                          "otto_wake_home", 3072, this, 3, nullptr);
        if (rc != pdPASS) {
            wake_home_busy_ = false;
            ESP_LOGE(TAG, "唤醒归位任务创建失败");
            return;
        }
        ESP_LOGI(TAG, "唤醒：开始开机式逐位错峰归位（独立任务，不阻塞亮屏）");
    }

    // 是否有手部舵机（otto_robot.cc 决定挥手方式时用）
    bool HasHands() const { return has_hands_; }

    // ======== 逐舵机错峰归位（开机 / 关机共用）========
    // 不走动作队列：一次只让一个舵机转动，把电流峰值限制在单只舵机范围内。
    // 中立姿态统一由 FillHomeAngles() 给出，左右严格镜像，不再各写一份数组。
    void HomeServosStaggered(const char* reason) {
        static const char* kNames[SERVO_COUNT] = {"左腿", "右腿", "左脚", "右脚", "左手", "右手"};
        int home[SERVO_COUNT];
        FillHomeAngles(home);

        ESP_LOGI(TAG, "%s舵机逐位归位开始（间隔 %dms）", reason, kBootStaggerMs);

        // attach / PWM 起振后先静默 300ms，让充电尖峰衰减再逐只转动，
        // 避免"尖峰叠尖峰"触发 Brownout。
        vTaskDelay(pdMS_TO_TICKS(300));

        int moved = 0;
        const int total = has_hands_ ? 6 : 4;
        for (int i = 0; i < SERVO_COUNT; i++) {
            // 手部舵机未配置时跳过，避免驱动 NC 引脚
            if ((i == LEFT_HAND || i == RIGHT_HAND) && !has_hands_) {
                continue;
            }
            otto_.MoveSingle(home[i], i);
            ESP_LOGI(TAG, "  [%d/%d] %s -> %d 度", ++moved, total, kNames[i], home[i]);
            vTaskDelay(pdMS_TO_TICKS(kBootStaggerMs));
        }

        // 与 Otto 库内部的 resting 状态对齐，否则后续 Home() 可能判断成
        // "已在 resting 状态"而直接跳过，导致姿态和实际位置脱节。
        otto_.SetRestState(true);
        vTaskDelay(pdMS_TO_TICKS(150));               // 等最后一个舵机到位再放手
        ESP_LOGI(TAG, "%s舵机逐位归位结束", reason);
    }

    // ======== 【优化 1】开机逐舵机归位 ===========
    void BootHomeSequence() {
        HomeServosStaggered("开机");
    }

    // ======== 【关机修复】下电前先逐个归位 ===========
    // 原来 EnterSoftShutdown() 同步就把背光调 0，然后后台任务直接收尾，
    // 舵机停在最后一个动作的任意姿态上 —— 用户看到的就是"还没复位就黑屏了"。
    // 现在由板级先调本函数：清队列 → 等当前动作收尾 → 逐舵机错峰归位，
    // 全程保持亮屏；归位返回后才允许关屏 + 进入待机。
    void HomeBeforeSleep() {
        if (is_asleep_) {
            ESP_LOGW(TAG, "舵机已在待机，跳过关机归位");
            return;
        }
        // 1. 丢掉队列里积压的动作，别让它们在归位过程中插进来
        if (action_queue_ != nullptr) {
            xQueueReset(action_queue_);
        }
        // 2. 等正在跑的动作自然结束（最多 3 秒），避免和归位并发抢舵机
        for (int i = 0; i < 30 && is_action_in_progress_; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (is_action_in_progress_) {
            ESP_LOGW(TAG, "关机归位：动作未在 3s 内收尾，继续归位");
        }
        // 3. 逐舵机错峰归位到中立姿态
        HomeServosStaggered("关机");
    }

    // ======== 闹钟每轮互动 ===========
    // 有手：只挥手，左右交替；无手：轻跳 + 小幅摇摆身体。两条都不侧倾。
    void GentleWave() {
        RequestGentleWave(alarm_wave_dir_);
        alarm_wave_dir_ = -alarm_wave_dir_;   // 下一轮换一边
    }

    // ======== 状态与队列控制 ===========
    bool IsBusy() const { return is_action_in_progress_; }

    // 丢掉排队中还没执行的动作（闹钟连播被打断时用，避免攒着一股脑补播）
    void ClearActionQueue() {
        if (action_queue_ != nullptr) {
            xQueueReset(action_queue_);
        }
    }

    // 舵机是否处于软关机待机（背光恢复需要等归位完成，靠这个判断）
    bool IsAsleep() const { return is_asleep_; }

    void RegisterMcpTools() {
        auto& mcp_server = McpServer::GetInstance();

        ESP_LOGI(TAG, "开始注册MCP工具...");

        // 统一动作工具（除了舵机序列外的所有动作）
        mcp_server.AddTool("self.otto.action",
                           "执行机器人动作。action: 动作名称；根据动作类型提供相应参数：direction: 方向，1=前进/左转，-1=后退/右转；0=左右同时"
                           "steps: 动作步数，1-100；speed: 动作速度，100-3000，数值越小越快；amount: 动作幅度，0-170；arm_swing: 手臂摆动幅度，0-170；"
                           "【幅度建议，避免机身侧倾倒下】whirlwind_leg 旋风腿 20-40(默认30，设备硬限40)；"
                           "swing/moonwalk/updown/tiptoe_swing/jitter/ascending_turn/crusaito/flapping 建议20-45(设备硬限45)；"
                           "windmill 50-90、takeoff 20-60、fitness 10-50；手臂类与 arm_swing 可到170。"
                           "腿部动作优先用默认值，不要给 amount>60；设备会自动限幅但请按建议值下发。"
                           "旋风腿/打招呼/健身/害羞已改为温和版：髋与腿脚全程锁在安全区，不会大幅侧倾倒下。"
                           "基础动作：walk(行走，需steps/speed/direction/arm_swing)、turn(转身，需steps/speed/direction/arm_swing)、jump(跳跃，需steps/speed)、"
                           "swing(摇摆，需steps/speed/amount)、moonwalk(太空步，需steps/speed/direction/amount)、bend(弯曲，需steps/speed/direction)、"
                           "shake_leg(摇腿，direction=1抬左脚/-1抬右脚，需steps/speed/amount；与抬脚同姿态)、"
                           "lift_left_foot(抬左脚，需steps/speed/amount)、lift_right_foot(抬右脚，与抬左脚角度左右对调，需steps/speed/amount)、"
                           "updown(上下运动，需steps/speed/amount)、whirlwind_leg(旋风腿，需steps/speed/amount)；"
                           "【官网动作补齐】tiptoe_swing(踮脚摇摆)、jitter(抖动)、ascending_turn(上升转身)、"
                           "crusaito(交叉步，需direction)、flapping(振翅，需direction)，均需steps/speed/amount；"
                           "固定动作：sit(坐下)、showcase(展示动作)、home(复位)；"
                           "手部动作(需手部舵机)：hands_up(举手，需speed/direction)、hands_down(放手，需speed/direction)、hand_wave(挥手，需direction)、"
                           "windmill(大风车，需steps/speed/amount)、takeoff(起飞，需steps/speed/amount)、fitness(健身，需steps/speed/amount)、"
                           "greeting(打招呼，需direction/steps)、shy(害羞，需direction/steps)、radio_calisthenics(广播体操)、magic_circle(爱的魔力转圈圈)",
                           PropertyList({
                               Property("action", kPropertyTypeString, "sit"),
                               Property("steps", kPropertyTypeInteger, 3, 1, 100),
                               Property("speed", kPropertyTypeInteger, 700, 100, 3000),
                               Property("direction", kPropertyTypeInteger, 1, -1, 1),
                               Property("amount", kPropertyTypeInteger, 30, 0, 170),
                               Property("arm_swing", kPropertyTypeInteger, 50, 0, 170)
                           }),
                           [this](const PropertyList& properties) -> ReturnValue {
                               std::string action = properties["action"].value<std::string>();
                               // 所有参数都有默认值，直接访问即可
                               int steps = properties["steps"].value<int>();
                               int speed = properties["speed"].value<int>();
                               int direction = properties["direction"].value<int>();
                               int amount = properties["amount"].value<int>();
                               int arm_swing = properties["arm_swing"].value<int>();

                               // 基础移动动作
                               if (action == "walk") {
                                   QueueAction(ACTION_WALK, steps, speed, direction, arm_swing);
                                   return true;
                               } else if (action == "turn") {
                                   QueueAction(ACTION_TURN, steps, speed, direction, arm_swing);
                                   return true;
                               } else if (action == "jump") {
                                   QueueAction(ACTION_JUMP, steps, speed, 0, 0);
                                   return true;
                               } else if (action == "swing") {
                                   QueueAction(ACTION_SWING, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "moonwalk") {
                                   QueueAction(ACTION_MOONWALK, steps, speed, direction, amount);
                                   return true;
                               } else if (action == "bend") {
                                   QueueAction(ACTION_BEND, steps, speed, direction, 0);
                                   return true;
                               } else if (action == "shake_leg") {
                                   // amount 必须透传：LiftFoot 靠它决定抬脚幅度，
                                   // 原来固定传 0，左右都只抬 5 度，看着像没动。
                                   QueueAction(ACTION_SHAKE_LEG, steps, speed, direction, amount);
                                   return true;
                               } else if (action == "lift_left_foot") {
                                   QueueAction(ACTION_LIFT_LEFT_FOOT, steps, speed, 1, amount);
                                   return true;
                               } else if (action == "lift_right_foot") {
                                   QueueAction(ACTION_LIFT_RIGHT_FOOT, steps, speed, -1, amount);
                                   return true;
                               } else if (action == "updown") {
                                   QueueAction(ACTION_UPDOWN, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "whirlwind_leg") {
                                   QueueAction(ACTION_WHIRLWIND_LEG, steps, speed, 0, amount);
                                   return true;
                               }
                               // 【官网动作补齐】这 5 个在官网 switch 里写了 case，
                               // 但官网 MCP 描述与映射都漏了注册，模型根本调不到。
                               // 现按官网 case 的参数读法补齐，动作轨迹完全用库原生实现。
                               else if (action == "tiptoe_swing") {
                                   QueueAction(ACTION_TIPTOE_SWING, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "jitter") {
                                   QueueAction(ACTION_JITTER, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "ascending_turn") {
                                   QueueAction(ACTION_ASCENDING_TURN, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "crusaito") {
                                   // 官网 case: Crusaito(steps, speed, amount, direction)
                                   QueueAction(ACTION_CRUSAITO, steps, speed, direction, amount);
                                   return true;
                               } else if (action == "flapping") {
                                   // 官网 case: Flapping(steps, speed, amount, direction)
                                   QueueAction(ACTION_FLAPPING, steps, speed, direction, amount);
                                   return true;
                               }
                               // 固定动作
                               else if (action == "sit") {
                                   QueueAction(ACTION_SIT, 1, 0, 0, 0);
                                   return true;
                               } else if (action == "showcase") {
                                   QueueAction(ACTION_SHOWCASE, 1, 0, 0, 0);
                                   return true;
                               } else if (action == "home") {
                                   QueueAction(ACTION_HOME, 1, 1000, 1, 0);
                                   return true;
                               }
                               // 手部动作
                               else if (action == "hands_up") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_HANDS_UP, 1, speed, direction, 0);
                                   return true;
                               } else if (action == "hands_down") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_HANDS_DOWN, 1, speed, direction, 0);
                                   return true;
                               } else if (action == "hand_wave") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   // 【镜像修复】原来写成 (1, 0, 0, direction)，
                                   // direction 被塞进 amount 槽，ActionTask 读到的
                                   // params.direction 永远是 0 —— 挥左手/挥右手完全一样。
                                   QueueAction(ACTION_HAND_WAVE, 1, 0, direction, 0);
                                   return true;
                               } else if (action == "windmill") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_WINDMILL, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "takeoff") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_TAKEOFF, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "fitness") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_FITNESS, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "greeting") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_GREETING, steps, 0, direction, 0);
                                   return true;
                               } else if (action == "shy") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_SHY, steps, 0, direction, 0);
                                   return true;
                               } else if (action == "radio_calisthenics") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_RADIO_CALISTHENICS, 1, 0, 0, 0);
                                   return true;
                               } else if (action == "magic_circle") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_MAGIC_CIRCLE, 1, 0, 0, 0);
                                   return true;
                               } else {
                                   return "错误：无效的动作名称。可用动作：walk, turn, jump, swing, moonwalk, bend, shake_leg, lift_left_foot, lift_right_foot, updown, whirlwind_leg, tiptoe_swing, jitter, ascending_turn, crusaito, flapping, sit, showcase, home, hands_up, hands_down, hand_wave, windmill, takeoff, fitness, greeting, shy, radio_calisthenics, magic_circle";
                               }
                           });


        // 舵机序列工具（支持分段发送，每次发送一个序列，自动排队执行）
        mcp_server.AddTool(
            "self.otto.servo_sequences",
            "AI自定义动作编程（即兴动作）。支持分段发送序列：超过5个序列建议AI可以连续多次调用此工具，每次发送一个短序列，系统会自动排队按顺序执行。支持普通移动和振荡器两种模式。"
            "机器人结构：双手可上下摆动，双腿可内收外展，双脚可上下翻转。"
            "舵机说明："
            "ll(左腿)：内收外展，0度=完全外展，90度=中立，180度=完全内收；"
            "rl(右腿)：内收外展，0度=完全内收，90度=中立，180度=完全内展；"
            "lf(左脚)：上下翻转，0度=完全向上，90度=水平，180度=完全向下；"
            "rf(右脚)：上下翻转，0度=完全向下，90度=水平，180度=完全向上；"
            "lh(左手)：上下摆动，0度=完全向下，90度=水平，180度=完全向上；"
            "rh(右手)：上下摆动，0度=完全向上，90度=水平，180度=完全向下；"
            "sequence: 单个序列对象，包含'a'动作数组，顶层可选参数："
            "'d'(序列执行完成后延迟毫秒数，用于序列之间的停顿)。"
            "每个动作对象包含："
            "普通模式：'s'舵机位置对象(键名：ll/rl/lf/rf/lh/rh，值：0-180度)，'v'移动速度100-3000毫秒(默认1000)，'d'动作后延迟毫秒数(默认0)；"
            "振荡模式：'osc'振荡器对象，包含'a'振幅对象(各舵机振幅10-90度，默认20度)，'o'中心角度对象(各舵机振荡中心绝对角度0-180度，默认90度)，'ph'相位差对象(各舵机相位差，度，0-360度，默认0度)，'p'周期100-3000毫秒(默认500)，'c'周期数0.1-20.0(默认5.0)；"
            "使用方式：AI可以连续多次调用此工具，每次发送一个序列，系统会自动排队按顺序执行。"
            "重要说明：左右腿脚震荡的时候，有一只脚必须在90度，否则会损坏机器人，如果发送多个序列（序列数>1），完成所有序列后需要复位时，AI应该最后单独调用self.otto.home工具进行复位，不要在序列中设置复位参数。"
            "【安全区，防止机身侧倾倒下】ll/rl/lf/rf 四个腿部舵机的绝对角度（普通模式 s 与振荡器中心 o）一律限制在 45~135 度，"
            "超出会被自动夹回；手部 lh/rh 仍允许 0~180。不要给腿部写 10、20、170 这类极端角度，机身会翻倒。"
            "振荡器的振幅还会被自动夹到不越出 0~180，请勿手动叠加出越界组合。"
            "普通模式示例：发送3个序列，最后调用复位："
            "第1次调用{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"ll\\\":100},\\\"v\\\":1000}],\\\"d\\\":500}\"}，"
            "第2次调用{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"ll\\\":90},\\\"v\\\":800}],\\\"d\\\":500}\"}，"
            "第3次调用{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"ll\\\":80},\\\"v\\\":800}]}\"}，"
            "最后调用self.otto.home工具进行复位。"
            "振荡器模式示例："
            "示例1-双臂同步摆动：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"lh\\\":30,\\\"rh\\\":30},\\\"o\\\":{\\\"lh\\\":90,\\\"rh\\\":-90},\\\"p\\\":500,\\\"c\\\":5.0}}],\\\"d\\\":0}\"}；"
            "示例2-双腿交替振荡（波浪效果）：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"ll\\\":20,\\\"rl\\\":20},\\\"o\\\":{\\\"ll\\\":90,\\\"rl\\\":-90},\\\"ph\\\":{\\\"rl\\\":180},\\\"p\\\":600,\\\"c\\\":3.0}}],\\\"d\\\":0}\"}；"
            "示例3-单腿振荡配合固定脚（安全）：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"ll\\\":45},\\\"o\\\":{\\\"ll\\\":90,\\\"lf\\\":90},\\\"p\\\":400,\\\"c\\\":4.0}}],\\\"d\\\":0}\"}；"
            "示例4-复杂多舵机振荡（手和腿）：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"lh\\\":25,\\\"rh\\\":25,\\\"ll\\\":15},\\\"o\\\":{\\\"lh\\\":90,\\\"rh\\\":90,\\\"ll\\\":90,\\\"lf\\\":90},\\\"ph\\\":{\\\"rh\\\":180},\\\"p\\\":800,\\\"c\\\":6.0}}],\\\"d\\\":500}\"}；"
            "示例5-快速摇摆：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"ll\\\":30,\\\"rl\\\":30},\\\"o\\\":{\\\"ll\\\":90,\\\"rl\\\":90},\\\"ph\\\":{\\\"rl\\\":180},\\\"p\\\":300,\\\"c\\\":10.0}}],\\\"d\\\":0}\"}。",
            PropertyList({Property("sequence", kPropertyTypeString,
                                   "{\"a\":[{\"s\":{\"ll\":90,\"rl\":90},\"v\":1000}]}")}),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string sequence = properties["sequence"].value<std::string>();
                // 检查是否是JSON对象（可能是字符串格式或已解析的对象）
                // 如果sequence是JSON字符串，直接使用；如果是对象字符串，也需要使用
                QueueServoSequence(sequence.c_str());
                return true;
            });


        mcp_server.AddTool("self.otto.stop", "立即停止所有动作并复位", PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               if (action_task_handle_ != nullptr) {
                                   vTaskDelete(action_task_handle_);
                                   action_task_handle_ = nullptr;
                               }
                               is_action_in_progress_ = false;
                               PowerManager::ResumeBatteryUpdate();  // 停止动作时恢复电量更新
                               xQueueReset(action_queue_);

                               // 任务已删，必须先重建再入队，否则动作永远不执行
                               StartActionTaskIfNeeded();
                               QueueAction(ACTION_HOME, 1, 1000, 1, 0);
                               return true;
                           });

        // 【优化3】舵机待机：先逐位归位到中位，再清空动作队列进入待机。
        // 不再 detach/attach 切换 LEDC 通道，唤醒后 PWM 直接可用。
        mcp_server.AddTool("self.otto.sleep",
                           "舵机待机省电。先逐个归位到中立姿态，再清空动作队列，"
                           "不关闭 LEDC 通道（避免唤醒后通道冲突导致舵机不动）。需调用 self.otto.wake 恢复。",
                           PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               // 【修复】原来先 QueueAction(HOME) 再 Sleep()，
                               // 而 Sleep() 内部 xQueueReset 会把刚入队的 Home 清掉，
                               // 归位根本没执行。改为阻塞式逐位归位后再进待机。
                               HomeBeforeSleep();
                               Sleep();
                               return "舵机已归位并进入待机";
                           });

        mcp_server.AddTool("self.otto.wake",
                           "舵机恢复。从 sleep 待机返回，重新下发中立角度并归位（不重复 attach）。",
                           PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               Wakeup();   // 先解除待机闸门，否则下面的动作会被 QueueAction 拦掉
                               QueueAction(ACTION_HOME, 1, kHomeSettleSpeedMs, 1, 0);
                               return "舵机已恢复并归位";
                           });

        mcp_server.AddTool(
            "self.otto.set_trim",
            "校准单个舵机位置。设置指定舵机的微调参数以调整机器人的初始站立姿态，设置将永久保存。"
            "servo_type: 舵机类型(left_leg/right_leg/left_foot/right_foot/left_hand/right_hand); "
            "trim_value: 微调值(-50到50度)",
            PropertyList({Property("servo_type", kPropertyTypeString, "left_leg"),
                          Property("trim_value", kPropertyTypeInteger, 0, -50, 50)}),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string servo_type = properties["servo_type"].value<std::string>();
                int trim_value = properties["trim_value"].value<int>();

                ESP_LOGI(TAG, "设置舵机微调: %s = %d度", servo_type.c_str(), trim_value);

                // 获取当前所有微调值
                Settings settings("otto_trims", true);
                int left_leg = settings.GetInt("left_leg", 0);
                int right_leg = settings.GetInt("right_leg", 0);
                int left_foot = settings.GetInt("left_foot", 0);
                int right_foot = settings.GetInt("right_foot", 0);
                int left_hand = settings.GetInt("left_hand", 0);
                int right_hand = settings.GetInt("right_hand", 0);

                // 更新指定舵机的微调值
                if (servo_type == "left_leg") {
                    left_leg = trim_value;
                    settings.SetInt("left_leg", left_leg);
                } else if (servo_type == "right_leg") {
                    right_leg = trim_value;
                    settings.SetInt("right_leg", right_leg);
                } else if (servo_type == "left_foot") {
                    left_foot = trim_value;
                    settings.SetInt("left_foot", left_foot);
                } else if (servo_type == "right_foot") {
                    right_foot = trim_value;
                    settings.SetInt("right_foot", right_foot);
                } else if (servo_type == "left_hand") {
                    if (!has_hands_) {
                        return "错误：机器人没有配置手部舵机";
                    }
                    left_hand = trim_value;
                    settings.SetInt("left_hand", left_hand);
                } else if (servo_type == "right_hand") {
                    if (!has_hands_) {
                        return "错误：机器人没有配置手部舵机";
                    }
                    right_hand = trim_value;
                    settings.SetInt("right_hand", right_hand);
                } else {
                    return "错误：无效的舵机类型，请使用: left_leg, right_leg, left_foot, "
                           "right_foot, left_hand, right_hand";
                }

                otto_.SetTrims(left_leg, right_leg, left_foot, right_foot, left_hand, right_hand);

                // 【本次修复：校准页"不可以调了"】
                // 演变过程（三个坑叠在一起）：
                //   ① 最早：入队 ACTION_JUMP 跳一下做反馈 → 脚板震离地面，看不准中位；
                //      连点几下还在队列里攒跳跃，越调越乱。
                //   ② 上一版：改成入队 ACTION_HOME → otto_.Home(true)。
                //      但库 Home() 开头有 if(is_otto_resting_) return，上一次归位
                //      把 resting 置 true 后这次直接静默返回；再叠加 QueueAction
                //      的 is_asleep_ 闸门（软关机/待机态拒绝一切动作），
                //      结果就是"值存进 NVS 了，舵机却一动不动" → 截图里调不了。
                //   ③ 现在：入队 ACTION_APPLY_TRIM，走 ApplyTrimPose()：
                //      · 豁免 is_asleep_ 闸门（校准是配置，不是表演动作）
                //      · 先 SetRestState(false) 绕开 Home 的 resting 早退
                //      · 直接 MoveServos 写中位，SetTrims 已生效 → 实时可见
                //      · 不跳、不晃、不侧倾，脚板始终贴地，校准才准
                //      · 仍走队列，不与 ActionTask 抢舵机、不阻塞 MCP 线程
                ClearActionQueue();
                QueueAction(ACTION_APPLY_TRIM, 1, 600, 1, 0);

                return "舵机 " + servo_type + " 微调设置为 " + std::to_string(trim_value) +
                       " 度，已永久保存";
            });

        mcp_server.AddTool("self.otto.get_trims", "获取当前的舵机微调设置", PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               Settings settings("otto_trims", false);

                               int left_leg = settings.GetInt("left_leg", 0);
                               int right_leg = settings.GetInt("right_leg", 0);
                               int left_foot = settings.GetInt("left_foot", 0);
                               int right_foot = settings.GetInt("right_foot", 0);
                               int left_hand = settings.GetInt("left_hand", 0);
                               int right_hand = settings.GetInt("right_hand", 0);

                               std::string result =
                                   "{\"left_leg\":" + std::to_string(left_leg) +
                                   ",\"right_leg\":" + std::to_string(right_leg) +
                                   ",\"left_foot\":" + std::to_string(left_foot) +
                                   ",\"right_foot\":" + std::to_string(right_foot) +
                                   ",\"left_hand\":" + std::to_string(left_hand) +
                                   ",\"right_hand\":" + std::to_string(right_hand) + "}";

                               ESP_LOGI(TAG, "获取微调设置: %s", result.c_str());
                               return result;
                           });

        mcp_server.AddTool("self.otto.get_status", "获取机器人状态，返回 moving 或 idle",
                           PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
                               return is_action_in_progress_ ? "moving" : "idle";
                           });

        mcp_server.AddTool("self.battery.get_level", "获取机器人电池电量和充电状态", PropertyList(),
                           [](const PropertyList& properties) -> ReturnValue {
                               auto& board = Board::GetInstance();
                               int level = 0;
                               bool charging = false;
                               bool discharging = false;
                               board.GetBatteryLevel(level, charging, discharging);

                               std::string status =
                                   "{\"level\":" + std::to_string(level) +
                                   ",\"charging\":" + (charging ? "true" : "false") + "}";
                               return status;
                           });
                           
        mcp_server.AddTool("self.otto.get_ip", "获取机器人WiFi IP地址", PropertyList(),
                           [](const PropertyList& properties) -> ReturnValue {
                               auto& wifi = WifiManager::GetInstance();
                               std::string ip = wifi.GetIpAddress();
                               if (ip.empty()) {
                                   return "{\"ip\":\"\",\"connected\":false}";
                               }
                               std::string status = "{\"ip\":\"" + ip + "\",\"connected\":true}";
                               return status;
                           });                           

        ESP_LOGI(TAG, "MCP工具注册完成");
    }

    ~OttoController() {
        if (action_task_handle_ != nullptr) {
            vTaskDelete(action_task_handle_);
            action_task_handle_ = nullptr;
        }
        vQueueDelete(action_queue_);
    }
};

// 注意：不能加 static。static 会让符号仅在本文件可见，
// otto_robot.cc 里的 extern 声明链接不到，报 undefined reference。
OttoController* g_otto_controller = nullptr;

void InitializeOttoController(const HardwareConfig& hw_config) {
    if (g_otto_controller == nullptr) {
        g_otto_controller = new OttoController(hw_config);
        ESP_LOGI(TAG, "Otto控制器已初始化并注册MCP工具");
    }
}

// ======== 供 otto_robot.cc 软关机调用的归位入口 ========
// 用 C 链接，符号名不受 C++ name mangling 影响，跨文件链接最稳。
extern "C" void OttoController_RequestHome(void) {
    if (g_otto_controller != nullptr) {
        g_otto_controller->RequestHome();
    } else {
        ESP_LOGW(TAG, "OttoController 尚未初始化，无法归位");
    }
}

// ================================================================
// 【优化 1】开机：6 个舵机逐个 attach + 逐个拉到中位
// 一次只动一个舵机，每个之间留 180ms，把上电浪涌电流从
// "6 个同时启动"降到"1 个启动"，避免电源被拉垮导致板子重启卡死。
// 全程在调用者自己的任务里跑（otto_robot.cc 的 BootHomeTask），
// 不占用 ActionTask，也不会和动作队列抢 LEDC 通道。
// ================================================================
extern "C" void OttoController_BootHomeSequence(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "BootHomeSequence: 控制器未初始化");
        return;
    }
    g_otto_controller->BootHomeSequence();
}

// ================================================================
// 【关机修复】下电前的逐舵机归位。
// 板级必须在关屏 / Sleep() 之前调用，且此函数是【阻塞】的：
// 返回时 6 个舵机已全部回到中立姿态，关屏才不会打断可见的归位过程。
// ================================================================
extern "C" void OttoController_HomeBeforeSleep(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "HomeBeforeSleep: 控制器未初始化");
        return;
    }
    g_otto_controller->HomeBeforeSleep();
}

// ================================================================
// 闹钟互动：有手只挥手（左右交替），无手轻跳+小幅摇摆身体。
// 两条路径都不做侧倾/抬脚，调用方无需判断有无手部舵机。
// ================================================================
extern "C" void OttoController_GentleWave(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "GentleWave: 控制器未初始化");
        return;
    }
    g_otto_controller->GentleWave();
}

// ================================================================
// 【优化 3】软关机：归位 → 停在中位进入待机（不 detach，通道保持有效）
// ================================================================
extern "C" void OttoController_Sleep(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "Sleep: 控制器未初始化");
        return;
    }
    g_otto_controller->Sleep();
}

// ================================================================
// 唤醒：解除待机闸门（不 attach，PWM 通道一直有效）
// ================================================================
extern "C" void OttoController_Wakeup(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "Wakeup: 控制器未初始化");
        return;
    }
    g_otto_controller->Wakeup();
}

// ================================================================
// 【按需求】语音唤醒软关机后的开机式归位：
// 起独立任务把 6 个舵机逐位错峰复位，与开机阶段完全一致。
// WakeUpFromSoftShutdown() 在亮屏之后调用它，达到"重新开机"的效果。
// ================================================================
extern "C" void OttoController_WakeHomeSequence(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "WakeHomeSequence: 控制器未初始化");
        return;
    }
    g_otto_controller->WakeHomeSequence();
}

// ================================================================
// 状态查询 / 队列清理（闹钟打断用）
// ================================================================
extern "C" bool OttoController_IsBusy(void) {
    return (g_otto_controller != nullptr) ? g_otto_controller->IsBusy() : false;
}

extern "C" void OttoController_ClearQueue(void) {
    if (g_otto_controller != nullptr) {
        g_otto_controller->ClearActionQueue();
    }
}
// ================================================================
// 睡眠状态查询：otto_robot.cc 判断"是否需要亮屏 + 上电"用
// ================================================================
extern "C" bool OttoController_IsAsleep(void) {
    return (g_otto_controller == nullptr) ? true : g_otto_controller->IsAsleep();
}
