//鍏ㄥ眬闈欐€佸弬锟?(鐙楃殑鏋侀€熼檺鍒躲€丳ID鍙傛暟銆佸潗鏍囬槇鍊肩瓑)
// include/common/config.hpp
// 鍏ㄥ眬闈欐€侀厤缃弬锟?- 鎵€鏈夐渶瑕佺幇鍦鸿皟鐨勬暟瀛楅兘鏀捐繖锟?
#ifndef CONFIG_HPP
#define CONFIG_HPP

#include <string>

namespace ruikang {
namespace config {

namespace cargo {
    // A failed cargo task must never hold the competition FSM forever. Covers
    // holding/unknown recovery: public release, open, then empty stow.
    constexpr float DEGRADED_STOW_TIMEOUT = 20.0f;
}

// =====================================================
// State02: 璧风偣璺ㄦ爮锛堢函閲岀▼瑙﹀彂锟? 鍏ㄧ▼绾洿绾匡紙灏濊瘯1锛氫笉宸＄嚎锟?
// =====================================================
namespace s02 {
    // ===== 锟?灏濊瘯1锛氬叏绋嬬函鐩磋蛋锛屼笉宸＄嚎 =====
    constexpr float STRAIGHT_VX = 0.40f;   // 鍏ㄧ▼鐩磋蛋閫熷害 (m/s)

    // ===== 鍔犻€熸蹇界暐 ticks =====
    constexpr int ACCEL_IGNORE_TICKS = 0;

    // ===== 鐗╃悊鍙傝€冮噺锛堟敞閲婄敤锛屼究浜庡绠楋級 =====
    constexpr float D_JUMP_REACH        = 1.03f;
    constexpr float DOG_HALF_LENGTH     = 0.30f;
    constexpr float TARGET_FOOT_TO_OBS  = 0.165f;

    // ===== 锟?鏍稿績瑙﹀彂璺濈 锟?=====
    constexpr float D_JUMP_TRIGGER = 0.33f;

    // Prefer real SportModeState odometry for the State02 jump trigger.
    // Commanded vx*time is retained only as a bounded compatibility fallback.
    constexpr float ODOM_MAX_AGE             = 0.25f;
    constexpr float ODOM_ACQUIRE_TIMEOUT     = 0.80f;
    constexpr float ODOM_LOSS_TIMEOUT        = 0.50f;
    constexpr float ODOM_MAX_STEP_PER_SAMPLE = 0.12f;

    // ===== 璺宠穬鍓嶅悗鏃跺簭 =====
    constexpr float BRAKE_BEFORE_JUMP  = 0.8f;
    constexpr float RECOVER_AFTER_JUMP = 0.8f;

    // ===== 璺冲悗鐩磋蛋 =====
    constexpr float POST_JUMP_STRAIGHT_VX = 0.40f;  // 璺冲悗鐩磋蛋閫熷害 (m/s)
    constexpr int   POST_JUMP_STRAIGHT_TICKS = 100; // 鐩磋蛋 200 ticks = 2s
    constexpr int   POST_JUMP_STOP_TICKS      = 30;   // 鍒瑰仠宸插彇锟?
    constexpr float POST_JUMP_SHIFT_VY        = -0.30f; // 跳后右移减速；持续ticks保持不变
    constexpr int   POST_JUMP_SHIFT_TICKS     = 33;    // 鍙崇Щ宸插彇锟?
    constexpr int   POST_JUMP_BRAKE_TICKS     = 30;    // 鍒圭ǔ宸插彇锟?
}

// =====================================================
// State03: 閬块殰鍖猴紙D435i 娣卞害鐩告満鏂规锟?
// 鐗╃悊鍩虹嚎锛欴435i 鍓嶅€剧害 45掳
//   - 鏃犻殰纰嶏細鐪嬪埌鍦伴潰锛岃窛锟?锟?0.66m
//   - 鏈夐殰纰嶏細璺濈绐佺劧 < 0.50m
// =====================================================
namespace s03 {
    // 7.20实测无障碍时 DF约 0.54m。
    // 直行恢复最初版标定：固定速度、不用左右框修改航向。
    constexpr float CRUISE_VX = 0.45f;
    constexpr float TURN_TRIGGER_DIST = 0.45f;

    // 五框数据仍全部保留，当前只用中框 DF 触发转弯；
    // 确认计数只接受不同 depth_frame_id，避免 100Hz 循环重复计数。
    constexpr float DEPTH_MIN_VALID = 0.20f;
    constexpr float DEPTH_MAX_VALID = 5.00f;
    constexpr float DEPTH_STALE_TIMEOUT = 0.35f;
    constexpr int   CONFIRM_FRAMES = 3;

    // ===== 五框柔和修正（只在 FORWARD 直行阶段生效） =====
    // 无障碍地面 D约0.54m；只有“距离<0.50m + 占比>12%”才认为侧板。
    constexpr float D5_ACTIVE_DIST = 0.50f;
    constexpr float D5_DANGER_DIST = 0.28f;
    constexpr float D5_ACTIVE_OCCUPANCY = 0.12f;
    constexpr int   D5_CONFIRM_FRAMES = 2;
    constexpr int   D5_RELEASE_FRAMES = 5;
    constexpr float D5_OUTER_WEIGHT = 1.40f;
    constexpr float D5_AVOID_KP = 0.45f;
    constexpr float D5_MAX_AVOID_VYAW = 0.08f;
    constexpr float D5_HEADING_KP = 0.70f;
    constexpr float D5_MAX_HEADING_VYAW = 0.04f;
    constexpr float D5_MAX_TOTAL_VYAW = 0.10f;
    constexpr float D5_FILTER_ALPHA = 0.25f;
    constexpr float D5_MAX_YAW_STEP_PER_FRAME = 0.015f;
    constexpr float D5_MODERATE_HAZARD = 0.12f;
    constexpr float D5_STRONG_HAZARD = 0.35f;
    constexpr float D5_MODERATE_VX = 0.30f;
    constexpr float D5_STRONG_VX = 0.20f;

    // ===== 前墙五框对称闭环校正 =====
    // 五框都看到近处高占比平面时才认为是“完整前墙”，避免把地面或单侧板误判成校正基准。
    constexpr float D5_FRONT_WALL_MAX_DIST = 0.50f;
    constexpr float D5_FRONT_WALL_MIN_OCCUPANCY = 0.45f;
    constexpr int   D5_FRONT_WALL_CONFIRM_FRAMES = 2;
    // 完整五框尚未形成前，只要中框已看到近墙就提前减速，给四足制动留出距离。
    constexpr float D5_FRONT_APPROACH_DIST = 0.52f;
    constexpr float D5_FRONT_APPROACH_MIN_OCCUPANCY = 0.15f;
    constexpr float D5_FRONT_APPROACH_VX = 0.20f;

    // Second wall only: once the wall is observed reliably, keep a low
    // approach speed so depth-frame jitter cannot restore CRUISE_VX.
    // The actual two 180-degree turns and the other two walls are unchanged.
    constexpr float SECOND_WALL_APPROACH_DIST = 0.52f;
    constexpr float SECOND_WALL_APPROACH_MIN_OCCUPANCY = 0.10f;
    constexpr int   SECOND_WALL_APPROACH_CONFIRM_FRAMES = 2;
    constexpr float SECOND_WALL_APPROACH_VX = 0.15f;
    // Stop on the first near-wall observation, then confirm using three new
    // frames captured after the robot has stopped. A rejected sample creeps
    // forward more slowly and retries; bounded retries fall back to the old
    // trigger path so State03 can never be held here indefinitely.
    constexpr float SECOND_WALL_STOP_SAMPLE_DIST = 0.46f;
    constexpr float SECOND_WALL_STOP_ACCEPT_DIST = 0.47f;
    constexpr int   SECOND_WALL_STOP_SAMPLE_FRAMES = 3;
    constexpr float SECOND_WALL_STOP_SAMPLE_TIMEOUT = 0.40f;
    constexpr float SECOND_WALL_STOP_RETRY_DELAY = 0.15f;
    constexpr float SECOND_WALL_STOP_RETRY_VX = 0.12f;
    constexpr int   SECOND_WALL_STOP_MAX_ATTEMPTS = 2;
    // 内框与外框的墙面斜率相互校验；差异过大说明外框看到了侧板/墙角，只信内框。
    constexpr float D5_ALIGN_OUTER_INNER_MAX_DIFF = 0.020f;
    // error>0 表示右侧更远（狗头偏右），需要正向（左转）脉冲。
    constexpr float D5_ALIGN_TOLERANCE = 0.010f;       // 实测深度噪声下放宽到 6mm
    constexpr int   D5_ALIGN_STABLE_FRAMES = 3;
    constexpr int   D5_ALIGN_MEASURE_FRAMES = 2;
    constexpr float D5_ALIGN_FILTER_ALPHA = 0.40f;
    // Go2 实测低于 0.20rad/s 容易落入转向死区，因此用短脉冲而不是连续弱转。
    constexpr float D5_ALIGN_PULSE_VYAW = 0.20f;
    constexpr float D5_ALIGN_PULSE_TIME = 0.12f;
    constexpr float D5_ALIGN_SETTLE_TIME = 0.25f;
    constexpr float D5_ALIGN_TIMEOUT = 6.0f;
    constexpr int   D5_ALIGN_MAX_PULSES = 8;
    // 仅第三面墙允许多两次小脉冲；前两面墙仍保留原来的 8 次上限。
    constexpr int   D5_FINAL_ALIGN_MAX_PULSES = 10;
    constexpr int   D5_ALIGN_MAX_LOST_FRAMES = 5;

    // ===== 第一次180°后：五框反馈闭环横移 =====
    // 仅在左右危险度明显失衡时启动；视觉决定停止，里程计和时间只负责安全限幅。
    // 第二次右转前的闭环侧移使用独立的边缘弱证据阈值：
    // 实测左外框 D=0.488/0.495m、occ=10.6%/5.0% 时应连续确认并右移。
    // 全局直行避障仍使用 0.50m/12%，不受这些参数影响。
    constexpr float D5_RECENTER_ACTIVE_DIST = 0.52f;
    constexpr float D5_RECENTER_ACTIVE_OCCUPANCY = 0.04f;
    constexpr float D5_RECENTER_START_IMBALANCE = 0.06f;
    // A single strong, direction-consistent side hazard is remembered while
    // approaching wall 2.  This prevents the full-wall transition from
    // erasing a genuine need to recenter before the right turn.
    constexpr float D5_RECENTER_STRONG_LATCH_IMBALANCE = 0.20f;
    constexpr int   D5_RECENTER_CONFIRM_FRAMES = 2;
    constexpr int   D5_RECENTER_SKIP_FRAMES = 3;
    // 0.18m/s 实测仍可能只有机身摆动、足端没有形成有效横移；提高到0.25。
    // 三轮保持同一有效速度，通过递减每轮距离实现由粗到细修正。
    constexpr float D5_RECENTER_VY = 0.18f;
    // 最多三轮：4cm粗调、2cm中调、1.5cm细调。每轮以停车后的稳定位置
    // 重新置零，避免上一轮停车回弹被计入下一轮。
    constexpr float D5_RECENTER_ROUND_DISTANCE[3] = {
        0.04f, 0.02f, 0.015f
    };
    constexpr int   D5_RECENTER_MAX_SETTLE_ATTEMPTS = 3;
    // 先完全静止0.65s，再采集5张全新的深度帧进行判断。
    constexpr float D5_RECENTER_SETTLE_TIME = 0.65f;
    constexpr int   D5_RECENTER_MEASURE_FRAMES = 5;
    constexpr float D5_RECENTER_MEASURE_TIMEOUT = 1.00f;
    // 相对危险度=(L-R)/(L+R)。向右移时不高于8%即认为左侧已释放；
    // 向左移时符号相反。完整前墙出现时不再把墙面斜率误当横向偏差。
    constexpr float D5_RECENTER_RELEASE_DOMINANCE = 0.10f;
    // 左右危险度都为0只是板子暂时离开五框，并不能证明转弯余量足够；
    // 这种“无证据”情况至少完成前两轮后才允许结束。
    constexpr float D5_RECENTER_MIN_HAZARD_EVIDENCE = 0.05f;
    constexpr int   D5_RECENTER_MIN_EMPTY_RELEASE_ROUNDS = 2;
    constexpr int   D5_RECENTER_FRONT_WALL_FRAMES = 3;
    constexpr float D5_RECENTER_TIMEOUT = 6.0f;
    constexpr float D5_RECENTER_HEADING_KP = 1.20f;
    constexpr float D5_RECENTER_MAX_VYAW = 0.08f;

    constexpr float TURN_BUFFER_TIME      = 1.0f;
    constexpr float POST_TURN_BUFFER_TIME = 1.0f;
    constexpr float POST_FIRST_TURN_BUFFER_TIME = 0.50f;

    // 第一次左转前先原地停稳+后退，让掉头点离第一面墙更远，避免180°掉头的
    // 前进位移把后腿推向后板（实测前墙校正时离墙仅约0.275m，起转点过近）。
    // 实测后退过多会离右侧板太近而碰右板，因此后退量减半。
    constexpr float FIRST_TURN_BACKOFF_HOLD_TIME   = 0.25f;  // 先原地停稳
    constexpr float FIRST_TURN_BACKOFF_TIME        = 0.20f;  // 后退时长（约0.06m）
    constexpr float FIRST_TURN_BACKOFF_VX          = 0.20f;  // 后退速度
    constexpr float FIRST_TURN_BACKOFF_SETTLE_TIME = 0.20f;  // 后退后停稳再转
    // 第一次左转180°完成后，先向前走一小段，远离身后的第一面墙，再进入第二段前进。
    constexpr float POST_FIRST_TURN_HOLD_TIME      = 0.20f;  // 转完后先停稳
    constexpr float POST_FIRST_TURN_FWD_VX         = 0.20f;  // 前进速度（约0.06m）

    // 第一弯单独降速，减小落脚冲击；第二次右转保持已验证参数。
    constexpr float SHARP_TURN_VX[2] = { 0.160f, 0.175f };
    constexpr float SHARP_TURN_VYAW[2] = { 0.40f, 0.45f };
    constexpr float SHARP_TURN_DIR[2]   = { +1.0f, -1.0f };
    constexpr float SHARP_TURN_ANGLE[2] = { 3.1416f, 3.1416f };
    // 第一弯末段两级收敛：剩余约60°时减半前进，剩余约50°时取消前进；
    // 第二弯不使用中间减速段，仍在剩余约20°时直接取消前进。
    constexpr float SHARP_TURN_TRANSLATION_SLOW_ANGLE[2] = {
        1.0472f, 0.35f
    };
    constexpr float SHARP_TURN_TRANSLATION_STOP_ANGLE[2] = {
        0.8727f, 0.35f
    };
    constexpr float SHARP_TURN_SLOW_VX[2] = {
        0.080f, 0.175f
    };
    // 第一次左转中的五框双向轻量横移：左近向右、右近向左。
    // 连续帧与释放滞回避免画面变化时左右抖动；不规定侧移距离或时间。
    // 前45°主要仍在看第一面前墙；120°以后新走廊板进入画面，不再横移扰动收尾。
    constexpr float FIRST_TURN_D5_ENABLE_ANGLE_START = 0.7854f; // 45°
    constexpr float FIRST_TURN_D5_ENABLE_ANGLE_END = 2.0944f;   // 120°
    constexpr float FIRST_TURN_D5_START_IMBALANCE = 0.35f;
    constexpr float FIRST_TURN_D5_START_DOMINANCE = 0.25f;
    constexpr float FIRST_TURN_D5_RELEASE_IMBALANCE = 0.10f;
    constexpr int   FIRST_TURN_D5_CONFIRM_FRAMES = 2;
    constexpr int   FIRST_TURN_D5_RELEASE_FRAMES = 3;
    constexpr float FIRST_TURN_D5_MAX_VY = 0.06f;

    // Second 180-degree right turn: reduce the rear-leg sweep near 90 degrees.
    // Depth feedback may add a small lateral correction, but yaw always continues.
    constexpr float SECOND_TURN_SWEEP_ANGLE_START = 0.9599f; // 55 deg
    constexpr float SECOND_TURN_SWEEP_ANGLE_END   = 2.1817f; // 125 deg
    // 90deg附近左后腿向外扫掠：只压低第二次右转的弧线前进量，
    // IMU右转角速度和180deg目标保持不变，避免改变其余避障路线。
    constexpr float SECOND_TURN_SWEEP_VX          = 0.140f;
    constexpr float SECOND_TURN_D5_RISK_VX        = 0.120f;
    constexpr float SECOND_TURN_D5_START_IMBALANCE = 0.35f;
    constexpr float SECOND_TURN_D5_START_DOMINANCE = 0.25f;
    constexpr float SECOND_TURN_D5_RELEASE_IMBALANCE = 0.10f;
    constexpr int   SECOND_TURN_D5_CONFIRM_FRAMES = 2;
    constexpr int   SECOND_TURN_D5_RELEASE_FRAMES = 3;
    constexpr float SECOND_TURN_D5_MAX_VY          = 0.06f;
    constexpr float SECOND_TURN_D5_MAX_SHIFT       = 0.04f;

    constexpr float SIDE_SHIFT_VY   = 0.12f;
    constexpr float SIDE_SHIFT_TIME = 0.88f;

    // ===== 第一次180°后：向右里程计闭环侧移 =====
    // 正侧向=左，负侧向=右；目标 -0.08m 用于远离左挡板。
    constexpr float FIRST_SHIFT_TARGET = -0.06f;
    constexpr float CLOSED_LOOP_SHIFT_VY = 0.12f;
    constexpr float SHIFT_POSITION_TOLERANCE = 0.01f;
    constexpr int   SHIFT_SETTLE_FRAMES = 3;
    constexpr float SHIFT_TIMEOUT = 2.0f;
    constexpr float SHIFT_YAW_KP = 1.50f;
    constexpr float SHIFT_MAX_VYAW = 0.15f;
    constexpr float SHIFT_GUARD_DIST = 0.28f;
    constexpr float SHIFT_GUARD_OCCUPANCY = 0.06f;

    constexpr float FINAL_TURN_DIR    = +1.0f;
    // 第三面墙五框完整确认后，中框到该距离才开始最终左转；调大=更早转，调小=更靠近墙再转。
    constexpr float FINAL_TURN_TRIGGER_DIST = 0.38f;
    // 第三次左转扫过左板时保守些；转弯中五框近板还会立即取消该前进量。
    constexpr float FINAL_TURN_VX     = 0.16f;
    constexpr float FINAL_TURN_VYAW   = 0.44f;
    constexpr float FINAL_TURN_TARGET = 1.450f;

    // ===== IMU 偏航角闭环 =====
    constexpr float YAW_MAX_AGE = 0.25f;              // 姿态超过该时间即停车
    constexpr float YAW_LOSS_TIMEOUT = 2.0f;          // 连续丢姿态超时后终止实验
    constexpr float CLOSED_LOOP_TURN_TIMEOUT = 12.0f;
    constexpr float TURN_YAW_KP = 1.20f;
    // 6.1 实测 0.12rad/s 在剩余约6°时无法克服 Go2 转向死区，提高到 0.20。
    constexpr float TURN_MIN_VYAW = 0.20f;
    constexpr float TURN_ANGLE_TOLERANCE = 0.035f;    // 约 2°
    constexpr int   TURN_SETTLE_FRAMES = 3;           // 3 帧独立姿态都在容差内
    constexpr float TURN_TRANSLATION_STOP_ANGLE = 0.35f; // 最后约 20°原地收敛
    constexpr float YAW_MAX_SAMPLE_JUMP = 0.35f;      // 拒绝 IMU 复位/异常跳变
    constexpr float YAW_WRONG_DIRECTION_LIMIT = 0.15f; // 反向转过约 8.6°立即停车
    constexpr float YAW_PROGRESS_TIMEOUT = 2.0f;      // 下发转弯后无实际进展则停车

    constexpr float FINAL_SHIFT_VY   = -0.12f;
    constexpr float FINAL_SHIFT_TIME = 1.33f;

    constexpr float EXIT_BUFFER_DURATION = 2.0f;
    constexpr float NEW_TOTAL_TIMEOUT = 60.0f;

    constexpr bool ENABLE_FIXED_SIDE_SHIFTS = false; // 入口偏差不同，禁用固定侧移补偿
}

// =====================================================
// State04: 鍙伴樁鍖猴紙ArUco 杈呭姪瀹氫綅 + 姝ユ€佸垏鎹級
// 娴佺▼锛氬贰绾库啋ArUco闈犺繎鈫掑榻愨啋鐩寸埇1s鈫掑姬绾胯浆90掳鈫掔洿锟?s鈫掑贰锟?s鈫掑垏姝ユ€佲啋宸＄嚎
// =====================================================
namespace s04 {
    // ===== 避障出口黑线航向对正：只转向，不根据黑线横向位置侧移 =====
    // 首轮只看8889预览做左右偏置静态标定；确认角度与符号后改为true启用实车控制。
    constexpr bool  LINE_HEADING_ALIGN_ENABLED = true;
    constexpr float LINE_HEADING_MIN_CONFIDENCE = 0.55f;
    constexpr float LINE_HEADING_TOLERANCE_DEG = 3.0f;
    constexpr int   LINE_HEADING_STABLE_FRAMES = 3;
    constexpr float LINE_HEADING_PULSE_VYAW = 0.20f;
    constexpr float LINE_HEADING_PULSE_TIME = 0.12f;
    constexpr float LINE_HEADING_SETTLE_TIME = 0.22f;
    constexpr float LINE_HEADING_TIMEOUT = 2.0f;
    constexpr int   LINE_HEADING_MAX_PULSES = 6;
    // 视觉误差>0表示黑线远端在右；Go2右转命令为负，因此默认取-1。
    constexpr float LINE_HEADING_YAW_SIGN = -1.0f;
    constexpr float HEADING_YAW_MAX_AGE = 0.20f;

    // 对正完成后锁存IMU航向；前进阶段正常保持，爬台阶段更弱且死区更大。
    constexpr float APPROACH_HEADING_KP = 0.80f;
    constexpr float APPROACH_HEADING_MAX_VYAW = 0.05f;
    constexpr float APPROACH_HEADING_DEADBAND = 0.012f;
    constexpr float CLIMB_HEADING_KP = 0.60f;
    constexpr float CLIMB_HEADING_MAX_VYAW = 0.025f;
    constexpr float CLIMB_HEADING_DEADBAND = 0.026f;

    // ============== State04 瀹為檯娴佺▼锛堟寜椤哄簭鎵ц锛?=============
    //  1) APPROACH_FORWARD : 鐩磋蛋 APPROACH_FORWARD_TIME 绉掞紙鍏ㄧ▼涓嶇湅 ArUco锛?
    //                        鍐嶅師鍦扮紦鍐?APPROACH_FORWARD_BUFFER 绉掞紙绋充綇濮挎€侊級
    //  2) CLIMB_UP         : 鐩寸埇 CLIMB_UP_DURATION 绉?
    //  3) CLIMB_ARC        : 寮х嚎宸﹁浆 CLIMB_ARC_TARGET锛堢害 107 搴︼級
    //  4) CLIMB_DOWN       : 鐩翠笅 CLIMB_DOWN_DURATION 绉?
    //  5) EXIT_FOLLOW      : 鐏靛姩宸＄嚎 GAIT_SWITCH_DELAY 绉?-> 鍒囩粡鍏?-> 绱鍋忚埅 180 搴?-> State05
    //  娉ㄦ剰锛氫笅闈㈢殑 APPROACH / ALIGN_ARUCO / ARUCO_NEAR_Y_THRESHOLD
    //        鏄棫 ArUco 閫昏緫閬楃暀锛屼唬鐮佸凡涓嶅啀璋冪敤 = 姝诲弬鏁帮紝鏀逛簡涓嶇敓鏁堛€?
    // ========================================================
    // ===== APPROACH锛氬杩归潬锟?=====
    constexpr float APPROACH_VX = 0.36f;  // 鐏靛姩姝ユ€佷笅闇€瑕佽緝楂橀€熷害鎵嶈兘锟?

    // ===== ArUco 闈犺繎鍒ゆ柇锛歝enter_y 瓒呰繃姝ら槇鍊艰涓哄凡璧拌繎鍙伴樁 =====
    // 鍓嶆憚 640脳480锛孉rUco 杩滄椂 cy锟?40锛岃秺杩戣秺闈犱笅(cy锟?
    constexpr float ARUCO_NEAR_Y_THRESHOLD = 850.0f;  // 5.10鐜板満鏍囧畾

    // ===== APPROACH_FORWARD锛氳繘鍏tate04鍗崇洿璧颁竴娈靛浐瀹氭椂闂村啀鐖紙涓嶄緷璧朅rUco璇嗗埆锛?====
    constexpr float APPROACH_FORWARD_TIME   = 2.4f;  // 鐩磋蛋鏃堕暱 (s) <-- 璋冭繖涓敼鈥滆繘鍙伴樁鍓嶈蛋澶氳繙鈥?
    constexpr float APPROACH_FORWARD_BUFFER = 1.0f;  // 鐩磋蛋鍚庡師鍦扮紦鍐?(s)锛岀ǔ浣忓啀鐖?

    // ===== ALIGN_ARUCO锛氬榻愬彴锟?=====
    constexpr float ALIGN_TIMEOUT        = 3.0f;   // 瀵归綈鏈€闀跨瓑寰呮椂锟?(s)
    constexpr float ALIGN_CENTER_TOL_PX  = 30.0f;  // ArUco 涓績鍋忓樊瀹瑰繊锛堝儚绱狅級
    constexpr float ALIGN_VYAW           = 0.0f;  // 瀵归綈杞拷?
    constexpr int   IMAGE_CENTER_X       = 320;    // 鍥惧儚瀹藉害涓€鍗婏紙640x480锟?

    // ===== CLIMB_UP锛氱洿锟?s涓婂彴锟?=====
    constexpr float CLIMB_UP_VX       = 0.50f;   // 鐩寸埇閫熷害 (m/s)
    constexpr float CLIMB_UP_DURATION = 2.45f;   // 鐩寸埇鏃堕暱 (s)锟?.10鏍囧畾

    // ===== CLIMB_ARC锛氬姬绾胯竟璧拌竟宸﹁浆 90掳 =====
    constexpr float CLIMB_ARC_VX     = 0.50f;     // 寮х嚎鍓嶈繘閫熷害 (m/s)
    constexpr float CLIMB_ARC_VYAW   = 0.845f;    // 寮х嚎宸﹁浆瑙掗€熷害 (rad/s)锟?.10鏍囧畾
    constexpr float CLIMB_ARC_TARGET = 1.8708f;   // 鐩爣 ~107掳锟?.10鏍囧畾锟?

    // ===== CLIMB_DOWN锛氱洿锟?s =====
    constexpr float CLIMB_DOWN_VX       = 0.50f;   // 鐩翠笅閫熷害 (m/s)
    constexpr float CLIMB_DOWN_DURATION = 1.0f;    // 鐩翠笅鏃堕暱 (s)

    // ===== EXIT_FOLLOW锛氱寮€鍙伴樁锛堝墠鐏靛姩宸＄嚎鍒囨锟?锟?鍚庣粡鍏稿贰锟?锟?State05锟?=====
    constexpr float EXIT_FOLLOW_VX          = 0.30f;  // 缁忓吀姝ユ€佸贰绾块€熷害
    constexpr float EXIT_CURVE_TARGET_YAW  = 3.34159f; // 绱鍑€鍋忚埅鐩爣 (蟺=180掳, 涓や釜宸﹁浆90掳锟?
    constexpr float GAIT_SWITCH_DELAY       = 1.0f;   // 鐏靛姩宸＄嚎1s鍚庡垏缁忓吀

    // ===== 瀹夊叏淇濇姢 =====
    constexpr float TOTAL_TIMEOUT = 80.0f;
}

// =====================================================
// State05: 鎶撳彇骞冲彴锛圥ython 鏈烘锟?ArUco 鎶撳彇 + 鎶撳彇鍚庡畾浣嶏級
// 娴佺▼锛歠ork Python worker鈫掓姄鍙栤啋鍙崇Щ鈫掑乏锟?0掳鈫扜o2鍓嶆憚ArUco瀵逛腑鈫扴tate06
// =====================================================
namespace s05 {
    // ===== 鎶撳彇鍚庡姩浣滐細鍙充晶锟?=====
    constexpr float POST_GRASP_SHIFT_VY       = -0.15f;   // 鍙崇Щ閫熷害 (m/s)
    constexpr float POST_GRASP_SHIFT_DURATION = 3.0f;     // 鍙崇Щ鏃堕暱 (s)

    // ===== 鎶撳彇鍚庡姩浣滐細宸﹁浆 90掳 =====
    constexpr float POST_GRASP_TURN_VYAW   = 0.50f;   // 宸﹁浆瑙掗€熷害 (rad/s)
    constexpr float POST_GRASP_TURN_TARGET = 1.5708f; // 鐩爣 90掳

    // ===== ArUco 璇嗗埆锛圙o2 鍓嶇疆鎽勫儚澶达紝璇诲埌骞冲彴鐮佸氨璧帮級 =====
    constexpr float ARUCO_ALIGN_TIMEOUT   = 60.0f;    // 璇嗗埆瓒呮椂 (s)
    // 首次看到圆码只作为触发，不采用该帧编号。先用短脉冲小侧移+小摆头
    // 将码移到画面中心；每个脉冲后完全停车复测，避免运动模糊。
    constexpr float ROUND_TAG_ALIGN_TARGET_CX           = 320.0f;
    constexpr float ROUND_TAG_ALIGN_TOL_PX              = 30.0f;
    constexpr int   ROUND_TAG_ALIGN_STABLE_FRAMES       = 3;
    constexpr float ROUND_TAG_ALIGN_INITIAL_SETTLE_TIME = 0.25f;
    constexpr float ROUND_TAG_ALIGN_PULSE_VY            = 0.12f;
    constexpr float ROUND_TAG_ALIGN_PULSE_VYAW          = 0.22f;
    constexpr float ROUND_TAG_ALIGN_PULSE_TIME          = 0.12f;
    constexpr float ROUND_TAG_ALIGN_SETTLE_TIME         = 0.20f;
    constexpr float ROUND_TAG_ALIGN_TIMEOUT             = 4.00f;
    constexpr int   ROUND_TAG_ALIGN_MAX_PULSES          = 8;
    constexpr int   ROUND_TAG_ALIGN_LOST_FRAMES_BEFORE_HEAD_PULSE = 2;

    // 对正完成后再次清空圆码历史。停稳0.5秒后只统计新会话的新图像，
    // 连续静止观察3.2秒且票数/优势足够才采用1或2。
    constexpr float ROUND_TAG_STOP_SETTLE_TIME    = 0.50f;
    constexpr float ROUND_TAG_VOTE_DURATION       = 3.20f;
    constexpr float ROUND_TAG_MAX_CONFIRM_TIME    = 5.20f;
    constexpr int   ROUND_TAG_MIN_VALID_FRAMES    = 12;
    constexpr int   ROUND_TAG_MIN_VOTE_MARGIN     = 4;
    constexpr float ROUND_TAG_MIN_WIN_RATIO       = 0.70f;

    // ===== ArUco 鎼滅储锛堢湅涓嶅埌鏍囩鏃讹紝浠ュ乏锟?0掳鍚庣殑濮挎€佷负闆剁偣绛夊箙宸﹀彸鎵級 =====
    constexpr float ARUCO_SEARCH_VYAW       = 0.30f; // 鎼滅储杞拷?(rad/s)
    constexpr float ARUCO_SEARCH_HALF_RANGE = 0.45f; // 宸﹀彸鍚勬壂骞呭害 (rad)锛岀害 26掳

    // ===== 璇嗗埆鍚庡彸锟?50掳 锟?State06 =====
    constexpr float FINAL_RIGHT_ANGLE = 0.9727f; // 鍙宠浆 50掳
    constexpr float FINAL_TURN_VYAW   = 0.50f;   // 鍙宠浆杞拷?(rad/s)
}

// =====================================================
// State06: 涓浆骞冲彴锛堝贰绾库啋鐩磋寮啋娣卞害鐩告満妫€娴嬧啋鏀剧疆鎶撳彇鈫掑乏杞啋State07锟?
// 娴佺▼锛欰PPROACH宸＄嚎鈫掔洿瑙掑集鍙宠浆90掳鈫扵O_PLATFORM鐩磋蛋鍒板钩鍙扳啋鏀剧疆鎶撳彇鈫扙XIT宸﹁浆90掳
// =====================================================
namespace s06 {
    // ===== APPROACH锛氬贰绾匡紙锟?s鎱㈤€燂紝涔嬪悗鎭㈠姝ｅ父锟?=====
    constexpr float APPROACH_VX            = 0.45f;   // 宸＄嚎閫熷害锛堟甯革級
    constexpr float APPROACH_SLOW_VX       = 0.15f;   // 锟?s鎱拷?
    constexpr float APPROACH_SLOW_DURATION = 7.0f;    // 鎱㈤€熸寔缁椂锟?(s)
    constexpr float APPROACH_DURATION      = 25.0f;   // 宸＄嚎瓒呮椂 (s)

    // ===== 鐩磋锟?锟?鍙宠浆 90掳 =====
    constexpr float SHARP_TURN_BLIND_VX   = 0.45f;   // 鐩茶蛋闈犺繎寮亾閫熷害
    constexpr float SHARP_TURN_BLIND_TIME = 2.7f;    // 鐩茶蛋鏃堕暱 (s)
    constexpr float SHARP_TURN_VYAW       = 0.50f;   // 鍙宠浆瑙掗€熷害 (rad/s)
    constexpr float SHARP_TURN_TARGET     = 1.5708f; // 鐩爣 90掳
    constexpr int   SHARP_TURN_CONFIRM_FRAMES = 10;  // 杩炵画甯х‘璁ょ洿瑙掑集

    // ===== TO_PLATFORM锛氱洸璧板彸杞悗锛屼綆閫熺洿璧板贰绾匡紝浠呯敤娣卞害璇嗗埆涓浆骞冲彴 =====
    constexpr float TO_PLATFORM_VX         = 0.18f;  // 宸＄嚎閫熷害锛堥檷閫熶繚绋筹紝鍘?0.50锛?
    constexpr float TO_PLATFORM_MAX_VYAW   = 0.20f;  // 宸＄嚎绾犲亸瑙掗€熷害涓婇檺锛堝彧璁歌交寰洖姝ｏ紝绂佹澶у箙鎽嗗姩/宸﹁浆锛?
    constexpr float PLATFORM_TRIGGER_DIST  = 0.40f;  // 骞冲彴瑙﹀彂璺濈 (m)
    constexpr int   PLATFORM_CONFIRM_FRAMES = 3;     // Platform confirmation frames

    // ===== DOCK_ALIGN: closed-loop front docking =====
    constexpr float DOCK_TARGET_DIST       = 0.35f;
    constexpr float DOCK_DIST_TOL          = 0.03f;
    constexpr float DOCK_LINE_TOL_PX       = 30.0f;
    constexpr int   DOCK_STABLE_FRAMES     = 15;
    constexpr float DOCK_TIMEOUT           = 4.0f;
    constexpr float DOCK_VX                = 0.06f;
    constexpr float DOCK_MAX_VYAW          = 0.25f;

    // ===== SIDE_ALIGN: open-loop arc after front dock =====
    constexpr float SIDE_ALIGN_VX       = 0.10f;
    constexpr float SIDE_ALIGN_VYAW     = 0.3f;
    constexpr float SIDE_ALIGN_DURATION = 5.3f;
    constexpr float SIDE_SHIFT_RIGHT_VY       = -0.20f;
    constexpr float SIDE_SHIFT_RIGHT_DURATION = 1.0f;

    // ===== Clear the right-side transfer platform before the exit turn =====
    constexpr float EXIT_SHIFT_LEFT_VY       = 0.20f;
    constexpr float EXIT_SHIFT_LEFT_TARGET   = 0.040f;
    constexpr float EXIT_SHIFT_LEFT_TOL      = 0.005f;
    constexpr float EXIT_SHIFT_LEFT_TIMEOUT  = 0.90f;
    // If fresh SportModeState odometry is unavailable, retain a bounded timed
    // shift and continue the competition flow instead of stopping State06.
    constexpr float EXIT_SHIFT_LEFT_FALLBACK_DURATION = 0.35f;

    // ===== Exit turn to State07 =====
    constexpr float EXIT_TURN_VYAW   = 0.50f;
    constexpr float EXIT_TURN_TARGET = 1.0708f;

    // Starts at State06::enter and covers navigation plus both cargo tasks.
    // Recovery stow and TURN_EXIT deliberately run outside this deadline.
    constexpr float TOTAL_TIMEOUT = 180.0f;

    // ===== 宸﹀集鍙冲亸琛ュ伩锛堝锟?s07 閫昏緫锟?=====
    constexpr float LEFT_TURN_TREND_THRESHOLD = -30.0f;
    constexpr float LEFT_TURN_VY              = -0.06f;
}

// =====================================================
// State07: 妫€娴嬪钩鍙帮紙璀︾ず鐗岃瘑鍒?+ 鎸囧畾鍔ㄤ綔鎵ц锛?
// 娴佺▼锛氬贰绾挎壘绾㈢偣 鈫?鐩茶蛋浣跨孩鐐瑰湪鐙楁涓嬫柟 鈫?宸﹁浆90掳闈㈠悜璀︾ず鐗?鈫?鍚庨€€涓€鐐?
//       鈫?璇嗗埆璀︾ず鐗?鈫?鎵ц鍔ㄤ綔 鈫?鍒囩粡鍏告鎬?鈫?鍙宠浆90掳鍥炴
//       鈫?宸＄嚎涓€灏忔淇濊瘉濮挎€佹 鈫?鐩茶蛋閲岀▼鍒颁袱骞冲彴涓棿 鈫?State08
// =====================================================
namespace s07 {
    // ===== 闃舵1 APPROACH锛氱粡鍏告鎬佸贰绾匡紝瀵绘壘绾㈢偣 =====
    constexpr float APPROACH_VX       = 0.25f;   // 宸＄嚎鍓嶈繘閫熷害 (m/s)
    constexpr float APPROACH_DURATION = 25.0f;   // 绾㈢偣鏈嚭鐜扮殑鍏滃簳瓒呮椂 (s)
    // 鎶戝埗宸﹀彸鎽嗗ご锛堜粎浣滅敤浜?State07锛屼笉鏀瑰叡浜?PID锛?
    constexpr float TRACK_DEADZONE_PX = 15.0f;   // 涓績姝诲尯(px)锛氬亸宸皬浜庢鍊间笉绾犲亸锛屾秷闄よ繎涓嚎鎶栧姩
    constexpr float TRACK_MAX_VYAW    = 0.45f;   // 绾犲亸瑙掗€熷害涓婇檺(rad/s)锛氶檺鍒舵憜澶村箙搴︼紙鍏变韩PID涓婇檺0.8锛?

    // 宸﹀集鍙冲亸琛ュ伩锛歵urn_trend 涓鸿礋(宸﹀集)涓旇秴杩囬槇鍊兼椂锛屽悜鍙冲钩绉婚槻鍘嬬嚎
    constexpr float LEFT_TURN_TREND_THRESHOLD = -30.0f; // 浣庝簬姝ゅ€煎垽瀹氫负宸﹀集 (px)
    constexpr float LEFT_TURN_VY              = -0.06f;  // 鍙冲亸琛ュ伩閫熷害 (m/s锛岃礋=鍙?

    // ===== 闃舵2 MOVE_TO_DOT锛氱洸璧帮紝浣跨孩鐐硅惤鍒扮嫍姝ｄ笅鏂?=====
    constexpr float RED_DOT_BLIND_VX       = 0.18f;  // 鐩茶蛋鍓嶈繘閫熷害 (m/s)
    constexpr float RED_DOT_BLIND_DURATION = 6.0f;   // 鐩茶蛋鏃堕暱 (s)锛屽姞闀胯蛋杩滀竴鐐?

    // ===== State07 red-dot docking phase 2 =====
    // The legacy red-dot boolean remains the trigger. After it fires, stop and
    // lock fresh RGB-D samples in the odometry world frame. Any lock/pose
    // failure falls back to RED_DOT_BLIND_* above.
    constexpr bool  RED_DOCK_PHASE2_TEST_HOLD       = false;
    // Final integration: after the calculated turn and bounded back-away,
    // continue directly into the original sign-read/action/right-turn flow.
    constexpr bool  RED_DOCK_PHASE3_TEST_HOLD       = false;
    constexpr int   RED_DOCK_LOCK_MIN_FRAMES        = 3;
    constexpr float RED_DOCK_LOCK_TIMEOUT           = 2.0f;
    constexpr float RED_DOCK_MIN_CONFIDENCE         = 0.55f;
    constexpr float RED_DOCK_MAX_CURVE_RMS          = 0.020f;
    constexpr float RED_DOCK_MAX_PLANE_RMS          = 0.015f;
    constexpr float RED_DOCK_MIN_CURVE_SPAN         = 0.35f;
    constexpr float RED_DOCK_MIN_FORWARD            = 0.30f;
    constexpr float RED_DOCK_MAX_FORWARD            = 1.20f;
    constexpr float RED_DOCK_MAX_ABS_LEFT           = 0.45f;
    constexpr float RED_DOCK_MAX_POSITION_STD       = 0.040f;
    constexpr float RED_DOCK_POSE_MAX_AGE           = 0.25f;
    constexpr float RED_DOCK_POSE_LOSS_TIMEOUT      = 1.0f;
    // Final tested world-frame docking offsets. These are closed-loop target
    // coordinates, not blind extra motion.
    constexpr float RED_DOCK_CENTER_PAST_RED         = 0.165f;
    // Positive means the final body-centre target is shifted to the dog's
    // right side of the locked black-curve tangent.
    constexpr float RED_DOCK_CENTER_RIGHT_OFFSET     = 0.150f;

    // Follow the existing black-curve controller, but use the locked world
    // point as the stop condition and a weak bearing term as drift correction.
    constexpr float RED_DOCK_APPROACH_TIMEOUT       = 18.0f;
    constexpr float RED_DOCK_APPROACH_KP            = 0.55f;
    constexpr float RED_DOCK_APPROACH_MIN_VX        = 0.06f;
    constexpr float RED_DOCK_APPROACH_MAX_VX        = 0.15f;
    constexpr float RED_DOCK_NEAR_DISTANCE          = 0.22f;
    constexpr float RED_DOCK_NEAR_MAX_VX            = 0.08f;
    constexpr float RED_DOCK_TARGET_BEARING_KP      = 0.35f;
    constexpr float RED_DOCK_TARGET_MAX_VYAW        = 0.08f;
    constexpr float RED_DOCK_APPROACH_MAX_VYAW      = 0.45f;
    constexpr float RED_DOCK_POSITION_TOL           = 0.025f;
    constexpr float RED_DOCK_LATERAL_TOL            = 0.050f;
    constexpr float RED_DOCK_OVERSHOOT_LIMIT        = 0.050f;
    constexpr int   RED_DOCK_SETTLE_FRAMES          = 5;

    // Inside this radius the red marker/curve can corrupt line_offset and
    // turn_trend.  Stop using the line PID and trim directly in the locked
    // world frame: x/y converge to the red point while IMU yaw converges to
    // the curve tangent measured at that point.
    constexpr float RED_DOCK_FINAL_TRIM_DISTANCE     = 0.30f;
    // The tested dog does not reliably translate forward at 0.07m/s once it
    // has settled into the final stance.  First align without advancing, then
    // use an effective continuous speed outside 12cm and stop/re-measure
    // pulses inside 12cm so that the extra speed cannot cause a long overshoot.
    constexpr float RED_DOCK_FINAL_ALIGN_LATERAL_TOL = 0.025f;
    constexpr float RED_DOCK_FINAL_ALIGN_HEADING_TOL = 3.0f * 3.14159265358979323846f / 180.0f;
    constexpr float RED_DOCK_FINAL_CONTINUOUS_LIMIT  = 0.12f;
    constexpr float RED_DOCK_FINAL_CONTINUOUS_VX     = 0.12f;
    constexpr float RED_DOCK_FINAL_PULSE_VX          = 0.25f;
    constexpr float RED_DOCK_FINAL_PULSE_ON          = 0.18f;
    constexpr float RED_DOCK_FINAL_PULSE_SETTLE      = 0.30f;
    constexpr float RED_DOCK_FINAL_LATERAL_KP        = 0.60f;
    constexpr float RED_DOCK_FINAL_MIN_VY            = 0.12f;
    constexpr float RED_DOCK_FINAL_MAX_VY            = 0.14f;
    constexpr float RED_DOCK_FINAL_X_DEADZONE        = 0.015f;
    constexpr float RED_DOCK_FINAL_Y_DEADZONE        = 0.015f;
    constexpr float RED_DOCK_FINAL_HEADING_KP        = 0.80f;
    constexpr float RED_DOCK_FINAL_MIN_VYAW          = 0.20f;
    constexpr float RED_DOCK_FINAL_MAX_VYAW          = 0.30f;
    constexpr float RED_DOCK_FINAL_HEADING_DEADZONE  = 2.0f * 3.14159265358979323846f / 180.0f;
    constexpr float RED_DOCK_FINAL_HEADING_TOL       = 4.0f * 3.14159265358979323846f / 180.0f;

    // Smart phase 3.  The sign-facing direction is the locked curve tangent
    // plus 90 degrees, not the legacy fixed 130-degree turn.  After turning,
    // calculate how far the dog may back away while the red point remains
    // inside a conservative body-footprint rectangle.
    constexpr float RED_DOCK_SIGN_YAW_OFFSET         = 0.5f * 3.14159265358979323846f;
    constexpr float RED_DOCK_SIGN_TURN_KP            = 0.90f;
    constexpr float RED_DOCK_SIGN_TURN_MIN_VYAW      = 0.20f;
    constexpr float RED_DOCK_SIGN_TURN_MAX_VYAW      = 0.50f;
    constexpr float RED_DOCK_SIGN_TURN_TOL           = 3.0f * 3.14159265358979323846f / 180.0f;
    constexpr int   RED_DOCK_SIGN_TURN_SETTLE_FRAMES = 4;
    // 智能红点对正完成后不再后退，直接停稳读牌；旧路线降级仍保留原后退。
    constexpr float RED_DOCK_SIGN_BACK_DESIRED       = 0.00f;
    constexpr float RED_DOCK_SIGN_BACK_VX            = -0.15f;
    constexpr float RED_DOCK_BODY_FORWARD_SAFE_HALF  = 0.22f;
    constexpr float RED_DOCK_BODY_LATERAL_SAFE_HALF  = 0.18f;
    constexpr float RED_DOCK_SIGN_BACK_TOL           = 0.010f;
    constexpr float RED_DOCK_SIGN_BACK_EXTRA_TIMEOUT = 1.20f;
    constexpr float RED_DOCK_SIGN_BACK_YAW_KP        = 0.55f;
    constexpr float RED_DOCK_SIGN_BACK_MAX_VYAW      = 0.08f;

    // Smart-route recovery.  Before the old blind route is used, return to
    // the x/y/yaw saved when the red dot first triggered.  Fresh odometry is
    // preferred; if DDS pose stays unavailable, use the last reliable pose to
    // perform one bounded open-loop translation/rotation back to that origin.
    constexpr float RED_DOCK_RETURN_TIMEOUT           = 10.0f;
    constexpr float RED_DOCK_RETURN_POSE_WAIT         = 1.0f;
    constexpr float RED_DOCK_RETURN_POSITION_TOL      = 0.055f;
    constexpr float RED_DOCK_RETURN_HEADING_TOL       = 5.0f * 3.14159265358979323846f / 180.0f;
    constexpr int   RED_DOCK_RETURN_SETTLE_FRAMES     = 4;
    constexpr float RED_DOCK_RETURN_XY_DEADZONE       = 0.020f;
    constexpr float RED_DOCK_RETURN_HEADING_DEADZONE  = 2.0f * 3.14159265358979323846f / 180.0f;
    constexpr float RED_DOCK_RETURN_KP_XY             = 0.65f;
    constexpr float RED_DOCK_RETURN_MIN_VX            = 0.06f;
    constexpr float RED_DOCK_RETURN_MAX_VX            = 0.13f;
    constexpr float RED_DOCK_RETURN_MIN_VY            = 0.12f;
    constexpr float RED_DOCK_RETURN_MAX_VY            = 0.16f;
    constexpr float RED_DOCK_RETURN_KP_YAW            = 0.85f;
    constexpr float RED_DOCK_RETURN_MIN_VYAW          = 0.20f;
    constexpr float RED_DOCK_RETURN_MAX_VYAW          = 0.35f;
    constexpr float RED_DOCK_RETURN_OPEN_VX           = 0.10f;
    constexpr float RED_DOCK_RETURN_OPEN_VY           = 0.14f;
    constexpr float RED_DOCK_RETURN_OPEN_VYAW         = 0.30f;
    constexpr float RED_DOCK_RETURN_OPEN_SETTLE       = 0.30f;

    // ===== 闃舵3 TURN_TO_SIGN锛氬師鍦板乏杞?90掳 闈㈠悜璀︾ず鐗?=====
    constexpr float TURN_TO_SIGN_VYAW   = 0.50f;   // 宸﹁浆瑙掗€熷害 (rad/s锛屾=宸﹁浆)
    constexpr float TURN_TO_SIGN_TARGET = 2.2708f; // 鐩爣瑙掑害 ~130掳锛堢幇鍦烘爣瀹氾級

    // ===== 闃舵4 BACK_AWAY锛氬悗閫€鎷夊紑涓庤绀虹墝鐨勮窛绂?=====
    constexpr float BACK_AWAY_VX       = -0.15f;  // 鍚庨€€閫熷害 (m/s锛岃礋=鍚庨€€)
    constexpr float BACK_AWAY_DURATION = 0.8f;    // 鍚庨€€鏃堕暱 (s)

    // ===== 闃舵5 STOP_AND_READ锛氬仠绋宠瘑鍒绀虹墝 =====
    constexpr float STOP_DURATION = 1.0f;   // 鍋滅ǔ纭鏃堕棿 (s)
    
    // 🆕 文档第6节：警示牌新鲜识别参数
    constexpr float SIGN_READ_MIN_DURATION = 1.5f;   // 最少采集时间 (s)
    constexpr float SIGN_READ_MAX_DURATION = 1.8f;   // 最多采集时间 (s)
    constexpr float SIGN_SCAN_VYAW = 0.20f;           // 扫描角速度 (rad/s)
    constexpr float SIGN_SCAN_STEP_DURATION = 0.90f;  // 扫描持续时间 (s)
    constexpr int   SIGN_CONFIRM_FRAMES = 3;          // 连续确认帧数
    // ===== 闃舵6 WAIT_ACTION锛氱瓑寰呭姩浣滃畬鎴?=====
    constexpr float ACTION_TIMEOUT = 5.0f;  // 鍔ㄤ綔瓒呮椂 (s)

    // ===== 闃舵7 缂撳啿锛氬姩浣滃畬鎴愨啋鍙宠浆鍓嶏紝鍏堝仠绋充竴浼氬効锛堝惁鍒欐湁鏃跺彸杞笉瑙﹀彂锛?====
    constexpr float TURN_BACK_BUFFER_DURATION = 0.6f;  // 鍙宠浆鍓嶅仠绋崇紦鍐叉椂闀?(s)

    // ===== 闃舵7 TURN_BACK锛氬師鍦板彸杞?90掳 鍥炴锛岄潰鍚戝贰绾挎柟鍚?=====
    constexpr float TURN_BACK_VYAW   = 0.50f;   // 鍙宠浆瑙掗€熷害 (rad/s)
    constexpr float TURN_BACK_TARGET = 0.8727f; // 鐩爣瑙掑害 50掳锛堢幇鍦烘爣瀹氾級
    // 鍙宠浆瀹屾垚鍚庡啀鍋滅ǔ缂撳啿涓€涓嬶紝鍐嶅紑濮嬪贰绾匡紙璁╂満韬ǔ瀹氾級
    constexpr float AFTER_TURN_BUFFER_DURATION = 0.6f; // 鍙宠浆鍚庡仠绋崇紦鍐叉椂闀?(s)

    // ===== 闃舵8 EXIT_TRACK锛氬叏绋嬪贰绾垮埌涓ゅ钩鍙颁腑闂达紙鎸佺画瑙掑害淇锛屼笉鐩茶蛋锛?====
    // 鍊熼壌 State04 鏈熬锛氱敤 computeYaw 鎸佺画绾犳瑙掑害锛岀嫍涓€鐩磋俯绾匡紱閲岀▼鍒拌揪鍗宠繘 State08
    constexpr float EXIT_TRACK_VX   = 0.25f;  // 宸＄嚎閫熷害 (m/s)
    constexpr float EXIT_TRACK_DIST = 2.7f;   // 宸＄嚎閲岀▼ (m)锛屽埌杈惧嵆杩?State08锛堢幇鍦烘爣瀹氾級

    // ===== 瀹夊叏淇濇姢 =====
    constexpr float TOTAL_TIMEOUT = 80.0f;   // 含智能失败返回触发点并重走旧路线

    // 璀︾ず鐗?鈫?鍔ㄤ綔鏄犲皠锛堢敱 ActionManager::triggerAction 闈為樆濉炴墽琛岋級
    inline const char* action_for_sign(const std::string& sign) {
        if (sign == "ELECTRIC")  return "stretch";
        if (sign == "OXIDANT")   return "greet";
        if (sign == "RADIATION") return "flash_lights";
        if (sign == "FIRE")      return "greet";
        if (sign == "TOXIC")     return "stretch";
        return nullptr;  // NONE / 鏃犳硶璇嗗埆 鈫?涓嶅仛鍔ㄤ綔
    }
}

// =====================================================
// State08: 鏀剧疆骞冲彴锛堢嫍宸插湪 State07 鏈熬瀹氫綅鍒颁袱骞冲彴涓棿锛岀函鑷傛斁缃級
// 娴佺▼锛氭牴锟?memorized_tag 杞満姊拌噦 base(tag=1锟?掳, tag=2锟?80掳) 锟?Python worker 鏀剧疆 锟?State09
// =====================================================
namespace s08 {
    // ===== ALIGN_TO_LINE锛氭斁缃畬鎴愬悗銆佽繘 State09 鍓嶏紝鍘熷湴瀵规榛戠嚎 =====
    // 姝ヨ繘寮忕籂鍋忥細娓╁拰杞竴灏忎笅 鈫?鍋滅ǔ鏉€鎯€?鈫?鍋滅ǔ鍚庢墠鍒ゆ柇锛涗笉鈥滆竟杞竟鍒ゆ柇鈥濓紝闃叉儻鎬у甫鍋忋€?
    // offset 绗﹀彿绾﹀畾锛氳礋=鍋忓彸锛屾=鍋忓乏
    constexpr float ALIGN_SKIP_PX      = 5.0f;   // 鍋忓乏娈嬪樊鍙帴鍙椾笂闄?px)锛歰ffset 瓒呰繃姝ゅ€?鏄庢樉鍋忓乏)鎵嶇籂鍋?
    constexpr float ALIGN_BIAS_PX      = -10.0f; // 瀵规鐩爣鍋忕疆(px)锛氱暐鍋忓彸锛堣礋=鍙筹紝姝?宸︼紝鍙皟锛?
    constexpr float ALIGN_TOL_PX       = 12.0f;  // 鍙帴鍙楀尯闂村崐瀹?px)锛氫笅鐣?bias-TOL锛堣繃鍙虫墠绾狅級
    constexpr float ALIGN_VYAW         = 0.16f;  // 绾犲亸杞姩瑙掗€熷害(rad/s)锛屾俯鍜屽埆澶寷
    constexpr float ALIGN_TURN_TIME    = 0.15f;  // 姣忔杞姩 burst 鏃堕暱(s)锛岃浆涓€灏忎笅
    constexpr float ALIGN_SETTLE_TIME  = 0.40f;  // 姣忔杞畬鍋滅ǔ鍐嶅垽鏂殑鏃堕暱(s)锛屾潃鎺夋儻鎬?
    constexpr float ALIGN_TIMEOUT      = 5.0f;   // 瀵规鍏滃簳瓒呮椂(s)锛岃秴鏃朵篃杩?State09
}

// =====================================================
// State09: 缁堢偣璺ㄦ爮锛堝惊锟?閲岀▼瑙﹀彂+闈為樆濉炶烦锟?璺冲悗寰抗+宸﹁浆鈫扴tate10锟?
// =====================================================
namespace s09 {
    // State09 white-bar trigger: confirm the interrupted black line on fresh
    // D435i frames, then blind-drive this short distance before the old jump flow.
    // Frame processing is slower when RGB-D blue-zone geometry is enabled.
    // Confirm two hits within a five-frame window instead of requiring three
    // perfectly consecutive frames while the robot is moving.
    constexpr int   WHITE_BAR_CONFIRM_FRAMES      = 2;
    constexpr int   WHITE_BAR_CONFIRM_WINDOW      = 5;
    constexpr float WHITE_BAR_MIN_CONFIDENCE      = 0.62f;
    constexpr float WHITE_BAR_BLIND_DISTANCE      = 0.58f;
    // Safety stop only when no bar is detected; never used as a jump fallback.
    constexpr float WHITE_BAR_SEARCH_MAX_DISTANCE = 3.00f;

    constexpr float CRUISE_VX        = 0.20f;   // 闄嶉€燂紒涓嶇敤1.0
    constexpr float SLOW_VX          = 0.06f;
    constexpr int   ACCEL_IGNORE_TICKS = 0;     // 璺宠繃鍔犻€熸

    // 閲岀▼瑙﹀彂璺宠穬璺濈锛堢洸璧扮洿琛?1.25m 鍗宠烦锛?
    constexpr float D_JUMP_TRIGGER     = 1.25f;  // 鐩茶蛋瑙﹀彂璺濈

    // 闈為樆濉炶烦锟?
    constexpr float BRAKE_BEFORE_JUMP  = 1.5f;
    constexpr float RECOVER_AFTER_JUMP = 0.5f;

    // 璺冲悗鍒硅溅 + 宸＄嚎
    constexpr int   POST_JUMP_BRAKE_TICKS = 50;      // 璺冲悗闆堕€熷埞锟?(ticks)
    constexpr float POST_JUMP_VX          = 0.20f;   // 璺冲悗宸＄嚎閫熷害
    constexpr int   POST_JUMP_TICKS       = 600;     // 璺冲悗宸＄嚎鏃堕暱 (ticks)

    // Blue-zone smart parking. The RGB-D pose is converted to a world-frame
    // target using SportModeState position/yaw, so loss of camera visibility
    // after the approach does not force an open-loop finish.
    // Partial blue rectangles are common after landing because the right and
    // bottom edges leave the D435i image. Require three metric-valid frames
    // rather than trusting a single completed rectangle.
    constexpr int   BLUE_LOCK_MIN_FRAMES          = 3;
    constexpr float BLUE_LOCK_MIN_CONFIDENCE      = 0.90f;
    // Test 2 produced stable centers (about 2 cm spread) with 0.081--0.085 m
    // completion uncertainty and 0.76/0.87 visible ratios. These frames are
    // suitable when averaged, even though Python deliberately marks them
    // candidate=0/usable=0 for single-frame control.
    constexpr float BLUE_LOCK_MAX_UNCERTAINTY     = 0.090f;
    constexpr float BLUE_LOCK_MIN_LENGTH_VISIBLE  = 0.72f;
    constexpr float BLUE_LOCK_MIN_WIDTH_VISIBLE   = 0.82f;
    // D435i optical origin to Go2 odometry/body origin, measured forward.
    constexpr float BLUE_CAMERA_FORWARD_OFFSET    = 0.270f;
    constexpr float BLUE_ACQUIRE_TIMEOUT          = 2.20f;
    constexpr float BLUE_POSE_MAX_AGE             = 0.25f;
    constexpr float BLUE_POSE_LOSS_TIMEOUT        = 1.00f;

    // Move the final body center backward along the final heading to give the
    // left-front foot extra clearance from the final front boundary.
    constexpr float BLUE_FINAL_FRONT_SAFETY_BIAS  = 0.030f;

    // First test needed about 8 s to reduce the forward error from 80 cm to
    // 9 cm.  Give the odometry loop enough time to actually reach the turn
    // center; otherwise that residual becomes a lateral error after 90 deg.
    constexpr float BLUE_APPROACH_TIMEOUT         = 11.0f;
    constexpr float BLUE_APPROACH_KP              = 0.90f;
    constexpr float BLUE_APPROACH_MAX_VX          = 0.18f;
    constexpr float BLUE_APPROACH_MAX_VY          = 0.10f;
    constexpr float BLUE_APPROACH_MIN_VX          = 0.06f;
    constexpr float BLUE_APPROACH_MIN_VY          = 0.08f;
    constexpr float BLUE_APPROACH_POS_TOL         = 0.025f;
    constexpr float BLUE_APPROACH_YAW_KP          = 1.20f;
    constexpr float BLUE_APPROACH_MAX_VYAW        = 0.12f;
    constexpr float BLUE_APPROACH_YAW_DEADBAND    = 0.035f;
    constexpr int   BLUE_APPROACH_SETTLE_FRAMES   = 6;

    constexpr float BLUE_TURN_TIMEOUT             = 6.0f;
    constexpr float BLUE_TURN_KP                  = 1.25f;
    constexpr float BLUE_TURN_MIN_VYAW            = 0.20f;
    constexpr float BLUE_TURN_MAX_VYAW            = 0.50f;
    constexpr float BLUE_TURN_TOL                 = 0.035f;
    constexpr int   BLUE_TURN_SETTLE_FRAMES       = 5;

    // Low-speed pose trim after the IMU turn. This replaces the fixed 0.88 s
    // back-off whenever a reliable blue-zone lock is available.
    constexpr float BLUE_FINAL_TIMEOUT            = 5.0f;
    constexpr float BLUE_FINAL_KP                 = 0.85f;
    constexpr float BLUE_FINAL_MAX_VX             = 0.10f;
    // Test 1 showed vy=0.08 remained in the Go2 lateral dead zone: the target
    // stayed about 14.4 cm to the right for the whole 4 s trim.  Use the
    // proven side-step range from State03 so the command produces motion.
    constexpr float BLUE_FINAL_MAX_VY             = 0.16f;
    constexpr float BLUE_FINAL_MIN_VX             = 0.06f;
    constexpr float BLUE_FINAL_MIN_VY             = 0.16f;
    constexpr float BLUE_FINAL_POS_TOL            = 0.018f;
    constexpr float BLUE_FINAL_YAW_KP             = 1.00f;
    constexpr float BLUE_FINAL_MAX_VYAW           = 0.10f;
    constexpr int   BLUE_FINAL_SETTLE_FRAMES      = 8;

    // 宸＄嚎瀹屾垚鍚庡乏锟?90掳 锟?State10
    constexpr float EXIT_TURN_VYAW   = 0.50f;   // 宸﹁浆瑙掗€熷害
    constexpr float EXIT_TURN_TARGET = 1.5708f; // 90掳

    // 宸﹁浆瀹屾垚鍚庯紝鍚庨€€涓€鐐圭偣鍐嶈繘 State10
    constexpr float BACK_OFF_VX       = -0.12f;  // 鍚庨€€閫熷害 (m/s锛岃礋=鍚庨€€)
    constexpr float BACK_OFF_DURATION = 0.88f;    // 鍚庨€€鏃堕暱 (s)
}

// =====================================================
// State10: 钃濊壊鍚仠锟?锟?绋冲畾鍋滈潬 + 瀹屽叏閿佹鐢垫満
// =====================================================
namespace s10 {
    constexpr float STOP_DELAY   = 1.5f;   // 杩涘尯鍚庣ǔ瀹氭椂锟?(s)
    constexpr float TOTAL_TIMEOUT = 15.0f;  // 鍏ㄥ眬瓒呮椂淇濇姢
}

// =====================================================
// 鍏ㄥ眬锛氳皟璇曞紑锟?
// =====================================================
namespace debug {
    // true: 璇︾粏鎵撳嵃閲岀▼ / 闆疯揪鏁版嵁锛沠alse: 鍙墦鍗板叧閿簨锟?
    constexpr bool VERBOSE_LOG = true;

    // true: 涓嶄笅鍙戣烦璺冩寚浠わ紝鍙墦鍗版棩蹇楋紙dry-run锛屾爣锟?D_JUMP_TRIGGER 鐢級
    constexpr bool DRY_RUN_NO_JUMP = false;
}

} // namespace config
} // namespace ruikang

#endif // CONFIG_HPP
