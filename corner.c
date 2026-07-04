/**
 * @file  corner.c
 * @brief 直角转弯状态机实现 — 四状态: FOLLOW → WHITE_DETECT → FIXED_TURN → FOLLOW
 *        Right-angle corner state machine: 4-state design for stable cornering.
 *
 * 状态转换条件 (State Transition Conditions):
 * ┌──────────┐  连续3帧全白    ┌──────────────┐   记录方向   ┌────────────┐
 * │  FOLLOW  │ ─────────────> │ WHITE_DETECT │ ──────────> │ FIXED_TURN │
 * │ PID循迹  │                │ 记录最后位置  │             │ 固定差速转弯│
 * └──────────┘                └──────────────┘             └──────┬─────┘
 *       ↑                                                         │
 *       └────────── 连续2帧检测到黑线, PID_Reset() ────────────────┘
 *
 * 转弯逻辑 (Turn Logic):
 *   LastPosition < 0 → 左转: Left=10, Right=35, 检测 CH3~CH6
 *   LastPosition > 0 → 右转: Left=35, Right=10, 检测 CH5~CH8
 *
 * 推荐参数 (Recommended Parameters):
 *   FOLLOW_SPEED = 35   (正常循迹速度)
 *   TURN_INNER   = 10   (转弯内侧轮速度)
 *   TURN_OUTER   = 35   (转弯外侧轮速度)
 *   WHITE_FRAME  = 3    (全白帧数阈值)
 *   CAPTURE_FRAME = 2   (重新捕获黑线帧数阈值)
 */

#include "corner.h"
#include "grayscale.h"
#include "pid.h"
#include "motor.h"

/*===========================================================================
 * 可调参数 — Tunable Parameters
 *===========================================================================*/

/** @brief 正常循迹时的基础速度 (传给 PID_Init) */
#define FOLLOW_SPEED     35U

/** @brief 转弯时内侧轮速度 */
#define TURN_INNER       10U

/** @brief 转弯时外侧轮速度 */
#define TURN_OUTER       35U

/** @brief 连续全白帧数阈值 — 触发直角转弯检测 */
#define WHITE_FRAME      3U

/** @brief 重新检测到黑线的连续帧数阈值 — 恢复循迹 */
#define CAPTURE_FRAME    2U

/*===========================================================================
 * 运行时状态 — Runtime State
 *===========================================================================*/

/** @brief 当前状态机状态 */
static CornerState_t   gState       = CORNER_STATE_FOLLOW;

/** @brief 当前转弯方向 (仅在 FIXED_TURN 状态有效) */
static CornerTurnDir_t gTurnDir     = CORNER_TURN_LEFT;

/** @brief 全白帧计数器 (FOLLOW 状态下累加) */
static uint8_t         gWhiteCount  = 0U;

/** @brief 检测到黑线的连续帧计数器 (FIXED_TURN 状态下累加) */
static uint8_t         gBlackCount  = 0U;

/*===========================================================================
 * 内部辅助函数 — Internal Helpers
 *===========================================================================*/

/**
 * @brief 检测指定通道范围内是否有黑线 (传感器读数为1)。
 *        Check if black line is detected within a channel range (sensor = 1).
 * @param sensor_values 12路灰度传感器 bitmap
 * @param ch_start      起始通道号 (含)
 * @param ch_end        结束通道号 (含)
 * @return 1=检测到黑线, 0=未检测到
 */
static uint8_t Corner_DetectBlackLine(uint16_t sensor_values,
                                       uint8_t ch_start,
                                       uint8_t ch_end)
{
    uint8_t ch;
    for (ch = ch_start; ch <= ch_end; ch++) {
        if ((sensor_values >> ch) & 0x01U) {
            return 1U;
        }
    }
    return 0U;
}

/*===========================================================================
 * 公有函数 — Public API
 *===========================================================================*/

/**
 * @brief 初始化直角转弯状态机。
 *        Initialize corner state machine to FOLLOW state.
 */
void Corner_Init(void)
{
    gState      = CORNER_STATE_FOLLOW;
    gTurnDir    = CORNER_TURN_LEFT;
    gWhiteCount = 0U;
    gBlackCount = 0U;
}

/**
 * @brief 直角转弯状态机更新 (每控制周期调用一次, ~5ms)。
 *        Corner state machine update — call once per control cycle (~5ms).
 *
 * FOLLOW 状态:
 *   1. 调用 PID_Update() 正常循迹
 *   2. 检测 sensor_values 是否全白 (0x0000)
 *   3. 全白 → 累加计数器; 非全白 → 清零计数器
 *   4. 连续 WHITE_FRAME 帧全白 → 进入 WHITE_DETECT 判定方向 → FIXED_TURN
 *
 * FIXED_TURN 状态:
 *   1. 关闭 PID, 直接 Motor_SetSpeed() 差速转弯
 *   2. 左转: 检测 CH3~CH6; 右转: 检测 CH5~CH8
 *   3. 连续 CAPTURE_FRAME 帧检测到黑线 → PID_Reset() → 回到 FOLLOW
 */
void Corner_Update(uint16_t sensor_values)
{
    float last_position;

    switch (gState) {

    /*=======================================================================
     * FOLLOW — 正常 PID 循迹 + 全白检测
     *=======================================================================*/
    case CORNER_STATE_FOLLOW:
        /* 正常 PID 循迹 (会控制电机) */
        PID_Update(sensor_values);

        /* 检测是否全白 (所有传感器读0 = 车完全离开黑线进入白色区域) */
        if (sensor_values == 0x0000U) {
            gWhiteCount++;
            if (gWhiteCount >= WHITE_FRAME) {
                /* 连续3帧全白 → 记录方向, 进入转弯 */
                gState = CORNER_STATE_WHITE_DETECT;
            }
        } else {
            /* 还看得到线 → 重置计数器 */
            gWhiteCount = 0U;
        }
        break;

    /*=======================================================================
     * WHITE_DETECT — 记录最后有效位置, 判定方向, 立即进入 FIXED_TURN
     *=======================================================================*/
    case CORNER_STATE_WHITE_DETECT:
        /*
         * 读取 EMA 滤波后的线位置 (不用 raw last position,
         * 避免 PID 过冲导致单帧瞬时值符号翻转):
         *   FilteredPosition < 0 → 线在车左侧消失 → 左转
         *   FilteredPosition > 0 → 线在车右侧消失 → 右转
         */
        /* 使用 EMA 滤波后的位置, 避免单帧过冲导致方向误判 */
        last_position = PID_GetFilteredPosition();

        if (last_position < 0.0f) {
            gTurnDir = CORNER_TURN_LEFT;
        } else {
            gTurnDir = CORNER_TURN_RIGHT;
        }

        /* 重置黑线计数器, 进入固定转弯状态 */
        gBlackCount = 0U;
        gWhiteCount = 0U;
        gState = CORNER_STATE_FIXED_TURN;

        /* 立即设置转弯电机速度 (不经过 PID) */
        if (gTurnDir == CORNER_TURN_LEFT) {
            /* 左转: 左轮慢, 右轮快 */
            Motor_SetSpeed(TURN_INNER, TURN_OUTER);
        } else {
            /* 右转: 左轮快, 右轮慢 */
            Motor_SetSpeed(TURN_OUTER, TURN_INNER);
        }
        break;

    /*=======================================================================
     * FIXED_TURN — 固定差速转弯, 等待重新找到黑线
     *=======================================================================*/
    case CORNER_STATE_FIXED_TURN:
        /*
         * 根据转弯方向检测对应侧通道的黑线:
         *   左转 → 检测车头左侧 CH3~CH6
         *   右转 → 检测车头右侧 CH5~CH8
         *
         * 传感器排列 (俯视图, 车头朝前):
         *   CH0..CH5 = 左侧 ←→ 右侧 = CH6..CH11
         *   左转时车头向左摆, CH3~CH6 会先扫到直角弯后的黑线
         *   右转时车头向右摆, CH5~CH8 会先扫到直角弯后的黑线
         */
        if (gTurnDir == CORNER_TURN_LEFT) {
            /* 保持左转差速 */
            Motor_SetSpeed(TURN_INNER, TURN_OUTER);

            /* 检测 CH3~CH6 */
            if (Corner_DetectBlackLine(sensor_values, 3U, 6U)) {
                gBlackCount++;
                if (gBlackCount >= CAPTURE_FRAME) {
                    /* 连续2帧检测到黑线 → 重置PID, 恢复循迹 */
                    PID_Reset();
                    gBlackCount = 0U;
                    gState = CORNER_STATE_FOLLOW;
                }
            } else {
                gBlackCount = 0U;
            }
        } else { /* CORNER_TURN_RIGHT */
            /* 保持右转差速 */
            Motor_SetSpeed(TURN_OUTER, TURN_INNER);

            /* 检测 CH5~CH8 */
            if (Corner_DetectBlackLine(sensor_values, 5U, 8U)) {
                gBlackCount++;
                if (gBlackCount >= CAPTURE_FRAME) {
                    /* 连续2帧检测到黑线 → 重置PID, 恢复循迹 */
                    PID_Reset();
                    gBlackCount = 0U;
                    gState = CORNER_STATE_FOLLOW;
                }
            } else {
                gBlackCount = 0U;
            }
        }
        break;

    default:
        /* 未知状态 → 安全回退 */
        gState = CORNER_STATE_FOLLOW;
        break;
    }
}

/*===========================================================================
 * 状态查询 (调试/遥测)
 * State Query (Debugging / Telemetry)
 *===========================================================================*/
CornerState_t Corner_GetState(void)
{
    return gState;
}

CornerTurnDir_t Corner_GetTurnDir(void)
{
    return gTurnDir;
}
