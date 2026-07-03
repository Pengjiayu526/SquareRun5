/**
 * @file  corner.h
 * @brief 直角转弯状态机 — 检测直角弯, 固定差速转弯, 重新找回黑线
 *        Right-angle corner state machine: detect corner, fixed differential
 *        turn, re-acquire black line.
 *
 * 状态机流程 (State Machine Flow):
 *   FOLLOW ──(3帧全白)──> WHITE_DETECT ──(记录方向)──> FIXED_TURN
 *     ↑                                                    │
 *     └──────────(连续2帧检测到黑线, PID_Reset)──────────────┘
 *
 * 使用示例:
 * @code
 *   SYSCFG_DL_init();
 *   Motor_Init();
 *   PID_Init(1.0f, 0.0f, 0.5f, 50.0f, 0.0f);
 *   Corner_Init();
 *
 *   while (1) {
 *       uint16_t sensors = Grayscale_ReadAll();
 *       Corner_Update(sensors);
 *       delay_ms(5);
 *   }
 * @endcode
 */

#ifndef __CORNER_H__
#define __CORNER_H__

#include <stdint.h>

/*===========================================================================
 * 状态定义 — State Definitions
 *===========================================================================*/

/** @brief 直角转弯状态机状态 */
typedef enum {
    CORNER_STATE_FOLLOW       = 0,  /**< 正常 PID 循迹                    */
    CORNER_STATE_WHITE_DETECT = 1,  /**< 检测全白, 记录方向, 判定转弯类型 */
    CORNER_STATE_FIXED_TURN   = 2,  /**< 固定差速转弯, 等待重新找到黑线    */
} CornerState_t;

/** @brief 转弯方向 */
typedef enum {
    CORNER_TURN_LEFT  = 0,  /**< 左转: LastPosition < 0                  */
    CORNER_TURN_RIGHT = 1,  /**< 右转: LastPosition > 0                  */
} CornerTurnDir_t;

/*===========================================================================
 * 函数声明 — API
 *===========================================================================*/

/**
 * @brief 初始化直角转弯状态机, 设置为 FOLLOW 状态。
 *        Initialize corner state machine, set to FOLLOW state.
 */
void Corner_Init(void);

/**
 * @brief 直角转弯状态机更新 (每控制周期调用一次)。
 *        Corner state machine update (call once per control cycle).
 * @param sensor_values 12路灰度传感器 bitmap (Grayscale_ReadAll 返回值)
 *
 * FOLLOW 状态:
 *   调用 PID_Update() 正常循迹, 同时检测连续 WHITE_FRAME 帧全白
 * WHITE_DETECT 状态:
 *   记录最后有效位置, 判定左转/右转, 立即进入 FIXED_TURN
 * FIXED_TURN 状态:
 *   关闭 PID, 直接调用 Motor_SetSpeed() 差速转弯,
 *   检测特定通道的黑线, 连续 CAPTURE_FRAME 帧 → PID_Reset() → 回到 FOLLOW
 */
void Corner_Update(uint16_t sensor_values);

/**
 * @brief 获取当前状态机状态 (用于调试/遥测)。
 *        Get current state machine state (for debugging/telemetry).
 */
CornerState_t Corner_GetState(void);

/**
 * @brief 获取当前转弯方向 (用于调试/遥测)。
 *        Get current turn direction (for debugging/telemetry).
 */
CornerTurnDir_t Corner_GetTurnDir(void);

#endif /* __CORNER_H__ */
