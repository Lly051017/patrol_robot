#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stddef.h>
#include "Fuzzy_Pid.h"
#include "Speed_PID.h"
#include "wheel_sample.h"

/* =====================================================================
 *  电机通道 ID (与 Fuzzy_Pid.h 中的定义一致)
 * ===================================================================== */
#define CASCADE_CH_L1   FUZZY_POS_PID_L1   /**< 左前电机 */
#define CASCADE_CH_L2   FUZZY_POS_PID_L2   /**< 左后电机 */
#define CASCADE_CH_R1   FUZZY_POS_PID_R1   /**< 右前电机 */
#define CASCADE_CH_R2   FUZZY_POS_PID_R2   /**< 右后电机 */

/* =====================================================================
 *  公开函数接口
 * ===================================================================== */

/**
 * @brief 初始化级联PID控制器 (外环 + 内环)
 *
 * 内部依次调用 Fuzzy_PID_Init() 和各路内环 Speed_PID 参数写入。
 * 必须在 Motor_Init()、Encoder_Init()、MyPWM_Init() 之后调用一次。
 */
void Cascade_PID_Init(void);

/**
 * @brief 设置指定电机的目标位置 (绝对脉冲数，相对于零点)
 *
 * @param id         电机通道 (CASCADE_CH_L1/L2/R1/R2)
 * @param target_pos 目标脉冲数，正值=正转，负值=反转，4096 为编码器轴一圈，不等同于车轮一圈
 */
void Cascade_PID_Set_Target(uint8_t id, int32_t target_pos);

/**
 * @brief 清零指定电机的位置计数器及PID内部状态
 *
 * @param id 电机通道 或 0xFF (清零全部4路)
 *
 * 注意: 清零后需重新调用 Cascade_PID_Set_Target() 设置新目标。
 */
void Cascade_PID_Clear_Position(uint8_t id);

/**
 * @brief 级联PID主计算函数，由控制任务在读入四轮快照后周期调用
 *
 * 对每个选中通道依次执行:
 *   ① 外环: 模糊位置PID计算，输出目标速度
 *   ② 比例缩放: 外环输出 × CASCADE_SPEED_SCALE → 内环目标速度
 *   ③ 内环: 速度PID计算，输出PWM
 *
 * @param id 电机通道 (CASCADE_CH_L1/L2/R1/R2) 或 0xFF (全部4路)
 *
 * 注意: 先调用 Cascade_PID_Sample()，允许多个控制步共用一个采样窗。
 */
void Cascade_PID_Calculate(uint8_t id);
void Cascade_PID_Sample(const WheelSample *sample);
float Cascade_PID_Get_Inner_Output(uint8_t id);
#endif
