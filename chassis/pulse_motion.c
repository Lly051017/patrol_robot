#include "pulse_motion.h"
#include "IMU660RB.h"
#include "PID.h"
#include "FreeRTOS.h"
#include "task.h"

/* Bind once during ControlTask startup. The old pulse entry points must
 * never let a different task replace the target behind the mailbox. */
static TaskHandle_t owner;
void Pulse_BindControlTask(void)
{
    if (!owner) owner = xTaskGetCurrentTaskHandle();
}

static void Mecanum_Move(int32_t target_vx, int32_t target_vy, int32_t target_omega)
{
    /* ==================== 底层航向自动锁定 (开始运动一次) ==================== */
    /* 收到非零运动指令视为"开始运动": 若当前尚未锁定, 沿用原 Heading_Lock 参考值
     * 锁定一次, 使小车在本段运动中自动保持直线/朝向。
     * 解锁由 Motor_Heading_AutoUpdate() 在小车停稳进死区后完成。 */
    if ((target_vx != 0 || target_vy != 0 || target_omega != 0) && !Heading_Is_Locked())
    {
        Heading_Lock();
    }

    /* ==================== 逆运动学计算 (O型安装) ==================== */
    int32_t pos_L1 = target_vy - target_vx - target_omega; /* 左前轮 */
    int32_t pos_R1 = target_vy + target_vx + target_omega; /* 右前轮 */
    int32_t pos_L2 = target_vy + target_vx - target_omega; /* 左后轮 */
    int32_t pos_R2 = target_vy - target_vx + target_omega; /* 右后轮 */

    /* ===== 设置各轮位置目标 ==================== */
    Cascade_PID_Set_Target(CASCADE_CH_L1, pos_L1);
    Cascade_PID_Set_Target(CASCADE_CH_L2, pos_L2);
    Cascade_PID_Set_Target(CASCADE_CH_R1, pos_R1);
    Cascade_PID_Set_Target(CASCADE_CH_R2, pos_R2);
}

void Pulse_Move(int32_t lateral, int32_t forward, int32_t turn)
{
    if (owner && xTaskGetCurrentTaskHandle() == owner)
        Mecanum_Move(lateral, forward, turn);
}

void Motor_Heading_AutoUpdate(void)
{
    if (Heading_Is_Locked() && Fuzzy_PID_SyncLocked() && !IMU660RB_Is_Rotating())
    {
        Heading_Unlock();
    }
}

/*********************************************************************************************************************
 * 函数名称: Car_Forward
 * 函数功能: 前进 (目标编码器脉冲数)
 * 参数说明: pulses = 正向位移目标 (编码器脉冲, 正值)
 *          内部调用 Mecanum_Move → Cascade_PID_Set_Target
 ********************************************************************************************************************/
void Car_Forward(int32_t pulses)
{
    Pulse_Move(0, pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Backward
 * 函数功能: 后退 (目标编码器脉冲数)
 ********************************************************************************************************************/
void Car_Backward(int32_t pulses)
{
    Pulse_Move(0, -pulses, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Right
 * 函数功能: 纯右平移 (目标编码器脉冲数)
 * 车头方向不变, 整车右移
 ********************************************************************************************************************/
void Car_Right(int32_t pulses)
{
    Pulse_Move(-pulses, 0, 0);
}

/*********************************************************************************************************************
 * 函数名称: Car_Left
 * 函数功能: 纯左平移 (目标编码器脉冲数)
 * 车头方向不变, 整车左移
 ********************************************************************************************************************/
void Car_Left(int32_t pulses)
{
    Pulse_Move(pulses, 0, 0);
}

void Pulse_GetOutput(int32_t pwm[4])
{
    for (unsigned i=0; i<4; ++i)
        pwm[i] = Fuzzy_PID_Is_Locked(i) ? 0 : (int32_t)Cascade_PID_Get_Inner_Output(i);
}
