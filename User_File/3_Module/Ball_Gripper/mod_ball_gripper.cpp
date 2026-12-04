/**
 * @file mod_ball_gripper.cpp
 * @brief 取球旋转与夹爪电机的CAN1控制。
 * @note 旋转、开合与0x04、0x05的轴号对应关系由实机接线确认。
 */

/* Includes ------------------------------------------------------------------*/

#include "mod_ball_gripper.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "4_Task/tsk_remote/tsk_remote.h"

/* Function prototypes -------------------------------------------------------*/

bool Ball_Gripper_Set_Motor_04_Enable(bool Enable)
{
    return (!Enable || Remote_Motor_Control_Allowed()) && Mechanism_Motor_Set_Enable(DM_BALL_GRIPPER_04_ID, Enable, HAL_GetTick());
}

bool Ball_Gripper_Set_Motor_05_Enable(bool Enable)
{
    return (!Enable || Remote_Motor_Control_Allowed()) && Mechanism_Motor_Set_Enable(DM_BALL_GRIPPER_05_ID, Enable, HAL_GetTick());
}

bool Ball_Gripper_Set_Motor_04_Target(float Angle_Rad, float Speed_Rad_S)
{
    return Remote_Motor_Control_Allowed() && Mechanism_Motor_Set_Target(DM_BALL_GRIPPER_04_ID, Angle_Rad, Speed_Rad_S);
}

bool Ball_Gripper_Set_Motor_05_Target(float Angle_Rad, float Speed_Rad_S)
{
    return Remote_Motor_Control_Allowed() && Mechanism_Motor_Set_Target(DM_BALL_GRIPPER_05_ID, Angle_Rad, Speed_Rad_S);
}
