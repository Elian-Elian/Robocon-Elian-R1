/**
 * @file mod_ball_gripper.h
 * @brief CAN1两台DM-S2325取球电机的独立控制接口。
 */

#ifndef MOD_BALL_GRIPPER_H
#define MOD_BALL_GRIPPER_H

/* Exported function declarations --------------------------------------------*/

// 使能受理后等待驱动器反馈确认；false发出失能。
bool Ball_Gripper_Set_Motor_04_Enable(bool Enable);
bool Ball_Gripper_Set_Motor_05_Enable(bool Enable);

// 电机绝对角相对驱动器保存零点，单位rad；速度参数为正的限速，单位rad/s。
bool Ball_Gripper_Set_Motor_04_Target(float Angle_Rad, float Speed_Rad_S);
bool Ball_Gripper_Set_Motor_05_Target(float Angle_Rad, float Speed_Rad_S);

#endif
