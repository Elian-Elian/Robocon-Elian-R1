/**
 * @file mod_sky_block_motor_test.h
 * @brief 天空块机械臂的达妙单轴点动接口
 */

#ifndef MOD_SKY_BLOCK_MOTOR_TEST_H
#define MOD_SKY_BLOCK_MOTOR_TEST_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

enum Enum_Sky_Block_Motor_Test_Status : uint8_t
{
    Sky_Block_Motor_Test_Status_IDLE = 0,
    Sky_Block_Motor_Test_Status_WAIT_DISABLE, // 读取失能后的位置，检查相对目标
    Sky_Block_Motor_Test_Status_WAIT_ENABLE,  // 等待驱动器确认使能
    Sky_Block_Motor_Test_Status_RUNNING,
    Sky_Block_Motor_Test_Status_DONE,         // 到位并已发送失能命令
    Sky_Block_Motor_Test_Status_STOPPED,
    Sky_Block_Motor_Test_Status_FAULT,
};

/* Exported functions --------------------------------------------------------*/

// DEBUG页、遥控在线且总使能有效时，在前台调用其中一个入口。
// Delta_Deg为相对电机输出轴的步长，单位°，有效范围为±5°且非零。true表示受理。
bool Sky_Block_Motor_Test_Left_Elbow(float Delta_Deg);     // 0x01
bool Sky_Block_Motor_Test_Left_Shoulder(float Delta_Deg);  // 0x02
bool Sky_Block_Motor_Test_Left_Upper(float Delta_Deg);     // 0x03
bool Sky_Block_Motor_Test_Left_Wrist(float Delta_Deg);     // 0x04
bool Sky_Block_Motor_Test_Right_Elbow(float Delta_Deg);    // 0x05
bool Sky_Block_Motor_Test_Right_Shoulder(float Delta_Deg); // 0x06
bool Sky_Block_Motor_Test_Right_Upper(float Delta_Deg);    // 0x07
bool Sky_Block_Motor_Test_Right_Wrist(float Delta_Deg);    // 0x08

void Sky_Block_Motor_Test_Stop();
bool Sky_Block_Motor_Test_Is_Active();
Enum_Sky_Block_Motor_Test_Status Sky_Block_Motor_Test_Get_Status();
void Sky_Block_Motor_Test_10ms_PeriodElapsedCallback();

#endif
