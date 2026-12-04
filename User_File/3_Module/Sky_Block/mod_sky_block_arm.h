/**
 * @file mod_sky_block_arm.h
 * @brief R1 双侧天空块机械臂的回收拢零位、坐标运动与取块翻面。
 */

#ifndef MOD_SKY_BLOCK_ARM_H
#define MOD_SKY_BLOCK_ARM_H

/* Includes ------------------------------------------------------------------*/

#include "fdcan.h"

/* Exported types ------------------------------------------------------------*/

enum Enum_Sky_Block_Arm : uint8_t
{
    Sky_Block_Arm_LEFT = 0U,
    Sky_Block_Arm_RIGHT,
    Sky_Block_Arm_COUNT,
};

enum Enum_Sky_Block_Arm_Status : uint8_t
{
    Sky_Block_Arm_Status_DISABLED = 0U,
    Sky_Block_Arm_Status_HOMING,
    Sky_Block_Arm_Status_READY,   // 已到位，可以接受坐标或取块指令
    Sky_Block_Arm_Status_MOVING,
    Sky_Block_Arm_Status_HOLDING, // 翻面完成，保持最后一段关节姿态
    Sky_Block_Arm_Status_FAULT,
};

enum Enum_Sky_Block_Arm_Quarter : uint8_t
{
    Sky_Block_Arm_Quarter_UPPER_BLOCK = 0U, // 第二排上边
    Sky_Block_Arm_Quarter_LOWER_BLOCK,      // 第二排下边，旋转方向相反
};

struct Struct_Sky_Block_Arm_Pose
{
    float Angle_Rad[4]{}; // 电机绝对角：肘、肩、上轴、3519
};

/**
 * @brief 单侧机械臂标定参数，电机角度用rad，轴心距离用mm。
 * @note 实测收拢与伸出路径、零位和方向后，才将Calibrated置true。
 */
struct Struct_Sky_Block_Arm_Parameter
{
    bool Calibrated = false;
    float Shoulder_To_Elbow_MM = 280.0f; // CAD初值，轴心距
    float Elbow_To_Wrist_MM = 71.5f;
    float Shoulder_At_Zero_Rad = 0.0f; // 收拢时大臂相对+Y方向的角
    float Elbow_At_Zero_Rad = 0.0f;    // 收拢时小臂相对大臂的角
    int8_t Shoulder_Direction = 0;     // 电机正方向到几何角正方向，±1
    int8_t Elbow_Direction = 0;
    int8_t Wrist_Pitch_Direction = 0;  // 电机正方向到腕部俯仰正方向，±1
    int8_t Wrist_Flip_Direction = 0;   // 翻块时3519电机指令方向，±1
    int8_t Upper_Quarter_Direction = 0; // 第二排上边块的上轴电机方向，±1
    float Wrist_Down_At_Zero_Rad = 0.0f; // 肩肘电机角均为0时，吸盘朝下的3519电机角
    float Wrist_Home_Rad = 0.0f;        // 收拢时3519电机角
    Struct_Sky_Block_Arm_Pose Fold_Clearance{}; // 回收拢零点前的实测避让姿态
    Struct_Sky_Block_Arm_Pose Deploy{};  // 伸出前的避让姿态，其上轴角定义取块平面
    float Speed_Rad_S = 0.0f;          // 电机角速度上限
    float Clearance_MM = 0.0f;         // 垂直抬高量，须足以让块翻转
    uint32_t Vacuum_Wait_MS = 0U;      // 真空建立等待时间
    GPIO_TypeDef *Pump_Port = nullptr;
    uint16_t Pump_Pin = 0U;
    GPIO_PinState Pump_Active_Level = GPIO_PIN_SET;
};

/* Exported variables --------------------------------------------------------*/

extern const Struct_Sky_Block_Arm_Parameter Sky_Block_Arm_Parameter[Sky_Block_Arm_COUNT];

/* Exported function declarations --------------------------------------------*/

// 初始化和使能
void Sky_Block_Arm_Init(const Struct_Sky_Block_Arm_Parameter (&Parameter)[Sky_Block_Arm_COUNT] = Sky_Block_Arm_Parameter);
bool Sky_Block_Arm_Set_Enable(Enum_Sky_Block_Arm Side, bool Enable);
bool Sky_Block_Arm_Return_Home(Enum_Sky_Block_Arm Side); // 释放块后，可在保持使能的情况下收拢

// 前台动作入口，READY时提交。Y/Z为相对肩轴的腕轴中心坐标，单位mm。
bool Sky_Block_Arm_Set_Target_Position(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM);
bool Sky_Block_Arm_Pick_Wrist_90(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM); // 第一排左上
bool Sky_Block_Arm_Pick_Upper_180(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM); // 第一排左中、左下
bool Sky_Block_Arm_Pick_Upper_90(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM, Enum_Sky_Block_Arm_Quarter Block); // 第二排

bool Sky_Block_Arm_Release(Enum_Sky_Block_Arm Side);

// 状态读取和前台周期回调
Enum_Sky_Block_Arm_Status Sky_Block_Arm_Get_Status(Enum_Sky_Block_Arm Side);
bool Sky_Block_Arm_Is_Moving();
bool Sky_Block_Arm_Can_Jog();
void Sky_Block_Arm_10ms_PeriodElapsedCallback();

#endif
