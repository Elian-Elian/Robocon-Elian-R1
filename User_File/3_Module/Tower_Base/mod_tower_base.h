/**
 * @file mod_tower_base.h
 * @brief 塔基四连杆电机与上、下层四只气缸的独立控制。
 */

#ifndef MOD_TOWER_BASE_H
#define MOD_TOWER_BASE_H

/* Includes ------------------------------------------------------------------*/

#include "gpio.h"

/* Exported types ------------------------------------------------------------*/

constexpr uint8_t TOWER_BASE_CYLINDER_COUNT = 4U;

struct Struct_Tower_Base_Cylinder_Parameter
{
    GPIO_TypeDef *Port = nullptr; // CubeMX配置为普通GPIO输出后填写
    uint16_t Pin = 0U;
    GPIO_PinState Active_Level = GPIO_PIN_SET; // 以阀控电路和气路实测为准
};

/* Exported variables --------------------------------------------------------*/

extern const Struct_Tower_Base_Cylinder_Parameter Tower_Base_Cylinder_Parameter[TOWER_BASE_CYLINDER_COUNT];

/* Exported function declarations --------------------------------------------*/

void Tower_Base_Init(const Struct_Tower_Base_Cylinder_Parameter (&Parameter)[TOWER_BASE_CYLINDER_COUNT] = Tower_Base_Cylinder_Parameter);
// Enable 为 true 时请求使能，为 false 时请求失能。返回 true 表示请求已受理。
bool Tower_Base_Set_Motor_Enable(bool Enable);
// 设置四连杆电机目标角(rad)和正的速度上限(rad/s)。返回 true 表示目标已受理。
bool Tower_Base_Set_Motor_Target(float Angle_Rad, float Speed_Rad_S);

// 每个动作只写一路GPIO。引脚未配置或遥控未许可时保持原输出。
void Tower_Base_Upper_Left_Valve_Open(void); // 打开上层左气缸的电磁阀通道。
void Tower_Base_Upper_Left_Valve_Close(void); // 关闭上层左气缸的电磁阀通道。
void Tower_Base_Upper_Right_Valve_Open(void); // 打开上层右气缸的电磁阀通道。
void Tower_Base_Upper_Right_Valve_Close(void); // 关闭上层右气缸的电磁阀通道。
void Tower_Base_Lower_Left_Valve_Open(void); // 打开下层左气缸的电磁阀通道。
void Tower_Base_Lower_Left_Valve_Close(void); // 关闭下层左气缸的电磁阀通道。
void Tower_Base_Lower_Right_Valve_Open(void); // 打开下层右气缸的电磁阀通道。
void Tower_Base_Lower_Right_Valve_Close(void); // 关闭下层右气缸的电磁阀通道。

void Tower_Base_Left_Valves_Open(void); // 打开左侧上、下两个气缸的电磁阀。
void Tower_Base_Left_Valves_Close(void); // 关闭左侧上、下两个气缸的电磁阀。
void Tower_Base_Right_Valves_Open(void); // 打开右侧上、下两个气缸的电磁阀。
void Tower_Base_Right_Valves_Close(void); // 关闭右侧上、下两个气缸的电磁阀。
void Tower_Base_All_Valves_Open(void); // 打开全部四个气缸的电磁阀。
void Tower_Base_All_Valves_Close(void); // 关闭全部四个气缸的电磁阀。

#endif
