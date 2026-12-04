/**
 * @file mod_tower_base.cpp
 * @brief 塔基4340位置速度控制及四路气阀GPIO控制。
 */

/* Includes ------------------------------------------------------------------*/

#include "mod_tower_base.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "4_Task/tsk_remote/tsk_remote.h"

/* Exported variables --------------------------------------------------------*/

const Struct_Tower_Base_Cylinder_Parameter Tower_Base_Cylinder_Parameter[TOWER_BASE_CYLINDER_COUNT] =
{
    {}, // 上层左，GPIO待定
    {}, // 上层右，GPIO待定
    {}, // 下层左，GPIO待定
    {}, // 下层右，GPIO待定
};

/* Private types -------------------------------------------------------------*/

enum Enum_Tower_Base_Cylinder : uint8_t
{
    Tower_Base_Cylinder_UPPER_LEFT = 0U,
    Tower_Base_Cylinder_UPPER_RIGHT,
    Tower_Base_Cylinder_LOWER_LEFT,
    Tower_Base_Cylinder_LOWER_RIGHT,
};

/* Private variables ---------------------------------------------------------*/

static Struct_Tower_Base_Cylinder_Parameter Cylinder[TOWER_BASE_CYLINDER_COUNT];

/* Function prototypes -------------------------------------------------------*/

/** @brief 按阀板的有效电平写GPIO，兼容高电平和低电平有效的通道。 */
static void Write_Cylinder(const Struct_Tower_Base_Cylinder_Parameter &Output, bool Active)
{
    const GPIO_PinState inactive = Output.Active_Level == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(Output.Port, Output.Pin, Active ? Output.Active_Level : inactive);
}

/**
 * @brief 绑定四路气阀输出，将经过核对的GPIO置为无效电平。
 * @param Parameter 上左、上右、下左、下右的GPIO和有效电平
 * @note 在MX_GPIO_Init后调用。CubeMX的上电初始电平也应配置为相同无效电平。
 */
void Tower_Base_Init(const Struct_Tower_Base_Cylinder_Parameter (&Parameter)[TOWER_BASE_CYLINDER_COUNT])
{
    for (uint8_t i = 0U; i < TOWER_BASE_CYLINDER_COUNT; i++)
    {
        Cylinder[i] = {};
        const auto &output = Parameter[i];
        if (output.Port == nullptr || output.Pin == 0U || (output.Pin & (output.Pin - 1U)) != 0U ||
            (output.Active_Level != GPIO_PIN_RESET && output.Active_Level != GPIO_PIN_SET))
        {
            continue;
        }
        // 一个引脚只能控制一路气阀。配置重复时，两路都跳过，以免误动作。
        uint8_t same_pin = 0U;
        for (const auto &other : Parameter)
        {
            if (other.Port == output.Port && (other.Pin & output.Pin) != 0U) { same_pin++; }
        }
        if (same_pin != 1U) { continue; }

        Cylinder[i] = output;
        Write_Cylinder(output, false);
    }
}

/**
 * @brief 请求使能或失能塔基四连杆的4340电机（CAN1，0x06）。
 * @param Enable true 请求使能，false 请求失能。失能随时可以请求。
 * @return true 表示请求已受理，驱动器的实际使能状态由后续CAN反馈确认。
 */
bool Tower_Base_Set_Motor_Enable(bool Enable)
{
    if (Enable && !Remote_Motor_Control_Allowed()) { return false; }
    return Mechanism_Motor_Set_Enable(DM_TOWER_BASE_ID, Enable, HAL_GetTick());
}

/**
 * @brief 设置驱动四连杆的4340输出轴位置和速度上限。
 * @param Angle_Rad 电机相对已保存零位的绝对角，rad
 * @param Speed_Rad_S 正的速度上限，rad/s
 * @return true表示电机已使能且目标在实测行程、限速范围内。
 */
bool Tower_Base_Set_Motor_Target(float Angle_Rad, float Speed_Rad_S)
{
    if (!Remote_Motor_Control_Allowed()) { return false; }
    return Mechanism_Motor_Set_Target(DM_TOWER_BASE_ID, Angle_Rad, Speed_Rad_S);
}

/**
 * @brief 单独控制一路气阀输出，遥控撤销后保持上次输出。
 * @note 保持电平可避免失联时主动松开已夹住的块，实际气缸动作取决于阀型和接管。
 */
static void Set_Cylinder(Enum_Tower_Base_Cylinder Index, bool Active)
{
    const auto &output = Cylinder[Index];
    if (output.Port == nullptr || !Remote_Motor_Control_Allowed()) { return; }
    Write_Cylinder(output, Active);
}

/** @brief 打开上层左气缸的电磁阀通道。 */
void Tower_Base_Upper_Left_Valve_Open(void)
{
    Set_Cylinder(Tower_Base_Cylinder_UPPER_LEFT, true);
}

/** @brief 关闭上层左气缸的电磁阀通道。 */
void Tower_Base_Upper_Left_Valve_Close(void)
{
    Set_Cylinder(Tower_Base_Cylinder_UPPER_LEFT, false);
}

/** @brief 打开上层右气缸的电磁阀通道。 */
void Tower_Base_Upper_Right_Valve_Open(void)
{
    Set_Cylinder(Tower_Base_Cylinder_UPPER_RIGHT, true);
}

/** @brief 关闭上层右气缸的电磁阀通道。 */
void Tower_Base_Upper_Right_Valve_Close(void)
{
    Set_Cylinder(Tower_Base_Cylinder_UPPER_RIGHT, false);
}

/** @brief 打开下层左气缸的电磁阀通道。 */
void Tower_Base_Lower_Left_Valve_Open(void)
{
    Set_Cylinder(Tower_Base_Cylinder_LOWER_LEFT, true);
}

/** @brief 关闭下层左气缸的电磁阀通道。 */
void Tower_Base_Lower_Left_Valve_Close(void)
{
    Set_Cylinder(Tower_Base_Cylinder_LOWER_LEFT, false);
}

/** @brief 打开下层右气缸的电磁阀通道。 */
void Tower_Base_Lower_Right_Valve_Open(void)
{
    Set_Cylinder(Tower_Base_Cylinder_LOWER_RIGHT, true);
}

/** @brief 关闭下层右气缸的电磁阀通道。 */
void Tower_Base_Lower_Right_Valve_Close(void)
{
    Set_Cylinder(Tower_Base_Cylinder_LOWER_RIGHT, false);
}

/** @brief 打开左侧上、下两个气缸的电磁阀。 */
void Tower_Base_Left_Valves_Open(void)
{
    Tower_Base_Upper_Left_Valve_Open();
    Tower_Base_Lower_Left_Valve_Open();
}

/** @brief 关闭左侧上、下两个气缸的电磁阀。 */
void Tower_Base_Left_Valves_Close(void)
{
    Tower_Base_Upper_Left_Valve_Close();
    Tower_Base_Lower_Left_Valve_Close();
}

/** @brief 打开右侧上、下两个气缸的电磁阀。 */
void Tower_Base_Right_Valves_Open(void)
{
    Tower_Base_Upper_Right_Valve_Open();
    Tower_Base_Lower_Right_Valve_Open();
}

/** @brief 关闭右侧上、下两个气缸的电磁阀。 */
void Tower_Base_Right_Valves_Close(void)
{
    Tower_Base_Upper_Right_Valve_Close();
    Tower_Base_Lower_Right_Valve_Close();
}

/** @brief 打开全部四个气缸的电磁阀。 */
void Tower_Base_All_Valves_Open(void)
{
    Tower_Base_Left_Valves_Open();
    Tower_Base_Right_Valves_Open();
}

/** @brief 关闭全部四个气缸的电磁阀。 */
void Tower_Base_All_Valves_Close(void)
{
    Tower_Base_Left_Valves_Close();
    Tower_Base_Right_Valves_Close();
}
