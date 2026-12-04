/**
 * @file tsk_remote.cpp
 * @brief 遥控器接收和底盘指令换算
 * @version 0.1
 * @date 2026-10-05 0.1 新建文档
 *
 * @note 遥控任务：接收NRF报文、换算摇杆速度并选择MANUAL/AUTOMATIC/DEBUG。
 * @note Task_Init调用Remote_Init，前台每10ms更新Remote_Chassis_Command。
 * @note F2平移四挡2/4/6/7.5 m/s，F1独立旋转挡位；DEBUG只使用右摇杆Y。
 * @note 通道范围和死区见Struct_Remote_Parameter，报文布局见pro_sbus。
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_remote.h"

#include <math.h>

/* Private variables ---------------------------------------------------------*/

static Class_Remote_Control Remote_Control;

/* Exported variables --------------------------------------------------------*/

Class_NRF24L01 NRF24L01;
Struct_Remote_Chassis_Command Remote_Chassis_Command;

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 将通道限制在有效范围内，返回相对摇杆中点的有符号偏量。
 *
 * @param Channel 遥控通道值, 200~1800
 * @return 通道计数，满推四挡对应偏量幅值200、400、600、800。
 */
float Class_Remote_Control::Channel_Offset(uint16_t Channel)
{
    if (Channel < Parameter.Channel_Min)
    {
        Channel = Parameter.Channel_Min;
    }
    else if (Channel > Parameter.Channel_Max)
    {
        Channel = Parameter.Channel_Max;
    }

    return static_cast<float>(Channel) - Parameter.Channel_Middle;
}

/**
 * @brief 将遥控旋转通道值换算为底盘角速度
 *
 * @param Channel 遥控通道值, 200~1800
 * @return float 底盘目标角速度, rad/s
 * @note F1独立缩放旋转通道，沿用原旋转速度范围。
 */
float Class_Remote_Control::Channel_To_Angular_Speed(uint16_t Channel)
{
    float speed = Channel_Offset(Channel) * Parameter.Angular_Speed_Max / (Parameter.Channel_Max - Parameter.Channel_Middle);
    if (fabsf(speed) < Parameter.Angular_Speed_Dead_Zone)
    {
        speed = 0.0f;
    }

    return speed;
}

/**
 * @brief 根据遥控在线、模式和使能状态更新底盘控制指令
 */
void Class_Remote_Control::Update_Chassis_Command()
{
    Remote_Chassis_Command.Online = SBUS_Receive.SBUS_Data.Online;
    Remote_Chassis_Command.Mode = SBUS_Receive.SBUS_Data.Mode;
    Remote_Chassis_Command.Motor_Enable = SBUS_Receive.SBUS_Data.Motor_Enable;

    Update_Control_Source();
    if (Remote_Chassis_Command.Online == 0 || Remote_Chassis_Command.Motor_Enable == 0 ||
        (Remote_Chassis_Command.Control_Source != Remote_Control_Source_MANUAL && Remote_Chassis_Command.Control_Source != Remote_Control_Source_DEBUG_U8))
    {
        Remote_Chassis_Command.Speed_X = 0.0f;
        Remote_Chassis_Command.Speed_Y = 0.0f;
        Remote_Chassis_Command.Speed_W = 0.0f;
        return;
    }

    const bool manual = Remote_Chassis_Command.Control_Source == Remote_Control_Source_MANUAL;
    float x = manual ? Channel_Offset(SBUS_Receive.SBUS_Data.Channel[1]) : 0.0f; // DEBUG只使用右摇杆Y
    float y = Channel_Offset(SBUS_Receive.SBUS_Data.Channel[0]);
    if (fabsf(x) < Parameter.Translation_Dead_Zone) { x = 0.0f; }
    if (fabsf(y) < Parameter.Translation_Dead_Zone) { y = 0.0f; }

    // 遥控端已按F2缩放。较大轴决定合速度，斜推时保持原X/Y方向。
    const float peak = fmaxf(fabsf(x), fabsf(y));
    const float full_span = Parameter.Channel_Max - Parameter.Channel_Middle;
    const float third_span = 0.75f * full_span;
    float speed = peak * Parameter.Translation_Third_Gear_Speed / third_span;
    if (peak > third_span)
    {
        // 四挡最后四分之一行程连续从6升至7.5 m/s，满杆前仍能微调。
        const float fraction = (peak - third_span) / (full_span - third_span);
        speed = Parameter.Translation_Third_Gear_Speed + fraction * (Parameter.Translation_Speed_Max - Parameter.Translation_Third_Gear_Speed);
    }
    const float scale = peak > 0.0f ? speed / hypotf(x, y) : 0.0f;
    Remote_Chassis_Command.Speed_X = x * scale;
    Remote_Chassis_Command.Speed_Y = y * scale;
    Remote_Chassis_Command.Speed_W = manual ? Channel_To_Angular_Speed(SBUS_Receive.SBUS_Data.Channel[3]) : 0.0f;
}

/**
 * @brief 保存本次控制权选择及事件编号, 不直接使能电机
 * @param Source 遥控或自主控制来源
 */
void Class_Remote_Control::Select_Control_Source(Enum_Remote_Control_Source Source)
{
    Remote_Chassis_Command.Control_Source = Source;
    Remote_Chassis_Command.Control_Request_Count++;
}

/**
 * @brief 根据遥控页面选择控制权, MANUAL驾驶、AUTOMATIC上位机速度、DEBUG测试U8
 * @note 只在来源变化时生成事件; 功能键不参与选择, 离线或其他页面撤销许可
 */
void Class_Remote_Control::Update_Control_Source()
{
    const auto &remote = SBUS_Receive.SBUS_Data;
    Enum_Remote_Control_Source source = Remote_Control_Source_NONE;
    if (remote.Online != 0U)
    {
        if (remote.Mode == REMOTE_MODE_MANUAL) { source = Remote_Control_Source_MANUAL; }
        else if (remote.Mode == REMOTE_MODE_AUTOMATIC) { source = Remote_Control_Source_AUTO; }
        else if (remote.Mode == REMOTE_MODE_DEBUG) { source = Remote_Control_Source_DEBUG_U8; }
    }
    if (source != Remote_Chassis_Command.Control_Source) { Select_Control_Source(source); }
}

/**
 * @brief 初始化遥控器接收及控制权安全状态
 */
void Class_Remote_Control::Init()
{
    SBUS_Receive.Init();
    Remote_Chassis_Command = {};
    NRF24L01.NRF24L01_Init();
    Update_Chassis_Command();
}

/**
 * @brief 每10ms接收NRF24L01数据、解析SBUS并更新底盘指令
 */
void Class_Remote_Control::TIM_10ms_PeriodElapsedCallback()
{
    SBUS_Receive.TIM_10ms_PeriodElapsedCallback();

    if (NRF24L01.NRF24L01_Receive() == 1)
    {
        SBUS_Receive.Data_Process(NRF24L01.NRF24L01_data.NRF24L01_RxPacket);
    }

    Update_Chassis_Command();
}

/* 兼容原有任务入口 ----------------------------------------------------------*/

void Remote_Init()
{
    Remote_Control.Init();
}

void Remote_10ms_PeriodElapsedCallback()
{
    Remote_Control.TIM_10ms_PeriodElapsedCallback();
}
