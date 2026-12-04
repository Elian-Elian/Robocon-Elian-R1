/**
 * @file motor_init.cpp
 * @brief 电机对象和初始化配置
 * @version 0.1
 * @date 2026-10-05 0.1 新建文档
 *
 * @note 电机绑定与初值：集中定义DM、VESC对象及CAN节点参数。
 * @note Task_Init先调用Motor_Init，再初始化底盘、机械臂和塔基气阀模块。
 * @note 底盘参数见同名头文件，其余机构的逐轴参数集中在本文件。
 */

/* Includes ------------------------------------------------------------------*/

#include "motor_init.h"

#include "fdcan.h"
#include <math.h>

/* Private types -------------------------------------------------------------*/

enum Enum_Mechanism_Motor_Status : uint8_t
{
    Mechanism_Motor_DISABLED = 0U,
    Mechanism_Motor_WAIT_DISABLE,
    Mechanism_Motor_WAIT_ENABLE,
    Mechanism_Motor_ENABLED,
};

struct Struct_Mechanism_Motor
{
    Struct_Motor_Travel Travel;
    Enum_Mechanism_Motor_Status Status;
    uint32_t Rx_Barrier;                  // 电机命令发出前的反馈计数
    uint32_t Command_Tick;                // 握手步骤开始时刻，ms
};

/* Private variables ---------------------------------------------------------*/

static const Struct_Motor_DM_Init_Parameter DM_Parameter{};
static const Struct_Motor_VESC_Init_Parameter VESC_Parameter{};

static constexpr float DEG_TO_RAD = 0.01745329252f;
static constexpr float TOP_TRAVEL_RAD = 200.0f * DEG_TO_RAD;
static constexpr float FEEDBACK_WRAP_TOL_RAD = 0.3f * DEG_TO_RAD;
static Struct_Motor_Travel Motor_Travel[SKY_BLOCK_MOTOR_COUNT];
static Struct_Mechanism_Motor Mechanism_Motor[MECHANISM_MOTOR_COUNT];
static constexpr uint32_t MECHANISM_FEEDBACK_TIMEOUT_MS = 100U;
static constexpr uint32_t MECHANISM_HANDSHAKE_TIMEOUT_MS = 300U;
static Class_Motor_DM_Normal *const Mechanism_Motor_Object[MECHANISM_MOTOR_COUNT] =
{
    &DM_Ball_Gripper_04, &DM_Ball_Gripper_05, &DM_Tower_Base,
};

/* Exported variables --------------------------------------------------------*/

Class_Motor_DM_Normal DM_Chassis_R;
Class_Motor_DM_Normal DM_Chassis_LF;
Class_Motor_DM_Normal DM_Chassis_RF;
Class_Motor_VESC VESC_Chassis_R;
Class_Motor_VESC VESC_Chassis_LF;
Class_Motor_VESC VESC_Chassis_RF;

Class_Motor_DM_Normal DM_Sky_Block[SKY_BLOCK_MOTOR_COUNT];

// 按 CAN ID 0x01～0x08 排列。回读驱动器参数并实测关节行程后逐行填写。
const Struct_Sky_Block_Motor_Parameter Sky_Block_Motor_Parameter[SKY_BLOCK_MOTOR_COUNT] =
{
    {}, // 0x01 左4340P，肘轴
    {}, // 0x02 左4340P，肩轴
    {}, // 0x03 左4340P，上轴，线束软件限位±200°
    {}, // 0x04 左3519，腕部齿轮输入轴
    {}, // 0x05 右4340P，肘轴
    {}, // 0x06 右4340P，肩轴
    {}, // 0x07 右4340P，上轴，线束软件限位±200°
    {}, // 0x08 右3519，腕部齿轮输入轴
};

Class_Motor_DM_Normal DM_Ball_Gripper_04;
Class_Motor_DM_Normal DM_Ball_Gripper_05;
Class_Motor_DM_Normal DM_Tower_Base;

// 按 CAN ID 0x04～0x06 排列。实机回读并测完行程后逐行填写。
const Struct_Mechanism_Motor_Parameter Mechanism_Motor_Parameter[MECHANISM_MOTOR_COUNT] =
{
    {}, // 0x04 取球DM-S2325
    {}, // 0x05 取球DM-S2325
    {}, // 0x06 塔基四连杆4340
};

/* Private function declarations ---------------------------------------------*/

static void Motor_Swerve_Init();

static void Motor_VESC_Init();

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 统一初始化底盘、天空块、取球和取塔基电机。
 * @note 在启动CAN前完成，机构节点参数齐全才绑定，全部默认失能。
 */
void Motor_Init()
{
    Motor_Swerve_Init();
    Motor_VESC_Init();
    Motor_Sky_Block_Init(Sky_Block_Motor_Parameter);
    Motor_Mechanism_Init(Mechanism_Motor_Parameter);
}

/**
 * @brief 初始化舵轮底盘舵向电机
 * @note 当前默认使用舵轮底盘
 */
static void Motor_Swerve_Init()
{
    DM_Chassis_R.Init(&hfdcan1, DM_CHASSIS_R_MASTER_ID, DM_CHASSIS_R_MOTOR_ID, Motor_DM_Control_Method_NORMAL_MIT, DM_Parameter.Angle_Max, DM_Parameter.Omega_Max, DM_Parameter.Torque_Max);
    DM_Chassis_LF.Init(&hfdcan1, DM_CHASSIS_LF_MASTER_ID, DM_CHASSIS_LF_MOTOR_ID, Motor_DM_Control_Method_NORMAL_MIT, DM_Parameter.Angle_Max, DM_Parameter.Omega_Max, DM_Parameter.Torque_Max);
    DM_Chassis_RF.Init(&hfdcan1, DM_CHASSIS_RF_MASTER_ID, DM_CHASSIS_RF_MOTOR_ID, Motor_DM_Control_Method_NORMAL_MIT, DM_Parameter.Angle_Max, DM_Parameter.Omega_Max, DM_Parameter.Torque_Max);

    DM_Chassis_R.Set_Control_Angle(0.0f);
    DM_Chassis_LF.Set_Control_Angle(0.0f);
    DM_Chassis_RF.Set_Control_Angle(0.0f);
    DM_Chassis_R.Set_Control_Omega(0.0f);
    DM_Chassis_LF.Set_Control_Omega(0.0f);
    DM_Chassis_RF.Set_Control_Omega(0.0f);
    DM_Chassis_R.Set_Control_Torque(DM_Parameter.Torque_Feedforward);
    DM_Chassis_LF.Set_Control_Torque(DM_Parameter.Torque_Feedforward);
    DM_Chassis_RF.Set_Control_Torque(DM_Parameter.Torque_Feedforward);
    DM_Chassis_R.Set_K_P(DM_Parameter.K_P);
    DM_Chassis_LF.Set_K_P(DM_Parameter.K_P);
    DM_Chassis_RF.Set_K_P(DM_Parameter.K_P);
    DM_Chassis_R.Set_K_D(DM_Parameter.K_D);
    DM_Chassis_LF.Set_K_D(DM_Parameter.K_D);
    DM_Chassis_RF.Set_K_D(DM_Parameter.K_D);
}

/**
 * @brief 初始化舵轮底盘行进电机VESC
 */
static void Motor_VESC_Init()
{
    VESC_Chassis_R.Init(&hfdcan3, VESC_CHASSIS_R_ID, VESC_Parameter.Pole_Pairs, VESC_Parameter.Gearbox_Rate, VESC_Parameter.ERPM_Max, VESC_Parameter.Current_Max, VESC_Parameter.Current_Brake_Max);
    VESC_Chassis_LF.Init(&hfdcan3, VESC_CHASSIS_LF_ID, VESC_Parameter.Pole_Pairs, VESC_Parameter.Gearbox_Rate, VESC_Parameter.ERPM_Max, VESC_Parameter.Current_Max, VESC_Parameter.Current_Brake_Max);
    VESC_Chassis_RF.Init(&hfdcan3, VESC_CHASSIS_RF_ID, VESC_Parameter.Pole_Pairs, VESC_Parameter.Gearbox_Rate, VESC_Parameter.ERPM_Max, VESC_Parameter.Current_Max, VESC_Parameter.Current_Brake_Max);

    VESC_Chassis_R.Set_Motor_Enable(false);
    VESC_Chassis_LF.Set_Motor_Enable(false);
    VESC_Chassis_RF.Set_Motor_Enable(false);
}

/**
 * @brief 绑定已配置的天空块电机，供点动与自动控制共用。
 * @param Parameter 依电机ID 0x01～0x08排列的回读量程和实测行程
 * @note Task_Init 在启动CAN2之前调用，电机默认失能。
 */
void Motor_Sky_Block_Init(const Struct_Sky_Block_Motor_Parameter (&Parameter)[SKY_BLOCK_MOTOR_COUNT])
{
    for (uint8_t i = 0U; i < SKY_BLOCK_MOTOR_COUNT; i++)
    {
        const auto &param = Parameter[i];
        auto &travel = Motor_Travel[i];
        travel = {};
        if (param.Master_ID > 0xffU ||
            !isfinite(param.Angle_Max) || !isfinite(param.Omega_Max) || !isfinite(param.Torque_Max) ||
            !isfinite(param.Travel_Min_Deg) || !isfinite(param.Travel_Max_Deg) ||
            param.Angle_Max <= 0.0f || param.Omega_Max <= 0.0f || param.Torque_Max <= 0.0f)
        {
            continue;
        }
        uint8_t master_count = 0U;
        for (const auto &other : Parameter)
        {
            if (other.Master_ID == param.Master_ID) { master_count++; }
        }
        if (master_count != 1U) { continue; }

        // 行程取机械实测与协议反馈量程的交集，0x03和0x07额外受线束±200°约束。
        const float angle_limit = (i == 2U || i == 6U) ? fminf(param.Angle_Max, TOP_TRAVEL_RAD) : param.Angle_Max;
        travel.Min_Rad = fmaxf(param.Travel_Min_Deg * DEG_TO_RAD, -angle_limit);
        travel.Max_Rad = fminf(param.Travel_Max_Deg * DEG_TO_RAD, angle_limit);
        if (travel.Min_Rad >= travel.Max_Rad) { continue; }

        travel.Master_ID = static_cast<uint8_t>(param.Master_ID);
        travel.Max_Omega_Rad_S = param.Omega_Max;
        DM_Sky_Block[i].Init(&hfdcan2, travel.Master_ID, i + 1U, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA,
                             param.Angle_Max, param.Omega_Max, param.Torque_Max);
        travel.Configured = true;
    }
}

const Struct_Motor_Travel &Sky_Block_Motor_Get_Travel(uint8_t Index)
{
    return Motor_Travel[Index];
}

bool Sky_Block_Motor_Angle_In_Range(uint8_t Index, float Angle_Rad)
{
    const auto &travel = Motor_Travel[Index];
    return travel.Configured && Angle_Rad >= travel.Min_Rad && Angle_Rad <= travel.Max_Rad;
}

/**
 * @brief 确认电机反馈角在有效行程内，拒绝已越过反馈回绕点的位置。
 * @param Index CAN电机ID减1，范围0～7
 * @return true表示已取得范围内的未回绕位置，反馈时效由调用方检查。
 */
bool Sky_Block_Motor_Feedback_In_Range(uint8_t Index)
{
    const auto &motor = DM_Sky_Block[Index];
    const float angle = motor.Get_Now_Angle();
    return motor.Get_Total_Angle_Initialized() && Sky_Block_Motor_Angle_In_Range(Index, angle) &&
           fabsf(angle - motor.Get_Now_Total_Angle()) <= FEEDBACK_WRAP_TOL_RAD;
}

/**
 * @brief 校验CAN2反馈的帧类型、电机ID与Master ID后交给对应达妙电机解析。
 * @param Header CAN2接收帧头
 * @param Buffer CAN2接收缓冲区，首字节低四位为电机ID
 * @param Rx_Tick 本帧接收时刻，ms
 */
void Sky_Block_Motor_CAN_RxCpltCallback(const FDCAN_RxHeaderTypeDef &Header, const uint8_t *Buffer, uint32_t Rx_Tick)
{
    if (Header.IdType != FDCAN_STANDARD_ID || Header.RxFrameType != FDCAN_DATA_FRAME || Header.DataLength != FDCAN_DLC_BYTES_8) { return; }
    const uint8_t id = Buffer[0] & 0x0fU;
    if (id == 0U || id > SKY_BLOCK_MOTOR_COUNT) { return; }
    const uint8_t index = id - 1U;
    if (!Motor_Travel[index].Configured || Header.Identifier != Motor_Travel[index].Master_ID) { return; }

    DM_Sky_Block[index].CAN_RxCpltCallback();
    Motor_Travel[index].Last_Rx_Tick = Rx_Tick;
}

/**
 * @brief 初始化CAN1取球两轴和塔基四连杆驱动，保留失能状态。
 * @param Parameter 按节点0x04～0x06填写的实机参数
 * @note 在启动CAN前调用。反馈ID须与同总线的底盘和其他机构电机区分。
 */
void Motor_Mechanism_Init(const Struct_Mechanism_Motor_Parameter (&Parameter)[MECHANISM_MOTOR_COUNT])
{
    for (uint8_t i = 0U; i < MECHANISM_MOTOR_COUNT; i++)
    {
        auto &axis = Mechanism_Motor[i];
        axis = {};
        const auto &p = Parameter[i];
        if (!p.Angle_Omega_Confirmed || p.Master_ID > 0xffU ||
            p.Master_ID == DM_CHASSIS_R_MASTER_ID || p.Master_ID == DM_CHASSIS_LF_MASTER_ID || p.Master_ID == DM_CHASSIS_RF_MASTER_ID ||
            !isfinite(p.Angle_Max) || p.Angle_Max <= 0.0f || !isfinite(p.Omega_Max) || p.Omega_Max <= 0.0f ||
            !isfinite(p.Torque_Max) || p.Torque_Max <= 0.0f || !isfinite(p.Travel_Min_Deg) || !isfinite(p.Travel_Max_Deg) ||
            !isfinite(p.Speed_Max_Rad_S) || p.Speed_Max_Rad_S <= 0.0f || p.Speed_Max_Rad_S > p.Omega_Max)
        {
            continue;
        }
        uint8_t master_count = 0U;
        for (const auto &other : Parameter)
        {
            if (other.Master_ID == p.Master_ID) { master_count++; }
        }
        if (master_count != 1U) { continue; }

        auto &travel = axis.Travel;
        travel.Min_Rad = fmaxf(p.Travel_Min_Deg * DEG_TO_RAD, -p.Angle_Max);
        travel.Max_Rad = fminf(p.Travel_Max_Deg * DEG_TO_RAD, p.Angle_Max);
        if (travel.Min_Rad >= travel.Max_Rad) { continue; }
        travel.Master_ID = static_cast<uint8_t>(p.Master_ID);
        travel.Max_Omega_Rad_S = p.Speed_Max_Rad_S;
        Mechanism_Motor_Object[i]->Init(&hfdcan1, travel.Master_ID, DM_BALL_GRIPPER_04_ID + i,
                                      Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, p.Angle_Max, p.Omega_Max, p.Torque_Max);
        travel.Configured = true;
    }
}

/**
 * @brief 从CAN1标准反馈帧分发给取球和塔基电机，并记录接收时刻。
 */
void Mechanism_Motor_CAN_RxCpltCallback(const FDCAN_RxHeaderTypeDef &Header, const uint8_t *Buffer, uint32_t Rx_Tick)
{
    if (Header.IdType != FDCAN_STANDARD_ID || Header.RxFrameType != FDCAN_DATA_FRAME || Header.DataLength != FDCAN_DLC_BYTES_8) { return; }
    const uint8_t id = Buffer[0] & 0x0fU;
    if (id < DM_BALL_GRIPPER_04_ID || id > DM_TOWER_BASE_ID) { return; }
    const uint8_t i = id - DM_BALL_GRIPPER_04_ID;
    auto &travel = Mechanism_Motor[i].Travel;
    if (!travel.Configured || travel.Master_ID != Header.Identifier) { return; }
    Mechanism_Motor_Object[i]->CAN_RxCpltCallback();
    travel.Last_Rx_Tick = Rx_Tick;
}

static void Mechanism_Motor_Disable(uint8_t Index)
{
    auto &axis = Mechanism_Motor[Index];
    if (axis.Status == Mechanism_Motor_DISABLED) { return; }
    auto &motor = *Mechanism_Motor_Object[Index];
    motor.Set_Control_Omega(0.0f);
    motor.CAN_Send_Exit();
    axis.Status = Mechanism_Motor_DISABLED;
}

/**
 * @brief 申请一轴使能，先取得失能位置，再以该角度等待使能确认。
 * @return true表示请求已受理，握手完成前不能提交目标。
 */
/**
 * @brief 提交指定电机的使能或失能请求，前台周期处理握手。
 */
bool Mechanism_Motor_Set_Enable(uint8_t Motor_ID, bool Enable, uint32_t Now)
{
    if (Motor_ID < DM_BALL_GRIPPER_04_ID || Motor_ID > DM_TOWER_BASE_ID) { return false; }
    const uint8_t i = Motor_ID - DM_BALL_GRIPPER_04_ID;
    auto &axis = Mechanism_Motor[i];
    if (!axis.Travel.Configured) { return false; }
    if (!Enable)
    {
        Mechanism_Motor_Disable(i);
        return true;
    }
    if (axis.Status != Mechanism_Motor_DISABLED) { return true; }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    auto &motor = *Mechanism_Motor_Object[i];
    axis.Rx_Barrier = motor.Get_Rx_Update_Count();
    axis.Command_Tick = Now;
    motor.CAN_Send_Exit();
    axis.Status = Mechanism_Motor_WAIT_DISABLE;
    __set_PRIMASK(primask);
    return true;
}

/**
 * @brief 写入电机绝对目标角与正的限速，均以驱动器输出轴为准。
 * @return true表示驱动器已确认使能，且目标角和速度均在已配置范围内。
 */
/**
 * @brief 暂存通过行程和限速校验的目标，由10ms前台任务下发。
 * @param Motor_ID CAN1电机ID，0x04～0x06
 * @param Angle_Rad 电机相对已保存零点的绝对角，rad
 * @param Speed_Rad_S 驱动器位置速度模式的正限速，rad/s
 * @return true表示已受理目标。
 */
bool Mechanism_Motor_Set_Target(uint8_t Motor_ID, float Angle_Rad, float Speed_Rad_S)
{
    if (Motor_ID < DM_BALL_GRIPPER_04_ID || Motor_ID > DM_TOWER_BASE_ID) { return false; }
    const uint8_t i = Motor_ID - DM_BALL_GRIPPER_04_ID;
    const auto &axis = Mechanism_Motor[i];
    const auto &travel = axis.Travel;
    if (axis.Status != Mechanism_Motor_ENABLED ||
        !(Angle_Rad >= travel.Min_Rad && Angle_Rad <= travel.Max_Rad) ||
        !(Speed_Rad_S > 0.0f && Speed_Rad_S <= travel.Max_Omega_Rad_S))
    {
        return false;
    }
    auto &motor = *Mechanism_Motor_Object[i];
    motor.Set_Control_Angle(Angle_Rad);
    motor.Set_Control_Omega(Speed_Rad_S);
    return true;
}

static void Mechanism_Motor_Update(uint8_t Index, uint32_t Now)
{
    auto &axis = Mechanism_Motor[Index];
    const auto &travel = axis.Travel;
    auto &motor = *Mechanism_Motor_Object[Index];
    const uint32_t rx_count = motor.Get_Rx_Update_Count();
    if (axis.Status != Mechanism_Motor_ENABLED)
    {
        if (Now - axis.Command_Tick >= MECHANISM_HANDSHAKE_TIMEOUT_MS)
        {
            Mechanism_Motor_Disable(Index);
            return;
        }
        if (rx_count == axis.Rx_Barrier) { return; }
    }
    const auto status = motor.Get_Control_Status();
    const float angle = motor.Get_Now_Angle();
    if (Now - travel.Last_Rx_Tick >= MECHANISM_FEEDBACK_TIMEOUT_MS ||
        !motor.Get_Total_Angle_Initialized() || !(angle >= travel.Min_Rad && angle <= travel.Max_Rad) ||
        !(fabsf(angle - motor.Get_Now_Total_Angle()) <= FEEDBACK_WRAP_TOL_RAD) ||
        (status != Motor_DM_Control_Status_DISABLE && status != Motor_DM_Control_Status_ENABLE))
    {
        Mechanism_Motor_Disable(Index);
        return;
    }
    if (axis.Status == Mechanism_Motor_WAIT_DISABLE)
    {
        if (status != Motor_DM_Control_Status_DISABLE) { return; }
        motor.Set_Control_Angle(angle);
        motor.Set_Control_Omega(travel.Max_Omega_Rad_S);
        axis.Rx_Barrier = rx_count;
        axis.Command_Tick = Now;
        motor.CAN_Send_Enter();
        axis.Status = Mechanism_Motor_WAIT_ENABLE;
        return;
    }
    if (axis.Status == Mechanism_Motor_WAIT_ENABLE)
    {
        if (status != Motor_DM_Control_Status_ENABLE) { return; }
        // 以使能确认帧的位置保持，避免把握手期间的外力位移当作目标。
        motor.Set_Control_Angle(angle);
        axis.Status = Mechanism_Motor_ENABLED;
    }
    if (status != Motor_DM_Control_Status_ENABLE)
    {
        Mechanism_Motor_Disable(Index);
        return;
    }
    motor.TIM_Send_PeriodElapsedCallback();
}

/**
 * @brief 前台每10ms推进握手并下发位置速度帧，遥控撤销或反馈异常时失能。
 */
void Mechanism_Motor_10ms_PeriodElapsedCallback(bool Remote_Allowed, uint32_t Now)
{
    for (uint8_t i = 0U; i < MECHANISM_MOTOR_COUNT; i++)
    {
        if (Mechanism_Motor[i].Status == Mechanism_Motor_DISABLED) { continue; }
        // 避免校验与发送之间CAN反馈改变状态，触发驱动的自动重试。
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (Remote_Allowed) { Mechanism_Motor_Update(i, Now); }
        else { Mechanism_Motor_Disable(i); }
        __set_PRIMASK(primask);
    }
}
