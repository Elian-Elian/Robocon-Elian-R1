/**
 * @file motor_init.h
 * @brief 电机对象和初始化配置
 * @version 0.1
 * @date 2026-10-05 0.1 新建文档
 *
 * @note 电机绑定与初值：集中定义DM、VESC对象及CAN节点参数。
 * @note Task_Init通过Motor_Init统一初始化底盘和机械臂电机，默认保持失能。
 * @note 底盘参数见本头文件，机械臂逐轴参数见motor_init.cpp。
 */

#ifndef MOTOR_INIT_H
#define MOTOR_INIT_H

/* Includes ------------------------------------------------------------------*/

#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"
#include "2_Device/Motor/Motor_VESC/dvc_motor_vesc.h"
#include "fdcan.h"

/* Exported macros -----------------------------------------------------------*/

// CAN1 反馈 ID：0x11 已回读；0x22、0x33 沿用工程配置，接线前逐台核对。
#define DM_CHASSIS_R_MASTER_ID 0x11
#define DM_CHASSIS_LF_MASTER_ID 0x22
#define DM_CHASSIS_RF_MASTER_ID 0x33

// 底盘达妙DM3507电机ID
#define DM_CHASSIS_R_MOTOR_ID 0x01
#define DM_CHASSIS_LF_MOTOR_ID 0x02
#define DM_CHASSIS_RF_MOTOR_ID 0x03

// DM3507 MIT协议量程
#define DM_CHASSIS_ANGLE_MAX 12.566f
#define DM_CHASSIS_OMEGA_MAX 50.0f
#define DM_CHASSIS_TORQUE_MAX 5.0f

// DM3507 MIT舵向初始参数，后续可通过USART9在RAM中调整
#define DM_CHASSIS_MIT_K_P_DEFAULT 1.0f
#define DM_CHASSIS_MIT_K_D_DEFAULT 0.10f
#define DM_CHASSIS_MIT_TORQUE_DEFAULT 0.0f

// 底盘VESC节点ID（后中R=1, 左前LF=2, 右前RF=3）
#define VESC_CHASSIS_R_ID 1U
#define VESC_CHASSIS_LF_ID 2U
#define VESC_CHASSIS_RF_ID 3U

constexpr uint8_t SKY_BLOCK_MOTOR_COUNT = 8U;

#define DM_BALL_GRIPPER_04_ID 0x04U
#define DM_BALL_GRIPPER_05_ID 0x05U
#define DM_TOWER_BASE_ID 0x06U
constexpr uint8_t MECHANISM_MOTOR_COUNT = 3U;

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 三个DM3507共用的MIT协议量程和初值, 轮组ID沿用上方定义
 */
struct Struct_Motor_DM_Init_Parameter
{
    float Angle_Max = DM_CHASSIS_ANGLE_MAX;                    // 位置协议范围, ±rad
    float Omega_Max = DM_CHASSIS_OMEGA_MAX;                    // 速度协议范围, ±rad/s
    float Torque_Max = DM_CHASSIS_TORQUE_MAX;                  // 转矩协议范围, ±N·m
    float K_P = DM_CHASSIS_MIT_K_P_DEFAULT;                    // 初始位置增益
    float K_D = DM_CHASSIS_MIT_K_D_DEFAULT;                    // 初始速度阻尼
    float Torque_Feedforward = DM_CHASSIS_MIT_TORQUE_DEFAULT;  // 初始前馈转矩, N·m
};

/**
 * @brief U8 KV100的STM32侧VESC驱动初始化配置, 不改写VESC内部Flash参数
 * @note 21极对、1440机械rpm对应30240 ERPM；按102 mm轮径折合约7.69 m/s。
 * @note 实际车速取决于待实测轮径、传动及电调配置; 不随遥控挡位擅自提高电机限幅
 */
struct Struct_Motor_VESC_Init_Parameter
{
    uint8_t Pole_Pairs = 21U;        // 电机极对数
    float Gearbox_Rate = 1.0f;       // 驱动内转速换算比
    int32_t ERPM_Max = 30240;        // STM32侧目标电转速限幅, ERPM
    float Current_Max = 5.0f;        // STM32侧电流命令限幅, A
    float Current_Brake_Max = 5.0f;  // STM32侧制动电流命令限幅, A
};

/**
 * @brief CAN2单轴配置，协议量程以驱动器回读为准。
 * @note Travel_Min_Deg和Travel_Max_Deg填写机械实测行程，供点动与自动控制共用。
 */
struct Struct_Sky_Block_Motor_Parameter
{
    uint16_t Master_ID = 0x100U; // 逐轴回读，0x100 表示尚未配置
    float Angle_Max = 0.0f;     // PMAX，rad
    float Omega_Max = 0.0f;     // VMAX，rad/s
    float Torque_Max = 0.0f;    // TMAX，N·m
    float Travel_Min_Deg = 0.0f; // 实测允许范围，电机输出轴相对已保存零位
    float Travel_Max_Deg = 0.0f;
};

/**
 * @brief 由逐轴配置换算出的运行限位和最近一次有效反馈时间。
 */
struct Struct_Motor_Travel
{
    bool Configured;
    uint8_t Master_ID;
    float Min_Rad;
    float Max_Rad;
    float Max_Omega_Rad_S;
    volatile uint32_t Last_Rx_Tick; // CAN接收回调更新，前台读取，ms
};

/**
 * @brief CAN1取球和塔基电机的协议参数及实测运行范围。
 */
struct Struct_Mechanism_Motor_Parameter
{
    uint16_t Master_ID = 0x100U;     // 反馈ID，0x100表示尚未回读
    float Angle_Max = 0.0f;         // PMAX，rad
    float Omega_Max = 0.0f;         // VMAX，rad/s
    float Torque_Max = 0.0f;        // TMAX，N·m
    float Travel_Min_Deg = 0.0f;    // 相对驱动器已保存零位的电机行程，°
    float Travel_Max_Deg = 0.0f;
    float Speed_Max_Rad_S = 0.0f;   // 实测机构安全速度上限，rad/s
    bool Angle_Omega_Confirmed = false; // 回读驱动器位置速度模式后置true
};

/* Exported variables --------------------------------------------------------*/

// 底盘达妙DM3507舵向电机
extern Class_Motor_DM_Normal DM_Chassis_R;
extern Class_Motor_DM_Normal DM_Chassis_LF;
extern Class_Motor_DM_Normal DM_Chassis_RF;

// 舵轮底盘行进电机VESC
extern Class_Motor_VESC VESC_Chassis_R;
extern Class_Motor_VESC VESC_Chassis_LF;
extern Class_Motor_VESC VESC_Chassis_RF;

// CAN2 天空块机械臂，数组下标为电机 ID 减 1
extern Class_Motor_DM_Normal DM_Sky_Block[SKY_BLOCK_MOTOR_COUNT];
extern const Struct_Sky_Block_Motor_Parameter Sky_Block_Motor_Parameter[SKY_BLOCK_MOTOR_COUNT];

// CAN1 取球与取塔基机构
extern Class_Motor_DM_Normal DM_Ball_Gripper_04;
extern Class_Motor_DM_Normal DM_Ball_Gripper_05;
extern Class_Motor_DM_Normal DM_Tower_Base;
extern const Struct_Mechanism_Motor_Parameter Mechanism_Motor_Parameter[MECHANISM_MOTOR_COUNT];

/* Exported function declarations --------------------------------------------*/

void Motor_Init();
void Motor_Sky_Block_Init(const Struct_Sky_Block_Motor_Parameter (&Parameter)[SKY_BLOCK_MOTOR_COUNT] = Sky_Block_Motor_Parameter);
void Sky_Block_Motor_CAN_RxCpltCallback(const FDCAN_RxHeaderTypeDef &Header, const uint8_t *Buffer, uint32_t Rx_Tick);
const Struct_Motor_Travel &Sky_Block_Motor_Get_Travel(uint8_t Index);
bool Sky_Block_Motor_Feedback_In_Range(uint8_t Index);
bool Sky_Block_Motor_Angle_In_Range(uint8_t Index, float Angle_Rad);

void Motor_Mechanism_Init(const Struct_Mechanism_Motor_Parameter (&Parameter)[MECHANISM_MOTOR_COUNT]);
void Mechanism_Motor_CAN_RxCpltCallback(const FDCAN_RxHeaderTypeDef &Header, const uint8_t *Buffer, uint32_t Rx_Tick);
bool Mechanism_Motor_Set_Enable(uint8_t Motor_ID, bool Enable, uint32_t Now);
bool Mechanism_Motor_Set_Target(uint8_t Motor_ID, float Angle_Rad, float Speed_Rad_S);
void Mechanism_Motor_10ms_PeriodElapsedCallback(bool Remote_Allowed, uint32_t Now);

#endif
