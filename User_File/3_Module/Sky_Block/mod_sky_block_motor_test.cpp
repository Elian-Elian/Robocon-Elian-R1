/**
 * @file mod_sky_block_motor_test.cpp
 * @brief R1双臂CAN2位置速度模式单轴点动
 * @note 前台每10ms调用，遥控在线、DEBUG页且总使能有效时才允许点动。
 * @note 电机使用驱动器保存的零位，点动不改零位，不跨反馈回绕点。
 */

/* Includes ------------------------------------------------------------------*/

#include "mod_sky_block_motor_test.h"
#include "mod_sky_block_arm.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "4_Task/tsk_remote/tsk_remote.h"

#include <math.h>

/* Private variables ---------------------------------------------------------*/

static constexpr float DEG_TO_RAD = 0.01745329252f;
static constexpr float TEST_MAX_STEP_DEG = 5.0f;
static constexpr float TEST_MAX_OMEGA_RAD_S = 0.1f;
static constexpr float ANGLE_TOL_RAD = 0.3f * DEG_TO_RAD;
static constexpr float STOP_OMEGA_RAD_S = 0.05f;
static constexpr uint32_t HANDSHAKE_TIMEOUT_MS = 300U;
static constexpr uint32_t FEEDBACK_TIMEOUT_MS = 100U;
static constexpr uint32_t MOTION_TIMEOUT_MS = 3000U;

static volatile Enum_Sky_Block_Motor_Test_Status Test_Status = Sky_Block_Motor_Test_Status_IDLE;
static volatile uint8_t Test_Index;
static uint32_t State_Start_Tick;
static uint32_t Rx_Barrier; // 每次发送失能或使能后，等待新的驱动反馈
static float Delta_Rad;
static float Start_Rad;
static float Target_Rad;

/* Function prototypes -------------------------------------------------------*/

bool Sky_Block_Motor_Test_Is_Active()
{
    const auto status = Test_Status;
    return status == Sky_Block_Motor_Test_Status_WAIT_DISABLE ||
           status == Sky_Block_Motor_Test_Status_WAIT_ENABLE ||
           status == Sky_Block_Motor_Test_Status_RUNNING;
}

Enum_Sky_Block_Motor_Test_Status Sky_Block_Motor_Test_Get_Status()
{
    return Test_Status;
}

static bool Remote_Allows_Test()
{
    const auto &remote = Remote_Chassis_Command;
    return remote.Online != 0U && remote.Mode == REMOTE_MODE_DEBUG && remote.Motor_Enable != 0U;
}

/**
 * @brief 前台发起一次相对点动，返回true表示受理，等待CAN反馈后才会运动。
 * @param Motor_ID CAN节点号0x01～0x08
 * @param Delta_Deg 电机输出轴相对步长，±5°以内
 * @note 自动控制或真空仍占用机械臂时拒绝点动。
 */
static bool Start_Motor_Test(uint8_t Motor_ID, float Delta_Deg)
{
    if (Motor_ID == 0U || Motor_ID > SKY_BLOCK_MOTOR_COUNT || !Sky_Block_Motor_Get_Travel(Motor_ID - 1U).Configured ||
        !isfinite(Delta_Deg) || Delta_Deg == 0.0f || fabsf(Delta_Deg) > TEST_MAX_STEP_DEG ||
        Sky_Block_Motor_Test_Is_Active() || !Sky_Block_Arm_Can_Jog() || !Remote_Allows_Test())
    {
        return false;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Test_Index = Motor_ID - 1U;
    auto &motor = DM_Sky_Block[Test_Index];
    Delta_Rad = Delta_Deg * DEG_TO_RAD;
    State_Start_Tick = HAL_GetTick();
    Rx_Barrier = motor.Get_Rx_Update_Count();
    Test_Status = Sky_Block_Motor_Test_Status_WAIT_DISABLE;
    motor.Set_Control_Omega(0.0f);
    motor.CAN_Send_Exit();
    __set_PRIMASK(primask);
    return true;
}

bool Sky_Block_Motor_Test_Left_Elbow(float Delta_Deg) { return Start_Motor_Test(0x01U, Delta_Deg); }
bool Sky_Block_Motor_Test_Left_Shoulder(float Delta_Deg) { return Start_Motor_Test(0x02U, Delta_Deg); }
bool Sky_Block_Motor_Test_Left_Upper(float Delta_Deg) { return Start_Motor_Test(0x03U, Delta_Deg); }
bool Sky_Block_Motor_Test_Left_Wrist(float Delta_Deg) { return Start_Motor_Test(0x04U, Delta_Deg); }
bool Sky_Block_Motor_Test_Right_Elbow(float Delta_Deg) { return Start_Motor_Test(0x05U, Delta_Deg); }
bool Sky_Block_Motor_Test_Right_Shoulder(float Delta_Deg) { return Start_Motor_Test(0x06U, Delta_Deg); }
bool Sky_Block_Motor_Test_Right_Upper(float Delta_Deg) { return Start_Motor_Test(0x07U, Delta_Deg); }
bool Sky_Block_Motor_Test_Right_Wrist(float Delta_Deg) { return Start_Motor_Test(0x08U, Delta_Deg); }

static void Finish_Test(Enum_Sky_Block_Motor_Test_Status Status)
{
    auto &motor = DM_Sky_Block[Test_Index];
    motor.Set_Control_Omega(0.0f);
    motor.CAN_Send_Exit();
    Test_Status = Status;
}

/**
 * @brief 停止当前单电机点动，并向被测电机发送失能。
 */
void Sky_Block_Motor_Test_Stop()
{
    if (Sky_Block_Motor_Test_Is_Active()) { Finish_Test(Sky_Block_Motor_Test_Status_STOPPED); }
}

static void Update_Test(uint32_t Tick)
{
    auto &motor = DM_Sky_Block[Test_Index];
    const auto &travel = Sky_Block_Motor_Get_Travel(Test_Index);
    const bool running = Test_Status == Sky_Block_Motor_Test_Status_RUNNING;
    const uint32_t timeout = running ? MOTION_TIMEOUT_MS : HANDSHAKE_TIMEOUT_MS;
    if (Tick - State_Start_Tick >= timeout || (running && Tick - travel.Last_Rx_Tick >= FEEDBACK_TIMEOUT_MS))
    {
        Finish_Test(Sky_Block_Motor_Test_Status_FAULT);
        return;
    }
    const uint32_t rx_count = motor.Get_Rx_Update_Count();
    if (rx_count == Rx_Barrier) { return; }
    if (Tick - travel.Last_Rx_Tick >= FEEDBACK_TIMEOUT_MS)
    {
        Finish_Test(Sky_Block_Motor_Test_Status_FAULT);
        return;
    }

    const float angle = motor.Get_Now_Angle();
    const auto status = motor.Get_Control_Status();
    if (!Sky_Block_Motor_Feedback_In_Range(Test_Index))
    {
        Finish_Test(Sky_Block_Motor_Test_Status_FAULT);
        return;
    }
    if (Test_Status == Sky_Block_Motor_Test_Status_WAIT_DISABLE)
    {
        const float target = angle + Delta_Rad;
        if (status != Motor_DM_Control_Status_DISABLE || !Sky_Block_Motor_Angle_In_Range(Test_Index, target))
        {
            Finish_Test(Sky_Block_Motor_Test_Status_FAULT);
            return;
        }
        Start_Rad = angle;
        Target_Rad = target;
        Rx_Barrier = rx_count;
        State_Start_Tick = Tick;
        Test_Status = Sky_Block_Motor_Test_Status_WAIT_ENABLE;
        motor.CAN_Send_Enter();
        return;
    }

    if (status != Motor_DM_Control_Status_ENABLE || (!running && fabsf(angle - Start_Rad) > ANGLE_TOL_RAD))
    {
        Finish_Test(Sky_Block_Motor_Test_Status_FAULT);
        return;
    }
    if (running && fabsf(Target_Rad - angle) <= ANGLE_TOL_RAD && fabsf(motor.Get_Now_Omega()) <= STOP_OMEGA_RAD_S)
    {
        Finish_Test(Sky_Block_Motor_Test_Status_DONE);
        return;
    }
    if (!running)
    {
        Test_Status = Sky_Block_Motor_Test_Status_RUNNING;
        State_Start_Tick = Tick;
        motor.Set_Control_Angle(Target_Rad);
        motor.Set_Control_Omega(fminf(travel.Max_Omega_Rad_S, TEST_MAX_OMEGA_RAD_S));
    }
    motor.TIM_Send_PeriodElapsedCallback();
}

/**
 * @brief 前台每10ms处理反馈握手、单电机点动和到位失能。
 * @note 由Task10ms_Callback在刷新遥控指令后调用。
 */
void Sky_Block_Motor_Test_10ms_PeriodElapsedCallback()
{
    if (!Sky_Block_Motor_Test_Is_Active()) { return; }
    if (!Remote_Allows_Test())
    {
        Sky_Block_Motor_Test_Stop();
        return;
    }

    // 检查到发送期间保持CAN反馈一致，避免DM公共发送函数在状态跳变时重发使能。
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Update_Test(HAL_GetTick());
    __set_PRIMASK(primask);
}
