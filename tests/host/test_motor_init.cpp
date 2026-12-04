#include "test_assert.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "fdcan.h"

FDCAN_HandleTypeDef hfdcan1{FDCAN1};
FDCAN_HandleTypeDef hfdcan2{FDCAN2};
FDCAN_HandleTypeDef hfdcan3{FDCAN3};
int fake_sequence = 0;

namespace
{
void Assert_Swerve_Motor(const Class_Motor_DM_Normal &motor, const std::uint8_t master_id, const std::uint8_t motor_id)
{
    const Fake_Motor_State &state = motor.Get_Fake_State();
    assert(state.can_handler == &hfdcan1);
    assert(state.init_rx_id == master_id);
    assert(state.init_tx_id == motor_id);
    assert(state.method == Motor_DM_Control_Method_NORMAL_MIT);
    assert(state.angle_max == 12.566f);
    assert(state.omega_max == 50.0f);
    assert(state.torque_max == 5.0f);
    assert(state.control_angle == 0.0f);
    assert(state.control_omega == 0.0f);
    assert(state.control_torque == 0.0f);
    assert(state.k_p == 1.0f);
    assert(state.k_d == 0.10f);
    assert(!state.motor_enable);
    assert(state.enter_count == 0);
}

void Assert_VESC_Motor(const Class_Motor_VESC &motor, const std::uint8_t vesc_id)
{
    const Fake_VESC_State &state = motor.Get_Fake_State();
    assert(state.can_handler == &hfdcan3);
    assert(state.vesc_id == vesc_id);
    assert(state.pole_pairs == 21U);
    assert(state.gearbox_rate == 1.0f);
    assert(state.erpm_max == 30240);
    assert(state.current_max == 5.0f);
    assert(state.current_brake_max == 5.0f);
    assert(state.control_method == Motor_VESC_Control_Method_RPM);
    assert(state.status == Motor_VESC_Status_DISABLE);
    assert(!state.motor_enable);
    assert(state.control_erpm == 0);
    assert(state.control_omega == 0.0f);
}

void Test_Three_DM3507_Initialization_Contract()
{
    fake_sequence = 0;
    Fake_DM_Init_Count = 0U;
    Fake_VESC_Init_Count = 0U;
    Motor_Init();
    assert(Fake_VESC_Init_Count == 3U); // 只初始化ID1~3。
    assert(Fake_DM_Init_Count == 3U); // 三舵轮底盘只初始化三台DM3507

    assert(DM_CHASSIS_R_MASTER_ID == 0x11U);
    assert(DM_CHASSIS_LF_MASTER_ID == 0x22U);
    assert(DM_CHASSIS_RF_MASTER_ID == 0x33U);
    Assert_Swerve_Motor(DM_Chassis_R, 0x11U, 0x01U);
    Assert_Swerve_Motor(DM_Chassis_LF, 0x22U, 0x02U);
    Assert_Swerve_Motor(DM_Chassis_RF, 0x33U, 0x03U);

    Assert_VESC_Motor(VESC_Chassis_R, 1U);
    Assert_VESC_Motor(VESC_Chassis_LF, 2U);
    Assert_VESC_Motor(VESC_Chassis_RF, 3U);
}

void Test_Motor_Init_Applies_Sky_Block_Configuration()
{
    // 临时配置一轴，验证总入口会重新装载工程的默认配置。
    Struct_Sky_Block_Motor_Parameter parameters[SKY_BLOCK_MOTOR_COUNT]{};
    parameters[2] = {0x33U, 12.566f, 50.0f, 10.0f, -250.0f, 250.0f};
    Motor_Sky_Block_Init(parameters);
    assert(Sky_Block_Motor_Angle_In_Range(2U, 0.0f));

    Motor_Init();
    assert(!Sky_Block_Motor_Get_Travel(2U).Configured);
    assert(!Sky_Block_Motor_Angle_In_Range(2U, 0.0f));
}

}

int main()
{
    Test_Three_DM3507_Initialization_Contract();
    Test_Motor_Init_Applies_Sky_Block_Configuration();
    return 0;
}
