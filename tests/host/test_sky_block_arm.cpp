#include "test_assert.h"
#include "3_Module/Sky_Block/mod_sky_block_arm.h"
#include "3_Module/Sky_Block/mod_sky_block_motor_test.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "4_Task/tsk_remote/tsk_remote.h"

#include <cmath>

FDCAN_HandleTypeDef hfdcan1{FDCAN1};
FDCAN_HandleTypeDef hfdcan2{FDCAN2};
FDCAN_HandleTypeDef hfdcan3{FDCAN3};
Struct_Remote_Chassis_Command Remote_Chassis_Command{};
int fake_sequence = 0;
static uint32_t Tick;
static GPIO_TypeDef Pump_GPIO;
static bool Pump_On;

uint32_t HAL_GetTick() { return Tick; }
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState State) { Pump_On = State == GPIO_PIN_SET; }

static constexpr auto Left = Sky_Block_Arm_LEFT;
static constexpr float Rad(float Deg) { return Deg * 0.01745329252f; }
static Fake_Motor_State &Axis(uint8_t ID) { return *Fake_DM_CAN2_State[ID]; }

static void Feedback(uint8_t ID)
{
    auto &axis = Axis(ID);
    axis.total_angle_initialized = true;
    axis.control_status = axis.motor_enable ? Motor_DM_Control_Status_ENABLE : Motor_DM_Control_Status_DISABLE;
    if (axis.motor_enable && axis.send_count != 0) { axis.now_angle = axis.control_angle; }
    axis.now_total_angle = axis.now_angle;
    FDCAN_RxHeaderTypeDef header{};
    header.Identifier = axis.init_rx_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.RxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    uint8_t data[8] = {ID};
    Sky_Block_Motor_CAN_RxCpltCallback(header, data, Tick);
}

static void Cycle(uint8_t Last_ID = 4U)
{
    Tick += 10U;
    for (uint8_t id = 1U; id <= Last_ID; id++) { Feedback(id); }
    Sky_Block_Arm_10ms_PeriodElapsedCallback();
}

static void Run_To(Enum_Sky_Block_Arm_Status Status)
{
    for (unsigned i = 0U; i < 3500U && Sky_Block_Arm_Get_Status(Left) != Status; i++) { Cycle(); }
    assert(Sky_Block_Arm_Get_Status(Left) == Status);
}

static void Prepare(float Top_Rad = Rad(30.0f), bool Both = false)
{
    for (auto *axis : Fake_DM_CAN2_State)
    {
        if (axis != nullptr) { *axis = {}; }
    }
    Tick = 0U;
    Remote_Chassis_Command.Online = 1U;
    Remote_Chassis_Command.Mode = REMOTE_MODE_DEBUG;
    Remote_Chassis_Command.Motor_Enable = 1U;
    Struct_Sky_Block_Motor_Parameter motors[SKY_BLOCK_MOTOR_COUNT]{};
    for (uint8_t i = 0U; i < SKY_BLOCK_MOTOR_COUNT; i++) { motors[i] = {uint16_t(0x31U + i), 12.566f, 50.0f, 10.0f, -250.0f, 250.0f}; }
    Motor_Sky_Block_Init(motors);

    Struct_Sky_Block_Arm_Parameter params[2]{};
    auto &left = params[Left];
    left.Calibrated = true;
    left.Shoulder_Direction = 1;
    left.Elbow_Direction = 1;
    left.Elbow_At_Zero_Rad = Rad(60.0f);
    left.Wrist_Pitch_Direction = -1;
    left.Wrist_Flip_Direction = -1;
    left.Upper_Quarter_Direction = 1;
    left.Wrist_Home_Rad = Rad(5.0f);
    left.Fold_Clearance = {{Rad(5.0f), Rad(5.0f), 0.0f, Rad(5.0f)}};
    left.Deploy = {{0.0f, 0.0f, Top_Rad, 0.0f}};
    left.Speed_Rad_S = 3.0f;
    left.Clearance_MM = 15.0f;
    left.Vacuum_Wait_MS = 30U;
    left.Pump_Port = &Pump_GPIO;
    left.Pump_Pin = 1U;
    if (Both)
    {
        auto &right = params[Sky_Block_Arm_RIGHT];
        right = left;
        right.Pump_Pin = 2U;
        right.Upper_Quarter_Direction = -1;
    }
    Sky_Block_Arm_Init(params);
}

static void Enable_And_Home()
{
    assert(!Sky_Block_Arm_Set_Target_Position(Left, 300.0f, 25.0f));
    Axis(1U).now_angle = Rad(10.0f);
    assert(Sky_Block_Arm_Set_Enable(Left, true));
    assert(!Sky_Block_Motor_Test_Left_Wrist(3.0f));
    assert(Axis(1U).enter_count == 0 && Axis(1U).send_count == 0);
    Run_To(Sky_Block_Arm_Status_READY);
    for (uint8_t id = 1U; id <= 3U; id++) { assert(Axis(id).now_angle == 0.0f && Axis(id).motor_enable); }
    assert(std::fabs(Axis(4U).now_angle - Rad(5.0f)) < 0.0001f);
    assert(!Pump_On);
}

static void Assert_Flip(bool (*Pick)(Enum_Sky_Block_Arm, float, float), float Expected_Top_Deg)
{
    Prepare();
    Enable_And_Home();
    assert(Pick(Left, 300.0f, 25.0f));
    Run_To(Sky_Block_Arm_Status_HOLDING);
    assert(Pump_On && std::fabs(Axis(3U).now_angle - Rad(Expected_Top_Deg)) < 0.001f);
    const float wrist_down = 2.0f * (Axis(1U).now_angle + Axis(2U).now_angle);
    assert(std::fabs(Axis(4U).now_angle - (wrist_down - Rad(180.0f))) < 0.001f);
    assert(!Sky_Block_Arm_Set_Target_Position(Left, 300.0f, 40.0f));
}

int main()
{
    Prepare();
    Cycle();
    assert(!Sky_Block_Arm_Set_Enable(Sky_Block_Arm_RIGHT, true));
    assert(Axis(1U).enter_count == 0);
    Enable_And_Home();
    assert(!Sky_Block_Arm_Set_Target_Position(Left, 600.0f, 25.0f));
    assert(Sky_Block_Arm_Set_Target_Position(Left, 300.0f, 25.0f));
    Run_To(Sky_Block_Arm_Status_READY);
    const float shoulder = Axis(2U).now_angle;
    const float forearm = shoulder + Rad(60.0f) + Axis(1U).now_angle;
    assert(std::fabs(280.0f * cosf(shoulder) + 71.5f * cosf(forearm) - 300.0f) < 0.01f);
    assert(std::fabs(280.0f * sinf(shoulder) + 71.5f * sinf(forearm) - 25.0f) < 0.01f);

    Assert_Flip(Sky_Block_Arm_Pick_Wrist_90, 30.0f);
    Assert_Flip(Sky_Block_Arm_Pick_Upper_180, -150.0f);
    Assert_Flip([](Enum_Sky_Block_Arm side, float y, float z) {
        return Sky_Block_Arm_Pick_Upper_90(side, y, z, Sky_Block_Arm_Quarter_UPPER_BLOCK);
    }, 120.0f);
    Assert_Flip([](Enum_Sky_Block_Arm side, float y, float z) {
        return Sky_Block_Arm_Pick_Upper_90(side, y, z, Sky_Block_Arm_Quarter_LOWER_BLOCK);
    }, -60.0f);
    Remote_Chassis_Command.Motor_Enable = 0U;
    Cycle();
    assert(Sky_Block_Arm_Get_Status(Left) == Sky_Block_Arm_Status_DISABLED);
    assert(!Axis(1U).motor_enable && Pump_On);
    assert(Sky_Block_Arm_Release(Left) && !Pump_On);

    Prepare(Rad(140.0f));
    Enable_And_Home();
    assert(!Sky_Block_Arm_Pick_Upper_90(Left, 300.0f, 25.0f, Sky_Block_Arm_Quarter_UPPER_BLOCK));
    assert(!Pump_On && Sky_Block_Arm_Get_Status(Left) == Sky_Block_Arm_Status_READY);
    assert(Sky_Block_Arm_Set_Target_Position(Left, 300.0f, 25.0f));
    for (int i = 0; i < 11; i++) { Cycle(3U); }
    assert(Sky_Block_Arm_Get_Status(Left) == Sky_Block_Arm_Status_FAULT && !Axis(1U).motor_enable);

    Prepare(0.0f, true);
    assert(Sky_Block_Arm_Set_Enable(Left, true));
    assert(Sky_Block_Arm_Set_Enable(Sky_Block_Arm_RIGHT, true));
    for (unsigned i = 0U; i < 200U; i++) { Cycle(8U); }
    assert(Sky_Block_Arm_Get_Status(Left) == Sky_Block_Arm_Status_READY);
    assert(Sky_Block_Arm_Get_Status(Sky_Block_Arm_RIGHT) == Sky_Block_Arm_Status_READY);
    assert(Sky_Block_Arm_Pick_Upper_90(Sky_Block_Arm_RIGHT, 300.0f, 25.0f, Sky_Block_Arm_Quarter_UPPER_BLOCK));
    for (unsigned i = 0U; i < 700U; i++) { Cycle(8U); }
    assert(Sky_Block_Arm_Get_Status(Sky_Block_Arm_RIGHT) == Sky_Block_Arm_Status_HOLDING);
    assert(Axis(3U).now_angle == 0.0f && std::fabs(Axis(7U).now_angle - Rad(-90.0f)) < 0.001f);
    assert(!Sky_Block_Arm_Return_Home(Sky_Block_Arm_RIGHT));
    assert(Sky_Block_Arm_Release(Sky_Block_Arm_RIGHT) && Axis(7U).motor_enable);
    assert(Sky_Block_Arm_Return_Home(Sky_Block_Arm_RIGHT));
    for (unsigned i = 0U; i < 200U; i++) { Cycle(8U); }
    assert(Sky_Block_Arm_Get_Status(Sky_Block_Arm_RIGHT) == Sky_Block_Arm_Status_READY && Axis(7U).now_angle == 0.0f);
}
