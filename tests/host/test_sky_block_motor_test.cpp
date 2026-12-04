#include "test_assert.h"
#include "3_Module/Sky_Block/mod_sky_block_motor_test.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "4_Task/tsk_remote/tsk_remote.h"

#include <cmath>

FDCAN_HandleTypeDef hfdcan1{FDCAN1};
FDCAN_HandleTypeDef hfdcan2{FDCAN2};
FDCAN_HandleTypeDef hfdcan3{FDCAN3};
Struct_Remote_Chassis_Command Remote_Chassis_Command{};
int fake_sequence = 0;
static uint32_t Tick = 0U;

uint32_t HAL_GetTick() { return Tick; }
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState) {}

static float Rad(float Deg) { return Deg * 0.01745329252f; }

static Fake_Motor_State &Axis(uint8_t ID) { return *Fake_DM_CAN2_State[ID]; }

using Motor_Test = bool (*)(float);
static const Motor_Test Motor_Test_By_ID[] = {
    Sky_Block_Motor_Test_Left_Elbow, Sky_Block_Motor_Test_Left_Shoulder,
    Sky_Block_Motor_Test_Left_Upper, Sky_Block_Motor_Test_Left_Wrist,
    Sky_Block_Motor_Test_Right_Elbow, Sky_Block_Motor_Test_Right_Shoulder,
    Sky_Block_Motor_Test_Right_Upper, Sky_Block_Motor_Test_Right_Wrist,
};

static void Feedback(uint8_t ID, float Deg, Enum_Motor_DM_Control_Status_Normal Status, float Turns_Deg = 0.0f, uint32_t Length = FDCAN_DLC_BYTES_8)
{
    auto &state = Axis(ID);
    state.now_angle = Rad(Deg);
    state.now_total_angle = Rad(Deg + Turns_Deg);
    state.total_angle_initialized = true;
    state.control_status = Status;
    FDCAN_RxHeaderTypeDef header{};
    header.Identifier = state.init_rx_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.RxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = Length;
    uint8_t data[8] = {ID};
    Sky_Block_Motor_CAN_RxCpltCallback(header, data, Tick);
}

static void Run_Tick(uint32_t Elapsed_MS = 10U)
{
    Tick += Elapsed_MS;
    Sky_Block_Motor_Test_10ms_PeriodElapsedCallback();
}

static void Prepare(bool All = false)
{
    for (auto *state : Fake_DM_CAN2_State)
    {
        if (state != nullptr) { *state = {}; }
    }
    Tick = 0U;
    Remote_Chassis_Command.Online = 1U;
    Remote_Chassis_Command.Mode = REMOTE_MODE_DEBUG;
    Remote_Chassis_Command.Motor_Enable = 1U;
    Struct_Sky_Block_Motor_Parameter params[SKY_BLOCK_MOTOR_COUNT]{};
    if (All)
    {
        for (uint8_t i = 0U; i < SKY_BLOCK_MOTOR_COUNT; i++)
        {
            params[i] = {static_cast<uint16_t>(0x31U + i), 12.566f, 50.0f, 10.0f, -250.0f, 250.0f};
        }
    }
    params[2] = {0x33U, 12.566f, 50.0f, 10.0f, -250.0f, 250.0f};
    params[3] = {0x34U, 12.566f, 50.0f, 5.0f, -15.0f, 15.0f};
    params[6] = {0x37U, 12.566f, 50.0f, 10.0f, -250.0f, 250.0f};
    Motor_Sky_Block_Init(params);
}

static void Assert_Limit(uint8_t ID, float Position_Deg, float Delta_Deg, float Turns_Deg = 0.0f)
{
    assert(Motor_Test_By_ID[ID - 1U](Delta_Deg));
    Feedback(ID, Position_Deg, Motor_DM_Control_Status_DISABLE, Turns_Deg);
    Run_Tick();
    assert(Sky_Block_Motor_Test_Get_Status() == Sky_Block_Motor_Test_Status_FAULT);
    assert(Axis(ID).enter_count == 0 && Axis(ID).send_count == 0);
}

int main()
{
    Prepare();
    auto &axis = Axis(3U);
    assert(axis.can_handler == &hfdcan2 && axis.init_tx_id == 3U && axis.init_rx_id == 0x33U);
    assert(axis.method == Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA && !axis.motor_enable);
    Run_Tick();
    assert(axis.enter_count == 0 && axis.exit_count == 0 && axis.send_count == 0);
    assert(!Sky_Block_Motor_Test_Left_Shoulder(3.0f));
    assert(!Sky_Block_Motor_Test_Left_Upper(5.1f));
    assert(!Sky_Block_Motor_Test_Left_Upper(NAN));
    Remote_Chassis_Command.Motor_Enable = 0U;
    assert(!Sky_Block_Motor_Test_Left_Upper(3.0f));
    Remote_Chassis_Command.Motor_Enable = 1U;

    Feedback(3U, 170.0f, Motor_DM_Control_Status_DISABLE);
    assert(Sky_Block_Motor_Test_Left_Upper(3.0f));
    assert(Sky_Block_Motor_Test_Is_Active());
    assert(!Sky_Block_Motor_Test_Left_Wrist(3.0f));
    assert(axis.exit_count == 1 && axis.enter_count == 0);
    Feedback(3U, 170.0f, Motor_DM_Control_Status_DISABLE, 0.0f, FDCAN_DLC_BYTES_7);
    Run_Tick();
    assert(axis.enter_count == 0);
    Feedback(3U, 170.0f, Motor_DM_Control_Status_DISABLE);
    Run_Tick();
    assert(axis.enter_count == 1 && axis.send_count == 0);
    Run_Tick();
    assert(axis.enter_count == 1 && axis.send_count == 0);
    Feedback(3U, 170.0f, Motor_DM_Control_Status_ENABLE);
    Run_Tick();
    assert(axis.send_count == 1 && fabsf(axis.control_angle - Rad(173.0f)) < 0.00001f);
    assert(axis.control_omega > 0.0f && axis.control_omega <= 0.1f);
    assert(Axis(4U).enter_count == 0 && Axis(4U).send_count == 0);
    Feedback(3U, 173.0f, Motor_DM_Control_Status_ENABLE);
    Run_Tick();
    assert(Sky_Block_Motor_Test_Get_Status() == Sky_Block_Motor_Test_Status_DONE);
    assert(!axis.motor_enable && axis.exit_count == 2 && axis.control_omega == 0.0f);

    Prepare();
    Assert_Limit(3U, 198.0f, 3.0f);
    Assert_Limit(3U, -198.0f, -3.0f);
    Assert_Limit(3U, 201.0f, -3.0f);
    Assert_Limit(3U, 0.0f, 3.0f, 1440.0f);
    Assert_Limit(4U, 14.0f, 3.0f);
    Assert_Limit(7U, 198.0f, 3.0f);

    assert(Sky_Block_Motor_Test_Left_Upper(-3.0f));
    Feedback(3U, 199.0f, Motor_DM_Control_Status_DISABLE);
    Run_Tick();
    Feedback(3U, 199.0f, Motor_DM_Control_Status_ENABLE);
    Run_Tick();
    assert(axis.send_count == 1 && fabsf(axis.control_angle - Rad(196.0f)) < 0.00001f);
    Run_Tick(100U);
    assert(Sky_Block_Motor_Test_Get_Status() == Sky_Block_Motor_Test_Status_FAULT);
    assert(axis.enter_count == 1 && axis.send_count == 1 && !axis.motor_enable);

    Prepare();
    assert(Sky_Block_Motor_Test_Left_Upper(3.0f));
    Run_Tick(300U);
    assert(Sky_Block_Motor_Test_Get_Status() == Sky_Block_Motor_Test_Status_FAULT);
    assert(axis.enter_count == 0 && axis.send_count == 0);

    assert(Sky_Block_Motor_Test_Left_Upper(3.0f));
    Feedback(3U, 0.0f, Motor_DM_Control_Status_DISABLE);
    Run_Tick();
    Feedback(3U, 0.0f, Motor_DM_Control_Status_ENABLE);
    Run_Tick();
    Remote_Chassis_Command.Motor_Enable = 0U;
    Run_Tick();
    assert(!axis.motor_enable && axis.send_count == 1);
    assert(Sky_Block_Motor_Test_Get_Status() == Sky_Block_Motor_Test_Status_STOPPED);

    for (uint8_t tested_id = 1U; tested_id <= SKY_BLOCK_MOTOR_COUNT; tested_id++)
    {
        Prepare(true);
        assert(Motor_Test_By_ID[tested_id - 1U](3.0f));
        Feedback(tested_id, 0.0f, Motor_DM_Control_Status_DISABLE);
        Run_Tick();
        Feedback(tested_id, 0.0f, Motor_DM_Control_Status_ENABLE);
        Run_Tick();
        for (uint8_t id = 1U; id <= SKY_BLOCK_MOTOR_COUNT; id++)
        {
            const int selected = id == tested_id ? 1 : 0;
            assert(Axis(id).init_tx_id == id && Axis(id).can_handler == &hfdcan2);
            assert(Axis(id).exit_count == selected && Axis(id).enter_count == selected && Axis(id).send_count == selected);
        }
        Sky_Block_Motor_Test_Stop();
    }
}
