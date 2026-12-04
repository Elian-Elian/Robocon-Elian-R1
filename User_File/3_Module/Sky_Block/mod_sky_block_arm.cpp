/**
 * @file mod_sky_block_arm.cpp
 * @brief R1 天空块双臂回零、平面逆解与取块翻转。
 * @note 运动前读回关节角，10ms前台发送达妙位置速度命令。
 */

/* Includes ------------------------------------------------------------------*/

#include "mod_sky_block_arm.h"
#include "mod_sky_block_motor_test.h"
#include "4_Task/tsk_motor_init/motor_init.h"
#include "4_Task/tsk_remote/tsk_remote.h"
#include <math.h>

/* Exported variables --------------------------------------------------------*/

// 两侧实机校准后逐侧启用，初始化时保持失能。
const Struct_Sky_Block_Arm_Parameter Sky_Block_Arm_Parameter[Sky_Block_Arm_COUNT]{};

/* Private constants ---------------------------------------------------------*/

static constexpr float SKY_BLOCK_PI = 3.14159265359f;
static constexpr float TWO_PI = 2.0f * SKY_BLOCK_PI;
static constexpr uint8_t JOINT_COUNT = 4U;
static constexpr uint8_t ELBOW = 0U, SHOULDER = 1U, UPPER = 2U, WRIST = 3U; // 同侧CAN ID从低到高
static constexpr float WRIST_RATIO = 2.0f; // 31齿带62齿，3519电机角是腕轴机械角的两倍
static constexpr float POSITION_TOL_RAD = SKY_BLOCK_PI / 180.0f;
static constexpr float TRACKING_TOL_RAD = 5.0f * SKY_BLOCK_PI / 180.0f;
static constexpr float STOP_OMEGA_RAD_S = 0.1f;
static constexpr uint32_t FEEDBACK_TIMEOUT_MS = 100U;
static constexpr uint32_t ENABLE_TIMEOUT_MS = 300U;
static constexpr uint32_t SETTLE_TIMEOUT_MS = 2000U;
static constexpr uint32_t MOVE_LIMIT_MS = 60000U;
static constexpr float PICK_PATH_STEP_MM = 5.0f;
static constexpr uint8_t PICK_PATH_LIMIT = 64U;

/* Private types -------------------------------------------------------------*/

enum Enum_Sky_Block_Arm_Flip : uint8_t
{
    Sky_Block_Arm_Flip_WRIST,
    Sky_Block_Arm_Flip_HALF,
    Sky_Block_Arm_Flip_QUARTER_UPPER,
    Sky_Block_Arm_Flip_QUARTER_LOWER,
};

enum Enum_Sky_Block_Arm_Step : uint8_t
{
    Arm_Step_WAIT_DISABLE,
    Arm_Step_WAIT_ENABLE,
    Arm_Step_FOLD_CLEARANCE,
    Arm_Step_FOLD,
    Arm_Step_DEPLOY,
    Arm_Step_TARGET,
    Arm_Step_ABOVE_BLOCK,
    Arm_Step_LOWER,
    Arm_Step_VACUUM_WAIT,
    Arm_Step_RAISE,
    Arm_Step_FLIP_WRIST,
    Arm_Step_FLIP_UPPER,
};

struct Struct_Sky_Block_Arm
{
    Struct_Sky_Block_Arm_Parameter Parameter;
    Enum_Sky_Block_Arm_Status Status;
    Enum_Sky_Block_Arm_Step Step;
    Enum_Sky_Block_Arm_Step After_Deploy;
    bool Pump_On;
    bool Deployed;
    uint32_t Tick; // 当前步骤开始时刻，ms
    uint32_t Duration_MS;
    uint32_t Rx_Barrier[JOINT_COUNT]; // 等待四轴收到新反馈时使用的计数基准
    uint8_t Stable_Count;
    uint8_t Path_End;
    uint8_t Path_Index;
    float Speed_Rad_S;
    Struct_Sky_Block_Arm_Pose Start;
    Struct_Sky_Block_Arm_Pose Goal;
    Struct_Sky_Block_Arm_Pose Target;
    Struct_Sky_Block_Arm_Pose Flip_Wrist;
    Struct_Sky_Block_Arm_Pose Flip_Upper;
    Struct_Sky_Block_Arm_Pose Path[PICK_PATH_LIMIT + 1U]; // 从块上方到接触点，抬升时逆序使用
};

/* Private variables ---------------------------------------------------------*/

static Struct_Sky_Block_Arm Arm[Sky_Block_Arm_COUNT];

/* Function prototypes -------------------------------------------------------*/

static uint8_t Motor_Index(uint8_t Side, uint8_t Joint) { return Side * JOINT_COUNT + Joint; }

static bool Remote_Allows_Motion()
{
    const auto &remote = Remote_Chassis_Command;
    return remote.Online != 0U && remote.Motor_Enable != 0U &&
           remote.Mode >= REMOTE_MODE_DEBUG && remote.Mode <= REMOTE_MODE_AUTOMATIC;
}

static bool Pump_Configured(uint8_t Side)
{
    const auto &param = Arm[Side].Parameter;
    const auto &other = Arm[1U - Side].Parameter;
    return param.Pump_Port != nullptr && param.Pump_Pin != 0U && (param.Pump_Pin & (param.Pump_Pin - 1U)) == 0U &&
           (param.Pump_Active_Level == GPIO_PIN_SET || param.Pump_Active_Level == GPIO_PIN_RESET) &&
           (param.Pump_Port != other.Pump_Port || param.Pump_Pin != other.Pump_Pin);
}

static void Set_Pump(uint8_t Side, bool Enable)
{
    auto &arm = Arm[Side];
    const auto &param = arm.Parameter;
    GPIO_PinState level = param.Pump_Active_Level;
    if (!Enable) { level = level == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET; }
    HAL_GPIO_WritePin(param.Pump_Port, param.Pump_Pin, level);
    arm.Pump_On = Enable;
}

/**
 * @brief 初始化双臂标定参数和运行状态，初始保持失能。
 * @param Parameter 左臂和右臂的机构参数及各自的真空GPIO配置
 * @note 在GPIO初始化后、开始前台调度前调用。
 */
void Sky_Block_Arm_Init(const Struct_Sky_Block_Arm_Parameter (&Parameter)[Sky_Block_Arm_COUNT])
{
    for (uint8_t side = 0U; side < Sky_Block_Arm_COUNT; side++)
    {
        Arm[side] = {};
        Arm[side].Parameter = Parameter[side];
    }
    for (uint8_t side = 0U; side < Sky_Block_Arm_COUNT; side++)
    {
        if (Pump_Configured(side)) { Set_Pump(side, false); }
    }
}

static bool Active(Enum_Sky_Block_Arm_Status Status)
{
    return Status != Sky_Block_Arm_Status_DISABLED && Status != Sky_Block_Arm_Status_FAULT;
}

Enum_Sky_Block_Arm_Status Sky_Block_Arm_Get_Status(Enum_Sky_Block_Arm Side)
{
    return Side < Sky_Block_Arm_COUNT ? Arm[Side].Status : Sky_Block_Arm_Status_FAULT;
}

bool Sky_Block_Arm_Is_Moving()
{
    for (const auto &arm : Arm)
    {
        if (arm.Status == Sky_Block_Arm_Status_HOMING || arm.Status == Sky_Block_Arm_Status_MOVING) { return true; }
    }
    return false;
}

bool Sky_Block_Arm_Can_Jog()
{
    for (const auto &arm : Arm)
    {
        if (Active(arm.Status) || arm.Pump_On) { return false; }
    }
    return true;
}

static Struct_Sky_Block_Arm_Pose Read_Pose(uint8_t Side)
{
    Struct_Sky_Block_Arm_Pose pose;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++) { pose.Angle_Rad[j] = DM_Sky_Block[Motor_Index(Side, j)].Get_Now_Angle(); }
    return pose;
}

static bool Pose_In_Range(uint8_t Side, const Struct_Sky_Block_Arm_Pose &Pose)
{
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        if (!Sky_Block_Motor_Angle_In_Range(Motor_Index(Side, j), Pose.Angle_Rad[j])) { return false; }
    }
    return true;
}

static Struct_Sky_Block_Arm_Pose Home_Pose(const Struct_Sky_Block_Arm_Parameter &Param)
{
    return {{0.0f, 0.0f, 0.0f, Param.Wrist_Home_Rad}};
}

static bool Direction_Valid(int8_t Direction) { return Direction == 1 || Direction == -1; }

static bool Configure_Speed(uint8_t Side)
{
    auto &arm = Arm[Side];
    const auto &p = arm.Parameter;
    if (!p.Calibrated || !isfinite(p.Speed_Rad_S) || p.Speed_Rad_S <= 0.0f ||
        !Pose_In_Range(Side, p.Fold_Clearance) || !Pose_In_Range(Side, Home_Pose(p)))
    {
        return false;
    }
    arm.Speed_Rad_S = p.Speed_Rad_S;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        arm.Speed_Rad_S = fminf(arm.Speed_Rad_S, Sky_Block_Motor_Get_Travel(Motor_Index(Side, j)).Max_Omega_Rad_S);
    }
    return arm.Speed_Rad_S > 0.0f;
}

static void Disable(uint8_t Side, Enum_Sky_Block_Arm_Status Status)
{
    auto &arm = Arm[Side];
    if (Active(arm.Status))
    {
        for (uint8_t j = 0U; j < JOINT_COUNT; j++)
        {
            auto &motor = DM_Sky_Block[Motor_Index(Side, j)];
            motor.Set_Control_Omega(0.0f);
            motor.CAN_Send_Exit();
        }
    }
    arm.Status = Status;
    arm.Deployed = false;
    // 已经吸住的块保持真空，由上层确认承托后显式释放。
}

/**
 * @brief 申请使能并回收拢零位，或撤销该侧电机使能。
 * @param Side 左臂或右臂
 * @param Enable true申请使能，false发出失能命令并复位故障状态
 * @return true表示请求已受理；新使能后等待状态变为READY再提交动作。
 * @note 回零前需收到四轴新反馈，随后依次经过避让姿态和收拢姿态。
 */
bool Sky_Block_Arm_Set_Enable(Enum_Sky_Block_Arm Side, bool Enable)
{
    if (Side >= Sky_Block_Arm_COUNT) { return false; }
    auto &arm = Arm[Side];
    if (!Enable)
    {
        Disable(Side, Sky_Block_Arm_Status_DISABLED);
        return true;
    }
    if (Active(arm.Status)) { return true; }
    if (arm.Status == Sky_Block_Arm_Status_FAULT || arm.Pump_On ||
        Sky_Block_Motor_Test_Is_Active() || !Remote_Allows_Motion() || !Configure_Speed(Side))
    {
        return false;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    arm.Status = Sky_Block_Arm_Status_HOMING;
    arm.Step = Arm_Step_WAIT_DISABLE;
    arm.Tick = HAL_GetTick();
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        auto &motor = DM_Sky_Block[Motor_Index(Side, j)];
        arm.Rx_Barrier[j] = motor.Get_Rx_Update_Count();
        motor.CAN_Send_Exit();
    }
    __set_PRIMASK(primask);
    return true;
}

/**
 * @brief 求同一装配分支的串联两轴逆解，并补偿3519使吸盘朝下。
 * @note 坐标是上轴位于取块角时、相对肩轴的腕轴中心，单位mm。
 */
static bool Inverse(uint8_t Side, float Y, float Z, const Struct_Sky_Block_Arm_Pose &Seed, Struct_Sky_Block_Arm_Pose &Goal)
{
    const auto &p = Arm[Side].Parameter;
    const float l1 = p.Shoulder_To_Elbow_MM;
    const float l2 = p.Elbow_To_Wrist_MM;
    if (!isfinite(Y) || !isfinite(Z) || !isfinite(l1) || !isfinite(l2) || l1 <= 0.0f || l2 <= 0.0f ||
        !isfinite(p.Shoulder_At_Zero_Rad) || !isfinite(p.Elbow_At_Zero_Rad) ||
        !Direction_Valid(p.Shoulder_Direction) || !Direction_Valid(p.Elbow_Direction) ||
        !Direction_Valid(p.Wrist_Pitch_Direction) || !Pose_In_Range(Side, Seed))
    {
        return false;
    }
    const float cosine = (Y * Y + Z * Z - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
    if (!isfinite(cosine) || fabsf(cosine) >= 0.9999f) { return false; }

    const float shoulder_now = p.Shoulder_At_Zero_Rad + p.Shoulder_Direction * Seed.Angle_Rad[SHOULDER];
    const float elbow_now = p.Elbow_At_Zero_Rad + p.Elbow_Direction * Seed.Angle_Rad[ELBOW];
    if (fabsf(sinf(elbow_now)) <= 0.001f) { return false; }
    float elbow = copysignf(acosf(cosine), sinf(elbow_now));
    elbow += roundf((elbow_now - elbow) / TWO_PI) * TWO_PI;
    if (floorf(elbow / SKY_BLOCK_PI) != floorf(elbow_now / SKY_BLOCK_PI)) { return false; }
    float shoulder = atan2f(Z, Y) - atan2f(l2 * sinf(elbow), l1 + l2 * cosf(elbow));
    shoulder += roundf((shoulder_now - shoulder) / TWO_PI) * TWO_PI;

    Goal = p.Deploy;
    Goal.Angle_Rad[ELBOW] = p.Elbow_Direction * (elbow - p.Elbow_At_Zero_Rad);
    Goal.Angle_Rad[SHOULDER] = p.Shoulder_Direction * (shoulder - p.Shoulder_At_Zero_Rad);
    const float pitch_change = shoulder - p.Shoulder_At_Zero_Rad + elbow - p.Elbow_At_Zero_Rad;
    Goal.Angle_Rad[WRIST] = p.Wrist_Down_At_Zero_Rad - WRIST_RATIO * p.Wrist_Pitch_Direction * pitch_change;
    return Pose_In_Range(Side, Goal);
}

/**
 * @brief 预先计算抬升后的腕轴和上轴目标，按电机绝对角校验软限位。
 * @note 上轴翻180°时优先选择朝零位方向起转的路径，保留线束余量。
 */
static bool Flip_Pose(uint8_t Side, Enum_Sky_Block_Arm_Flip Flip, const Struct_Sky_Block_Arm_Pose &Raised)
{
    auto &arm = Arm[Side];
    const auto &p = arm.Parameter;
    if (!Direction_Valid(p.Wrist_Flip_Direction)) { return false; }
    arm.Flip_Wrist = Raised;
    arm.Flip_Wrist.Angle_Rad[WRIST] += p.Wrist_Flip_Direction * WRIST_RATIO * (SKY_BLOCK_PI * 0.5f);
    if (!Pose_In_Range(Side, arm.Flip_Wrist)) { return false; }
    arm.Flip_Upper = arm.Flip_Wrist;
    const float upper_now = Raised.Angle_Rad[UPPER];
    if (Flip == Sky_Block_Arm_Flip_HALF)
    {
        const float preferred = upper_now - copysignf(SKY_BLOCK_PI, upper_now);
        arm.Flip_Upper.Angle_Rad[UPPER] = Sky_Block_Motor_Angle_In_Range(Motor_Index(Side, UPPER), preferred) ?
                                            preferred : upper_now + copysignf(SKY_BLOCK_PI, upper_now);
    }
    else if (Flip != Sky_Block_Arm_Flip_WRIST)
    {
        if (!Direction_Valid(p.Upper_Quarter_Direction)) { return false; }
        const float quarter = p.Upper_Quarter_Direction * (SKY_BLOCK_PI * 0.5f);
        arm.Flip_Upper.Angle_Rad[UPPER] += Flip == Sky_Block_Arm_Flip_QUARTER_UPPER ? quarter : -quarter;
    }
    return Pose_In_Range(Side, arm.Flip_Upper);
}

static void Start_Segment(uint8_t Side, Enum_Sky_Block_Arm_Step Step, const Struct_Sky_Block_Arm_Pose &Goal, uint32_t Now)
{
    auto &arm = Arm[Side];
    float distance = 0.0f;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        distance = fmaxf(distance, fabsf(Goal.Angle_Rad[j] - arm.Goal.Angle_Rad[j]));
    }
    // 三次曲线峰值速度是平均速度的1.5倍，四轴共用一个运动时长。
    const float time_ms = ceilf(1500.0f * distance / arm.Speed_Rad_S);
    if (!Pose_In_Range(Side, Goal) || !(time_ms <= MOVE_LIMIT_MS))
    {
        Disable(Side, Sky_Block_Arm_Status_FAULT);
        return;
    }
    arm.Start = arm.Goal;
    arm.Goal = Goal;
    arm.Step = Step;
    arm.Tick = Now;
    arm.Duration_MS = static_cast<uint32_t>(fmaxf(10.0f, time_ms));
    arm.Stable_Count = 0U;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        arm.Rx_Barrier[j] = DM_Sky_Block[Motor_Index(Side, j)].Get_Rx_Update_Count();
    }
}

/**
 * @brief 保持电机使能，经避让姿态回到收拢零位。
 * @param Side 左臂或右臂
 * @return true表示已开始收拢，等状态变为READY表示到位。
 * @note 吸附中的块须先交接并释放。
 */
bool Sky_Block_Arm_Return_Home(Enum_Sky_Block_Arm Side)
{
    if (Side >= Sky_Block_Arm_COUNT || !Remote_Allows_Motion()) { return false; }
    auto &arm = Arm[Side];
    if (arm.Pump_On || (arm.Status != Sky_Block_Arm_Status_READY && arm.Status != Sky_Block_Arm_Status_HOLDING)) { return false; }
    arm.Status = Sky_Block_Arm_Status_HOMING;
    arm.Deployed = false;
    Start_Segment(Side, Arm_Step_FOLD_CLEARANCE, arm.Parameter.Fold_Clearance, HAL_GetTick());
    return arm.Status == Sky_Block_Arm_Status_HOMING;
}

static void Start_Movement(uint8_t Side, Enum_Sky_Block_Arm_Step Step, const Struct_Sky_Block_Arm_Pose &Goal)
{
    auto &arm = Arm[Side];
    arm.Status = Sky_Block_Arm_Status_MOVING;
    arm.After_Deploy = Step;
    if (arm.Deployed) { Start_Segment(Side, Step, Goal, HAL_GetTick()); }
    else { Start_Segment(Side, Arm_Step_DEPLOY, arm.Parameter.Deploy, HAL_GetTick()); }
}

/**
 * @brief 通过肩、肘两轴逆解移动腕轴中心，3519补偿吸盘俯仰。
 * @param Side 左臂或右臂
 * @param Y_MM 取块平面内从肩轴向前的坐标，mm
 * @param Z_MM 取块平面内从肩轴向上的坐标，mm
 * @return true表示目标已受理，等状态变为READY表示到位。
 */
bool Sky_Block_Arm_Set_Target_Position(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM)
{
    if (Side >= Sky_Block_Arm_COUNT || !Remote_Allows_Motion()) { return false; }
    auto &arm = Arm[Side];
    if (arm.Status != Sky_Block_Arm_Status_READY || arm.Pump_On) { return false; }
    const auto &seed = arm.Deployed ? arm.Goal : arm.Parameter.Deploy;
    if (!Inverse(Side, Y_MM, Z_MM, seed, arm.Target)) { return false; }
    Start_Movement(Side, Arm_Step_TARGET, arm.Target);
    return arm.Status == Sky_Block_Arm_Status_MOVING;
}

static bool Pick_And_Flip(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM, Enum_Sky_Block_Arm_Flip Flip)
{
    if (Side >= Sky_Block_Arm_COUNT || !Remote_Allows_Motion()) { return false; }
    auto &arm = Arm[Side];
    const auto &p = arm.Parameter;
    if (arm.Status != Sky_Block_Arm_Status_READY || arm.Pump_On || !Pump_Configured(Side) ||
        p.Vacuum_Wait_MS == 0U || !(p.Clearance_MM > 0.0f && p.Clearance_MM <= PICK_PATH_LIMIT * PICK_PATH_STEP_MM))
    {
        return false;
    }

    // 先验算接近、下降、抬起与翻面。下降/抬起共用同一组竖直点位。
    const uint8_t end = static_cast<uint8_t>(ceilf(p.Clearance_MM / PICK_PATH_STEP_MM));
    auto seed = arm.Deployed ? arm.Goal : p.Deploy;
    for (uint8_t i = 0U; i <= end; i++)
    {
        const float z = Z_MM + p.Clearance_MM * static_cast<float>(end - i) / end;
        if (!Inverse(Side, Y_MM, z, seed, arm.Path[i])) { return false; }
        seed = arm.Path[i];
    }
    if (!Flip_Pose(Side, Flip, arm.Path[0])) { return false; }
    arm.Path_End = end;
    Start_Movement(Side, Arm_Step_ABOVE_BLOCK, arm.Path[0]);
    return arm.Status == Sky_Block_Arm_Status_MOVING;
}

/**
 * @brief 吸起第一排左上块后，吸盘腕轴翻90°，上轴保持。
 * @param Side 左臂或右臂
 * @param Y_MM 吸盘接触块时腕轴中心的前伸量，相对肩轴，mm
 * @param Z_MM 吸盘接触块时腕轴中心的高度，相对肩轴，mm
 * @return true表示动作已受理，等状态变为HOLDING表示翻面完成。
 */
bool Sky_Block_Arm_Pick_Wrist_90(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM)
{
    return Pick_And_Flip(Side, Y_MM, Z_MM, Sky_Block_Arm_Flip_WRIST);
}

/**
 * @brief 吸起第一排左中或左下块后，先翻腕90°，再转上轴180°。
 * @param Side 左臂或右臂
 * @param Y_MM 取块时腕轴中心相对肩轴的前伸量，mm
 * @param Z_MM 取块时腕轴中心相对肩轴的高度，mm
 * @return true表示动作已受理，等状态变为HOLDING表示翻面完成。
 */
bool Sky_Block_Arm_Pick_Upper_180(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM)
{
    return Pick_And_Flip(Side, Y_MM, Z_MM, Sky_Block_Arm_Flip_HALF);
}

/**
 * @brief 吸起第二排块后，先翻腕90°，再按块的朝向转上轴90°。
 * @param Side 左臂或右臂
 * @param Y_MM 取块时腕轴中心相对肩轴的前伸量，mm
 * @param Z_MM 取块时腕轴中心相对肩轴的高度，mm
 * @param Block 第二排上边块或下边块，两者的上轴旋转方向相反
 * @return true表示动作已受理，等状态变为HOLDING表示翻面完成。
 */
bool Sky_Block_Arm_Pick_Upper_90(Enum_Sky_Block_Arm Side, float Y_MM, float Z_MM, Enum_Sky_Block_Arm_Quarter Block)
{
    if (Block != Sky_Block_Arm_Quarter_UPPER_BLOCK && Block != Sky_Block_Arm_Quarter_LOWER_BLOCK) { return false; }
    const auto flip = Block == Sky_Block_Arm_Quarter_UPPER_BLOCK ? Sky_Block_Arm_Flip_QUARTER_UPPER : Sky_Block_Arm_Flip_QUARTER_LOWER;
    return Pick_And_Flip(Side, Y_MM, Z_MM, flip);
}

/**
 * @brief 关闭指定侧的真空输出，保持当前关节控制状态。
 * @param Side 左臂或右臂
 * @return true表示已关闭真空输出。
 * @note 确认交接架或接收臂已承托块后再调用。
 */
bool Sky_Block_Arm_Release(Enum_Sky_Block_Arm Side)
{
    if (Side >= Sky_Block_Arm_COUNT || !Arm[Side].Pump_On) { return false; }
    const auto status = Arm[Side].Status;
    if (status != Sky_Block_Arm_Status_HOLDING && Active(status)) { return false; }
    Set_Pump(Side, false);
    return true;
}

static void Advance_Segment(uint8_t Side, uint32_t Now)
{
    auto &arm = Arm[Side];
    switch (arm.Step)
    {
    case Arm_Step_FOLD_CLEARANCE:
        Start_Segment(Side, Arm_Step_FOLD, Home_Pose(arm.Parameter), Now);
        break;
    case Arm_Step_DEPLOY:
        arm.Deployed = true;
        Start_Segment(Side, arm.After_Deploy, arm.After_Deploy == Arm_Step_TARGET ? arm.Target : arm.Path[0], Now);
        break;
    case Arm_Step_FOLD:
    case Arm_Step_TARGET:
        arm.Status = Sky_Block_Arm_Status_READY;
        break;
    case Arm_Step_ABOVE_BLOCK:
        arm.Path_Index = 1U;
        Start_Segment(Side, Arm_Step_LOWER, arm.Path[arm.Path_Index], Now);
        break;
    case Arm_Step_LOWER:
        if (arm.Path_Index < arm.Path_End)
        {
            arm.Path_Index++;
            Start_Segment(Side, Arm_Step_LOWER, arm.Path[arm.Path_Index], Now);
        }
        else
        {
            Set_Pump(Side, true);
            arm.Step = Arm_Step_VACUUM_WAIT;
            arm.Tick = Now;
        }
        break;
    case Arm_Step_RAISE:
        if (arm.Path_Index > 0U)
        {
            arm.Path_Index--;
            Start_Segment(Side, Arm_Step_RAISE, arm.Path[arm.Path_Index], Now);
        }
        else { Start_Segment(Side, Arm_Step_FLIP_WRIST, arm.Flip_Wrist, Now); }
        break;
    case Arm_Step_FLIP_WRIST:
        Start_Segment(Side, Arm_Step_FLIP_UPPER, arm.Flip_Upper, Now);
        break;
    case Arm_Step_FLIP_UPPER:
        arm.Status = Sky_Block_Arm_Status_HOLDING;
        break;
    default:
        Disable(Side, Sky_Block_Arm_Status_FAULT);
        break;
    }
}

static bool Feedback_Valid(uint8_t Index, uint32_t Now)
{
    const auto &travel = Sky_Block_Motor_Get_Travel(Index);
    return Now - travel.Last_Rx_Tick < FEEDBACK_TIMEOUT_MS && Sky_Block_Motor_Feedback_In_Range(Index) &&
           isfinite(DM_Sky_Block[Index].Get_Now_Omega());
}

static void Update_Enable(uint8_t Side, uint32_t Now)
{
    auto &arm = Arm[Side];
    if (Now - arm.Tick >= ENABLE_TIMEOUT_MS)
    {
        Disable(Side, Sky_Block_Arm_Status_FAULT);
        return;
    }
    const bool waiting_enable = arm.Step == Arm_Step_WAIT_ENABLE;
    const auto expected = waiting_enable ? Motor_DM_Control_Status_ENABLE : Motor_DM_Control_Status_DISABLE;
    uint8_t ready = 0U;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        const uint8_t index = Motor_Index(Side, j);
        const auto &motor = DM_Sky_Block[index];
        if (motor.Get_Rx_Update_Count() == arm.Rx_Barrier[j]) { continue; }
        const auto status = motor.Get_Control_Status();
        if (!Feedback_Valid(index, Now) ||
            (status != Motor_DM_Control_Status_DISABLE && status != Motor_DM_Control_Status_ENABLE) ||
            (waiting_enable && fabsf(motor.Get_Now_Angle() - arm.Goal.Angle_Rad[j]) > 2.0f * POSITION_TOL_RAD))
        {
            Disable(Side, Sky_Block_Arm_Status_FAULT);
            return;
        }
        if (status == expected) { ready++; }
    }
    if (ready != JOINT_COUNT) { return; }

    arm.Goal = Read_Pose(Side);
    if (waiting_enable)
    {
        Start_Segment(Side, Arm_Step_FOLD_CLEARANCE, arm.Parameter.Fold_Clearance, Now);
        return;
    }

    arm.Step = Arm_Step_WAIT_ENABLE;
    arm.Tick = Now;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        auto &motor = DM_Sky_Block[Motor_Index(Side, j)];
        arm.Rx_Barrier[j] = motor.Get_Rx_Update_Count();
        motor.Set_Control_Angle(arm.Goal.Angle_Rad[j]);
        motor.Set_Control_Omega(arm.Speed_Rad_S);
        motor.CAN_Send_Enter();
    }
}

static void Send_Pose(uint8_t Side, const Struct_Sky_Block_Arm_Pose &Command)
{
    if (!Pose_In_Range(Side, Command))
    {
        Disable(Side, Sky_Block_Arm_Status_FAULT);
        return;
    }
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        auto &motor = DM_Sky_Block[Motor_Index(Side, j)];
        motor.Set_Control_Angle(Command.Angle_Rad[j]);
        motor.Set_Control_Omega(Arm[Side].Speed_Rad_S);
        motor.TIM_Send_PeriodElapsedCallback();
    }
}

static bool Tracking_Valid(uint8_t Side, const Struct_Sky_Block_Arm_Pose &Command)
{
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        if (fabsf(DM_Sky_Block[Motor_Index(Side, j)].Get_Now_Angle() - Command.Angle_Rad[j]) > TRACKING_TOL_RAD)
        {
            return false;
        }
    }
    return true;
}

static void Update_Arm(uint8_t Side, uint32_t Now)
{
    auto &arm = Arm[Side];
    if (!Active(arm.Status)) { return; }
    if (!Remote_Allows_Motion())
    {
        Disable(Side, Sky_Block_Arm_Status_DISABLED);
        return;
    }
    if (arm.Step == Arm_Step_WAIT_DISABLE || arm.Step == Arm_Step_WAIT_ENABLE)
    {
        Update_Enable(Side, Now);
        return;
    }

    uint8_t settled = 0U;
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        const uint8_t index = Motor_Index(Side, j);
        const auto &motor = DM_Sky_Block[index];
        if (!Feedback_Valid(index, Now) || motor.Get_Control_Status() != Motor_DM_Control_Status_ENABLE)
        {
            Disable(Side, Sky_Block_Arm_Status_FAULT);
            return;
        }
        if (fabsf(motor.Get_Now_Angle() - arm.Goal.Angle_Rad[j]) <= POSITION_TOL_RAD &&
            fabsf(motor.Get_Now_Omega()) <= STOP_OMEGA_RAD_S)
        {
            settled++;
        }
    }

    if (arm.Status == Sky_Block_Arm_Status_READY || arm.Status == Sky_Block_Arm_Status_HOLDING)
    {
        if (Tracking_Valid(Side, arm.Goal)) { Send_Pose(Side, arm.Goal); }
        else { Disable(Side, Sky_Block_Arm_Status_FAULT); }
        return;
    }
    const uint32_t elapsed = Now - arm.Tick;
    if (arm.Step == Arm_Step_VACUUM_WAIT)
    {
        if (!Tracking_Valid(Side, arm.Goal) ||
            (elapsed >= arm.Parameter.Vacuum_Wait_MS && elapsed - arm.Parameter.Vacuum_Wait_MS >= SETTLE_TIMEOUT_MS))
        {
            Disable(Side, Sky_Block_Arm_Status_FAULT);
        }
        else if (elapsed >= arm.Parameter.Vacuum_Wait_MS && settled == JOINT_COUNT)
        {
            arm.Path_Index = arm.Path_End - 1U;
            Start_Segment(Side, Arm_Step_RAISE, arm.Path[arm.Path_Index], Now);
        }
        else { Send_Pose(Side, arm.Goal); }
        return;
    }

    if (elapsed >= arm.Duration_MS + SETTLE_TIMEOUT_MS)
    {
        Disable(Side, Sky_Block_Arm_Status_FAULT);
        return;
    }
    auto command = arm.Goal;
    if (elapsed < arm.Duration_MS)
    {
        const float t = static_cast<float>(elapsed) / static_cast<float>(arm.Duration_MS);
        const float ratio = t * t * (3.0f - 2.0f * t);
        for (uint8_t j = 0U; j < JOINT_COUNT; j++)
        {
            command.Angle_Rad[j] = arm.Start.Angle_Rad[j] + ratio * (arm.Goal.Angle_Rad[j] - arm.Start.Angle_Rad[j]);
        }
    }
    if (!Tracking_Valid(Side, command))
    {
        Disable(Side, Sky_Block_Arm_Status_FAULT);
        return;
    }
    Send_Pose(Side, command);
    if (elapsed < arm.Duration_MS) { return; }
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        if (DM_Sky_Block[Motor_Index(Side, j)].Get_Rx_Update_Count() == arm.Rx_Barrier[j]) { return; }
    }
    for (uint8_t j = 0U; j < JOINT_COUNT; j++)
    {
        arm.Rx_Barrier[j] = DM_Sky_Block[Motor_Index(Side, j)].Get_Rx_Update_Count();
    }
    if (settled == JOINT_COUNT) { arm.Stable_Count++; }
    else { arm.Stable_Count = 0U; }
    if (arm.Stable_Count >= 3U) { Advance_Segment(Side, Now); }
}

/**
 * @brief 每10ms在前台推进双臂动作并发送位置速度指令。
 * @note 由Task10ms_Callback在更新遥控许可后调用，反馈超时或撤销许可时发送失能。
 */
void Sky_Block_Arm_10ms_PeriodElapsedCallback()
{
    for (uint8_t side = 0U; side < Sky_Block_Arm_COUNT; side++)
    {
        if (!Active(Arm[side].Status)) { continue; }
        // 确保反馈校验到发送期间状态一致，公共达妙驱动不会在故障时自动重发使能。
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        Update_Arm(side, HAL_GetTick());
        __set_PRIMASK(primask);
    }
}
