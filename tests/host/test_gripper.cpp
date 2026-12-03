#include "test_assert.h"
#include <cmath>
#include <cstdint>
#include "3_Module/Gripper/mod_gripper_control.h"
#include "fdcan.h"

FDCAN_HandleTypeDef hfdcan1{FDCAN1};
FDCAN_HandleTypeDef hfdcan2{FDCAN2};
FDCAN_HandleTypeDef hfdcan3{FDCAN3};
int fake_sequence = 0;

namespace
{
Class_Motor_DM_Normal *const Gripper_Motors[Gripper_Side_Number] = {
    &DM_Gripper_L,
    &DM_Gripper_R,
};

void Near(const float actual, const float expected, const float tolerance = 1e-4f)
{
    assert(std::fabs(actual - expected) <= tolerance);
}

void Push_Motor_Feedback(Class_Motor_DM_Normal *const motor, const float total_angle, const float omega,
                         const Enum_Motor_DM_Control_Status_Normal control_status = Motor_DM_Control_Status_ENABLE,
                         const Enum_Motor_DM_Status alive_status = Motor_DM_Status_ENABLE)
{
    Fake_Motor_State &state = motor->Get_Fake_State();
    state.rx_update_count++;
    state.total_angle_initialized = true;
    state.now_total_angle = total_angle;
    state.now_angle = total_angle;
    state.now_omega = omega;
    state.control_status = control_status;
    state.status = alive_status;
}

void Reset_Gripper_Motors()
{
    fake_sequence = 0;
    Fake_DM_Init_Count = 0U;
    for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
    {
        Gripper_Motors[i]->Get_Fake_State() = Fake_Motor_State{};
    }
    Motor_Gripper_Init();
}

void Assert_Gripper_Disabled()
{
    for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
    {
        const Fake_Motor_State &state = Gripper_Motors[i]->Get_Fake_State();
        assert(!state.motor_enable);
        assert(state.control_omega == 0.0f);
    }
}

void Test_Motor_Gripper_Init_Binding()
{
    Reset_Gripper_Motors();
    assert(Fake_DM_Init_Count == 2U);

    const uint8_t expected_master[Gripper_Side_Number] = {0x88, 0x99};
    const uint8_t expected_motor[Gripper_Side_Number] = {0x08, 0x09};
    for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
    {
        const Fake_Motor_State &state = Gripper_Motors[i]->Get_Fake_State();
        assert(state.can_handler == &hfdcan1);
        assert(state.init_rx_id == expected_master[i]);
        assert(state.init_tx_id == expected_motor[i]);
        assert(state.method == Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA);
        assert(state.angle_max == DM_GRIPPER_ANGLE_MAX);
        assert(state.omega_max == DM_GRIPPER_OMEGA_MAX);
        assert(state.torque_max == DM_GRIPPER_TORQUE_MAX);
        assert(state.control_angle == 0.0f);
        assert(state.control_omega == 0.0f);
        assert(!state.motor_enable);
        assert(state.enter_count == 0);
    }
}

void Test_Enable_Lock_Angle_And_Symmetric_Target()
{
    Reset_Gripper_Motors();
    Class_Gripper_Control gripper;
    gripper.Init();

    assert(!gripper.Get_Enable());
    assert(!gripper.Is_Ready());
    assert(!gripper.Get_Fault());
    assert(gripper.Get_Status() == Gripper_Status_DISABLED);
    assert(gripper.Set_Same_Target_Angle(1.0f) == Gripper_Result_NOT_READY);
    Assert_Gripper_Disabled();

    // 首周期发起使能并保持速度上限为0等待双方ENABLE反馈
    assert(gripper.Set_Enable(true) == Gripper_Result_ACCEPTED);
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(gripper.Get_Status() == Gripper_Status_WAIT_FEEDBACK);
    assert(DM_Gripper_L.Get_Motor_Enable() && DM_Gripper_R.Get_Motor_Enable());
    assert(DM_Gripper_L.Get_Control_Omega() == 0.0f && DM_Gripper_R.Get_Control_Omega() == 0.0f);
    assert(!gripper.Is_Ready());

    // 仅左电机收到反馈时仍等待右电机
    Push_Motor_Feedback(&DM_Gripper_L, -1.2f, 0.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(!gripper.Is_Ready());
    assert(gripper.Get_Status() == Gripper_Status_WAIT_FEEDBACK);

    // 双方收到有效反馈后就绪并锁定各自当前等效位置（默认方向左-1/右+1）
    Push_Motor_Feedback(&DM_Gripper_L, -1.2f, 0.0f);
    Push_Motor_Feedback(&DM_Gripper_R, 0.8f, 0.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(gripper.Is_Ready());
    assert(gripper.Get_Status() == Gripper_Status_READY);
    Near(gripper.Get_Target_Angle(Gripper_Side_L), 1.2f);
    Near(gripper.Get_Target_Angle(Gripper_Side_R), 0.8f);
    Near(DM_Gripper_L.Get_Control_Angle(), -1.2f);
    Near(DM_Gripper_R.Get_Control_Angle(), 0.8f);
    Near(DM_Gripper_L.Get_Control_Omega(), GRIPPER_DEFAULT_OMEGA_RAD_S);
    Near(DM_Gripper_R.Get_Control_Omega(), GRIPPER_DEFAULT_OMEGA_RAD_S);

    // 非法目标拦截与对称/独立目标控制
    assert(gripper.Set_Same_Target_Angle(NAN) == Gripper_Result_INVALID_TARGET);
    assert(gripper.Set_Same_Target_Angle(GRIPPER_MAX_ANGLE_RAD + 1.0f) == Gripper_Result_INVALID_TARGET);
    assert(gripper.Set_Target_Angle(Gripper_Side_L, 2.0f, -1.0f) == Gripper_Result_INVALID_TARGET);

    assert(gripper.Set_Same_Target_Angle(2.5f, 15.0f) == Gripper_Result_ACCEPTED);
    Push_Motor_Feedback(&DM_Gripper_L, -2.5f, -3.0f);
    Push_Motor_Feedback(&DM_Gripper_R, 2.5f, 3.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    Near(DM_Gripper_L.Get_Control_Angle(), -2.5f);
    Near(DM_Gripper_R.Get_Control_Angle(), 2.5f);
    Near(DM_Gripper_L.Get_Control_Omega(), 15.0f);
    Near(DM_Gripper_R.Get_Control_Omega(), 15.0f);
    Near(gripper.Get_Angle(Gripper_Side_L), 2.5f);
    Near(gripper.Get_Angle(Gripper_Side_R), 2.5f);
    Near(gripper.Get_Omega(Gripper_Side_L), 3.0f);
    Near(gripper.Get_Omega(Gripper_Side_R), 3.0f);

    assert(gripper.Set_Both_Target_Angle(1.0f, 3.5f) == Gripper_Result_ACCEPTED);
    Push_Motor_Feedback(&DM_Gripper_L, -1.0f, 0.0f);
    Push_Motor_Feedback(&DM_Gripper_R, 3.5f, 0.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    Near(DM_Gripper_L.Get_Control_Angle(), -1.0f);
    Near(DM_Gripper_R.Get_Control_Angle(), 3.5f);
}

void Test_Safety_Timeout_Error_And_Offline()
{
    Reset_Gripper_Motors();
    Struct_Gripper_Parameter param;
    param.Enable_Timeout_Cycles = 3U;
    param.Feedback_Timeout_Cycles = 4U;
    Class_Gripper_Control gripper;
    gripper.Init(param);

    // 1. 使能超时（无反馈）双侧同步失能并锁FAULT
    assert(gripper.Set_Enable(true) == Gripper_Result_ACCEPTED);
    for (uint8_t k = 0U; k < 4U; k++)
    {
        gripper.TIM_10ms_PeriodElapsedCallback();
    }
    assert(gripper.Get_Fault());
    assert(gripper.Get_Status() == Gripper_Status_FAULT);
    Assert_Gripper_Disabled();
    assert(gripper.Set_Enable(true) == Gripper_Result_FAULT);
    assert(gripper.Set_Enable(false, true) == Gripper_Result_ACCEPTED);
    assert(!gripper.Get_Fault());

    // 2. 运行中单侧报错(0x8)触发立即失能，且当周期不再发送清错/重使能帧
    assert(gripper.Set_Enable(true) == Gripper_Result_ACCEPTED);
    gripper.TIM_10ms_PeriodElapsedCallback();
    Push_Motor_Feedback(&DM_Gripper_L, 0.0f, 0.0f);
    Push_Motor_Feedback(&DM_Gripper_R, 0.0f, 0.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(gripper.Is_Ready());

    Push_Motor_Feedback(&DM_Gripper_L, 0.0f, 0.0f, static_cast<Enum_Motor_DM_Control_Status_Normal>(0x8));
    Push_Motor_Feedback(&DM_Gripper_R, 0.0f, 0.0f);
    const int send_before = DM_Gripper_R.Get_Fake_State().send_count;
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(gripper.Get_Fault());
    assert(DM_Gripper_R.Get_Fake_State().send_count == send_before);
    Assert_Gripper_Disabled();

    // 3. 运行中单侧丢失反馈与100ms掉线检测同步保护
    assert(gripper.Set_Enable(false, true) == Gripper_Result_ACCEPTED);
    assert(gripper.Set_Enable(true) == Gripper_Result_ACCEPTED);
    gripper.TIM_10ms_PeriodElapsedCallback();
    Push_Motor_Feedback(&DM_Gripper_L, 0.0f, 0.0f);
    Push_Motor_Feedback(&DM_Gripper_R, 0.0f, 0.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(gripper.Is_Ready());

    for (uint8_t k = 0U; k < 4U; k++)
    {
        Push_Motor_Feedback(&DM_Gripper_L, 0.0f, 0.0f);
        gripper.TIM_10ms_PeriodElapsedCallback();
    }
    assert(gripper.Get_Fault());
    Assert_Gripper_Disabled();

    assert(gripper.Set_Enable(false, true) == Gripper_Result_ACCEPTED);
    assert(gripper.Set_Enable(true) == Gripper_Result_ACCEPTED);
    gripper.TIM_10ms_PeriodElapsedCallback();
    Push_Motor_Feedback(&DM_Gripper_L, 0.0f, 0.0f);
    Push_Motor_Feedback(&DM_Gripper_R, 0.0f, 0.0f);
    gripper.TIM_10ms_PeriodElapsedCallback();
    assert(gripper.Is_Ready());

    DM_Gripper_L.Get_Fake_State().status = Motor_DM_Status_DISABLE;
    gripper.TIM_100ms_PeriodElapsedCallback();
    assert(gripper.Get_Fault());
    Assert_Gripper_Disabled();
}
} // namespace

int main()
{
    Test_Motor_Gripper_Init_Binding();
    Test_Enable_Lock_Angle_And_Symmetric_Target();
    Test_Safety_Timeout_Error_And_Offline();
    return 0;
}
