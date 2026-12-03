#include "test_assert.h"
#include <cmath>
#include <cstdint>
#include "3_Module/Lift/mod_lift_control.h"
#include "fdcan.h"

FDCAN_HandleTypeDef hfdcan1{FDCAN1};
FDCAN_HandleTypeDef hfdcan2{FDCAN2};
FDCAN_HandleTypeDef hfdcan3{FDCAN3};
int fake_sequence = 0;

namespace
{
Class_Motor_DM_Normal *const Lift_Motors[Lift_Column_Number] = {
    &DM_Lift_LF,
    &DM_Lift_RF,
    &DM_Lift_RB,
    &DM_Lift_LB,
};

Class_Motor_DM_Normal *const Rear_Motors[Lift_Rear_Number] = {
    &DM_Lift_Rear_L,
    &DM_Lift_Rear_R,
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

void Push_All_Height_Feedback(const Class_Lift_Control &lift, const float height_m, const float omega = 0.0f)
{
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Enum_Lift_Column col = static_cast<Enum_Lift_Column>(i);
        Push_Motor_Feedback(Lift_Motors[i], lift.Height_To_Motor_Angle(col, height_m), omega);
    }
}

void Assert_All_Motors_Disabled()
{
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Fake_Motor_State &state = Lift_Motors[i]->Get_Fake_State();
        assert(!state.motor_enable);
        assert(state.control_omega == 0.0f);
    }
}

void Reset_All_Lift_Motors()
{
    fake_sequence = 0;
    Fake_DM_Init_Count = 0U;
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        Lift_Motors[i]->Get_Fake_State() = Fake_Motor_State{};
    }
    for (uint8_t i = 0U; i < Lift_Rear_Number; i++)
    {
        Rear_Motors[i]->Get_Fake_State() = Fake_Motor_State{};
    }
    DM_Lift_Slider.Get_Fake_State() = Fake_Motor_State{};
    Motor_Lift_Init();
}

void Test_Motor_Lift_Init_Binding()
{
    Reset_All_Lift_Motors();
    assert(Fake_DM_Init_Count == 7U);

    const uint8_t expected_master[Lift_Column_Number] = {0x11U, 0x22U, 0x33U, 0x44U};
    const uint8_t expected_motor[Lift_Column_Number] = {0x01U, 0x02U, 0x03U, 0x04U};

    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Fake_Motor_State &state = Lift_Motors[i]->Get_Fake_State();
        assert(state.can_handler == &hfdcan2);
        assert(state.init_rx_id == expected_master[i]);
        assert(state.init_tx_id == expected_motor[i]);
        assert(state.method == Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA);
        assert(state.angle_max == 12.5f);
        assert(state.omega_max == 30.0f);
        assert(state.torque_max == 10.0f);
        assert(!state.motor_enable);
        assert(state.enter_count == 0);
        assert(state.control_angle == 0.0f);
        assert(state.control_omega == 0.0f);
    }

    const uint8_t rear_master[Lift_Rear_Number] = {0x55U, 0x66U};
    const uint8_t rear_motor[Lift_Rear_Number] = {0x05U, 0x06U};
    for (uint8_t i = 0U; i < Lift_Rear_Number; i++)
    {
        const Fake_Motor_State &state = Rear_Motors[i]->Get_Fake_State();
        assert(state.can_handler == &hfdcan2);
        assert(state.init_rx_id == rear_master[i]);
        assert(state.init_tx_id == rear_motor[i]);
        assert(state.method == Motor_DM_Control_Method_NORMAL_OMEGA);
        assert(state.angle_max == DM_LIFT_2325_ANGLE_MAX);
        assert(state.omega_max == DM_LIFT_2325_OMEGA_MAX);
        assert(state.torque_max == DM_LIFT_2325_TORQUE_MAX);
        assert(!state.motor_enable);
        assert(state.enter_count == 0);
        assert(state.control_angle == 0.0f);
        assert(state.control_omega == 0.0f);
    }

    const Fake_Motor_State &slider = DM_Lift_Slider.Get_Fake_State();
    assert(slider.can_handler == &hfdcan2);
    assert(slider.init_rx_id == 0x77U);
    assert(slider.init_tx_id == 0x07U);
    assert(slider.method == Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA);
    assert(slider.angle_max == DM_LIFT_2325_ANGLE_MAX);
    assert(slider.omega_max == DM_LIFT_2325_OMEGA_MAX);
    assert(slider.torque_max == DM_LIFT_2325_TORQUE_MAX);
    assert(!slider.motor_enable);
    assert(slider.enter_count == 0);
    assert(slider.control_angle == 0.0f);
    assert(slider.control_omega == 0.0f);
}

void Test_Height_Angle_And_Symmetric_Directions()
{
    Reset_All_Lift_Motors();
    Class_Lift_Control lift;
    lift.Init();

    const float expected_10cm_rad = 0.10f / 0.035f;
    Near(Class_Lift_Control::Height_To_Mechanism_Angle(0.10f), expected_10cm_rad);
    Near(Class_Lift_Control::Mechanism_To_Height(expected_10cm_rad), 0.10f);
    Near(Class_Lift_Control::Speed_To_Motor_Omega(0.105f), 3.0f);
    Near(Class_Lift_Control::Motor_Omega_To_Speed(3.0f), 0.105f);

    // 实车标定确认四柱向上对应电机符号为 LF(+1)/RF(-1)/RB(+1)/LB(-1)
    Near(lift.Height_To_Motor_Angle(Lift_Column_LF, 0.10f), expected_10cm_rad);
    Near(lift.Height_To_Motor_Angle(Lift_Column_RF, 0.10f), -expected_10cm_rad);
    Near(lift.Height_To_Motor_Angle(Lift_Column_RB, 0.10f), expected_10cm_rad);
    Near(lift.Height_To_Motor_Angle(Lift_Column_LB, 0.10f), -expected_10cm_rad);

    Near(lift.Motor_To_Height(Lift_Column_LF, expected_10cm_rad), 0.10f);
    Near(lift.Motor_To_Height(Lift_Column_RF, -expected_10cm_rad), 0.10f);
    Near(lift.Motor_To_Height(Lift_Column_RB, expected_10cm_rad), 0.10f);
    Near(lift.Motor_To_Height(Lift_Column_LB, -expected_10cm_rad), 0.10f);
}

void Test_Enable_Auto_Home_To_Zero_And_Target_Control()
{
    Reset_All_Lift_Motors();
    Class_Lift_Control lift;
    lift.Init();

    assert(!lift.Get_Enable());
    assert(!lift.Get_Fault());
    assert(!lift.Is_Ready());
    assert(!lift.Is_Init_Height_Reached());
    assert(lift.Set_Target_Height(0.04f) == Lift_Result_NOT_READY);
    assert(lift.Lift_Rod() == Lift_Result_NOT_READY);
    assert(lift.Lift_Chassis() == Lift_Result_NOT_READY);

    lift.TIM_10ms_PeriodElapsedCallback();
    Assert_All_Motors_Disabled();

    // 申请使能: 第1个10ms进入WAIT_FEEDBACK, 模仿DM6220发Enter前保持0速度等待首帧新反馈
    assert(lift.Set_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        assert(lift.Get_Column_Init_Status(static_cast<Enum_Lift_Column>(i)) == Lift_Init_Status_WAIT_FEEDBACK);
        assert(Lift_Motors[i]->Get_Motor_Enable());
        assert(Lift_Motors[i]->Get_Control_Omega() == 0.0f);
    }

    // 收到偏离零点的反馈(-0.20m)后, 进入MOVING_TO_INIT并下发0.00m回零目标和初始化速度
    Push_All_Height_Feedback(lift, -0.20f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Enum_Lift_Column col = static_cast<Enum_Lift_Column>(i);
        assert(lift.Get_Column_Init_Status(col) == Lift_Init_Status_MOVING_TO_INIT);
        Near(Lift_Motors[i]->Get_Control_Angle(), 0.0f);
        Near(Lift_Motors[i]->Get_Control_Omega(), LIFT_INIT_OMEGA_RAD_S);
    }
    assert(!lift.Is_Ready());

    // 未回到零点前不能提前就绪
    Push_All_Height_Feedback(lift, -0.02f, 1.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(!lift.Is_Ready());

    // 四柱全部稳定回到着地零点(0.00m)后同时就绪
    for (uint8_t k = 0U; k < LIFT_INIT_STABLE_CYCLES; k++)
    {
        Push_All_Height_Feedback(lift, 0.00f, 0.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }
    assert(lift.Is_Ready());
    assert(lift.Is_Init_Height_Reached());
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Enum_Lift_Column col = static_cast<Enum_Lift_Column>(i);
        assert(lift.Get_Column_Init_Status(col) == Lift_Init_Status_READY);
        Near(lift.Get_Column_Height(col), 0.00f);
        Near(lift.Get_Column_Target_Height(col), 0.00f);
    }

    // 非法输入与软限位([-0.40m, +0.15m])拦截
    assert(lift.Set_Target_Height(NAN) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Target_Height(LIFT_MIN_HEIGHT_M - 0.01f) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Target_Height(LIFT_MAX_HEIGHT_M + 0.01f) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Target_Height(0.04f, -0.1f) == Lift_Result_INVALID_TARGET);
    assert(lift.Lift_Rod(-0.01f) == Lift_Result_INVALID_TARGET);
    assert(lift.Lift_Chassis(-0.01f) == Lift_Result_INVALID_TARGET);
    Near(lift.Get_Column_Target_Height(Lift_Column_LF), 0.00f);

    // 杆抬升4cm(+0.04m)
    assert(lift.Lift_Rod(LIFT_ROD_LIFT_HEIGHT_M, 0.14f) == Lift_Result_ACCEPTED);
    Push_All_Height_Feedback(lift, 0.04f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Enum_Lift_Column col = static_cast<Enum_Lift_Column>(i);
        Near(Lift_Motors[i]->Get_Control_Angle(), lift.Height_To_Motor_Angle(col, 0.04f));
        Near(Lift_Motors[i]->Get_Control_Omega(), 4.0f);
        Near(lift.Get_Column_Target_Height(col), 0.04f);
    }

    // 底盘抬升35cm(柱子相对零点下伸-0.35m, 与杆抬升方向相反)
    assert(lift.Lift_Chassis(LIFT_CHASSIS_LIFT_HEIGHT_M) == Lift_Result_ACCEPTED);
    Push_All_Height_Feedback(lift, -0.35f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        const Enum_Lift_Column col = static_cast<Enum_Lift_Column>(i);
        Near(Lift_Motors[i]->Get_Control_Angle(), lift.Height_To_Motor_Angle(col, -0.35f));
        Near(Lift_Motors[i]->Get_Control_Omega(), LIFT_DEFAULT_OMEGA_RAD_S);
        Near(lift.Get_Column_Target_Height(col), -0.35f);
    }
    Near(Lift_Motors[Lift_Column_LF]->Get_Control_Angle(), -10.0f);
    Near(Lift_Motors[Lift_Column_RF]->Get_Control_Angle(), 10.0f);

    // 回到零点与单柱目标、失能复位
    assert(lift.Return_To_Zero(0.07f) == Lift_Result_ACCEPTED);
    Push_All_Height_Feedback(lift, 0.0f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    Near(Lift_Motors[Lift_Column_LF]->Get_Control_Angle(), 0.0f);
    Near(Lift_Motors[Lift_Column_LF]->Get_Control_Omega(), 2.0f);

    assert(lift.Set_Column_Target_Height(Lift_Column_RF, 0.04f, 0.07f) == Lift_Result_ACCEPTED);
    Push_All_Height_Feedback(lift, 0.0f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    Near(Lift_Motors[Lift_Column_RF]->Get_Control_Angle(), lift.Height_To_Motor_Angle(Lift_Column_RF, 0.04f));
    Near(Lift_Motors[Lift_Column_RF]->Get_Control_Omega(), 2.0f);
    Near(Lift_Motors[Lift_Column_LF]->Get_Control_Angle(), 0.0f);

    assert(lift.Set_Enable(false) == Lift_Result_ACCEPTED);
    assert(!lift.Get_Enable());
    assert(!lift.Is_Ready());
    Assert_All_Motors_Disabled();
}

void Test_Init_Timeout_And_Fault_Lock()
{
    Reset_All_Lift_Motors();
    Struct_Lift_Parameter param;
    param.Init_Timeout_Cycles = 5U;
    param.Feedback_Timeout_Cycles = 10U;
    Class_Lift_Control lift;
    lift.Init(param);

    assert(lift.Set_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback(); // cycle 1: WAIT_FEEDBACK

    // 前3柱持续反馈在0cm, 第4柱LB一直失联超时 -> 必须四柱同步失能锁故障
    for (int step = 0; step < 5; step++)
    {
        Push_Motor_Feedback(&DM_Lift_LF, lift.Height_To_Motor_Angle(Lift_Column_LF, 0.00f), 0.0f);
        Push_Motor_Feedback(&DM_Lift_RF, lift.Height_To_Motor_Angle(Lift_Column_RF, 0.00f), 0.0f);
        Push_Motor_Feedback(&DM_Lift_RB, lift.Height_To_Motor_Angle(Lift_Column_RB, 0.00f), 0.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }

    assert(lift.Get_Fault());
    assert(!lift.Get_Enable());
    assert(!lift.Is_Ready());
    assert(lift.Get_Column_Init_Status(Lift_Column_LB) == Lift_Init_Status_TIMEOUT);
    Assert_All_Motors_Disabled();

    // 未明确清除故障前不允许直接重新使能
    assert(lift.Set_Enable(true) == Lift_Result_FAULT);
    assert(lift.Set_Enable(false, false) == Lift_Result_ACCEPTED);
    assert(lift.Get_Fault());
    assert(lift.Set_Enable(true) == Lift_Result_FAULT);

    // 显式失能并清故障后可恢复使能
    assert(lift.Set_Enable(false, true) == Lift_Result_ACCEPTED);
    assert(!lift.Get_Fault());
    assert(lift.Set_Enable(true) == Lift_Result_ACCEPTED);
}

void Test_Runtime_Feedback_Loss_And_Motor_Error_Shutdown()
{
    Reset_All_Lift_Motors();
    Struct_Lift_Parameter param;
    param.Stable_Cycles = 3U;
    param.Feedback_Timeout_Cycles = 4U;
    Class_Lift_Control lift;
    lift.Init(param);

    assert(lift.Set_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t k = 0U; k < 4U; k++)
    {
        Push_All_Height_Feedback(lift, 0.00f, 0.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }
    assert(lift.Is_Ready());

    // 运行中LF单柱停止更新反馈达到Feedback_Timeout_Cycles -> 全部四柱立即失能
    for (uint8_t k = 0U; k < 4U; k++)
    {
        Push_Motor_Feedback(&DM_Lift_RF, lift.Height_To_Motor_Angle(Lift_Column_RF, 0.00f), 0.0f);
        Push_Motor_Feedback(&DM_Lift_RB, lift.Height_To_Motor_Angle(Lift_Column_RB, 0.00f), 0.0f);
        Push_Motor_Feedback(&DM_Lift_LB, lift.Height_To_Motor_Angle(Lift_Column_LB, 0.00f), 0.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }
    assert(lift.Get_Fault());
    assert(!lift.Get_Enable());
    Assert_All_Motors_Disabled();

    // 清除故障重新就绪后, 模拟电机报错状态码(0x8)与100ms掉线检测
    assert(lift.Set_Enable(false, true) == Lift_Result_ACCEPTED);
    assert(lift.Set_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t k = 0U; k < 4U; k++)
    {
        Push_All_Height_Feedback(lift, 0.00f, 0.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }
    assert(lift.Is_Ready());

    Push_Motor_Feedback(&DM_Lift_LF, lift.Height_To_Motor_Angle(Lift_Column_LF, 0.00f), 0.0f);
    Push_Motor_Feedback(&DM_Lift_RF, lift.Height_To_Motor_Angle(Lift_Column_RF, 0.00f), 0.0f,
                        static_cast<Enum_Motor_DM_Control_Status_Normal>(0x8));
    Push_Motor_Feedback(&DM_Lift_RB, lift.Height_To_Motor_Angle(Lift_Column_RB, 0.00f), 0.0f);
    Push_Motor_Feedback(&DM_Lift_LB, lift.Height_To_Motor_Angle(Lift_Column_LB, 0.00f), 0.0f);
    const int send_before = Lift_Motors[Lift_Column_LF]->Get_Fake_State().send_count;
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(lift.Get_Fault());
    assert(Lift_Motors[Lift_Column_LF]->Get_Fake_State().send_count == send_before);
    Assert_All_Motors_Disabled();

    // 100ms在线检出单柱掉线同样锁故障并失能四柱
    assert(lift.Set_Enable(false, true) == Lift_Result_ACCEPTED);
    assert(lift.Set_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    for (uint8_t k = 0U; k < 4U; k++)
    {
        Push_All_Height_Feedback(lift, 0.00f, 0.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }
    assert(lift.Is_Ready());
    DM_Lift_RB.Get_Fake_State().status = Motor_DM_Status_DISABLE;
    lift.TIM_100ms_PeriodElapsedCallback();
    assert(lift.Get_Fault());
    Assert_All_Motors_Disabled();
}

void Test_Rear_2325_Speed_Mode_And_Safety()
{
    Reset_All_Lift_Motors();
    Struct_Lift_Parameter param;
    param.Feedback_Timeout_Cycles = 4U;
    Class_Lift_Control lift;
    lift.Init(param);

    assert(!lift.Get_Rear_Enable());
    assert(!lift.Is_Rear_Ready());
    assert(!lift.Get_Rear_Fault());
    assert(lift.Set_Rear_Omega(5.0f, 5.0f) == Lift_Result_NOT_READY);

    // 单独使能后两杆2325, 不影响4310升降柱和0x07滑车
    assert(lift.Set_Rear_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(DM_Lift_Rear_L.Get_Motor_Enable());
    assert(DM_Lift_Rear_R.Get_Motor_Enable());
    assert(DM_Lift_Rear_L.Get_Control_Omega() == 0.0f);
    assert(DM_Lift_Rear_R.Get_Control_Omega() == 0.0f);
    assert(!lift.Is_Rear_Ready());
    Assert_All_Motors_Disabled();
    assert(!DM_Lift_Slider.Get_Motor_Enable());

    // 收到双方有效反馈后进入READY
    Push_Motor_Feedback(&DM_Lift_Rear_L, 0.0f, 0.0f);
    Push_Motor_Feedback(&DM_Lift_Rear_R, 0.0f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(lift.Is_Rear_Ready());

    // 支持左右独立角速度及对称同向角速度(按CAD镜像默认左-1/右+1), 拦截超限与NaN
    assert(lift.Set_Rear_Omega(NAN, 5.0f) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Rear_Omega(LIFT_REAR_OMEGA_LIMIT_RAD_S + 1.0f, 0.0f) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Rear_Omega(10.0f, -15.0f) == Lift_Result_ACCEPTED);
    Push_Motor_Feedback(&DM_Lift_Rear_L, 0.0f, 10.0f);
    Push_Motor_Feedback(&DM_Lift_Rear_R, 0.0f, -15.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    Near(DM_Lift_Rear_L.Get_Control_Omega(), 10.0f);
    Near(DM_Lift_Rear_R.Get_Control_Omega(), -15.0f);

    assert(lift.Set_Rear_Same_Omega(12.0f) == Lift_Result_ACCEPTED);
    Push_Motor_Feedback(&DM_Lift_Rear_L, 0.0f, -12.0f);
    Push_Motor_Feedback(&DM_Lift_Rear_R, 0.0f, 12.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    Near(DM_Lift_Rear_L.Get_Control_Omega(), -12.0f);
    Near(DM_Lift_Rear_R.Get_Control_Omega(), 12.0f);
    Near(lift.Get_Rear_Omega(Lift_Rear_L), -12.0f);
    Near(lift.Get_Rear_Omega(Lift_Rear_R), 12.0f);

    // 单侧丢失反馈达到Feedback_Timeout_Cycles -> 后两杆2325同步失能锁故障
    for (uint8_t k = 0U; k < 4U; k++)
    {
        Push_Motor_Feedback(&DM_Lift_Rear_R, 0.0f, 12.0f);
        lift.TIM_10ms_PeriodElapsedCallback();
    }
    assert(lift.Get_Rear_Fault());
    assert(!lift.Get_Rear_Enable());
    assert(!lift.Is_Rear_Ready());
    assert(!DM_Lift_Rear_L.Get_Motor_Enable() && !DM_Lift_Rear_R.Get_Motor_Enable());
    assert(DM_Lift_Rear_L.Get_Control_Omega() == 0.0f && DM_Lift_Rear_R.Get_Control_Omega() == 0.0f);
    assert(!lift.Get_Fault()); // 4310状态保持独立

    // 未清故障不允许重使能, 显式清故障后恢复
    assert(lift.Set_Rear_Enable(true) == Lift_Result_FAULT);
    assert(lift.Set_Rear_Enable(false, true) == Lift_Result_ACCEPTED);
    assert(!lift.Get_Rear_Fault());
    assert(lift.Set_Rear_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    Push_Motor_Feedback(&DM_Lift_Rear_L, 0.0f, 0.0f);
    Push_Motor_Feedback(&DM_Lift_Rear_R, 0.0f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(lift.Is_Rear_Ready());

    // 100ms掉线检测同步保护
    DM_Lift_Rear_R.Get_Fake_State().status = Motor_DM_Status_DISABLE;
    lift.TIM_100ms_PeriodElapsedCallback();
    assert(lift.Get_Rear_Fault());
    assert(!DM_Lift_Rear_L.Get_Motor_Enable() && !DM_Lift_Rear_R.Get_Motor_Enable());
}

void Test_Slider_2325_Position_Velocity_And_Safety()
{
    Reset_All_Lift_Motors();
    Struct_Lift_Parameter param;
    param.Feedback_Timeout_Cycles = 4U;
    Class_Lift_Control lift;
    lift.Init(param);

    assert(!lift.Get_Slider_Enable());
    assert(!lift.Is_Slider_Ready());
    assert(!lift.Get_Slider_Fault());
    assert(lift.Set_Slider_Target(1.0f) == Lift_Result_NOT_READY);

    // 使能后等首帧新反馈, 并以当前角锁定初值防止上电突跳
    assert(lift.Set_Slider_Enable(true) == Lift_Result_ACCEPTED);
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(DM_Lift_Slider.Get_Motor_Enable());
    assert(DM_Lift_Slider.Get_Control_Omega() == 0.0f);
    assert(!lift.Is_Slider_Ready());

    Push_Motor_Feedback(&DM_Lift_Slider, 1.5f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(lift.Is_Slider_Ready());
    Near(lift.Get_Slider_Target_Angle(), 1.5f);
    Near(DM_Lift_Slider.Get_Control_Angle(), 1.5f);
    Near(DM_Lift_Slider.Get_Control_Omega(), LIFT_SLIDER_DEFAULT_OMEGA_RAD_S);

    // 正常目标与超限/非法参数检查
    assert(lift.Set_Slider_Target(NAN) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Slider_Target(LIFT_SLIDER_MAX_ANGLE_RAD + 0.5f) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Slider_Target(3.0f, -1.0f) == Lift_Result_INVALID_TARGET);
    assert(lift.Set_Slider_Target(3.0f, 8.0f) == Lift_Result_ACCEPTED);
    Push_Motor_Feedback(&DM_Lift_Slider, 3.0f, 0.0f);
    lift.TIM_10ms_PeriodElapsedCallback();
    Near(DM_Lift_Slider.Get_Control_Angle(), 3.0f);
    Near(DM_Lift_Slider.Get_Control_Omega(), 8.0f);
    Near(lift.Get_Slider_Angle(), 3.0f);

    // 电机报错状态码触发立即失能且本周期不发清错重使能帧
    Push_Motor_Feedback(&DM_Lift_Slider, 3.0f, 0.0f, static_cast<Enum_Motor_DM_Control_Status_Normal>(0x8));
    const int send_before = DM_Lift_Slider.Get_Fake_State().send_count;
    lift.TIM_10ms_PeriodElapsedCallback();
    assert(lift.Get_Slider_Fault());
    assert(!DM_Lift_Slider.Get_Motor_Enable());
    assert(DM_Lift_Slider.Get_Control_Omega() == 0.0f);
    assert(DM_Lift_Slider.Get_Fake_State().send_count == send_before);

    assert(lift.Set_Slider_Enable(true) == Lift_Result_FAULT);
    assert(lift.Set_Slider_Enable(false, true) == Lift_Result_ACCEPTED);
    assert(!lift.Get_Slider_Fault());
}
} // namespace

int main()
{
    Test_Motor_Lift_Init_Binding();
    Test_Height_Angle_And_Symmetric_Directions();
    Test_Enable_Auto_Home_To_Zero_And_Target_Control();
    Test_Init_Timeout_And_Fault_Lock();
    Test_Runtime_Feedback_Loss_And_Motor_Error_Shutdown();
    Test_Rear_2325_Speed_Mode_And_Safety();
    Test_Slider_2325_Position_Velocity_And_Safety();
    return 0;
}
