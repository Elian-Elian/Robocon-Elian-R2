/**
 * @file mod_gripper_control.cpp
 * @brief 左右对称双侧夹爪DM2325位置速度控制模块
 *
 * @note 两台DM-S2325-1EC挂载CAN1（0x08/0x09），默认失能；使能后等双方ENABLE反馈并锁定当前角防突跳。
 * @note 任一侧报错、丢帧或100ms掉线时，双侧同步失能并锁故障，直至显式清故障。
 */

/* Includes ------------------------------------------------------------------*/

#include "mod_gripper_control.h"

/* Exported variables --------------------------------------------------------*/

Class_Gripper_Control Gripper_Control;

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化夹爪控制器，保持双侧DM2325默认失能
 */
void Class_Gripper_Control::Init(const Struct_Gripper_Parameter &Parameter)
{
    this->Parameter = Parameter;
    Config_Valid = (fabsf(Parameter.Direction[0]) == 1.0f && fabsf(Parameter.Direction[1]) == 1.0f &&
                    isfinite(Parameter.Min_Angle_Rad) && isfinite(Parameter.Max_Angle_Rad) && Parameter.Min_Angle_Rad <= Parameter.Max_Angle_Rad &&
                    isfinite(Parameter.Default_Omega_Rad_S) && Parameter.Default_Omega_Rad_S > 0.0f && Parameter.Default_Omega_Rad_S <= DM_GRIPPER_OMEGA_MAX &&
                    Parameter.Enable_Timeout_Cycles > 0U && Parameter.Feedback_Timeout_Cycles > 0U);
    Disable_Motors(false);
}

/**
 * @brief 获取指定侧夹爪等效正向反馈角度, rad
 */
float Class_Gripper_Control::Get_Angle(Enum_Gripper_Side Side) const
{
    if (Side >= Gripper_Side_Number || !Config_Valid) { return 0.0f; }
    return (Parameter.Direction[Side] * Motor[Side]->Get_Now_Total_Angle());
}

/**
 * @brief 获取指定侧夹爪当前目标角度, rad
 */
float Class_Gripper_Control::Get_Target_Angle(Enum_Gripper_Side Side) const
{
    return (Side < Gripper_Side_Number) ? Motor_State[Side].Target_Angle_Rad : 0.0f;
}

/**
 * @brief 获取指定侧夹爪等效正向角速度, rad/s
 */
float Class_Gripper_Control::Get_Omega(Enum_Gripper_Side Side) const
{
    if (Side >= Gripper_Side_Number || !Config_Valid) { return 0.0f; }
    return (Parameter.Direction[Side] * Motor[Side]->Get_Now_Omega());
}

/**
 * @brief 申请使能或失能夹爪；故障锁定时须以Clear_Fault=true显式失能清除
 */
Enum_Gripper_Result Class_Gripper_Control::Set_Enable(bool Enable, bool Clear_Fault)
{
    if (!Config_Valid) { return Gripper_Result_NOT_READY; }
    if (!Enable)
    {
        Disable_Motors(Clear_Fault ? false : Fault);
        return Gripper_Result_ACCEPTED;
    }
    if (Fault) { return Gripper_Result_FAULT; }
    if (Enabled) { return Gripper_Result_ACCEPTED; }

    Enabled = true;
    Status = Gripper_Status_DISABLED;
    Enable_Elapsed_Cycles = 0U;
    Motor_State[0] = {};
    Motor_State[1] = {};
    return Gripper_Result_ACCEPTED;
}

/**
 * @brief 单侧设置夹爪目标角度(rad)与速度上限(rad/s，传0使用默认速度)
 */
Enum_Gripper_Result Class_Gripper_Control::Set_Target_Angle(Enum_Gripper_Side Side, float Angle_Rad, float Omega_Limit_Rad_S)
{
    if (Fault) { return Gripper_Result_FAULT; }
    if (!Is_Ready()) { return Gripper_Result_NOT_READY; }
    float omega = 0.0f;
    if (Side >= Gripper_Side_Number || !isfinite(Angle_Rad) || Angle_Rad < Parameter.Min_Angle_Rad || Angle_Rad > Parameter.Max_Angle_Rad || !Check_Omega_Limit(Omega_Limit_Rad_S, omega))
    {
        return Gripper_Result_INVALID_TARGET;
    }

    Motor_State[Side].Target_Angle_Rad = Angle_Rad;
    Motor_State[Side].Target_Omega_Rad_S = omega;
    return Gripper_Result_ACCEPTED;
}

/**
 * @brief 分别设置左右侧目标角度(rad)与统一速度上限(rad/s)
 */
Enum_Gripper_Result Class_Gripper_Control::Set_Both_Target_Angle(float Left_Angle_Rad, float Right_Angle_Rad, float Omega_Limit_Rad_S)
{
    if (Fault) { return Gripper_Result_FAULT; }
    if (!Is_Ready()) { return Gripper_Result_NOT_READY; }
    float omega = 0.0f;
    if (!isfinite(Left_Angle_Rad) || Left_Angle_Rad < Parameter.Min_Angle_Rad || Left_Angle_Rad > Parameter.Max_Angle_Rad ||
        !isfinite(Right_Angle_Rad) || Right_Angle_Rad < Parameter.Min_Angle_Rad || Right_Angle_Rad > Parameter.Max_Angle_Rad ||
        !Check_Omega_Limit(Omega_Limit_Rad_S, omega))
    {
        return Gripper_Result_INVALID_TARGET;
    }

    Motor_State[Gripper_Side_L].Target_Angle_Rad = Left_Angle_Rad;
    Motor_State[Gripper_Side_L].Target_Omega_Rad_S = omega;
    Motor_State[Gripper_Side_R].Target_Angle_Rad = Right_Angle_Rad;
    Motor_State[Gripper_Side_R].Target_Omega_Rad_S = omega;
    return Gripper_Result_ACCEPTED;
}

/**
 * @brief 按对称正向同步设置双侧相同目标角度(rad)与速度上限(rad/s)
 */
Enum_Gripper_Result Class_Gripper_Control::Set_Same_Target_Angle(float Angle_Rad, float Omega_Limit_Rad_S)
{
    return Set_Both_Target_Angle(Angle_Rad, Angle_Rad, Omega_Limit_Rad_S);
}

/**
 * @brief 每10ms执行一次夹爪状态机、安全监控与CAN1发送
 */
void Class_Gripper_Control::TIM_10ms_PeriodElapsedCallback()
{
    if (!Config_Valid || !Enabled || Fault)
    {
        Disable_Motors(Fault);
        return;
    }

    // 使能首周期发起Enter，并锁零速度等待双侧有效反馈
    if (Status == Gripper_Status_DISABLED)
    {
        Status = Gripper_Status_WAIT_FEEDBACK;
        Enable_Elapsed_Cycles = 1U;
        for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
        {
            Motor_State[i] = {};
            Motor_State[i].Rx_Count = Motor[i]->Get_Rx_Update_Count();
            if (!Motor[i]->Get_Motor_Enable()) { Motor[i]->CAN_Send_Enter(); }
            Motor[i]->Set_Control_Angle(Motor[i]->Get_Total_Angle_Initialized() ? Motor[i]->Get_Now_Total_Angle() : 0.0f);
            Motor[i]->Set_Control_Omega(0.0f);
            Motor[i]->TIM_Send_PeriodElapsedCallback();
        }
        return;
    }

    bool all_ready = true;
    for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
    {
        Struct_Gripper_Motor_State &s = Motor_State[i];
        const uint32_t rx = Motor[i]->Get_Rx_Update_Count();
        const bool rx_updated = (rx != s.Rx_Count);
        if (rx_updated) { s.Rx_Count = rx; s.Rx_Lost_Cycles = 0U; }
        else if (s.Rx_Lost_Cycles < UINT16_MAX) { s.Rx_Lost_Cycles++; }

        const Enum_Motor_DM_Control_Status_Normal ctrl = Motor[i]->Get_Control_Status();
        if (ctrl != Motor_DM_Control_Status_DISABLE && ctrl != Motor_DM_Control_Status_ENABLE)
        {
            Disable_Motors(true); // 电机报错，双侧立即失能且本周期不再发送清错/使能帧
            return;
        }

        if (!s.Ready)
        {
            if (rx_updated && ctrl == Motor_DM_Control_Status_ENABLE)
            {
                s.Ready = true;
                s.Target_Angle_Rad = Parameter.Direction[i] * Motor[i]->Get_Now_Total_Angle();
                s.Target_Omega_Rad_S = Parameter.Default_Omega_Rad_S;
            }
            else
            {
                all_ready = false;
                Motor[i]->Set_Control_Omega(0.0f);
                continue;
            }
        }

        if (ctrl != Motor_DM_Control_Status_ENABLE || s.Rx_Lost_Cycles >= Parameter.Feedback_Timeout_Cycles)
        {
            Disable_Motors(true);
            return;
        }
        Motor[i]->Set_Control_Angle(Parameter.Direction[i] * s.Target_Angle_Rad);
        Motor[i]->Set_Control_Omega(s.Target_Omega_Rad_S);
    }

    if (Status == Gripper_Status_WAIT_FEEDBACK)
    {
        if (all_ready) { Status = Gripper_Status_READY; }
        else if (Enable_Elapsed_Cycles >= Parameter.Enable_Timeout_Cycles) { Disable_Motors(true); return; }
        else { Enable_Elapsed_Cycles++; }
    }

    for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
    {
        Motor[i]->TIM_Send_PeriodElapsedCallback();
    }
}

/**
 * @brief 每100ms检测夹爪在线状态，就绪后任一侧掉线立即双侧失能锁故障
 */
void Class_Gripper_Control::TIM_100ms_PeriodElapsedCallback()
{
    Motor[0]->TIM_100ms_Alive_PeriodElapsedCallback();
    Motor[1]->TIM_100ms_Alive_PeriodElapsedCallback();
    if (Is_Ready() && (Motor[0]->Get_Status() == Motor_DM_Status_DISABLE || Motor[1]->Get_Status() == Motor_DM_Status_DISABLE))
    {
        Disable_Motors(true);
    }
}

bool Class_Gripper_Control::Check_Omega_Limit(float Omega_Limit_Rad_S, float &Resolved_Omega) const
{
    if (!isfinite(Omega_Limit_Rad_S) || Omega_Limit_Rad_S < 0.0f) { return false; }
    Resolved_Omega = (Omega_Limit_Rad_S == 0.0f) ? Parameter.Default_Omega_Rad_S : fminf(Omega_Limit_Rad_S, DM_GRIPPER_OMEGA_MAX);
    return true;
}

void Class_Gripper_Control::Disable_Motors(bool Keep_Fault)
{
    Enabled = false;
    Fault = Keep_Fault;
    Status = Keep_Fault ? Gripper_Status_FAULT : Gripper_Status_DISABLED;
    Enable_Elapsed_Cycles = 0U;
    for (uint8_t i = 0U; i < Gripper_Side_Number; i++)
    {
        Motor[i]->Set_Control_Omega(0.0f);
        if (Motor[i]->Get_Motor_Enable()) { Motor[i]->CAN_Send_Exit(); }
        Motor_State[i] = {};
    }
}
