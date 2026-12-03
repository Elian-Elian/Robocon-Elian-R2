/**
 * @file mod_lift_control.cpp
 * @brief 四立柱4310升降控制模块
 *
 * @note 齿轮齿条分度圆半径0.035m，电机按CAN2顺时针LF(0x01)~LB(0x04)排布。
 * @note 模仿底盘舵向安全逻辑：上电及Init后默认失能；使能后等反馈并同步上移至10cm；任一柱超时、报错或掉线时四柱同步失能锁故障。
 */

/* Includes ------------------------------------------------------------------*/

#include "mod_lift_control.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

Class_Lift_Control Lift_Control;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化升降控制器，保持4310及2325全部电机默认失能
 *
 * @param Parameter 升降几何、方向、初始化目标及安全阈值配置
 */
void Class_Lift_Control::Init(const Struct_Lift_Parameter &Parameter)
{
    this->Parameter = Parameter;
    Config_Valid = Validate_Parameter(this->Parameter);
    Disable_All_Motors(false);
    Disable_2325_Group(Rear_Motor, Rear_State, Lift_Rear_Number, Rear_Enabled, Rear_Fault, false);
    Class_Motor_DM_Normal *slider_motor = &DM_Lift_Slider;
    Disable_2325_Group(&slider_motor, &Slider_State, 1U, Slider_Enabled, Slider_Fault, false);
}

/**
 * @brief 柱子高度(m)换算为机构等效正转角(rad)
 *
 * @param Height_M 相对着地零点向上的高度, m
 * @param Gear_Pitch_Radius_M 齿轮分度圆半径, m
 * @return float 机构等效正转角, rad
 */
float Class_Lift_Control::Height_To_Mechanism_Angle(float Height_M, float Gear_Pitch_Radius_M)
{
    if (!isfinite(Height_M) || !isfinite(Gear_Pitch_Radius_M) || Gear_Pitch_Radius_M <= 0.0f)
    {
        return (0.0f);
    }
    return (Height_M / Gear_Pitch_Radius_M);
}

/**
 * @brief 机构等效正转角(rad)换算为柱子高度(m)
 *
 * @param Mechanism_Angle_Rad 机构等效正转角, rad
 * @param Gear_Pitch_Radius_M 齿轮分度圆半径, m
 * @return float 相对着地零点向上的高度, m
 */
float Class_Lift_Control::Mechanism_To_Height(float Mechanism_Angle_Rad, float Gear_Pitch_Radius_M)
{
    if (!isfinite(Mechanism_Angle_Rad) || !isfinite(Gear_Pitch_Radius_M) || Gear_Pitch_Radius_M <= 0.0f)
    {
        return (0.0f);
    }
    return (Mechanism_Angle_Rad * Gear_Pitch_Radius_M);
}

/**
 * @brief 柱子升降线速度(m/s)换算为电机角速度上限(rad/s)
 *
 * @param Speed_MPS 柱子升降速率, m/s
 * @param Gear_Pitch_Radius_M 齿轮分度圆半径, m
 * @return float 非负电机角速度, rad/s
 */
float Class_Lift_Control::Speed_To_Motor_Omega(float Speed_MPS, float Gear_Pitch_Radius_M)
{
    if (!isfinite(Speed_MPS) || !isfinite(Gear_Pitch_Radius_M) || Gear_Pitch_Radius_M <= 0.0f)
    {
        return (0.0f);
    }
    return (fabsf(Speed_MPS) / Gear_Pitch_Radius_M);
}

/**
 * @brief 电机角速度(rad/s)换算为柱子线速度(m/s)
 *
 * @param Omega_Rad_S 电机角速度, rad/s
 * @param Gear_Pitch_Radius_M 齿轮分度圆半径, m
 * @return float 柱子升降速率, m/s
 */
float Class_Lift_Control::Motor_Omega_To_Speed(float Omega_Rad_S, float Gear_Pitch_Radius_M)
{
    if (!isfinite(Omega_Rad_S) || !isfinite(Gear_Pitch_Radius_M) || Gear_Pitch_Radius_M <= 0.0f)
    {
        return (0.0f);
    }
    return (fabsf(Omega_Rad_S) * Gear_Pitch_Radius_M);
}

/**
 * @brief 将柱子向上目标高度(m)按对应柱子装配方向换算为电机位置(rad)
 *
 * @param Column 立柱编号
 * @param Height_M 相对着地零点向上的高度, m
 * @return float 电机位置指令, rad
 */
float Class_Lift_Control::Height_To_Motor_Angle(Enum_Lift_Column Column, float Height_M) const
{
    if (Column >= Lift_Column_Number || !Config_Valid)
    {
        return (0.0f);
    }
    return (Parameter.Direction[Column] * Height_To_Mechanism_Angle(Height_M, Parameter.Gear_Pitch_Radius_M));
}

/**
 * @brief 将电机当前连续角度(rad)换算为对应柱子当前高度(m)
 *
 * @param Column 立柱编号
 * @param Motor_Angle_Rad 电机连续角度, rad
 * @return float 相对着地零点向上的高度, m
 */
float Class_Lift_Control::Motor_To_Height(Enum_Lift_Column Column, float Motor_Angle_Rad) const
{
    if (Column >= Lift_Column_Number || !Config_Valid)
    {
        return (0.0f);
    }
    return (Parameter.Direction[Column] * Mechanism_To_Height(Motor_Angle_Rad, Parameter.Gear_Pitch_Radius_M));
}

/**
 * @brief 判断四立柱是否全部完成10cm初始化上移并处于就绪状态
 */
bool Class_Lift_Control::Is_Ready() const
{
    if (!Config_Valid || !Enabled || Fault)
    {
        return (false);
    }
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        if (Column_State[i].Init_Status != Lift_Init_Status_READY)
        {
            return (false);
        }
    }
    return (true);
}

/**
 * @brief 判断使能初始化10cm上移是否已全部到位
 */
bool Class_Lift_Control::Is_Init_Height_Reached() const
{
    return (Is_Ready());
}

/**
 * @brief 获取指定立柱当前反馈高度, m
 */
float Class_Lift_Control::Get_Column_Height(Enum_Lift_Column Column) const
{
    if (Column >= Lift_Column_Number || !Config_Valid)
    {
        return (0.0f);
    }
    return (Motor_To_Height(Column, Motor[Column]->Get_Now_Total_Angle()));
}

/**
 * @brief 获取指定立柱当前目标高度, m
 */
float Class_Lift_Control::Get_Column_Target_Height(Enum_Lift_Column Column) const
{
    if (Column >= Lift_Column_Number)
    {
        return (0.0f);
    }
    return (Column_State[Column].Target_Height_M);
}

/**
 * @brief 获取指定立柱当前初始化状态
 */
Enum_Lift_Init_Status Class_Lift_Control::Get_Column_Init_Status(Enum_Lift_Column Column) const
{
    if (Column >= Lift_Column_Number)
    {
        return (Lift_Init_Status_DISABLED);
    }
    return (Column_State[Column].Init_Status);
}

/**
 * @brief 判断后两杆2325是否均已收到使能反馈并就绪
 */
bool Class_Lift_Control::Is_Rear_Ready() const
{
    if (!Config_Valid || !Rear_Enabled || Rear_Fault)
    {
        return (false);
    }
    for (uint8_t i = 0U; i < Lift_Rear_Number; i++)
    {
        if (Rear_State[i].Status != Lift_Init_Status_READY)
        {
            return (false);
        }
    }
    return (true);
}

/**
 * @brief 获取后两杆2325指定电机的当前反馈角速度, rad/s
 */
float Class_Lift_Control::Get_Rear_Omega(Enum_Lift_Rear_Wheel Wheel) const
{
    if (Wheel >= Lift_Rear_Number || !Config_Valid)
    {
        return (0.0f);
    }
    return (Rear_Motor[Wheel]->Get_Now_Omega());
}

/**
 * @brief 判断前滑车2325是否已收到使能反馈并就绪
 */
bool Class_Lift_Control::Is_Slider_Ready() const
{
    return (Config_Valid && Slider_Enabled && !Slider_Fault && Slider_State.Status == Lift_Init_Status_READY);
}

/**
 * @brief 获取前滑车2325按装配正向换算的当前连续角度, rad
 */
float Class_Lift_Control::Get_Slider_Angle() const
{
    if (!Config_Valid)
    {
        return (0.0f);
    }
    return (Parameter.Slider_Direction * DM_Lift_Slider.Get_Now_Total_Angle());
}

/**
 * @brief 获取前滑车2325按装配正向换算的当前角速度, rad/s
 */
float Class_Lift_Control::Get_Slider_Omega() const
{
    if (!Config_Valid)
    {
        return (0.0f);
    }
    return (Parameter.Slider_Direction * DM_Lift_Slider.Get_Now_Omega());
}

/**
 * @brief 申请使能或失能升降模块；故障锁定时须以Clear_Fault=true显式失能清除后才能再次使能
 *
 * @param Enable true申请使能并执行10cm初始化上移；false立即失能四柱
 * @param Clear_Fault 仅在Enable为false且明确确认故障时传true清除故障锁
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Enable(bool Enable, bool Clear_Fault)
{
    if (!Config_Valid)
    {
        return (Lift_Result_NOT_READY);
    }
    if (!Enable)
    {
        const bool keep_fault = Clear_Fault ? false : Fault;
        Disable_All_Motors(keep_fault);
        return (Lift_Result_ACCEPTED);
    }
    if (Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (Enabled)
    {
        return (Lift_Result_ACCEPTED);
    }

    Enabled = true;
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        Column_State[i] = {};
        Column_State[i].Target_Height_M = Parameter.Init_Height_M;
        Column_State[i].Target_Omega_Rad_S = Parameter.Init_Omega_Rad_S;
    }
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 使四立柱回到着地零点(0.00m)
 *
 * @param Speed_MPS 升降线速度上限, m/s (0表示使用Default_Omega_Rad_S)
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Return_To_Zero(float Speed_MPS)
{
    return (Set_Target_Height(Parameter.Init_Height_M, Speed_MPS));
}

/**
 * @brief 四立柱相对车体向上抬升(柱子离地)，正方向为柱子向上
 *
 * @param Height_M 立柱抬升高度, m (非负, 例如0.04m对应4cm)
 * @param Speed_MPS 升降线速度上限, m/s (0表示使用Default_Omega_Rad_S)
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Lift_Rod(float Height_M, float Speed_MPS)
{
    if (!isfinite(Height_M) || Height_M < 0.0f)
    {
        return (Lift_Result_INVALID_TARGET);
    }
    return (Set_Target_Height(Height_M, Speed_MPS));
}

/**
 * @brief 四立柱相对车体向下伸出以抬升底盘，运动方向与抬杆相反
 *
 * @param Height_M 底盘抬升高度, m (非负, 例如0.35m对应35cm，内部取负指令下伸)
 * @param Speed_MPS 升降线速度上限, m/s (0表示使用Default_Omega_Rad_S)
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Lift_Chassis(float Height_M, float Speed_MPS)
{
    if (!isfinite(Height_M) || Height_M < 0.0f)
    {
        return (Lift_Result_INVALID_TARGET);
    }
    return (Set_Target_Height(-Height_M, Speed_MPS));
}

/**
 * @brief 同步设置四立柱目标高度(m)与升降速率(m/s，传0使用默认速度)
 *
 * @param Height_M 相对着地零点向上的目标高度, m
 * @param Speed_MPS 升降线速度上限, m/s (0表示使用Default_Omega_Rad_S)
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Target_Height(float Height_M, float Speed_MPS)
{
    if (Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (!Is_Ready())
    {
        return (Lift_Result_NOT_READY);
    }
    float target_omega = 0.0f;
    if (!Target_Height_Valid(Height_M) || !Resolve_Target_Omega(Speed_MPS, target_omega))
    {
        return (Lift_Result_INVALID_TARGET);
    }
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        Column_State[i].Target_Height_M = Height_M;
        Column_State[i].Target_Omega_Rad_S = target_omega;
    }
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 单独设置某一立柱的目标高度(m)与升降速率(m/s，传0使用默认速度)
 *
 * @param Column 立柱编号
 * @param Height_M 相对着地零点向上的目标高度, m
 * @param Speed_MPS 升降线速度上限, m/s (0表示使用Default_Omega_Rad_S)
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Column_Target_Height(Enum_Lift_Column Column, float Height_M, float Speed_MPS)
{
    if (Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (!Is_Ready())
    {
        return (Lift_Result_NOT_READY);
    }
    float target_omega = 0.0f;
    if (Column >= Lift_Column_Number || !Target_Height_Valid(Height_M) || !Resolve_Target_Omega(Speed_MPS, target_omega))
    {
        return (Lift_Result_INVALID_TARGET);
    }
    Column_State[Column].Target_Height_M = Height_M;
    Column_State[Column].Target_Omega_Rad_S = target_omega;
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 申请使能或失能后两杆2325电机；故障锁定时须以Clear_Fault=true显式失能清除
 *
 * @param Enable true申请使能并等待反馈就绪；false立即失能
 * @param Clear_Fault 仅在Enable为false时传入true清除故障锁
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Rear_Enable(bool Enable, bool Clear_Fault)
{
    if (!Config_Valid)
    {
        return (Lift_Result_NOT_READY);
    }
    if (!Enable)
    {
        Disable_2325_Group(Rear_Motor, Rear_State, Lift_Rear_Number, Rear_Enabled, Rear_Fault, Clear_Fault ? false : Rear_Fault);
        return (Lift_Result_ACCEPTED);
    }
    if (Rear_Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (Rear_Enabled)
    {
        return (Lift_Result_ACCEPTED);
    }

    Rear_Enabled = true;
    for (uint8_t i = 0U; i < Lift_Rear_Number; i++)
    {
        Rear_State[i] = {};
    }
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 分别设置后两杆2325电机原始目标角速度, rad/s
 *
 * @param Left_Omega_Rad_S 左后杆0x05目标角速度, rad/s
 * @param Right_Omega_Rad_S 右后杆0x06目标角速度, rad/s
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Rear_Omega(float Left_Omega_Rad_S, float Right_Omega_Rad_S)
{
    if (Rear_Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (!Is_Rear_Ready())
    {
        return (Lift_Result_NOT_READY);
    }
    if (!isfinite(Left_Omega_Rad_S) || !isfinite(Right_Omega_Rad_S) || fabsf(Left_Omega_Rad_S) > Parameter.Rear_Omega_Max_Rad_S || fabsf(Right_Omega_Rad_S) > Parameter.Rear_Omega_Max_Rad_S)
    {
        return (Lift_Result_INVALID_TARGET);
    }

    Rear_State[Lift_Rear_L].Target_Omega_Rad_S = Left_Omega_Rad_S;
    Rear_State[Lift_Rear_R].Target_Omega_Rad_S = Right_Omega_Rad_S;
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 按三维镜像方向同步设置后两杆2325同向动作角速度, rad/s
 *
 * @param Forward_Omega_Rad_S 同向等效角速度, rad/s
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Rear_Same_Omega(float Forward_Omega_Rad_S)
{
    if (Rear_Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (!Is_Rear_Ready())
    {
        return (Lift_Result_NOT_READY);
    }
    if (!isfinite(Forward_Omega_Rad_S) || fabsf(Forward_Omega_Rad_S) > Parameter.Rear_Omega_Max_Rad_S)
    {
        return (Lift_Result_INVALID_TARGET);
    }

    Rear_State[Lift_Rear_L].Target_Omega_Rad_S = Parameter.Rear_Direction[Lift_Rear_L] * Forward_Omega_Rad_S;
    Rear_State[Lift_Rear_R].Target_Omega_Rad_S = Parameter.Rear_Direction[Lift_Rear_R] * Forward_Omega_Rad_S;
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 申请使能或失能前滑车2325电机；故障锁定时须以Clear_Fault=true显式失能清除
 *
 * @param Enable true申请使能并在首帧反馈后锁定当前角；false立即失能
 * @param Clear_Fault 仅在Enable为false时传入true清除故障锁
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Slider_Enable(bool Enable, bool Clear_Fault)
{
    if (!Config_Valid)
    {
        return (Lift_Result_NOT_READY);
    }
    if (!Enable)
    {
        Class_Motor_DM_Normal *slider_motor = &DM_Lift_Slider;
        Disable_2325_Group(&slider_motor, &Slider_State, 1U, Slider_Enabled, Slider_Fault, Clear_Fault ? false : Slider_Fault);
        return (Lift_Result_ACCEPTED);
    }
    if (Slider_Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (Slider_Enabled)
    {
        return (Lift_Result_ACCEPTED);
    }

    Slider_Enabled = true;
    Slider_State = {};
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 设置前滑车2325位置速度模式目标角度(rad)与速度上限(rad/s，传0使用默认速度)
 *
 * @param Target_Angle_Rad 装配正向等效目标角度, rad
 * @param Omega_Limit_Rad_S 速度上限, rad/s (0表示使用Slider_Default_Omega_Rad_S)
 * @return Enum_Lift_Result 操作结果
 */
Enum_Lift_Result Class_Lift_Control::Set_Slider_Target(float Target_Angle_Rad, float Omega_Limit_Rad_S)
{
    if (Slider_Fault)
    {
        return (Lift_Result_FAULT);
    }
    if (!Is_Slider_Ready())
    {
        return (Lift_Result_NOT_READY);
    }
    if (!isfinite(Target_Angle_Rad) || Target_Angle_Rad < Parameter.Slider_Min_Angle_Rad || Target_Angle_Rad > Parameter.Slider_Max_Angle_Rad)
    {
        return (Lift_Result_INVALID_TARGET);
    }
    if (!isfinite(Omega_Limit_Rad_S) || Omega_Limit_Rad_S < 0.0f)
    {
        return (Lift_Result_INVALID_TARGET);
    }

    float omega_limit = (Omega_Limit_Rad_S == 0.0f) ? Parameter.Slider_Default_Omega_Rad_S : Omega_Limit_Rad_S;
    if (omega_limit > DM_LIFT_2325_OMEGA_MAX)
    {
        omega_limit = DM_LIFT_2325_OMEGA_MAX;
    }

    Slider_State.Target_Angle_Rad = Target_Angle_Rad;
    Slider_State.Target_Omega_Rad_S = omega_limit;
    return (Lift_Result_ACCEPTED);
}

/**
 * @brief 每10ms独立执行4310四立柱、后两杆2325及前滑车2325控制状态机与CAN2发送
 */
void Class_Lift_Control::TIM_10ms_PeriodElapsedCallback()
{
    if (!Config_Valid || !Enabled || Fault)
    {
        Disable_All_Motors(Fault);
    }
    else
    {
        bool all_ok = true;
        for (uint8_t i = 0U; i < Lift_Column_Number; i++)
        {
            if (!Update_Column_Control(i))
            {
                all_ok = false;
            }
        }

        // 任一立柱超时、报错或丢失反馈，必须四柱全部立即失能防歪斜，且本周期不再发控制/清错帧
        if (!all_ok)
        {
            Disable_All_Motors(true);
            Fault = true;
        }
        else
        {
            for (uint8_t i = 0U; i < Lift_Column_Number; i++)
            {
                Motor[i]->TIM_Send_PeriodElapsedCallback();
            }
        }
    }

    Class_Motor_DM_Normal *slider_motor = &DM_Lift_Slider;
    Update_2325_Group_10ms(Rear_Motor, Rear_State, Lift_Rear_Number, Rear_Enabled, Rear_Fault, false, 1.0f);
    Update_2325_Group_10ms(&slider_motor, &Slider_State, 1U, Slider_Enabled, Slider_Fault, true, Parameter.Slider_Direction);
}

/**
 * @brief 每100ms独立检测4310四立柱、后两杆2325及前滑车2325在线状态
 */
void Class_Lift_Control::TIM_100ms_PeriodElapsedCallback()
{
    for (uint8_t i = 0U; i < Lift_Column_Number; i++) { Motor[i]->TIM_100ms_Alive_PeriodElapsedCallback(); }
    for (uint8_t i = 0U; i < Lift_Rear_Number; i++) { Rear_Motor[i]->TIM_100ms_Alive_PeriodElapsedCallback(); }
    DM_Lift_Slider.TIM_100ms_Alive_PeriodElapsedCallback();

    if (!Config_Valid) { return; }

    if (Enabled && !Fault)
    {
        for (uint8_t i = 0U; i < Lift_Column_Number; i++)
        {
            if (Column_State[i].Init_Status == Lift_Init_Status_READY && Motor[i]->Get_Status() == Motor_DM_Status_DISABLE)
            {
                Disable_All_Motors(true);
                Fault = true;
                break;
            }
        }
    }

    if (Is_Rear_Ready() && (Rear_Motor[0]->Get_Status() == Motor_DM_Status_DISABLE || Rear_Motor[1]->Get_Status() == Motor_DM_Status_DISABLE))
    {
        Disable_2325_Group(Rear_Motor, Rear_State, Lift_Rear_Number, Rear_Enabled, Rear_Fault, true);
    }

    if (Is_Slider_Ready() && DM_Lift_Slider.Get_Status() == Motor_DM_Status_DISABLE)
    {
        Class_Motor_DM_Normal *slider_motor = &DM_Lift_Slider;
        Disable_2325_Group(&slider_motor, &Slider_State, 1U, Slider_Enabled, Slider_Fault, true);
    }
}

/**
 * @brief 校验初始化配置参数与方向符号
 */
bool Class_Lift_Control::Validate_Parameter(const Struct_Lift_Parameter &Param) const
{
    if (!isfinite(Param.Gear_Pitch_Radius_M) || Param.Gear_Pitch_Radius_M <= 0.0f) { return false; }
    if (!isfinite(Param.Min_Height_M) || !isfinite(Param.Max_Height_M) || !isfinite(Param.Init_Height_M)) { return false; }
    if (Param.Min_Height_M > Param.Init_Height_M || Param.Init_Height_M > Param.Max_Height_M) { return false; }
    if (!isfinite(Param.Init_Omega_Rad_S) || Param.Init_Omega_Rad_S <= 0.0f || Param.Init_Omega_Rad_S > DM_LIFT_OMEGA_MAX) { return false; }
    if (!isfinite(Param.Default_Omega_Rad_S) || Param.Default_Omega_Rad_S <= 0.0f || Param.Default_Omega_Rad_S > DM_LIFT_OMEGA_MAX) { return false; }
    if (!isfinite(Param.Height_Tolerance_M) || Param.Height_Tolerance_M <= 0.0f || !isfinite(Param.Omega_Tolerance_Rad_S) || Param.Omega_Tolerance_Rad_S <= 0.0f) { return false; }
    if (Param.Stable_Cycles == 0U || Param.Init_Timeout_Cycles == 0U || Param.Feedback_Timeout_Cycles == 0U) { return false; }
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        if (Param.Direction[i] != 1.0f && Param.Direction[i] != -1.0f) { return false; }
    }
    if (fabsf(Param.Rear_Direction[0]) != 1.0f || fabsf(Param.Rear_Direction[1]) != 1.0f ||
        !isfinite(Param.Rear_Omega_Max_Rad_S) || Param.Rear_Omega_Max_Rad_S <= 0.0f || Param.Rear_Omega_Max_Rad_S > DM_LIFT_2325_OMEGA_MAX) { return false; }
    if (fabsf(Param.Slider_Direction) != 1.0f || !isfinite(Param.Slider_Min_Angle_Rad) || !isfinite(Param.Slider_Max_Angle_Rad) ||
        Param.Slider_Min_Angle_Rad > Param.Slider_Max_Angle_Rad || !isfinite(Param.Slider_Default_Omega_Rad_S) ||
        Param.Slider_Default_Omega_Rad_S <= 0.0f || Param.Slider_Default_Omega_Rad_S > DM_LIFT_2325_OMEGA_MAX) { return false; }
    return (true);
}

/**
 * @brief 检查目标高度是否合法且在软限位范围内
 */
bool Class_Lift_Control::Target_Height_Valid(float Height_M) const
{
    return (isfinite(Height_M) && Height_M >= Parameter.Min_Height_M && Height_M <= Parameter.Max_Height_M);
}

/**
 * @brief 将外部线速度参数(m/s)换算并限幅为电机角速度上限(rad/s)
 */
bool Class_Lift_Control::Resolve_Target_Omega(float Speed_MPS, float &Omega_Rad_S) const
{
    if (!isfinite(Speed_MPS) || Speed_MPS < 0.0f)
    {
        return (false);
    }
    if (Speed_MPS == 0.0f)
    {
        Omega_Rad_S = Parameter.Default_Omega_Rad_S;
        return (true);
    }
    Omega_Rad_S = Speed_To_Motor_Omega(Speed_MPS, Parameter.Gear_Pitch_Radius_M);
    if (Omega_Rad_S > DM_LIFT_OMEGA_MAX)
    {
        Omega_Rad_S = DM_LIFT_OMEGA_MAX;
    }
    return (true);
}

/**
 * @brief 刷新单电机新反馈到达标志与连续丢帧计数
 */
bool Class_Lift_Control::Update_Motor_Rx_State(const Class_Motor_DM_Normal *Target_Motor, uint32_t &Feedback_Update_Count, uint16_t &Rx_Lost_Cycles) const
{
    const uint32_t rx_count = Target_Motor->Get_Rx_Update_Count();
    if (rx_count != Feedback_Update_Count)
    {
        Feedback_Update_Count = rx_count;
        Rx_Lost_Cycles = 0U;
        return (true);
    }
    if (Rx_Lost_Cycles < UINT16_MAX)
    {
        Rx_Lost_Cycles++;
    }
    return (false);
}

/**
 * @brief 发起电机使能并进入等反馈状态，等待首帧期间清零速度防误动
 */
void Class_Lift_Control::Start_Motor_Wait_Feedback(Class_Motor_DM_Normal *Target_Motor, uint32_t &Feedback_Update_Count, uint16_t &Elapsed_Cycles, uint16_t &Rx_Lost_Cycles, bool Lock_Angle)
{
    Feedback_Update_Count = Target_Motor->Get_Rx_Update_Count();
    Elapsed_Cycles = 1U;
    Rx_Lost_Cycles = 0U;
    if (!Target_Motor->Get_Motor_Enable())
    {
        Target_Motor->CAN_Send_Enter();
    }
    if (Lock_Angle)
    {
        Target_Motor->Set_Control_Angle(Target_Motor->Get_Total_Angle_Initialized() ? Target_Motor->Get_Now_Total_Angle() : 0.0f);
    }
    Target_Motor->Set_Control_Omega(0.0f);
}

/**
 * @brief 清零目标速度并同步失能全部四路电机；保留TIMEOUT诊断状态仅在Keep_Fault为true时维持
 */
void Class_Lift_Control::Disable_All_Motors(bool Keep_Fault)
{
    Enabled = false;
    Fault = Keep_Fault;
    for (uint8_t i = 0U; i < Lift_Column_Number; i++)
    {
        Motor[i]->Set_Control_Omega(0.0f);
        if (Motor[i]->Get_Motor_Enable())
        {
            Motor[i]->CAN_Send_Exit();
        }
        if (Keep_Fault && Column_State[i].Init_Status == Lift_Init_Status_TIMEOUT)
        {
            Column_State[i].Target_Omega_Rad_S = 0.0f;
            continue;
        }
        Column_State[i] = {};
    }
}

/**
 * @brief 清零一组2325电机速度并同步失能
 */
void Class_Lift_Control::Disable_2325_Group(Class_Motor_DM_Normal *const *Motors, Struct_Lift_2325_State *States, uint8_t Count, bool &Group_Enabled, bool &Group_Fault, bool Keep_Fault)
{
    Group_Enabled = false;
    Group_Fault = Keep_Fault;
    for (uint8_t i = 0U; i < Count; i++)
    {
        Motors[i]->Set_Control_Omega(0.0f);
        if (Motors[i]->Get_Motor_Enable()) { Motors[i]->CAN_Send_Exit(); }
        if (Keep_Fault && States[i].Status == Lift_Init_Status_TIMEOUT)
        {
            States[i].Target_Omega_Rad_S = 0.0f;
            continue;
        }
        States[i] = {};
    }
}

/**
 * @brief 更新单立柱10ms初始化上移状态机或正常位置速度输出
 *
 * @return true 当前立柱正常；false 触发超时、报错或丢失反馈
 */
bool Class_Lift_Control::Update_Column_Control(uint8_t Index)
{
    Class_Motor_DM_Normal *motor = Motor[Index];
    Struct_Lift_Column_State &col = Column_State[Index];

    if (col.Init_Status == Lift_Init_Status_DISABLED)
    {
        col.Stable_Cycles = 0U;
        col.Init_Status = Lift_Init_Status_WAIT_FEEDBACK;
        Start_Motor_Wait_Feedback(motor, col.Feedback_Update_Count, col.Elapsed_Cycles, col.Rx_Lost_Cycles, true);
        return (true);
    }

    const bool rx_updated = Update_Motor_Rx_State(motor, col.Feedback_Update_Count, col.Rx_Lost_Cycles);

    const Enum_Motor_DM_Control_Status_Normal status = motor->Get_Control_Status();
    const bool motor_error = (status != Motor_DM_Control_Status_DISABLE && status != Motor_DM_Control_Status_ENABLE);

    if (col.Init_Status == Lift_Init_Status_READY)
    {
        if (status != Motor_DM_Control_Status_ENABLE || col.Rx_Lost_Cycles >= Parameter.Feedback_Timeout_Cycles)
        {
            return (false);
        }
        Apply_Column_Target(Index, col.Target_Height_M, col.Target_Omega_Rad_S);
        return (true);
    }

    if (col.Elapsed_Cycles < Parameter.Init_Timeout_Cycles)
    {
        col.Elapsed_Cycles++;
    }

    if (col.Init_Status == Lift_Init_Status_WAIT_FEEDBACK)
    {
        if (rx_updated)
        {
            if (motor_error)
            {
                return (false);
            }
            col.Init_Status = Lift_Init_Status_MOVING_TO_INIT;
        }
        else
        {
            motor->Set_Control_Omega(0.0f);
            if (col.Elapsed_Cycles >= Parameter.Init_Timeout_Cycles)
            {
                col.Init_Status = Lift_Init_Status_TIMEOUT;
                col.Stable_Cycles = 0U;
                return (false);
            }
            return (true);
        }
    }

    if (motor_error || col.Rx_Lost_Cycles >= Parameter.Feedback_Timeout_Cycles)
    {
        return (false);
    }

    Apply_Column_Target(Index, Parameter.Init_Height_M, Parameter.Init_Omega_Rad_S);
    const float now_height = Motor_To_Height(static_cast<Enum_Lift_Column>(Index), motor->Get_Now_Total_Angle());
    if (status == Motor_DM_Control_Status_ENABLE && fabsf(now_height - Parameter.Init_Height_M) <= Parameter.Height_Tolerance_M && fabsf(motor->Get_Now_Omega()) <= Parameter.Omega_Tolerance_Rad_S)
    {
        col.Stable_Cycles++;
    }
    else
    {
        col.Stable_Cycles = 0U;
    }

    if (col.Stable_Cycles >= Parameter.Stable_Cycles)
    {
        col.Target_Height_M = Parameter.Init_Height_M;
        col.Target_Omega_Rad_S = Parameter.Default_Omega_Rad_S;
        col.Init_Status = Lift_Init_Status_READY;
        return (true);
    }

    if (col.Elapsed_Cycles >= Parameter.Init_Timeout_Cycles)
    {
        col.Init_Status = Lift_Init_Status_TIMEOUT;
        col.Stable_Cycles = 0U;
        return (false);
    }

    return (true);
}

/**
 * @brief 向单台DM4310写入位置速度模式目标角度与速度上限
 */
void Class_Lift_Control::Apply_Column_Target(uint8_t Index, float Height_M, float Omega_Rad_S)
{
    Motor[Index]->Set_Control_Angle(Height_To_Motor_Angle(static_cast<Enum_Lift_Column>(Index), Height_M));
    Motor[Index]->Set_Control_Omega(Omega_Rad_S);
}

/**
 * @brief 共用单台2325等反馈使能、首帧锁角防突跳（位置速度模式）及反馈丢失检查
 */
bool Class_Lift_Control::Update_2325_Motor_Control(Class_Motor_DM_Normal *Target_Motor, Struct_Lift_2325_State &State, bool Lock_Angle, float Direction)
{
    if (State.Status == Lift_Init_Status_DISABLED)
    {
        State = {};
        State.Status = Lift_Init_Status_WAIT_FEEDBACK;
        Start_Motor_Wait_Feedback(Target_Motor, State.Feedback_Update_Count, State.Elapsed_Cycles, State.Rx_Lost_Cycles, Lock_Angle);
        return (true);
    }

    const bool rx_updated = Update_Motor_Rx_State(Target_Motor, State.Feedback_Update_Count, State.Rx_Lost_Cycles);
    const Enum_Motor_DM_Control_Status_Normal status = Target_Motor->Get_Control_Status();
    if (status != Motor_DM_Control_Status_DISABLE && status != Motor_DM_Control_Status_ENABLE) { return false; }

    if (State.Status == Lift_Init_Status_WAIT_FEEDBACK)
    {
        if (State.Elapsed_Cycles < Parameter.Init_Timeout_Cycles) { State.Elapsed_Cycles++; }
        if (rx_updated && status == Motor_DM_Control_Status_ENABLE)
        {
            if (Lock_Angle)
            {
                State.Target_Angle_Rad = Direction * Target_Motor->Get_Now_Total_Angle();
                State.Target_Omega_Rad_S = Parameter.Slider_Default_Omega_Rad_S;
            }
            State.Status = Lift_Init_Status_READY;
        }
        else
        {
            Target_Motor->Set_Control_Omega(0.0f);
            if (State.Elapsed_Cycles >= Parameter.Init_Timeout_Cycles) { State.Status = Lift_Init_Status_TIMEOUT; return false; }
            return (true);
        }
    }

    if (status != Motor_DM_Control_Status_ENABLE || State.Rx_Lost_Cycles >= Parameter.Feedback_Timeout_Cycles) { return false; }
    if (Lock_Angle) { Target_Motor->Set_Control_Angle(Direction * State.Target_Angle_Rad); }
    Target_Motor->Set_Control_Omega(State.Target_Omega_Rad_S);
    return (true);
}

/**
 * @brief 一组2325电机每10ms状态刷新、同步故障失能与CAN2发送
 */
void Class_Lift_Control::Update_2325_Group_10ms(Class_Motor_DM_Normal *const *Motors, Struct_Lift_2325_State *States, uint8_t Count, bool &Group_Enabled, bool &Group_Fault, bool Lock_Angle, float Direction)
{
    if (!Config_Valid || !Group_Enabled || Group_Fault)
    {
        Disable_2325_Group(Motors, States, Count, Group_Enabled, Group_Fault, Group_Fault);
        return;
    }

    bool all_ok = true;
    for (uint8_t i = 0U; i < Count; i++)
    {
        if (!Update_2325_Motor_Control(Motors[i], States[i], Lock_Angle, Direction)) { all_ok = false; }
    }
    if (!all_ok)
    {
        Disable_2325_Group(Motors, States, Count, Group_Enabled, Group_Fault, true);
        return;
    }
    for (uint8_t i = 0U; i < Count; i++) { Motors[i]->TIM_Send_PeriodElapsedCallback(); }
}
