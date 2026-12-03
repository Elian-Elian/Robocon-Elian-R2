/**
 * @file mod_lift_control.h
 * @brief 四立柱4310升降控制模块
 *
 * @note 机构参数：35齿模数2齿轮(分度圆半径0.035m)配600mm齿条，使用CAN2位置速度模式。
 * @note 调用前先执行Motor_Lift_Init与Init，再在10ms和100ms回调周期调用。
 * @note 常改参数集中在本头文件宏：齿轮分度圆半径、回零高度、软限位、DEBUG抬杆/抬底盘高度及到位判据。
 */

#ifndef MOD_LIFT_CONTROL_H
#define MOD_LIFT_CONTROL_H

/* Includes ------------------------------------------------------------------*/

#include "4_Task/tsk_motor_init/motor_init.h"
#include <math.h>
#include <stdint.h>

/* Exported macros -----------------------------------------------------------*/

#define LIFT_GEAR_PITCH_RADIUS_M 0.035f   // 35齿模数2mm齿轮分度圆半径, m
#define LIFT_CONTROL_PERIOD_MS 10U        // 前台控制周期, ms
#define LIFT_INIT_HEIGHT_M 0.00f          // 使能后自动回到着地零点目标高度, m
#define LIFT_MIN_HEIGHT_M (-0.40f)        // 相对着地零点向下最大伸出软限位(负值对应顶起底盘), m
#define LIFT_MAX_HEIGHT_M 0.15f           // 相对着地零点向上最大抬升软限位(正值对应抬起立柱), m
#define LIFT_ROD_LIFT_HEIGHT_M 0.04f      // 调试按键1：杆相对着地零点向上抬升高度(4cm), m
#define LIFT_CHASSIS_LIFT_HEIGHT_M 0.35f  // 调试按键2：底盘相对地面抬升高度(35cm，对应柱子-0.35m), m
#define LIFT_INIT_OMEGA_RAD_S 3.0f        // 使能回零位置速度上限, rad/s (约0.105m/s)
#define LIFT_DEFAULT_OMEGA_RAD_S 3.0f     // 正常高度控制默认速度上限, rad/s
#define LIFT_HEIGHT_TOLERANCE_M 0.003f    // 初始化到位高度误差阈值, m
#define LIFT_OMEGA_TOLERANCE_RAD_S 0.20f  // 初始化到位停稳角速度阈值, rad/s
#define LIFT_INIT_STABLE_CYCLES 10U       // 初始化到位连续稳定10ms周期数
#define LIFT_INIT_TIMEOUT_CYCLES 500U          // 初始化等反馈与到位总超时, 10ms周期数(5s)
#define LIFT_FEEDBACK_TIMEOUT_CYCLES 20U       // 反馈丢失保护阈值, 10ms周期数(200ms)
#define LIFT_REAR_OMEGA_LIMIT_RAD_S 50.0f      // 后两杆2325允许最大角速度, rad/s
#define LIFT_SLIDER_DEFAULT_OMEGA_RAD_S 5.0f   // 前滑车2325位置速度模式默认速度上限, rad/s
#define LIFT_SLIDER_MIN_ANGLE_RAD (-12.5f)     // 前滑车2325最小位置软限位, rad
#define LIFT_SLIDER_MAX_ANGLE_RAD 12.5f        // 前滑车2325最大位置软限位, rad

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 四立柱编号，以左前LF为0x01顺时针排布
 */
enum Enum_Lift_Column : uint8_t
{
    Lift_Column_LF = 0, // 左前, CAN2 ID 0x01 / Master 0x11
    Lift_Column_RF,     // 右前, CAN2 ID 0x02 / Master 0x22
    Lift_Column_RB,     // 右后, CAN2 ID 0x03 / Master 0x33
    Lift_Column_LB,     // 左后, CAN2 ID 0x04 / Master 0x44
    Lift_Column_Number,
};

/**
 * @brief 后两杆2325编号，左后0x05 / 右后0x06
 */
enum Enum_Lift_Rear_Wheel : uint8_t
{
    Lift_Rear_L = 0, // 左后杆, CAN2 ID 0x05 / Master 0x55
    Lift_Rear_R,     // 右后杆, CAN2 ID 0x06 / Master 0x66
    Lift_Rear_Number,
};

/**
 * @brief 单立柱使能后的初始化上移状态，仿照底盘回零状态机
 */
enum Enum_Lift_Init_Status : uint8_t
{
    Lift_Init_Status_DISABLED = 0,
    Lift_Init_Status_WAIT_FEEDBACK,
    Lift_Init_Status_MOVING_TO_INIT,
    Lift_Init_Status_READY,
    Lift_Init_Status_TIMEOUT,
};

/**
 * @brief 升降控制接口返回结果
 */
enum Enum_Lift_Result : uint8_t
{
    Lift_Result_ACCEPTED = 0,
    Lift_Result_INVALID_TARGET,
    Lift_Result_NOT_READY,
    Lift_Result_FAULT,
};

/**
 * @brief 升降模块配置参数
 * @note 面向电机输出轴看CCW为正，实车标定柱子向上对应电机正向符号为{+1,-1,+1,-1}
 */
struct Struct_Lift_Parameter
{
    float Gear_Pitch_Radius_M = LIFT_GEAR_PITCH_RADIUS_M;                   // 齿轮分度圆半径, m
    float Direction[Lift_Column_Number] = {1.0f, -1.0f, 1.0f, -1.0f};       // 柱子向上对应电机正向符号(LF/RF/RB/LB)
    float Init_Height_M = LIFT_INIT_HEIGHT_M;                               // 使能后初始化目标高度, m
    float Min_Height_M = LIFT_MIN_HEIGHT_M;                                 // 最低高度软限位, m
    float Max_Height_M = LIFT_MAX_HEIGHT_M;                                 // 最高高度软限位, m
    float Init_Omega_Rad_S = LIFT_INIT_OMEGA_RAD_S;                         // 初始化上移速度上限, rad/s
    float Default_Omega_Rad_S = LIFT_DEFAULT_OMEGA_RAD_S;                   // 默认运动速度上限, rad/s
    float Height_Tolerance_M = LIFT_HEIGHT_TOLERANCE_M;                     // 初始化到位高度误差阈值, m
    float Omega_Tolerance_Rad_S = LIFT_OMEGA_TOLERANCE_RAD_S;               // 初始化到位角速度阈值, rad/s
    uint8_t Stable_Cycles = LIFT_INIT_STABLE_CYCLES;                        // 到位连续稳定10ms周期数
    uint16_t Init_Timeout_Cycles = LIFT_INIT_TIMEOUT_CYCLES;                // 初始化超时10ms周期数
    uint16_t Feedback_Timeout_Cycles = LIFT_FEEDBACK_TIMEOUT_CYCLES;        // 反馈丢失保护10ms周期数
    float Rear_Direction[Lift_Rear_Number] = {-1.0f, 1.0f};                 // 后两杆同向正转对应电机符号(左/右镜像)
    float Rear_Omega_Max_Rad_S = LIFT_REAR_OMEGA_LIMIT_RAD_S;               // 后两杆2325速度限幅, rad/s
    float Slider_Direction = 1.0f;                                          // 前滑车2325正向符号
    float Slider_Min_Angle_Rad = LIFT_SLIDER_MIN_ANGLE_RAD;                 // 前滑车2325最小位置软限位, rad
    float Slider_Max_Angle_Rad = LIFT_SLIDER_MAX_ANGLE_RAD;                 // 前滑车2325最大位置软限位, rad
    float Slider_Default_Omega_Rad_S = LIFT_SLIDER_DEFAULT_OMEGA_RAD_S;     // 前滑车2325位置速度模式默认速度上限, rad/s
};

/**
 * @brief 单立柱运行状态与目标
 */
struct Struct_Lift_Column_State
{
    Enum_Lift_Init_Status Init_Status = Lift_Init_Status_DISABLED;
    uint32_t Feedback_Update_Count = 0U; // 最近一次已消费的反馈计数
    uint16_t Elapsed_Cycles = 0U;        // 初始化累计耗时, 10ms周期数
    uint16_t Rx_Lost_Cycles = 0U;        // 连续未收到新反馈周期数, 10ms周期数
    uint8_t Stable_Cycles = 0U;          // 连续满足到位条件周期数
    float Target_Height_M = 0.0f;        // 当前目标高度, m
    float Target_Omega_Rad_S = 0.0f;     // 当前位置速度模式速度上限, rad/s
};

/**
 * @brief 单个2325电机运行状态与目标
 */
struct Struct_Lift_2325_State
{
    Enum_Lift_Init_Status Status = Lift_Init_Status_DISABLED;
    uint32_t Feedback_Update_Count = 0U; // 最近一次已消费的反馈计数
    uint16_t Elapsed_Cycles = 0U;        // 等反馈累计耗时, 10ms周期数
    uint16_t Rx_Lost_Cycles = 0U;        // 连续未收到新反馈周期数, 10ms周期数
    float Target_Angle_Rad = 0.0f;       // 目标位置(位置速度模式有效), rad
    float Target_Omega_Rad_S = 0.0f;     // 目标角速度或速度上限, rad/s
};

/**
 * @brief 四立柱4310升降控制类
 */
class Class_Lift_Control
{
public:
    // 初始化相关函数

    void Init(const Struct_Lift_Parameter &Parameter = Struct_Lift_Parameter{});

    // 换算辅助函数

    static float Height_To_Mechanism_Angle(float Height_M, float Gear_Pitch_Radius_M = LIFT_GEAR_PITCH_RADIUS_M);
    static float Mechanism_To_Height(float Mechanism_Angle_Rad, float Gear_Pitch_Radius_M = LIFT_GEAR_PITCH_RADIUS_M);
    static float Speed_To_Motor_Omega(float Speed_MPS, float Gear_Pitch_Radius_M = LIFT_GEAR_PITCH_RADIUS_M);
    static float Motor_Omega_To_Speed(float Omega_Rad_S, float Gear_Pitch_Radius_M = LIFT_GEAR_PITCH_RADIUS_M);
    float Height_To_Motor_Angle(Enum_Lift_Column Column, float Height_M) const;
    float Motor_To_Height(Enum_Lift_Column Column, float Motor_Angle_Rad) const;

    // 读变量

    inline bool Get_Enable() const { return Enabled; }
    inline bool Get_Fault() const { return Fault; }
    bool Is_Ready() const;
    bool Is_Init_Height_Reached() const;
    float Get_Column_Height(Enum_Lift_Column Column) const;
    float Get_Column_Target_Height(Enum_Lift_Column Column) const;
    Enum_Lift_Init_Status Get_Column_Init_Status(Enum_Lift_Column Column) const;
    inline bool Get_Rear_Enable() const { return Rear_Enabled; }
    inline bool Get_Rear_Fault() const { return Rear_Fault; }
    bool Is_Rear_Ready() const;
    float Get_Rear_Omega(Enum_Lift_Rear_Wheel Wheel) const;
    inline bool Get_Slider_Enable() const { return Slider_Enabled; }
    inline bool Get_Slider_Fault() const { return Slider_Fault; }
    bool Is_Slider_Ready() const;
    float Get_Slider_Angle() const;
    inline float Get_Slider_Target_Angle() const { return Slider_State.Target_Angle_Rad; }
    float Get_Slider_Omega() const;
    inline const Struct_Lift_Parameter &Get_Parameter() const { return Parameter; }

    // 写变量

    Enum_Lift_Result Set_Enable(bool Enable, bool Clear_Fault = false);
    Enum_Lift_Result Return_To_Zero(float Speed_MPS = 0.0f);
    Enum_Lift_Result Lift_Rod(float Height_M = LIFT_ROD_LIFT_HEIGHT_M, float Speed_MPS = 0.0f);
    Enum_Lift_Result Lift_Chassis(float Height_M = LIFT_CHASSIS_LIFT_HEIGHT_M, float Speed_MPS = 0.0f);
    Enum_Lift_Result Set_Target_Height(float Height_M, float Speed_MPS = 0.0f);
    Enum_Lift_Result Set_Column_Target_Height(Enum_Lift_Column Column, float Height_M, float Speed_MPS = 0.0f);
    Enum_Lift_Result Set_Rear_Enable(bool Enable, bool Clear_Fault = false);
    Enum_Lift_Result Set_Rear_Omega(float Left_Omega_Rad_S, float Right_Omega_Rad_S);
    Enum_Lift_Result Set_Rear_Same_Omega(float Forward_Omega_Rad_S);
    Enum_Lift_Result Set_Slider_Enable(bool Enable, bool Clear_Fault = false);
    Enum_Lift_Result Set_Slider_Target(float Target_Angle_Rad, float Omega_Limit_Rad_S = 0.0f);

    // 周期回调函数

    void TIM_10ms_PeriodElapsedCallback();
    void TIM_100ms_PeriodElapsedCallback();

private:
    // 初始化相关常量

    Struct_Lift_Parameter Parameter{};
    bool Config_Valid = false;

    // 内部变量

    bool Enabled = false;
    bool Fault = false;
    Struct_Lift_Column_State Column_State[Lift_Column_Number]{};
    Class_Motor_DM_Normal *const Motor[Lift_Column_Number] = {&DM_Lift_LF, &DM_Lift_RF, &DM_Lift_RB, &DM_Lift_LB};
    bool Rear_Enabled = false;
    bool Rear_Fault = false;
    Struct_Lift_2325_State Rear_State[Lift_Rear_Number]{};
    Class_Motor_DM_Normal *const Rear_Motor[Lift_Rear_Number] = {&DM_Lift_Rear_L, &DM_Lift_Rear_R};
    bool Slider_Enabled = false;
    bool Slider_Fault = false;
    Struct_Lift_2325_State Slider_State{};

    // 内部函数

    bool Validate_Parameter(const Struct_Lift_Parameter &Param) const;
    bool Target_Height_Valid(float Height_M) const;
    bool Resolve_Target_Omega(float Speed_MPS, float &Omega_Rad_S) const;
    bool Update_Motor_Rx_State(const Class_Motor_DM_Normal *Target_Motor, uint32_t &Feedback_Update_Count, uint16_t &Rx_Lost_Cycles) const;
    void Start_Motor_Wait_Feedback(Class_Motor_DM_Normal *Target_Motor, uint32_t &Feedback_Update_Count, uint16_t &Elapsed_Cycles, uint16_t &Rx_Lost_Cycles, bool Lock_Angle);
    void Disable_All_Motors(bool Keep_Fault);
    void Disable_2325_Group(Class_Motor_DM_Normal *const *Motors, Struct_Lift_2325_State *States, uint8_t Count, bool &Group_Enabled, bool &Group_Fault, bool Keep_Fault);
    bool Update_Column_Control(uint8_t Index);
    bool Update_2325_Motor_Control(Class_Motor_DM_Normal *Target_Motor, Struct_Lift_2325_State &State, bool Lock_Angle, float Direction);
    void Update_2325_Group_10ms(Class_Motor_DM_Normal *const *Motors, Struct_Lift_2325_State *States, uint8_t Count, bool &Group_Enabled, bool &Group_Fault, bool Lock_Angle, float Direction);
    void Apply_Column_Target(uint8_t Index, float Height_M, float Omega_Rad_S);
};

/* Exported variables --------------------------------------------------------*/

extern Class_Lift_Control Lift_Control;

#endif
