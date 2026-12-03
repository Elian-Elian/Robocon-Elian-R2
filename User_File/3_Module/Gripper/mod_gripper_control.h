/**
 * @file mod_gripper_control.h
 * @brief 左右对称双侧夹爪DM2325位置速度控制模块
 *
 * @note 对应三维模型左右两侧BR夹爪伸缩机构，两台DM-S2325-1EC挂载CAN1（0x08/0x09）。
 * @note 调用前先执行Motor_Gripper_Init与Init，再在10ms和100ms周期调用；当前仅封装暂不接入任务。
 * @note 常改参数集中在本头文件宏与Struct_Gripper_Parameter：对称方向、位置软限位与默认角速度。
 */

#ifndef MOD_GRIPPER_CONTROL_H
#define MOD_GRIPPER_CONTROL_H

/* Includes ------------------------------------------------------------------*/

#include "4_Task/tsk_motor_init/motor_init.h"
#include <math.h>
#include <stdint.h>

/* Exported macros -----------------------------------------------------------*/

#define GRIPPER_DEFAULT_OMEGA_RAD_S 10.0f   // 位置速度模式默认角速度上限, rad/s
#define GRIPPER_MIN_ANGLE_RAD (-12.5f)      // 夹爪最小目标角度软限位, rad
#define GRIPPER_MAX_ANGLE_RAD 12.5f         // 夹爪最大目标角度软限位, rad
#define GRIPPER_ENABLE_TIMEOUT_CYCLES 200U  // 使能等反馈确认超时阈值, 10ms周期数(2s)
#define GRIPPER_FEEDBACK_TIMEOUT_CYCLES 20U // 反馈丢失保护阈值, 10ms周期数(200ms)

/* Exported types ------------------------------------------------------------*/

enum Enum_Gripper_Side : uint8_t
{
    Gripper_Side_L = 0, // 左侧夹爪2325, CAN1 ID 0x08 / Master 0x88
    Gripper_Side_R,     // 右侧夹爪2325, CAN1 ID 0x09 / Master 0x99
    Gripper_Side_Number,
};

enum Enum_Gripper_Status : uint8_t
{
    Gripper_Status_DISABLED = 0,
    Gripper_Status_WAIT_FEEDBACK,
    Gripper_Status_READY,
    Gripper_Status_FAULT,
};

enum Enum_Gripper_Result : uint8_t
{
    Gripper_Result_ACCEPTED = 0,
    Gripper_Result_INVALID_TARGET,
    Gripper_Result_NOT_READY,
    Gripper_Result_FAULT,
};

struct Struct_Gripper_Parameter
{
    float Direction[Gripper_Side_Number] = {-1.0f, 1.0f};               // 左右内向镜像等效正向符号
    float Min_Angle_Rad = GRIPPER_MIN_ANGLE_RAD;                        // 最小位置软限位, rad
    float Max_Angle_Rad = GRIPPER_MAX_ANGLE_RAD;                        // 最大位置软限位, rad
    float Default_Omega_Rad_S = GRIPPER_DEFAULT_OMEGA_RAD_S;            // 位置速度模式默认速度上限, rad/s
    uint16_t Enable_Timeout_Cycles = GRIPPER_ENABLE_TIMEOUT_CYCLES;     // 使能等反馈超时, 10ms周期数
    uint16_t Feedback_Timeout_Cycles = GRIPPER_FEEDBACK_TIMEOUT_CYCLES; // 反馈丢失保护, 10ms周期数
};

struct Struct_Gripper_Motor_State
{
    bool Ready = false;
    uint32_t Rx_Count = 0U;         // 上次已消费反馈计数
    uint16_t Rx_Lost_Cycles = 0U;   // 连续未收到新反馈10ms周期数
    float Target_Angle_Rad = 0.0f;  // 等效正向目标位置, rad
    float Target_Omega_Rad_S = 0.0f; // 位置速度模式速度上限, rad/s
};

/**
 * @brief 双侧2325夹爪控制类
 */
class Class_Gripper_Control
{
public:
    // 初始化相关函数
    void Init(const Struct_Gripper_Parameter &Parameter = Struct_Gripper_Parameter{});

    // 读变量
    inline bool Get_Enable() const { return Enabled; }
    inline bool Get_Fault() const { return Fault; }
    inline Enum_Gripper_Status Get_Status() const { return Status; }
    inline bool Is_Ready() const { return (Config_Valid && Enabled && !Fault && Status == Gripper_Status_READY); }
    inline const Struct_Gripper_Parameter &Get_Parameter() const { return Parameter; }
    float Get_Angle(Enum_Gripper_Side Side) const;
    float Get_Target_Angle(Enum_Gripper_Side Side) const;
    float Get_Omega(Enum_Gripper_Side Side) const;

    // 写变量
    Enum_Gripper_Result Set_Enable(bool Enable, bool Clear_Fault = false);
    Enum_Gripper_Result Set_Target_Angle(Enum_Gripper_Side Side, float Angle_Rad, float Omega_Limit_Rad_S = 0.0f);
    Enum_Gripper_Result Set_Both_Target_Angle(float Left_Angle_Rad, float Right_Angle_Rad, float Omega_Limit_Rad_S = 0.0f);
    Enum_Gripper_Result Set_Same_Target_Angle(float Angle_Rad, float Omega_Limit_Rad_S = 0.0f);

    // 周期回调函数
    void TIM_10ms_PeriodElapsedCallback();
    void TIM_100ms_PeriodElapsedCallback();

private:
    Struct_Gripper_Parameter Parameter{};
    bool Config_Valid = false;
    bool Enabled = false;
    bool Fault = false;
    Enum_Gripper_Status Status = Gripper_Status_DISABLED;
    uint16_t Enable_Elapsed_Cycles = 0U;
    Struct_Gripper_Motor_State Motor_State[Gripper_Side_Number]{};
    Class_Motor_DM_Normal *const Motor[Gripper_Side_Number] = {&DM_Gripper_L, &DM_Gripper_R};

    bool Check_Omega_Limit(float Omega_Limit_Rad_S, float &Resolved_Omega) const;
    void Disable_Motors(bool Keep_Fault);
};

/* Exported variables --------------------------------------------------------*/

extern Class_Gripper_Control Gripper_Control;

#endif
