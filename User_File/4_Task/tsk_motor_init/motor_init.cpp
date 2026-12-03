/**
 * @file motor_init.cpp
 * @brief 电机对象和初始化配置
 * @version 0.1
 * @date 2026-10-05 0.1 新建文档
 *
 * @note 电机绑定与初值：集中定义DM、VESC对象及CAN节点参数。
 * @note Task_Init先调用Motor_Init，再初始化底盘，默认保持电机失能。
 * @note 常改参数见同名头文件：ID、DM量程/MIT初值、VESC极对数及命令限幅。
 */

/* Includes ------------------------------------------------------------------*/

#include "motor_init.h"

#include "fdcan.h"

/* Private variables ---------------------------------------------------------*/

static const Struct_Motor_DM_Init_Parameter DM_Parameter{};
static const Struct_Motor_VESC_Init_Parameter VESC_Parameter{};

/* Exported variables --------------------------------------------------------*/

Class_Motor_DM_Normal DM_Arm_Rotate;
Class_Motor_DM_Normal DM_Arm_Big;
Class_Motor_DM_Normal DM_Arm_Small;
Class_Motor_DM_Normal DM_Lift_LF;
Class_Motor_DM_Normal DM_Lift_RF;
Class_Motor_DM_Normal DM_Lift_RB;
Class_Motor_DM_Normal DM_Lift_LB;
Class_Motor_DM_Normal DM_Lift_Rear_L;
Class_Motor_DM_Normal DM_Lift_Rear_R;
Class_Motor_DM_Normal DM_Lift_Slider;
Class_Motor_DM_Normal DM_Gripper_L;
Class_Motor_DM_Normal DM_Gripper_R;
Class_Motor_DM_Normal DM_Chassis_F;
Class_Motor_DM_Normal DM_Chassis_LB;
Class_Motor_DM_Normal DM_Chassis_RB;
Class_Motor_VESC VESC_Chassis_F;
Class_Motor_VESC VESC_Chassis_LB;
Class_Motor_VESC VESC_Chassis_RB;

/* Private function declarations ---------------------------------------------*/

static void Motor_Swerve_Init();

static void Motor_VESC_Init();

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化底盘电机
 */
void Motor_Init()
{

    Motor_Swerve_Init();
    Motor_VESC_Init();
}

/** @brief 绑定机械臂CAN1节点和各型号反馈量程；仅初始化，不发送使能。 */
void Motor_Arm_Init()
{
    DM_Arm_Rotate.Init(&hfdcan1, DM_ARM_ROTATE_MASTER_ID, DM_ARM_ROTATE_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_ARM_ANGLE_MAX, DM_ARM_ROTATE_OMEGA_MAX, DM_ARM_ROTATE_TORQUE_MAX);
    DM_Arm_Big.Init(&hfdcan1, DM_ARM_BIG_MASTER_ID, DM_ARM_BIG_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_ARM_ANGLE_MAX, DM_ARM_JOINT_OMEGA_MAX, DM_ARM_JOINT_TORQUE_MAX);
    DM_Arm_Small.Init(&hfdcan1, DM_ARM_SMALL_MASTER_ID, DM_ARM_SMALL_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_ARM_ANGLE_MAX, DM_ARM_JOINT_OMEGA_MAX, DM_ARM_JOINT_TORQUE_MAX);
}

/**
 * @brief 绑定升降CAN2四个DM-J4310-2EC及三个DM-S2325-1EC节点和量程；仅初始化，不发送使能。
 */
void Motor_Lift_Init()
{
    DM_Lift_LF.Init(&hfdcan2, DM_LIFT_LF_MASTER_ID, DM_LIFT_LF_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_LIFT_ANGLE_MAX, DM_LIFT_OMEGA_MAX, DM_LIFT_TORQUE_MAX);
    DM_Lift_RF.Init(&hfdcan2, DM_LIFT_RF_MASTER_ID, DM_LIFT_RF_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_LIFT_ANGLE_MAX, DM_LIFT_OMEGA_MAX, DM_LIFT_TORQUE_MAX);
    DM_Lift_RB.Init(&hfdcan2, DM_LIFT_RB_MASTER_ID, DM_LIFT_RB_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_LIFT_ANGLE_MAX, DM_LIFT_OMEGA_MAX, DM_LIFT_TORQUE_MAX);
    DM_Lift_LB.Init(&hfdcan2, DM_LIFT_LB_MASTER_ID, DM_LIFT_LB_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_LIFT_ANGLE_MAX, DM_LIFT_OMEGA_MAX, DM_LIFT_TORQUE_MAX);
    DM_Lift_Rear_L.Init(&hfdcan2, DM_LIFT_REAR_L_MASTER_ID, DM_LIFT_REAR_L_MOTOR_ID, Motor_DM_Control_Method_NORMAL_OMEGA, DM_LIFT_2325_ANGLE_MAX, DM_LIFT_2325_OMEGA_MAX, DM_LIFT_2325_TORQUE_MAX);
    DM_Lift_Rear_R.Init(&hfdcan2, DM_LIFT_REAR_R_MASTER_ID, DM_LIFT_REAR_R_MOTOR_ID, Motor_DM_Control_Method_NORMAL_OMEGA, DM_LIFT_2325_ANGLE_MAX, DM_LIFT_2325_OMEGA_MAX, DM_LIFT_2325_TORQUE_MAX);
    DM_Lift_Slider.Init(&hfdcan2, DM_LIFT_SLIDER_MASTER_ID, DM_LIFT_SLIDER_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_LIFT_2325_ANGLE_MAX, DM_LIFT_2325_OMEGA_MAX, DM_LIFT_2325_TORQUE_MAX);

    DM_Lift_LF.Set_Control_Angle(0.0f);
    DM_Lift_RF.Set_Control_Angle(0.0f);
    DM_Lift_RB.Set_Control_Angle(0.0f);
    DM_Lift_LB.Set_Control_Angle(0.0f);
    DM_Lift_Slider.Set_Control_Angle(0.0f);
    DM_Lift_LF.Set_Control_Omega(0.0f);
    DM_Lift_RF.Set_Control_Omega(0.0f);
    DM_Lift_RB.Set_Control_Omega(0.0f);
    DM_Lift_LB.Set_Control_Omega(0.0f);
    DM_Lift_Rear_L.Set_Control_Omega(0.0f);
    DM_Lift_Rear_R.Set_Control_Omega(0.0f);
    DM_Lift_Slider.Set_Control_Omega(0.0f);
}

/**
 * @brief 绑定夹爪CAN1两个DM-S2325-1EC节点和位置速度模式量程；仅初始化，不发送使能。
 */
void Motor_Gripper_Init()
{
    DM_Gripper_L.Init(&hfdcan1, DM_GRIPPER_L_MASTER_ID, DM_GRIPPER_L_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_GRIPPER_ANGLE_MAX, DM_GRIPPER_OMEGA_MAX, DM_GRIPPER_TORQUE_MAX);
    DM_Gripper_R.Init(&hfdcan1, DM_GRIPPER_R_MASTER_ID, DM_GRIPPER_R_MOTOR_ID, Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, DM_GRIPPER_ANGLE_MAX, DM_GRIPPER_OMEGA_MAX, DM_GRIPPER_TORQUE_MAX);

    DM_Gripper_L.Set_Control_Angle(0.0f);
    DM_Gripper_R.Set_Control_Angle(0.0f);
    DM_Gripper_L.Set_Control_Omega(0.0f);
    DM_Gripper_R.Set_Control_Omega(0.0f);
}

/**
 * @brief 初始化舵轮底盘舵向电机
 * @note 当前默认使用舵轮底盘
 */
static void Motor_Swerve_Init()
{
    DM_Chassis_F.Init(&hfdcan1, DM_CHASSIS_F_MASTER_ID, DM_CHASSIS_F_MOTOR_ID, Motor_DM_Control_Method_NORMAL_MIT, DM_Parameter.Angle_Max, DM_Parameter.Omega_Max, DM_Parameter.Torque_Max);
    DM_Chassis_LB.Init(&hfdcan1, DM_CHASSIS_LB_MASTER_ID, DM_CHASSIS_LB_MOTOR_ID, Motor_DM_Control_Method_NORMAL_MIT, DM_Parameter.Angle_Max, DM_Parameter.Omega_Max, DM_Parameter.Torque_Max);
    DM_Chassis_RB.Init(&hfdcan1, DM_CHASSIS_RB_MASTER_ID, DM_CHASSIS_RB_MOTOR_ID, Motor_DM_Control_Method_NORMAL_MIT, DM_Parameter.Angle_Max, DM_Parameter.Omega_Max, DM_Parameter.Torque_Max);

    DM_Chassis_F.Set_Control_Angle(0.0f);
    DM_Chassis_LB.Set_Control_Angle(0.0f);
    DM_Chassis_RB.Set_Control_Angle(0.0f);
    DM_Chassis_F.Set_Control_Omega(0.0f);
    DM_Chassis_LB.Set_Control_Omega(0.0f);
    DM_Chassis_RB.Set_Control_Omega(0.0f);
    DM_Chassis_F.Set_Control_Torque(DM_Parameter.Torque_Feedforward);
    DM_Chassis_LB.Set_Control_Torque(DM_Parameter.Torque_Feedforward);
    DM_Chassis_RB.Set_Control_Torque(DM_Parameter.Torque_Feedforward);
    DM_Chassis_F.Set_K_P(DM_Parameter.K_P);
    DM_Chassis_LB.Set_K_P(DM_Parameter.K_P);
    DM_Chassis_RB.Set_K_P(DM_Parameter.K_P);
    DM_Chassis_F.Set_K_D(DM_Parameter.K_D);
    DM_Chassis_LB.Set_K_D(DM_Parameter.K_D);
    DM_Chassis_RB.Set_K_D(DM_Parameter.K_D);
}

/**
 * @brief 初始化舵轮底盘行进电机VESC
 */
static void Motor_VESC_Init()
{
    VESC_Chassis_F.Init(&hfdcan3, VESC_CHASSIS_F_ID, VESC_Parameter.Pole_Pairs, VESC_Parameter.Gearbox_Rate, VESC_Parameter.ERPM_Max, VESC_Parameter.Current_Max, VESC_Parameter.Current_Brake_Max);
    VESC_Chassis_LB.Init(&hfdcan3, VESC_CHASSIS_LB_ID, VESC_Parameter.Pole_Pairs, VESC_Parameter.Gearbox_Rate, VESC_Parameter.ERPM_Max, VESC_Parameter.Current_Max, VESC_Parameter.Current_Brake_Max);
    VESC_Chassis_RB.Init(&hfdcan3, VESC_CHASSIS_RB_ID, VESC_Parameter.Pole_Pairs, VESC_Parameter.Gearbox_Rate, VESC_Parameter.ERPM_Max, VESC_Parameter.Current_Max, VESC_Parameter.Current_Brake_Max);

    VESC_Chassis_F.Set_Motor_Enable(false);
    VESC_Chassis_LB.Set_Motor_Enable(false);
    VESC_Chassis_RB.Set_Motor_Enable(false);
}
