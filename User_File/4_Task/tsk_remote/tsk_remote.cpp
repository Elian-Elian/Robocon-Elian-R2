/**
 * @file tsk_remote.cpp
 * @brief 遥控器接收和底盘指令换算
 * @version 0.1
 * @date 2026-10-05 0.1 新建文档
 *
 * @note 遥控任务：接收NRF报文、换算摇杆速度并选择MANUAL/AUTOMATIC/DEBUG。
 * @note Task_Init调用Remote_Init，前台每10ms更新Remote_Chassis_Command。
 * @note F2平移四挡2/4/6/7.5m/s，F1独立旋转挡位；DEBUG只使用右摇杆Y。
 * @note 通道范围和死区见Struct_Remote_Parameter，报文布局见pro_sbus。
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_remote.h"

#include <math.h>

/* Private variables ---------------------------------------------------------*/

static Class_Remote_Control Remote_Control;

/* Exported variables --------------------------------------------------------*/

Class_NRF24L01 NRF24L01;
Struct_Remote_Chassis_Command Remote_Chassis_Command;

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 将平移通道换算为带符号的摇杆偏量，范围 -1 到 1
 * @note 遥控端已按挡位缩放幅度，R2 根据两轴偏量计算方向和合速度。
 */
float Class_Remote_Control::Channel_To_Deflection(uint16_t Channel)
{
    const int value = static_cast<int>(Channel) - Parameter.Channel_Middle;
    if (value >= -Parameter.Translation_Dead_Zone && value <= Parameter.Translation_Dead_Zone) { return 0.0f; }
    const float span = Parameter.Channel_Max - Parameter.Channel_Middle;
    return fmaxf(-1.0f, fminf(1.0f, value / span));
}

/**
 * @brief 将遥控旋转通道值换算为底盘角速度
 *
 * @param Channel 遥控通道值, 200~1800
 * @return float 底盘目标角速度, rad/s
 * @note 遥控端F1独立缩放旋转通道; 满推角速度等于同级线速度/轮组中心半径
 */
float Class_Remote_Control::Channel_To_Angular_Speed(uint16_t Channel)
{
    if (Channel < Parameter.Channel_Min)
    {
        Channel = Parameter.Channel_Min;
    }
    else if (Channel > Parameter.Channel_Max)
    {
        Channel = Parameter.Channel_Max;
    }

    float speed = (static_cast<float>(Channel) - Parameter.Channel_Middle) * Parameter.Angular_Speed_Max / (Parameter.Channel_Max - Parameter.Channel_Middle);
    if (fabsf(speed) < Parameter.Angular_Speed_Dead_Zone)
    {
        speed = 0.0f;
    }

    return speed;
}

/**
 * @brief 根据遥控在线、模式和使能状态更新底盘控制指令
 */
void Class_Remote_Control::Update_Chassis_Command()
{
    Remote_Chassis_Command.Online = SBUS_Receive.SBUS_Data.Online;
    Remote_Chassis_Command.Mode = SBUS_Receive.SBUS_Data.Mode;
    Remote_Chassis_Command.Motor_Enable = SBUS_Receive.SBUS_Data.Motor_Enable;

    Update_Control_Source();
    if (Remote_Chassis_Command.Online == 0 || Remote_Chassis_Command.Motor_Enable == 0 ||
        (Remote_Chassis_Command.Control_Source != Remote_Control_Source_MANUAL && Remote_Chassis_Command.Control_Source != Remote_Control_Source_DEBUG_U8))
    {
        Remote_Chassis_Command.Speed_X = 0.0f;
        Remote_Chassis_Command.Speed_Y = 0.0f;
        Remote_Chassis_Command.Speed_W = 0.0f;
        return;
    }

    const bool debug_u8 = Remote_Chassis_Command.Control_Source == Remote_Control_Source_DEBUG_U8;
    const float x = debug_u8 ? 0.0f : Channel_To_Deflection(SBUS_Receive.SBUS_Data.Channel[1]);
    const float y = Channel_To_Deflection(SBUS_Receive.SBUS_Data.Channel[0]);
    // 四挡满杆偏量分别为 1/4、1/2、3/4、1。对合速度插值，斜推时保留原方向。
    const float level = 4.0f * fmaxf(fabsf(x), fabsf(y));
    const int index = level >= 4.0f ? 3 : static_cast<int>(level);
    const float *speed = Parameter.Translation_Speed;
    const float magnitude = speed[index] + (level - index) * (speed[index + 1] - speed[index]);
    const float length = hypotf(x, y);
    const float scale = length > 0.0f ? magnitude / length : 0.0f;
    Remote_Chassis_Command.Speed_X = x * scale;
    Remote_Chassis_Command.Speed_Y = y * scale;
    Remote_Chassis_Command.Speed_W = debug_u8 ? 0.0f : Channel_To_Angular_Speed(SBUS_Receive.SBUS_Data.Channel[3]);
}

/**
 * @brief 保存本次控制权选择及事件编号, 不直接使能电机
 * @param Source 遥控或自主控制来源
 */
void Class_Remote_Control::Select_Control_Source(Enum_Remote_Control_Source Source)
{
    Remote_Chassis_Command.Control_Source = Source;
    Remote_Chassis_Command.Control_Request_Count++;
}

/**
 * @brief 根据遥控页面选择控制权, MANUAL驾驶、AUTOMATIC上位机速度、DEBUG测试U8
 * @note 只在来源变化时生成事件; 功能键不参与选择, 离线或其他页面撤销许可
 */
void Class_Remote_Control::Update_Control_Source()
{
    const auto &remote = SBUS_Receive.SBUS_Data;
    Enum_Remote_Control_Source source = Remote_Control_Source_NONE;
    if (remote.Online != 0U)
    {
        if (remote.Mode == REMOTE_MODE_MANUAL) { source = Remote_Control_Source_MANUAL; }
        else if (remote.Mode == REMOTE_MODE_AUTOMATIC) { source = Remote_Control_Source_AUTO; }
        else if (remote.Mode == REMOTE_MODE_DEBUG) { source = Remote_Control_Source_DEBUG_U8; }
    }
    if (source != Remote_Chassis_Command.Control_Source) { Select_Control_Source(source); }
}

/**
 * @brief 初始化遥控器接收及控制权安全状态
 */
void Class_Remote_Control::Init()
{
    SBUS_Receive.Init();
    Remote_Chassis_Command = {};
    NRF24L01.NRF24L01_Init();
    Update_Chassis_Command();
}

/**
 * @brief 每10ms接收NRF24L01数据、解析SBUS并更新底盘指令
 */
void Class_Remote_Control::TIM_10ms_PeriodElapsedCallback()
{
    SBUS_Receive.TIM_10ms_PeriodElapsedCallback();

    if (NRF24L01.NRF24L01_Receive() == 1)
    {
        SBUS_Receive.Data_Process(NRF24L01.NRF24L01_data.NRF24L01_RxPacket);
    }

    Update_Chassis_Command();
}

/* 兼容原有任务入口 ----------------------------------------------------------*/

void Remote_Init()
{
    Remote_Control.Init();
}

void Remote_10ms_PeriodElapsedCallback()
{
    Remote_Control.TIM_10ms_PeriodElapsedCallback();
}
