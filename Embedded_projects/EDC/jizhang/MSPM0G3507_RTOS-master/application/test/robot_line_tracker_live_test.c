/**
 ******************************************************************************
 * @file    robot_line_tracker_live_test.c
 * @author  Xun Wei
 * @brief   GS08RA实时循迹与直角弯组合调试期测试入口实现
 * @note    本文件属于application层，组合GS08RA、LineTracker、PID、INS消息和电机驱动module；
 *          当前硬件配置为S0=B22、S1=B11、S2=B26、OUT=B24。
 ******************************************************************************
 */

#include "robot_line_tracker_live_test.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bsp_adc.h"
#include "bsp_board_config.h"
#include "bsp_gpio.h"
#include "bsp_time.h"
#include "controller.h"
#include "message_center.h"
#include "robot_def.h"

#define ROBOT_LINE_TRACKER_LIVE_TEST_ADC_MEAN_COUNT 5U                   /**< 调试期宏：每通道ADC均值采样次数 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_TARGET_POSITION 0.18f               /**< 调试期宏：实测物理居中位置对应的循迹中心参考值 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_POSITION_CORRIDOR_HALF_WIDTH 1.5f   /**< 调试期宏：循迹免修正区间半宽，单位为通道位置权重 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_LINE_STRENGTH_DEADBAND 0.40f        /**< 调试期宏：单通道黑线强度死区，有效范围[0,1)，修改后需重新编译烧录 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_PID_KP 1.0f                         /**< 调试期宏：便于核对输出符号和数值的比例系数 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_PID_MAX_OUTPUT 3.5f                 /**< 调试期宏：转向观察输出绝对值上限 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED 15.0f                    /**< 调试期宏：基础前进速度，只修改此处并重新编译烧录 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED 5.0f                 /**< 调试期宏：首次落地测试的差速量绝对值上限 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_MOTOR_MAX_SPEED 40.0f               /**< 调试期宏：首次落地测试的单轮速度上限 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_CLOSED_LOOP_COUNT 5U                /**< 调试期宏：上电进入闭环指令发送次数 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_CLOSED_LOOP_INTERVAL_US 20000ULL    /**< 调试期宏：进入闭环指令最小发送间隔，单位us */
#define ROBOT_LINE_TRACKER_LIVE_TEST_SPEED_INTERVAL_US 10000ULL          /**< 调试期宏：有效转向命令最小发送间隔，单位us */
#define ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_DIRECTION_THRESHOLD 1.0f     /**< 调试期宏：记录直角弯方向所需的最小黑线位置偏差绝对值 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_DIRECTION_VALID_US 300000ULL /**< 调试期宏：丢线前方向证据最长有效时间，单位us */
#define ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_FORWARD_US 500000ULL         /**< 调试期宏：直角弯丢线后的直行补偿时间，单位us */
#define ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_ANGLE_DEG 90.0f              /**< 调试期宏：直角弯相对转向角绝对值，单位deg */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_TOLERANCE_DEG 10.0f             /**< 调试期宏：Yaw转向完成允许误差绝对值，单位deg */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_SETTLE_US 100000ULL             /**< 调试期宏：Yaw保持在允许误差带内的时间，单位us */
#define ROBOT_LINE_TRACKER_LIVE_TEST_INS_TIMEOUT_US 50000ULL             /**< 调试期宏：Yaw转向期间新INS消息超时时间，单位us */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_ANGLE_KP 1.2f                   /**< 调试期宏：已通过的Yaw角度外环比例系数 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_ANGLE_MAX_RATE_DPS 120.0f       /**< 调试期宏：Yaw角度外环目标角速度绝对值上限，单位deg/s */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_RATE_KP 0.4f                    /**< 调试期宏：已通过的Yaw角速度内环比例系数 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_RATE_KI 0.1f                    /**< 调试期宏：已通过的Yaw角速度内环积分系数 */
#define ROBOT_LINE_TRACKER_LIVE_TEST_YAW_RATE_MAX_OUTPUT 40.0f           /**< 调试期宏：已通过的Yaw角速度内环差速输出绝对值上限 */

volatile Robot_Line_Tracker_Live_Test_State_s robot_line_tracker_live_test_state = {0}; /**< 调试期变量：实时循迹完整链路观察状态 */

static LineTrackerInstance robot_line_tracker_live_test_instance = {0}; /**< 调试期变量：实时循迹位置解算实例 */

static PIDInstance robot_line_tracker_live_test_pid = {0}; /**< 调试期变量：低速落地阶段的循迹位置PID实例 */

static PIDInstance robot_line_tracker_live_test_yaw_angle_pid = {0}; /**< 调试期变量：直角弯Yaw角度外环PID实例 */

static PIDInstance robot_line_tracker_live_test_yaw_rate_pid = {0}; /**< 调试期变量：直角弯Yaw角速度内环PID实例 */

static MSPMotorDriverInstance* robot_line_tracker_live_test_motor_instance = NULL; /**< 调试期变量：电机驱动module实例，由module静态池持有 */

static MessageCenterSubscriberInstance* robot_line_tracker_live_test_ins_subscriber =
    NULL; /**< 调试期变量：INS话题订阅者，由消息中心静态池持有 */

/**
 * @brief  判断当前记录的后轮命令是否包含非零速度
 * @retval 1表示至少一个后轮命令非零，0表示两个后轮命令均为零
 */
static uint8_t Robot_Line_Tracker_Live_Test_Motor_Is_Active(void)
{
    return ((robot_line_tracker_live_test_state.motor_speed[0] != 0) || (robot_line_tracker_live_test_state.motor_speed[2] != 0)) ? 1U : 0U;
}

/**
 * @brief  发送并记录一组调试期四路电机速度
 * @param  speed 四路速度协议值，只在调用期间读取，不允许为空
 */
static void Robot_Line_Tracker_Live_Test_Send_Speed(const int16_t speed[MSP_MOTOR_DRIVER_MOTOR_COUNT])
{
    uint8_t index = 0U;

    for (index = 0U; index < MSP_MOTOR_DRIVER_MOTOR_COUNT; index++)
    {
        robot_line_tracker_live_test_state.motor_speed[index] = speed[index];
    }

    robot_line_tracker_live_test_state.last_speed_send_us = BSP_Time_Get_Us();
    robot_line_tracker_live_test_state.speed_send_status = MSPMotorDriver_Set_Four_Speeds(robot_line_tracker_live_test_motor_instance, speed);
    if (robot_line_tracker_live_test_state.speed_send_status == MSP_MOTOR_DRIVER_STATUS_OK)
    {
        robot_line_tracker_live_test_state.speed_send_count++;
    } else
    {
        robot_line_tracker_live_test_state.speed_send_error_count++;
    }
}

/**
 * @brief  按需发送调试期四路零速命令
 * @param  force 非0表示忽略10ms发送间隔立即发送，0表示服从发送间隔
 */
static void Robot_Line_Tracker_Live_Test_Send_Zero(uint8_t force)
{
    const int16_t zero_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT] = {0, 0, 0, 0};
    uint64_t current_us = BSP_Time_Get_Us();

    if ((force != 0U) || (robot_line_tracker_live_test_state.last_speed_send_us == 0U) || ((current_us - robot_line_tracker_live_test_state.last_speed_send_us) >= ROBOT_LINE_TRACKER_LIVE_TEST_SPEED_INTERVAL_US))
    {
        Robot_Line_Tracker_Live_Test_Send_Speed(zero_speed);
    }
}

/**
 * @brief  将循迹PID输出映射为低速落地差速量
 * @param  steering_correction 循迹修正值，范围-3.5..3.5，正值表示向左
 * @retval 四舍五入后的差速量，当前范围-10..10
 */
static int16_t Robot_Line_Tracker_Live_Test_Map_Turn_Speed(float steering_correction)
{
    float turn_speed = steering_correction * (ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED / ROBOT_LINE_TRACKER_LIVE_TEST_PID_MAX_OUTPUT);

    if (turn_speed > ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED)
    {
        turn_speed = ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED;
    } else if (turn_speed < -ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED)
    {
        turn_speed = -ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED;
    }

    return (turn_speed >= 0.0f) ? (int16_t)(turn_speed + 0.5f) : (int16_t)(turn_speed - 0.5f);
}

/**
 * @brief  将基础速度与差速量合成结果限制为首次落地安全轮速
 * @param  motor_speed 合成后的单轮浮点速度
 * @retval 四舍五入后的单轮命令，当前范围0..20
 */
static int16_t Robot_Line_Tracker_Live_Test_Clamp_Motor_Speed(float motor_speed)
{
    if (motor_speed > ROBOT_LINE_TRACKER_LIVE_TEST_MOTOR_MAX_SPEED)
    {
        motor_speed = ROBOT_LINE_TRACKER_LIVE_TEST_MOTOR_MAX_SPEED;
    } else if (motor_speed < 0.0f)
    {
        motor_speed = 0.0f;
    }

    return (int16_t)(motor_speed + 0.5f);
}

/**
 * @brief  填充一个GS08RA选通引脚输出配置
 * @param  config GPIO BSP初始化配置单输出指针，调用期间必须有效且不允许为空
 * @param  pin 逐飞GPIO引脚枚举
 */
static void Robot_Line_Tracker_Live_Test_Fill_Select_Config(BSP_GPIO_Init_Config_s* config, gpio_pin_enum pin)
{
    config->pin = pin;
    config->direction = GPO;
    config->initial_level = GPIO_LOW;
    config->mode = GPO_PUSH_PULL;
}

/**
 * @brief  清零调试期PID状态、转向观察输出和纯转向速度
 * @note   丢线、扫描失败或位置解算异常时调用，避免后续阶段误用上一次有效修正值；
 *         本函数只清理状态，零速发送由调用者在任务上下文执行。
 */
static void Robot_Line_Tracker_Live_Test_Reset_Control(void)
{
    PID_Reset(&robot_line_tracker_live_test_pid);
    robot_line_tracker_live_test_state.position_error = 0.0f;
    robot_line_tracker_live_test_state.steering_correction = 0.0f;
    robot_line_tracker_live_test_state.pid_dt_s = 0.0f;
    robot_line_tracker_live_test_state.turn_speed = 0;
    robot_line_tracker_live_test_state.control_output_valid = 0U;
    robot_line_tracker_live_test_state.pid_reset_count++;
}

/**
 * @brief  清零直角弯Yaw串级闭环调试期状态
 */
static void Robot_Line_Tracker_Live_Test_Reset_Yaw_Control(void)
{
    PID_Reset(&robot_line_tracker_live_test_yaw_angle_pid);
    PID_Reset(&robot_line_tracker_live_test_yaw_rate_pid);
    robot_line_tracker_live_test_state.yaw_angle_error_deg = 0.0f;
    robot_line_tracker_live_test_state.target_yaw_rate_dps = 0.0f;
    robot_line_tracker_live_test_state.yaw_rate_error_dps = 0.0f;
    robot_line_tracker_live_test_state.yaw_turn_output = 0.0f;
    robot_line_tracker_live_test_state.yaw_angle_pid_dt_s = 0.0f;
    robot_line_tracker_live_test_state.yaw_rate_pid_dt_s = 0.0f;
    robot_line_tracker_live_test_state.yaw_settle_start_us = 0U;
}

/**
 * @brief  判断当前是否允许发送下一帧周期速度命令
 * @param  current_us 当前全局时间戳，单位us
 * @retval 1表示允许发送，0表示仍需等待
 */
static uint8_t Robot_Line_Tracker_Live_Test_Speed_Send_Is_Due(uint64_t current_us)
{
    return ((robot_line_tracker_live_test_state.last_speed_send_us == 0U) || ((current_us - robot_line_tracker_live_test_state.last_speed_send_us) >= ROBOT_LINE_TRACKER_LIVE_TEST_SPEED_INTERVAL_US)) ? 1U : 0U;
}

/**
 * @brief  发送直角弯直行补偿使用的两后轮同速命令
 * @param  force 非0表示立即发送，0表示服从10ms发送间隔
 */
static void Robot_Line_Tracker_Live_Test_Send_Base_Straight(uint8_t force)
{
    int16_t motor_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT] = {0};
    uint64_t current_us = BSP_Time_Get_Us();

    if ((force == 0U) && (Robot_Line_Tracker_Live_Test_Speed_Send_Is_Due(current_us) == 0U))
    {
        return;
    }

    motor_speed[0] = Robot_Line_Tracker_Live_Test_Clamp_Motor_Speed(ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED);
    motor_speed[2] = motor_speed[0];
    Robot_Line_Tracker_Live_Test_Send_Speed(motor_speed);
}

/**
 * @brief  进入调试期故障锁定零速状态
 * @note   扫描、位置计算或Yaw转向期间INS异常时调用；重新上电前不自动恢复。
 */
static void Robot_Line_Tracker_Live_Test_Enter_Fault_Stop(void)
{
    uint8_t motor_was_active = Robot_Line_Tracker_Live_Test_Motor_Is_Active();

    Robot_Line_Tracker_Live_Test_Reset_Control();
    Robot_Line_Tracker_Live_Test_Reset_Yaw_Control();
    robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FAULT_STOP;
    Robot_Line_Tracker_Live_Test_Send_Zero(motor_was_active);
}

/**
 * @brief  轮询并记录最新INS消息
 * @param  current_us 当前全局时间戳，单位us
 * @retval 1表示本轮取得新INS消息，0表示无新消息或读取异常
 */
static uint8_t Robot_Line_Tracker_Live_Test_Receive_INS(uint64_t current_us)
{
    INS_Output_s ins_output = {0};

    robot_line_tracker_live_test_state.ins_message_status = MessageCenter_Receive(robot_line_tracker_live_test_ins_subscriber, &ins_output, (uint16_t)sizeof(ins_output));

    if (robot_line_tracker_live_test_state.ins_message_status == MESSAGE_CENTER_STATUS_OK)
    {
        robot_line_tracker_live_test_state.measured_yaw_deg = ins_output.yaw_total_deg;
        robot_line_tracker_live_test_state.measured_yaw_rate_dps = ins_output.body_gyro_dps[2];
        robot_line_tracker_live_test_state.last_ins_message_us = current_us;
        robot_line_tracker_live_test_state.ins_timeout_active = 0U;
        return 1U;
    }

    if ((robot_line_tracker_live_test_state.ins_message_status == MESSAGE_CENTER_STATUS_NO_MESSAGE) || (robot_line_tracker_live_test_state.ins_message_status == MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE))
    {
        robot_line_tracker_live_test_state.no_new_ins_message_count++;
    } else
    {
        robot_line_tracker_live_test_state.ins_message_error_count++;
    }

    return 0U;
}

/**
 * @brief  初始化GS08RA实时循迹与直角弯组合测试
 * @note   调试期接口：注入板卡引脚、实测标定、循迹PID、Yaw串级PID、电机和INS订阅配置；
 *         直角弯完整链路验收后应删除或收敛为正式底盘控制。
 */
void Robot_Line_Tracker_Live_Test_Init(void)
{
    GS08RA_Init_Config_s gs08ra_config = {0};
    PID_Init_Config_s pid_config = {0};
    PID_Init_Config_s yaw_angle_pid_config = {0};
    PID_Init_Config_s yaw_rate_pid_config = {0};
    MSPMotorDriver_Init_Config_s motor_config = {0};
    const LineTracker_Init_Config_s line_tracker_config =
        {
            .black_values = {1636U, 2009U, 2059U, 2024U, 2131U, 1668U, 1666U, 1403U},
            .white_values = {2461U, 3007U, 3129U, 3230U, 3370U, 3013U, 3122U, 2654U},
            .line_strength_deadband = ROBOT_LINE_TRACKER_LIVE_TEST_LINE_STRENGTH_DEADBAND,
            .lost_line_min_total_strength = 0.3f};

    memset((void*)&robot_line_tracker_live_test_state, 0, sizeof(robot_line_tracker_live_test_state));
    memset(&robot_line_tracker_live_test_instance, 0, sizeof(robot_line_tracker_live_test_instance));
    memset(&robot_line_tracker_live_test_pid, 0, sizeof(robot_line_tracker_live_test_pid));
    memset(&robot_line_tracker_live_test_yaw_angle_pid, 0, sizeof(robot_line_tracker_live_test_yaw_angle_pid));
    memset(&robot_line_tracker_live_test_yaw_rate_pid, 0, sizeof(robot_line_tracker_live_test_yaw_rate_pid));
    robot_line_tracker_live_test_state.scan_status = GS08RA_STATUS_NOT_INIT;
    robot_line_tracker_live_test_state.line_tracker_status = LINE_TRACKER_STATUS_NOT_INIT;
    robot_line_tracker_live_test_state.closed_loop_status = MSP_MOTOR_DRIVER_STATUS_NOT_INIT;
    robot_line_tracker_live_test_state.speed_send_status = MSP_MOTOR_DRIVER_STATUS_NOT_INIT;
    robot_line_tracker_live_test_state.ins_subscriber_status = MESSAGE_CENTER_STATUS_NOT_INIT;
    robot_line_tracker_live_test_state.ins_message_status = MESSAGE_CENTER_STATUS_NO_MESSAGE;
    robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FOLLOW_LINE;
    robot_line_tracker_live_test_state.target_position = ROBOT_LINE_TRACKER_LIVE_TEST_TARGET_POSITION;
    robot_line_tracker_live_test_state.base_speed = ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED;

    robot_line_tracker_live_test_state.ins_subscriber_status = MessageCenter_Register_Subscriber(INS_MESSAGE_TOPIC_NAME, (uint16_t)sizeof(INS_Output_s), &robot_line_tracker_live_test_ins_subscriber);

    Robot_Line_Tracker_Live_Test_Fill_Select_Config(&gs08ra_config.s0_config, B22);
    Robot_Line_Tracker_Live_Test_Fill_Select_Config(&gs08ra_config.s1_config, B11);
    Robot_Line_Tracker_Live_Test_Fill_Select_Config(&gs08ra_config.s2_config, B26);
    gs08ra_config.adc_config.adc_pin = ADC0_CH5_B24;
    gs08ra_config.adc_config.resolution = BSP_ADC_RESOLUTION_12BIT;
    gs08ra_config.mean_count = ROBOT_LINE_TRACKER_LIVE_TEST_ADC_MEAN_COUNT;

    robot_line_tracker_live_test_state.gs08ra_init_status = GS08RA_Init(&gs08ra_config);
    robot_line_tracker_live_test_state.line_tracker_init_status =
        LineTracker_Init(&robot_line_tracker_live_test_instance, &line_tracker_config);

    motor_config.uart_config.uart_index = BSP_BOARD_MOTOR_UART_INDEX;
    motor_config.uart_config.baudrate = BSP_BOARD_MOTOR_UART_BAUDRATE;
    motor_config.uart_config.tx_pin = BSP_BOARD_MOTOR_UART_TX_PIN;
    motor_config.uart_config.rx_pin = BSP_BOARD_MOTOR_UART_RX_PIN;
    motor_config.uart_config.dma_channel = BSP_BOARD_MOTOR_UART_DMA_CHANNEL;
    motor_config.uart_config.rx_buffer_size = BSP_BOARD_MOTOR_UART_RX_BUFFER_SIZE;
    motor_config.uart_config.callback = NULL;
    robot_line_tracker_live_test_motor_instance = MSPMotorDriver_Register(&motor_config);
    robot_line_tracker_live_test_state.motor_init_ok = (robot_line_tracker_live_test_motor_instance != NULL) ? 1U : 0U;

    pid_config.kp = ROBOT_LINE_TRACKER_LIVE_TEST_PID_KP;
    pid_config.ki = 0.0f;
    pid_config.kd = 0.0f;
    pid_config.max_out = ROBOT_LINE_TRACKER_LIVE_TEST_PID_MAX_OUTPUT;
    pid_config.deadband = 0.0f;
    pid_config.improve = PID_IMPROVE_NONE;
    PID_Init(&robot_line_tracker_live_test_pid, &pid_config);

    yaw_angle_pid_config.kp = ROBOT_LINE_TRACKER_LIVE_TEST_YAW_ANGLE_KP;
    yaw_angle_pid_config.ki = 0.0f;
    yaw_angle_pid_config.kd = 0.0f;
    yaw_angle_pid_config.max_out = ROBOT_LINE_TRACKER_LIVE_TEST_YAW_ANGLE_MAX_RATE_DPS;
    yaw_angle_pid_config.deadband = 0.0f;
    yaw_angle_pid_config.improve = PID_IMPROVE_NONE;
    PID_Init(&robot_line_tracker_live_test_yaw_angle_pid, &yaw_angle_pid_config);

    yaw_rate_pid_config.kp = ROBOT_LINE_TRACKER_LIVE_TEST_YAW_RATE_KP;
    yaw_rate_pid_config.ki = ROBOT_LINE_TRACKER_LIVE_TEST_YAW_RATE_KI;
    yaw_rate_pid_config.kd = 0.0f;
    yaw_rate_pid_config.max_out = ROBOT_LINE_TRACKER_LIVE_TEST_YAW_RATE_MAX_OUTPUT;
    yaw_rate_pid_config.deadband = 0.0f;
    yaw_rate_pid_config.integral_limit = 10.0f;
    yaw_rate_pid_config.improve = PID_INTEGRAL_LIMIT;
    PID_Init(&robot_line_tracker_live_test_yaw_rate_pid, &yaw_rate_pid_config);

    robot_line_tracker_live_test_state.initialized = ((robot_line_tracker_live_test_state.gs08ra_init_status == GS08RA_STATUS_OK) && (robot_line_tracker_live_test_state.line_tracker_init_status == LINE_TRACKER_STATUS_OK) && (robot_line_tracker_live_test_state.motor_init_ok != 0U) && (robot_line_tracker_live_test_state.ins_subscriber_status == MESSAGE_CENTER_STATUS_OK)) ? 1U : 0U;
}

/**
 * @brief  执行一次GS08RA循迹、直角弯直行补偿和Yaw转向状态机
 * @note   调试期接口：由Robot任务在任务上下文连续调用，函数自身不阻塞等待下一周期。
 *         GS08RA为单实例，不允许其他任务并发扫描；电机闭环建立、速度发送以及INS超时
 *         均使用各自的时间戳约束，不依赖Robot任务恰好按某一固定周期运行。
 * @note   状态流为FOLLOW_LINE -> CORNER_FORWARD -> YAW_TURN -> WAIT_LINE；
 *         无有效转弯方向的普通丢线直接进入WAIT_LINE，通信、扫描、解算或INS超时异常
 *         进入不可自动恢复的FAULT_STOP。WAIT_LINE重新识别到黑线后恢复FOLLOW_LINE。
 * @note   通道0为右后轮、通道2为左后轮，正速度表示前进。循迹正修正表示向左；
 *         Yaw闭环遵循俯视顺时针为正的姿态定义，具体轮速符号在转向分支内说明。
 */
void Robot_Line_Tracker_Live_Test_Update(void)
{
    uint16_t values[GS08RA_CHANNEL_COUNT] = {0};
    LineTracker_Output_s output = {0};
    int16_t motor_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT] = {0};
    uint64_t current_us = BSP_Time_Get_Us();
    uint8_t motor_was_active = 0U;
    uint8_t ins_message_is_new = 0U;
    float position_control_reference = 0.0f;

    /*
     * 初始化失败时电机实例或INS订阅者可能为空。此处禁止继续访问底层对象，
     * 初始化阶段也尚未发送任何运动命令，因此直接返回比尝试补发零速更安全。
     */
    if ((robot_line_tracker_live_test_state.initialized == 0U) || (robot_line_tracker_live_test_motor_instance == NULL) || (robot_line_tracker_live_test_ins_subscriber == NULL))
    {
        return;
    }

    /*
     * 驱动板上电后需要重复发送进入闭环命令。每次调用最多发送一帧，并通过最小
     * 时间间隔限制总线占用；闭环命令尚未发送完毕前禁止进入循迹和速度控制。
     */
    if (robot_line_tracker_live_test_state.closed_loop_send_count < ROBOT_LINE_TRACKER_LIVE_TEST_CLOSED_LOOP_COUNT)
    {
        if ((robot_line_tracker_live_test_state.last_closed_loop_send_us != 0U) && ((current_us - robot_line_tracker_live_test_state.last_closed_loop_send_us) < ROBOT_LINE_TRACKER_LIVE_TEST_CLOSED_LOOP_INTERVAL_US))
        {
            return;
        }

        robot_line_tracker_live_test_state.last_closed_loop_send_us = current_us;
        robot_line_tracker_live_test_state.closed_loop_status =
            MSPMotorDriver_Enter_Closed_Loop(robot_line_tracker_live_test_motor_instance);
        if (robot_line_tracker_live_test_state.closed_loop_status == MSP_MOTOR_DRIVER_STATUS_OK)
        {
            robot_line_tracker_live_test_state.closed_loop_send_count++;
        } else
        {
            robot_line_tracker_live_test_state.closed_loop_send_error_count++;
        }
        return;
    }

    /*
     * 最近一次速度帧发送失败后不再继续产生新运动命令，立即锁定零速。
     * last_speed_send_us非0用于区分“尚未发送过速度”和“已发送但返回失败”。
     */
    if ((robot_line_tracker_live_test_state.last_speed_send_us != 0U) && (robot_line_tracker_live_test_state.speed_send_status != MSP_MOTOR_DRIVER_STATUS_OK))
    {
        Robot_Line_Tracker_Live_Test_Enter_Fault_Stop();
        return;
    }

    /*
     * 所有运行状态都轮询INS最新值，以便进入直角弯时已有尽可能新的姿态。
     * NO_MESSAGE和NO_NEW_MESSAGE表示本周期没有新样本，符合最新值消息中心语义；
     * 只有其他返回值才属于订阅或拷贝错误并进入故障锁定。
     */
    ins_message_is_new = Robot_Line_Tracker_Live_Test_Receive_INS(current_us);
    if ((robot_line_tracker_live_test_state.ins_message_status != MESSAGE_CENTER_STATUS_OK) && (robot_line_tracker_live_test_state.ins_message_status != MESSAGE_CENTER_STATUS_NO_MESSAGE) && (robot_line_tracker_live_test_state.ins_message_status != MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE))
    {
        Robot_Line_Tracker_Live_Test_Enter_Fault_Stop();
        return;
    }

    /*
     * FAULT_STOP不允许通过重新识别黑线自动恢复。周期补发零速可覆盖驱动板偶发
     * 丢帧，但仍遵守统一的速度发送间隔，避免故障状态持续占用串口。
     */
    if (robot_line_tracker_live_test_state.run_state == ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FAULT_STOP)
    {
        Robot_Line_Tracker_Live_Test_Send_Zero(0U);
        return;
    }

    /*
     * 每个有效控制周期只执行一次八通道扫描。扫描结果先复制到调试状态，
     * 再进行逐通道标定、强度死区处理和位置质心计算，便于同时观察原始量与解算量。
     */
    robot_line_tracker_live_test_state.scan_status = GS08RA_Scan_Read(values);
    if (robot_line_tracker_live_test_state.scan_status != GS08RA_STATUS_OK)
    {
        robot_line_tracker_live_test_state.scan_error_count++;
        Robot_Line_Tracker_Live_Test_Enter_Fault_Stop();
        return;
    }

    memcpy((void*)robot_line_tracker_live_test_state.latest_values, values, sizeof(values));
    robot_line_tracker_live_test_state.scan_success_count++;
    robot_line_tracker_live_test_state.line_tracker_status = LineTracker_Calculate(&robot_line_tracker_live_test_instance, values, &output);
    robot_line_tracker_live_test_state.output = output;

    /*
     * LOST_LINE是直角弯状态机的正常输入，不能在此直接判为故障；
     * 只有空指针、未初始化或配置异常等其他解算状态才锁定零速。
     */
    if (robot_line_tracker_live_test_state.line_tracker_status == LINE_TRACKER_STATUS_LOST_LINE)
    {
        robot_line_tracker_live_test_state.lost_line_count++;
    } else if (robot_line_tracker_live_test_state.line_tracker_status != LINE_TRACKER_STATUS_OK)
    {
        robot_line_tracker_live_test_state.calculate_error_count++;
        Robot_Line_Tracker_Live_Test_Enter_Fault_Stop();
        return;
    }

    /*
     * FOLLOW_LINE负责正常直线循迹以及丢线时的直角弯入口判定。
     * 黑线有效时完成宽容区控制并立即返回；丢线时继续执行本分支末尾的方向判定。
     */
    if (robot_line_tracker_live_test_state.run_state == ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FOLLOW_LINE)
    {
        if (robot_line_tracker_live_test_state.line_tracker_status == LINE_TRACKER_STATUS_OK)
        {
            robot_line_tracker_live_test_state.position_valid_count++;
            /*
             * 黑线处于允许区间时用当前位置作为参考，使误差连续为0；
             * 越界后只修正超出边界的部分，避免直线阶段持续追逐物理中心。
             */
            position_control_reference = robot_line_tracker_live_test_state.target_position;
            if (output.position < (robot_line_tracker_live_test_state.target_position - ROBOT_LINE_TRACKER_LIVE_TEST_POSITION_CORRIDOR_HALF_WIDTH))
            {
                position_control_reference = robot_line_tracker_live_test_state.target_position - ROBOT_LINE_TRACKER_LIVE_TEST_POSITION_CORRIDOR_HALF_WIDTH;
            } else if (output.position > (robot_line_tracker_live_test_state.target_position + ROBOT_LINE_TRACKER_LIVE_TEST_POSITION_CORRIDOR_HALF_WIDTH))
            {
                position_control_reference = robot_line_tracker_live_test_state.target_position + ROBOT_LINE_TRACKER_LIVE_TEST_POSITION_CORRIDOR_HALF_WIDTH;
            } else
            {
                position_control_reference = output.position;
            }

            robot_line_tracker_live_test_state.steering_correction =
                PID_Calculate(&robot_line_tracker_live_test_pid, output.position, position_control_reference);
            robot_line_tracker_live_test_state.position_error = robot_line_tracker_live_test_pid.err;
            robot_line_tracker_live_test_state.pid_dt_s = robot_line_tracker_live_test_pid.dt;
            robot_line_tracker_live_test_state.pid_calculate_count++;
            robot_line_tracker_live_test_state.turn_speed = Robot_Line_Tracker_Live_Test_Map_Turn_Speed(robot_line_tracker_live_test_state.steering_correction);
            robot_line_tracker_live_test_state.control_output_valid = 1U;

            /*
             * 直角弯方向必须由未经位置宽容区处理的黑线位置偏差判断，避免宽容区
             * 将转向输出清零后同时丢失方向证据。超过有效时间仍未丢线则清除，
             * 避免长期使用旧方向。
             */
            if (fabsf(robot_line_tracker_live_test_state.target_position - output.position) >= ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_DIRECTION_THRESHOLD)
            {
                robot_line_tracker_live_test_state.corner_direction_candidate =
                    (output.position < robot_line_tracker_live_test_state.target_position) ? 1 : -1;
                robot_line_tracker_live_test_state.corner_direction_update_us =
                    current_us;
            } else if ((robot_line_tracker_live_test_state.corner_direction_candidate != 0) && ((current_us - robot_line_tracker_live_test_state.corner_direction_update_us) > ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_DIRECTION_VALID_US))
            {
                robot_line_tracker_live_test_state.corner_direction_candidate = 0;
            }

            if (Robot_Line_Tracker_Live_Test_Speed_Send_Is_Due(current_us) != 0U)
            {
                /*
                 * 循迹正修正表示向左：右轮叠加差速量、左轮扣除差速量。
                 * 两轮分别限制为非负速度，直角弯转向阶段才允许原地反转。
                 */
                motor_speed[0] = Robot_Line_Tracker_Live_Test_Clamp_Motor_Speed(ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED + (float)robot_line_tracker_live_test_state.turn_speed);
                motor_speed[2] = Robot_Line_Tracker_Live_Test_Clamp_Motor_Speed(ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED - (float)robot_line_tracker_live_test_state.turn_speed);
                Robot_Line_Tracker_Live_Test_Send_Speed(motor_speed);
            }
            return;
        }

        /*
         * FOLLOW_LINE发生丢线时先清除普通循迹PID，防止恢复后沿用丢线前输出。
         * 近期存在方向证据时按直角弯处理并保持基础速度直行；否则视为普通丢线，
         * 立即进入WAIT_LINE并停住，避免在未知方向下继续驶出赛道。
         */
        motor_was_active = Robot_Line_Tracker_Live_Test_Motor_Is_Active();
        Robot_Line_Tracker_Live_Test_Reset_Control();
        if ((robot_line_tracker_live_test_state.corner_direction_candidate != 0) && ((current_us - robot_line_tracker_live_test_state.corner_direction_update_us) <= ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_DIRECTION_VALID_US))
        {
            robot_line_tracker_live_test_state.corner_direction = robot_line_tracker_live_test_state.corner_direction_candidate;
            robot_line_tracker_live_test_state.corner_forward_start_us = current_us;
            robot_line_tracker_live_test_state.corner_forward_elapsed_us = 0U;
            robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_CORNER_FORWARD;
            robot_line_tracker_live_test_state.corner_trigger_count++;
            Robot_Line_Tracker_Live_Test_Send_Base_Straight(1U);
        } else
        {
            robot_line_tracker_live_test_state.corner_direction_candidate = 0;
            robot_line_tracker_live_test_state.corner_no_direction_count++;
            robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_WAIT_LINE;
            Robot_Line_Tracker_Live_Test_Send_Zero(motor_was_active);
        }
        return;
    }

    /*
     * CORNER_FORWARD在检测到直角弯丢线后继续直行固定时间，使大车的旋转中心
     * 到达拐角附近。补偿结束后必须确认INS数据仍新鲜，才允许捕获当前Yaw并
     * 生成相对90°目标；先发零速用于隔离直行段与原地旋转段。
     */
    if (robot_line_tracker_live_test_state.run_state == ROBOT_LINE_TRACKER_LIVE_TEST_STATE_CORNER_FORWARD)
    {
        robot_line_tracker_live_test_state.corner_forward_elapsed_us = current_us - robot_line_tracker_live_test_state.corner_forward_start_us;
        if (robot_line_tracker_live_test_state.corner_forward_elapsed_us < ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_FORWARD_US)
        {
            Robot_Line_Tracker_Live_Test_Send_Base_Straight(0U);
            return;
        }

        if ((robot_line_tracker_live_test_state.last_ins_message_us == 0U) || ((current_us - robot_line_tracker_live_test_state.last_ins_message_us) >= ROBOT_LINE_TRACKER_LIVE_TEST_INS_TIMEOUT_US))
        {
            robot_line_tracker_live_test_state.ins_timeout_active = 1U;
            robot_line_tracker_live_test_state.ins_timeout_count++;
            Robot_Line_Tracker_Live_Test_Enter_Fault_Stop();
            return;
        }

        robot_line_tracker_live_test_state.initial_yaw_deg = robot_line_tracker_live_test_state.measured_yaw_deg;
        robot_line_tracker_live_test_state.target_yaw_deg = robot_line_tracker_live_test_state.initial_yaw_deg - ((float)robot_line_tracker_live_test_state.corner_direction * ROBOT_LINE_TRACKER_LIVE_TEST_CORNER_ANGLE_DEG);
        robot_line_tracker_live_test_state.yaw_target_captured = 1U;
        Robot_Line_Tracker_Live_Test_Reset_Yaw_Control();
        robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_YAW_TURN;
        motor_was_active = Robot_Line_Tracker_Live_Test_Motor_Is_Active();
        Robot_Line_Tracker_Live_Test_Send_Zero(motor_was_active);
        return;
    }

    /*
     * YAW_TURN使用角度外环和角速度内环完成原地转向。控制器只在取得新INS样本时
     * 更新，避免Robot任务多次运行却把同一姿态样本重复当作新测量；若姿态发布
     * 超过允许时间则无法保证闭环安全，立即进入FAULT_STOP。
     */
    if (robot_line_tracker_live_test_state.run_state == ROBOT_LINE_TRACKER_LIVE_TEST_STATE_YAW_TURN)
    {
        if ((robot_line_tracker_live_test_state.last_ins_message_us == 0U) || ((current_us - robot_line_tracker_live_test_state.last_ins_message_us) >= ROBOT_LINE_TRACKER_LIVE_TEST_INS_TIMEOUT_US))
        {
            robot_line_tracker_live_test_state.ins_timeout_active = 1U;
            robot_line_tracker_live_test_state.ins_timeout_count++;
            Robot_Line_Tracker_Live_Test_Enter_Fault_Stop();
            return;
        }

        if (ins_message_is_new == 0U)
        {
            return;
        }

        robot_line_tracker_live_test_state.target_yaw_rate_dps = PID_Calculate(&robot_line_tracker_live_test_yaw_angle_pid, robot_line_tracker_live_test_state.measured_yaw_deg, robot_line_tracker_live_test_state.target_yaw_deg);
        robot_line_tracker_live_test_state.yaw_angle_error_deg = robot_line_tracker_live_test_yaw_angle_pid.err;
        robot_line_tracker_live_test_state.yaw_angle_pid_dt_s = robot_line_tracker_live_test_yaw_angle_pid.dt;
        robot_line_tracker_live_test_state.yaw_angle_pid_calculate_count++;

        /*
         * 角度进入容差带后必须连续保持指定时间才算完成；中途离开容差带就重新
         * 计时，避免惯性穿越目标角时因一次瞬时命中而提前退出闭环。
         */
        if (fabsf(robot_line_tracker_live_test_state.yaw_angle_error_deg) <= ROBOT_LINE_TRACKER_LIVE_TEST_YAW_TOLERANCE_DEG)
        {
            if (robot_line_tracker_live_test_state.yaw_settle_start_us == 0U)
            {
                robot_line_tracker_live_test_state.yaw_settle_start_us = current_us;
            } else if ((current_us - robot_line_tracker_live_test_state.yaw_settle_start_us) >= ROBOT_LINE_TRACKER_LIVE_TEST_YAW_SETTLE_US)
            {
                robot_line_tracker_live_test_state.target_yaw_rate_dps = 0.0f;
                robot_line_tracker_live_test_state.yaw_turn_output = 0.0f;
                robot_line_tracker_live_test_state.corner_complete_count++;
                robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_WAIT_LINE;
                Robot_Line_Tracker_Live_Test_Send_Zero(1U);
                return;
            }
        } else
        {
            robot_line_tracker_live_test_state.yaw_settle_start_us = 0U;
        }

        robot_line_tracker_live_test_state.yaw_turn_output =
            PID_Calculate(&robot_line_tracker_live_test_yaw_rate_pid, robot_line_tracker_live_test_state.measured_yaw_rate_dps, robot_line_tracker_live_test_state.target_yaw_rate_dps);
        robot_line_tracker_live_test_state.yaw_rate_error_dps = robot_line_tracker_live_test_yaw_rate_pid.err;
        robot_line_tracker_live_test_state.yaw_rate_pid_dt_s = robot_line_tracker_live_test_yaw_rate_pid.dt;
        robot_line_tracker_live_test_state.yaw_rate_pid_calculate_count++;

        /*
         * 姿态闭环以俯视顺时针为正：右轮取负、左轮取正。
         * 左弯锁存+1并建立Yaw-90°目标，右弯锁存-1并建立Yaw+90°目标。
         */
        motor_speed[0] = (int16_t)(-robot_line_tracker_live_test_state.yaw_turn_output);
        motor_speed[2] = (int16_t)robot_line_tracker_live_test_state.yaw_turn_output;
        Robot_Line_Tracker_Live_Test_Send_Speed(motor_speed);
        return;
    }

    /*
     * 运行到此处表示当前为WAIT_LINE或未知的非运动状态。先保持零速；
     * WAIT_LINE重新得到有效黑线后清除旧循迹输出和旧转弯方向，再恢复正常循迹。
     */
    Robot_Line_Tracker_Live_Test_Send_Zero(0U);
    if ((robot_line_tracker_live_test_state.run_state == ROBOT_LINE_TRACKER_LIVE_TEST_STATE_WAIT_LINE) && (robot_line_tracker_live_test_state.line_tracker_status == LINE_TRACKER_STATUS_OK))
    {
        Robot_Line_Tracker_Live_Test_Reset_Control();
        robot_line_tracker_live_test_state.corner_direction_candidate = 0;
        robot_line_tracker_live_test_state.corner_direction_update_us = 0U;
        robot_line_tracker_live_test_state.run_state = ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FOLLOW_LINE;
    }
}
