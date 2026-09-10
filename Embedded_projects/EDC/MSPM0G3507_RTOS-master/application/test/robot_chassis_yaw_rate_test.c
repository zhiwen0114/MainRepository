/**
 ******************************************************************************
 * @file    robot_chassis_yaw_rate_test.c
 * @author  Xun Wei
 * @brief   差速底盘Yaw角度与角速度串级闭环调试期测试入口实现
 * @note    本文件属于 application 层。相对角度目标和两级PID参数直接在下方宏中修改，
 *          每次修改后重新编译烧录，不提供运行期状态机或调试器改参接口。
 ******************************************************************************
 */

#include "robot_chassis_yaw_rate_test.h"

#include <stddef.h>

#include "bsp_board_config.h"
#include "bsp_time.h"
#include "controller.h"
#include "message_center.h"

/*
 * 调试期固定参数：只修改这里，然后重新编译烧录。
 * 正角度表示俯视顺时针旋转，负角度表示俯视逆时针旋转。
 */
#define ROBOT_CHASSIS_YAW_ANGLE_TEST_TARGET_DELTA_DEG -90.0f /**< 调试期宏：相对初始Yaw的目标角度，单位deg */
#define ROBOT_CHASSIS_YAW_ANGLE_TEST_KP 1.0f                 /**< 调试期宏：Yaw角度PID比例系数 */
#define ROBOT_CHASSIS_YAW_ANGLE_TEST_KI 0.0f                 /**< 调试期宏：Yaw角度PID积分系数 */
#define ROBOT_CHASSIS_YAW_ANGLE_TEST_KD 0.0f                 /**< 调试期宏：Yaw角度PID微分系数 */
#define ROBOT_CHASSIS_YAW_ANGLE_TEST_MAX_RATE_DPS 90.0f      /**< 调试期宏：角度外环目标角速度绝对值上限，单位deg/s */

#define ROBOT_CHASSIS_YAW_RATE_TEST_KP 0.4f          /**< 调试期宏：已通过的角速度PID比例系数 */
#define ROBOT_CHASSIS_YAW_RATE_TEST_KI 0.0f          /**< 调试期宏：已通过的角速度PID积分系数 */
#define ROBOT_CHASSIS_YAW_RATE_TEST_KD 0.0f          /**< 调试期宏：已通过的角速度PID微分系数 */
#define ROBOT_CHASSIS_YAW_RATE_TEST_MAX_OUTPUT 30.0f /**< 调试期宏：已通过的差速输出绝对值上限 */

#define ROBOT_CHASSIS_YAW_RATE_TEST_CLOSED_LOOP_COUNT 5U             /**< 调试期宏：上电进入闭环指令发送次数 */
#define ROBOT_CHASSIS_YAW_RATE_TEST_CLOSED_LOOP_INTERVAL_US 20000ULL /**< 调试期宏：进入闭环指令最小发送间隔，单位us */
#define ROBOT_CHASSIS_YAW_RATE_TEST_INS_TIMEOUT_US 50000ULL          /**< 调试期宏：新INS消息超时时间，单位us */

volatile Robot_Chassis_Yaw_Rate_Test_State_s robot_chassis_yaw_rate_test_state =
    {
        .target_delta_yaw_deg = ROBOT_CHASSIS_YAW_ANGLE_TEST_TARGET_DELTA_DEG,
        .closed_loop_status = MSP_MOTOR_DRIVER_STATUS_NOT_INIT,
        .subscriber_status = MESSAGE_CENTER_STATUS_NOT_INIT,
        .message_status = MESSAGE_CENTER_STATUS_NO_MESSAGE,
        .speed_send_status = MSP_MOTOR_DRIVER_STATUS_NOT_INIT}; /**< 调试期变量：差速底盘Yaw角度与角速度串级闭环板上观察状态 */

static PIDInstance robot_chassis_yaw_angle_test_pid = {0}; /**< 调试期变量：Yaw角度外环PID实例 */
static PIDInstance robot_chassis_yaw_rate_test_pid = {0};  /**< 调试期变量：角速度内环PID实例 */
static MSPMotorDriverInstance* robot_chassis_yaw_rate_test_motor_instance =
    NULL; /**< 调试期变量：电机驱动module实例，由module静态池持有 */
static MessageCenterSubscriberInstance* robot_chassis_yaw_rate_test_ins_subscriber =
    NULL; /**< 调试期变量：INS话题订阅者，由消息中心静态池持有 */

/**
 * @brief  发送并记录一组调试期四路电机速度
 * @param  speed 四路速度协议值，只在调用期间读取，不允许为空
 */
static void Robot_Chassis_Yaw_Rate_Test_Send_Speed(
    const int16_t speed[MSP_MOTOR_DRIVER_MOTOR_COUNT])
{
    uint8_t index = 0U;

    for (index = 0U; index < MSP_MOTOR_DRIVER_MOTOR_COUNT; index++)
    {
        robot_chassis_yaw_rate_test_state.motor_speed[index] = speed[index];
    }

    robot_chassis_yaw_rate_test_state.speed_send_status =
        MSPMotorDriver_Set_Four_Speeds(
            robot_chassis_yaw_rate_test_motor_instance,
            speed);
    if (robot_chassis_yaw_rate_test_state.speed_send_status == MSP_MOTOR_DRIVER_STATUS_OK)
    {
        robot_chassis_yaw_rate_test_state.speed_send_count++;
    } else
    {
        robot_chassis_yaw_rate_test_state.speed_send_error_count++;
    }
}

/**
 * @brief  发送调试期四路零速命令
 */
static void Robot_Chassis_Yaw_Rate_Test_Send_Zero(void)
{
    const int16_t zero_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT] = {0, 0, 0, 0};

    Robot_Chassis_Yaw_Rate_Test_Send_Speed(zero_speed);
}

/**
 * @brief  初始化差速底盘Yaw角度与角速度串级闭环调试期测试
 * @note   调试期接口：注册INS订阅者、电机驱动实例以及角度和角速度PID；
 *         必须在消息中心冻结和RTOS任务创建之前调用，测试完成后应删除。
 */
void Robot_Chassis_Yaw_Rate_Test_Init(void)
{
    MSPMotorDriver_Init_Config_s motor_config = {0};
    PID_Init_Config_s angle_pid_config = {0};
    PID_Init_Config_s yaw_rate_pid_config = {0};

    robot_chassis_yaw_rate_test_state.subscriber_status =
        MessageCenter_Register_Subscriber(
            INS_MESSAGE_TOPIC_NAME,
            (uint16_t)sizeof(INS_Output_s),
            &robot_chassis_yaw_rate_test_ins_subscriber);

    motor_config.uart_config.uart_index = BSP_BOARD_MOTOR_UART_INDEX;
    motor_config.uart_config.baudrate = BSP_BOARD_MOTOR_UART_BAUDRATE;
    motor_config.uart_config.tx_pin = BSP_BOARD_MOTOR_UART_TX_PIN;
    motor_config.uart_config.rx_pin = BSP_BOARD_MOTOR_UART_RX_PIN;
    motor_config.uart_config.dma_channel = BSP_BOARD_MOTOR_UART_DMA_CHANNEL;
    motor_config.uart_config.rx_buffer_size =
        BSP_BOARD_MOTOR_UART_RX_BUFFER_SIZE;
    motor_config.uart_config.callback = NULL;
    robot_chassis_yaw_rate_test_motor_instance =
        MSPMotorDriver_Register(&motor_config);
    robot_chassis_yaw_rate_test_state.motor_init_ok =
        (robot_chassis_yaw_rate_test_motor_instance != NULL) ? 1U : 0U;

    angle_pid_config.kp = ROBOT_CHASSIS_YAW_ANGLE_TEST_KP;
    angle_pid_config.ki = ROBOT_CHASSIS_YAW_ANGLE_TEST_KI;
    angle_pid_config.kd = ROBOT_CHASSIS_YAW_ANGLE_TEST_KD;
    angle_pid_config.max_out = ROBOT_CHASSIS_YAW_ANGLE_TEST_MAX_RATE_DPS;
    angle_pid_config.deadband = 0.0f;
    angle_pid_config.improve = PID_IMPROVE_NONE;
    PID_Init(&robot_chassis_yaw_angle_test_pid, &angle_pid_config);

    yaw_rate_pid_config.kp = ROBOT_CHASSIS_YAW_RATE_TEST_KP;
    yaw_rate_pid_config.ki = ROBOT_CHASSIS_YAW_RATE_TEST_KI;
    yaw_rate_pid_config.kd = ROBOT_CHASSIS_YAW_RATE_TEST_KD;
    yaw_rate_pid_config.max_out = ROBOT_CHASSIS_YAW_RATE_TEST_MAX_OUTPUT;
    yaw_rate_pid_config.deadband = 0.0f;
    yaw_rate_pid_config.improve = PID_IMPROVE_NONE;
    PID_Init(&robot_chassis_yaw_rate_test_pid, &yaw_rate_pid_config);
}

/**
 * @brief  执行一次差速底盘Yaw角度与角速度串级闭环调试期测试更新
 * @note   调试期接口：首次新INS消息建立相对角度目标，后续每份新消息先计算角度外环，
 *         再计算已通过的角速度内环；新INS消息超过50ms时发送零速。
 */
void Robot_Chassis_Yaw_Rate_Test_Update(void)
{
    INS_Output_s ins_output = {0};
    int16_t motor_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT] = {0};
    uint64_t current_us = BSP_Time_Get_Us();

    if ((robot_chassis_yaw_rate_test_motor_instance == NULL) || (robot_chassis_yaw_rate_test_ins_subscriber == NULL))
    {
        return;
    }

    if (robot_chassis_yaw_rate_test_state.closed_loop_send_count < ROBOT_CHASSIS_YAW_RATE_TEST_CLOSED_LOOP_COUNT)
    {
        if ((robot_chassis_yaw_rate_test_state.last_closed_loop_send_us != 0U) && ((current_us - robot_chassis_yaw_rate_test_state.last_closed_loop_send_us) < ROBOT_CHASSIS_YAW_RATE_TEST_CLOSED_LOOP_INTERVAL_US))
        {
            return;
        }

        robot_chassis_yaw_rate_test_state.last_closed_loop_send_us = current_us;
        robot_chassis_yaw_rate_test_state.closed_loop_status =
            MSPMotorDriver_Enter_Closed_Loop(
                robot_chassis_yaw_rate_test_motor_instance);
        if (robot_chassis_yaw_rate_test_state.closed_loop_status == MSP_MOTOR_DRIVER_STATUS_OK)
        {
            robot_chassis_yaw_rate_test_state.closed_loop_send_count++;
        }
        return;
    }

    robot_chassis_yaw_rate_test_state.message_status =
        MessageCenter_Receive(
            robot_chassis_yaw_rate_test_ins_subscriber,
            &ins_output,
            (uint16_t)sizeof(ins_output));

    if (robot_chassis_yaw_rate_test_state.message_status == MESSAGE_CENTER_STATUS_OK)
    {
        robot_chassis_yaw_rate_test_state.ins_output = ins_output;
        robot_chassis_yaw_rate_test_state.measured_yaw_deg =
            ins_output.yaw_total_deg;
        robot_chassis_yaw_rate_test_state.measured_yaw_rate_dps =
            ins_output.body_gyro_dps[2];
        robot_chassis_yaw_rate_test_state.last_ins_message_us = current_us;
        robot_chassis_yaw_rate_test_state.ins_timeout_active = 0U;

        if (robot_chassis_yaw_rate_test_state.target_captured == 0U)
        {
            robot_chassis_yaw_rate_test_state.initial_yaw_deg =
                ins_output.yaw_total_deg;
            robot_chassis_yaw_rate_test_state.target_delta_yaw_deg =
                ROBOT_CHASSIS_YAW_ANGLE_TEST_TARGET_DELTA_DEG;
            robot_chassis_yaw_rate_test_state.target_yaw_deg =
                ins_output.yaw_total_deg + ROBOT_CHASSIS_YAW_ANGLE_TEST_TARGET_DELTA_DEG;
            robot_chassis_yaw_rate_test_state.target_captured = 1U;
        }

        if (robot_chassis_yaw_rate_test_state.pid_started == 0U)
        {
            PID_Reset(&robot_chassis_yaw_angle_test_pid);
            PID_Reset(&robot_chassis_yaw_rate_test_pid);
            robot_chassis_yaw_rate_test_state.yaw_angle_error_deg =
                robot_chassis_yaw_rate_test_state.target_yaw_deg - ins_output.yaw_total_deg;
            robot_chassis_yaw_rate_test_state.target_yaw_rate_dps = 0.0f;
            robot_chassis_yaw_rate_test_state.pid_started = 1U;
            Robot_Chassis_Yaw_Rate_Test_Send_Zero();
            return;
        }

        robot_chassis_yaw_rate_test_state.target_yaw_rate_dps =
            PID_Calculate(
                &robot_chassis_yaw_angle_test_pid,
                ins_output.yaw_total_deg,
                robot_chassis_yaw_rate_test_state.target_yaw_deg);
        robot_chassis_yaw_rate_test_state.yaw_angle_error_deg =
            robot_chassis_yaw_angle_test_pid.err;
        robot_chassis_yaw_rate_test_state.angle_pid_dt_s =
            robot_chassis_yaw_angle_test_pid.dt;
        robot_chassis_yaw_rate_test_state.angle_pid_calculate_count++;

        robot_chassis_yaw_rate_test_state.turn_output =
            PID_Calculate(
                &robot_chassis_yaw_rate_test_pid,
                ins_output.body_gyro_dps[2],
                robot_chassis_yaw_rate_test_state.target_yaw_rate_dps);
        robot_chassis_yaw_rate_test_state.yaw_rate_error_dps =
            robot_chassis_yaw_rate_test_pid.err;
        robot_chassis_yaw_rate_test_state.pid_dt_s =
            robot_chassis_yaw_rate_test_pid.dt;
        robot_chassis_yaw_rate_test_state.pid_calculate_count++;

        motor_speed[0] =
            (int16_t)(-robot_chassis_yaw_rate_test_state.turn_output);
        motor_speed[2] =
            (int16_t)robot_chassis_yaw_rate_test_state.turn_output;
        Robot_Chassis_Yaw_Rate_Test_Send_Speed(motor_speed);
        return;
    }

    if ((robot_chassis_yaw_rate_test_state.message_status == MESSAGE_CENTER_STATUS_NO_MESSAGE) || (robot_chassis_yaw_rate_test_state.message_status == MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE))
    {
        robot_chassis_yaw_rate_test_state.no_new_message_count++;
    } else
    {
        robot_chassis_yaw_rate_test_state.message_error_count++;
    }

    if ((robot_chassis_yaw_rate_test_state.last_ins_message_us == 0U) || ((current_us - robot_chassis_yaw_rate_test_state.last_ins_message_us) >= ROBOT_CHASSIS_YAW_RATE_TEST_INS_TIMEOUT_US))
    {
        robot_chassis_yaw_rate_test_state.ins_timeout_active = 1U;
        robot_chassis_yaw_rate_test_state.ins_timeout_count++;
        robot_chassis_yaw_rate_test_state.target_yaw_rate_dps = 0.0f;
        robot_chassis_yaw_rate_test_state.pid_started = 0U;
        Robot_Chassis_Yaw_Rate_Test_Send_Zero();
    }
}
