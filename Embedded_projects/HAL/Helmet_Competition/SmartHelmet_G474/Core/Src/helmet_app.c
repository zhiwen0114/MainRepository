#include "helmet_app.h"

/* LSM6DSO 底层驱动接口：负责初始化、采样和 free-fall 配置。 */
#include "bsp_lsm6dso.h"

/* 电池 ADC 服务层：负责把 PA0/ADC1_IN1 的 1/4 分压值换算为三串电池电压。 */
#include "battery_service.h"

/* 蓝牙服务层：UART 错误回调里需要通知它重启 USART3 DMA 接收。 */
#include "ble_service.h"

/* CubeMX 生成的 GPIO 宏定义：LSM6DSO_INT2 等中断引脚定义在这里。 */
#include "gpio.h"

/* I2C1 的重新初始化函数。IMU 连续读失败时，会用它恢复 I2C 外设。 */
#include "i2c.h"

/* IMU 服务层：负责把原始 IMU 数据转换成姿态角、角速度等业务层可直接使用的量。 */
#include "imu_service.h"

/* 雷达服务层：这里只在 UART 错误回调里通知它重启 USART1 DMA 接收。 */
#include "radar_service.h"
#include "voice_service.h"

/* WS2812B 灯条服务层：当前只用 TIM3_CH3 驱动前 6 个灯作为左转灯。 */
#include "ws2812_service.h"

/* UART4 连接语音助手，姿势不正时发送 0x3A 触发语音提醒。 */
#include "usart.h"

/* fabsf()、atan2f() 这些浮点数学函数都在这里。 */
#include <math.h>

/* bool / true / false。 */
#include <stdbool.h>

/* 可变参数函数需要 va_list / va_start / va_end。 */
#include <stdarg.h>

/* vsnprintf() 用来把格式化文本写进缓冲区。 */
#include <stdio.h>

/* strlen()、memcpy() 需要 string.h。 */
#include <string.h>

/*
 * 这个文件是头盔项目的“应用层”。
 *
 * 分层关系要记清：
 *   1. bsp_lsm6dso.c 只管芯片寄存器和 I2C 读写。
 *   2. imu_service.c 只管把传感器数据转成姿态量。
 *   3. helmet_app.c 只管把姿态量变成头盔功能。
 *
 * 本文件当前负责四件事：
 *   - 左右转向灯
 *   - 姿势不正提醒
 *   - 自由落体 / 碰撞式跌倒检测
 *   - 串口调试输出
 *
 * 实时性原则：
 *   - TIM6 中断只置节拍，不做重活。
 *   - EXTI 中断只记录 free-fall 事件，不做复杂判断。
 *   - 串口使用 DMA，避免 printf 卡住主循环。
 */

/* TIM6 被配置成 10ms 节拍，所以每次节拍就代表 10ms 的时间推进。 */
#define APP_TICK_MS                  10U

/* 调试快照打印周期。500ms 打一次完整状态，避免 115200 串口被日志长期占满。 */
#define PRINT_PERIOD_MS              500U

/*
 * 左右转头灯阈值。
 *
 * yaw_angle_deg 表示“相对开机正前方”的短时水平扭头角。
 *   >= +50° 认为明显左转头，亮左灯。
 *   <= -50° 认为明显右转头，亮右灯。
 *   进入后要回到 ±15° 才熄灯。
 *
 * 这种双阈值是滞回结构，目的是减少灯在边界附近抖动。
 */
#define YAW_LEFT_ON_DEG              50.0f
#define YAW_RIGHT_ON_DEG             (-50.0f)
#define YAW_CENTER_OFF_DEG           15.0f

/* yaw_angle_deg 的积分限幅，防止陀螺仪积分漂移累积得太大。 */
#define YAW_ANGLE_LIMIT_DEG          95.0f

/* yaw_rate_dps 小于这个值，认为水平扭头动作基本停止。 */
#define YAW_STILL_RATE_DPS           3.0f

/* 回到正中并静止超过这个时间，才允许把 yaw_angle_deg 慢慢拉回 0。 */
#define YAW_CENTER_ZERO_DELAY_MS     250U

/* 左右灯切换时保留一个很短的空窗，进一步抑制闪烁。 */
#define YAW_SWITCH_BLANK_MS          120U

/* 头部回正后，转向灯继续保持的时间。头一直保持转向时，灯会一直亮。 */
#define TURN_LIGHT_HOLD_MS           2000U

/*
 * 转弯/掉头后方向基准重置参数。
 *
 * 目的：
 *   解决“车身已经进入新方向继续直行，但头盔不会回到旧 yaw=0°”的问题。
 *
 * 判断策略：
 *   使用“置信度积分”，不再要求所有条件连续硬满足。
 *   前后动态加速度出现时加分；短时间没有前后证据时缓慢扣分；
 *   明显继续转头或横向晃动过大时快速扣分；分数达到阈值后重置 yaw 基准。
 *
 * 注意：
 *   这不是绝对航向判断，只是 IMU 条件下的保守补偿。
 *   如果只是路口长时间扭头观察但没有明显前后运动加速度，不会触发自动重置。
 */
#define TURN_REBASE_MIN_ACTIVE_MS    1000U
#define TURN_REBASE_LATERAL_MAX_G    0.16f
#define TURN_REBASE_FORWARD_MIN_G    0.035f
#define TURN_REBASE_ACC_LPF_ALPHA    0.02f
#define TURN_REBASE_YAW_RATE_MAX_DPS 8.0f
#define TURN_REBASE_SCORE_TRIGGER    1000U
#define TURN_REBASE_SCORE_GAIN       5U
#define TURN_REBASE_SCORE_SOFT_DECAY 1U
#define TURN_REBASE_SCORE_BAD_DECAY  4U

/*
 * 姿势不正阈值。
 *
 * pitch_fwd_deg 表示前后俯仰角：
 *   超过 35° 认为姿势不正，触发语音提醒。
 *   回到 12° 以内认为恢复正常。
 *
 * 同样采用滞回，避免在阈值附近来回跳。
 */
#define POSTURE_PITCH_ON_DEG         35.0f
#define POSTURE_PITCH_OFF_DEG        12.0f
#define POSTURE_VOICE_DELAY_MS       1000U
#define POSTURE_BAD_CONFIRM_MS       350U
#define POSTURE_GOOD_CONFIRM_MS      500U
#define POSTURE_INVALID_CLEAR_MS     1200U
#define POSTURE_FILTER_ALPHA         0.30f

/*
 * 雷达目标会话结束判定时间。
 *
 * 雷达 active 状态本身只有短保持期，目标距离/速度抖动或串口分帧不完整时，
 * approach_active / fast_approach_active 可能短暂掉到 false。
 *
 * 如果应用层一看到 false 就清除“已播报”标志，会导致同一辆车在靠近过程中反复播报。
 * 因此这里额外定义“雷达目标会话”：
 *   - 只要近距离靠近或远距离快速靠近任一状态出现，就进入会话；
 *   - 两个状态都消失并持续 RADAR_SESSION_END_MS 后，才认为本轮目标离开；
 *   - 同一会话内 0x6A 最多播一次，0x4A 最多播一次。
 */
#define RADAR_SESSION_END_MS         5000U

/*
 * 上电时陀螺仪零偏校准参数。
 *
 * 采样 50 次，每次间隔 20ms，总计约 1 秒。
 * 要求头盔静止，是为了估计 gyro Y 轴的静止偏置。
 */
#define GYRO_BIAS_SAMPLE_COUNT       50U
#define GYRO_BIAS_SAMPLE_DELAY_MS    20U

/*
 * IMU 读失败恢复阈值。
 *
 * 1 次失败可能只是瞬时干扰，直接重启 I2C 反而会制造抖动。
 * 连续 3 次失败说明总线或传感器状态大概率异常，此时执行恢复流程。
 */
#define IMU_READ_FAIL_RECOVER_COUNT  3U

/*
 * IMU 离线后的恢复重试周期。
 *
 * 如果 I2C 总线真的被 LSM6DSO 或线路异常拉死，连续每 10ms 重试会让主循环一直耗在恢复上。
 * 因此恢复失败后先让 IMU 暂时离线，其他业务继续运行，每隔一段时间再尝试一次。
 */
#define IMU_RECOVER_RETRY_PERIOD_MS  1000U

/*
 * I2C 总线解锁参数。
 *
 * I2C 异常时，从机可能停在“等待剩余时钟”的状态，表现为 SDA 被持续拉低。
 * 标准处理方式是主机临时把 SCL/SDA 当 GPIO 用，手动给 SCL 打若干个脉冲，
 * 让从机把内部移位状态机走完，然后再制造一个 STOP 条件释放总线。
 */
#define I2C_BUS_CLEAR_CLOCK_PULSES   16U
#define I2C_BUS_CLEAR_DELAY_MS       1U

/*
 * 当前 G474 PCB 上 LSM6DSO 使用 I2C1：
 *   PA15 -> I2C1_SCL
 *   PB7  -> I2C1_SDA
 *
 * 这里显式写成宏，是为了让 I2C 总线恢复逻辑不依赖 CubeMX 生成函数。
 * 如果以后 PCB 改线，只需要同步改这里和 CubeMX 的 I2C 引脚。
 */
#define IMU_I2C_SCL_GPIO_PORT        GPIOA
#define IMU_I2C_SCL_GPIO_PIN         GPIO_PIN_15
#define IMU_I2C_SDA_GPIO_PORT        GPIOB
#define IMU_I2C_SDA_GPIO_PIN         GPIO_PIN_7

/*
 * 跌倒检测参数。
 *
 * 当前采用“A/B无序配对 + C姿态确认”：
 *   A = LSM6DSO硬件free-fall，或者FIFO样本连续低g；
 *   B = FIFO中任意加速度样本超过撞击阈值；
 *   C = A、B配对成功后，硬件6D连续不处于YH正常姿态。
 *
 * A和B不限制先后，只要时间差不超过 FALL_AB_PAIR_WINDOW_MS 就进入C判断。
 * 这样可以避免碰撞峰值先被FIFO读到、free-fall中断稍后才被主循环处理时漏判。
 */
#define FALL_IMPACT_THRESHOLD_G      2.0f
#define FALL_AB_PAIR_WINDOW_MS       1200U
#define FALL_NOT_YH_CONFIRM_MS       1000U
#define FALL_C_TOTAL_WINDOW_MS       5000U

/*
 * 每次10ms任务最多从FIFO弹出的记录数。
 * 208Hz加速度正常只产生约2条/10ms，24条可以消化约115ms的短暂任务延迟，
 * 同时把单轮I2C占用控制在合理范围内。
 */
#define FALL_FIFO_MAX_SAMPLES_PER_TASK 24U

/* 208Hz的单个FIFO样本间隔约4.8ms，软件低g计时取整为5ms。 */
#define FALL_FIFO_SAMPLE_PERIOD_MS      5U

/*
 * 软件低 g 失重兜底参数。
 *
 * 原来的跌倒入口只依赖 LSM6DSO 硬件 free-fall 中断。
 * 问题是：很多手持测试、侧摔、带缓冲材料的跌倒并不是真正“自由落体”，
 * 芯片硬件 free-fall 可能不触发，状态机就难以得到A证据。
 *
 * 这里增加一个软件兜底：
 *   - acc_norm_g 连续低于 FALL_SOFT_FREEFALL_ON_G 一小段时间，也认为出现过失重；
 *   - acc_norm_g 回到 FALL_SOFT_FREEFALL_OFF_G 以上后清掉低 g 计时；
 *   - 它只负责产生A证据，后面仍然必须在配对窗口内得到碰撞B和连续非YH姿态C。
 *
 * 这样不会把普通颠簸直接判成跌倒，只是让“失重入口”更容易进入。
 */
#define FALL_SOFT_FREEFALL_ON_G      0.65f
#define FALL_SOFT_FREEFALL_OFF_G     0.85f
#define FALL_SOFT_FREEFALL_CONFIRM_MS 30U

/*
 * FallState 是跌倒检测状态机。
 *
 * FALL_IDLE         : 没有候选证据。
 * FALL_WAIT_AB      : 已看到A或B之一，在配对窗口内等待另一个证据。
 * FALL_WAIT_C       : A、B已配对，等待连续非YH姿态C。
 * FALL_CONFIRMED    : 已确认跌倒，双闪和语音求助流程锁存。
 */
typedef enum {
  FALL_IDLE = 0,
  FALL_WAIT_AB,
  FALL_WAIT_C,
  FALL_CONFIRMED
} FallState;

/*
 * FallFifoEvidence 是一次10ms任务从FIFO提取出的跌倒证据摘要。
 * 应用层不会保存全部FIFO波形，只保留状态机真正需要的低g事件、碰撞事件和峰值。
 */
typedef struct {
  bool low_g_event;
  bool impact_event;
  float peak_g;
} FallFifoEvidence;

/*
 * TurnState 是左右转向灯状态机。
 *
 * TURN_NONE  : 中间态，左右灯都不亮。
 * TURN_LEFT  : 进入左转头状态，左灯亮。
 * TURN_RIGHT : 进入右转头状态，右灯亮。
 */
typedef enum {
  TURN_NONE = 0,
  TURN_LEFT,
  TURN_RIGHT
} TurnState;

/*
 * TurnLightMode 是灯光输出模式，和 turn_state 分开。
 *
 * turn_state 表示 IMU 当前识别到的头部方向。
 * TurnLightMode 表示灯光最终该怎么输出。
 *
 * 这样以后增加右转灯条、双闪时，可以统一处理优先级：
 *   TURN_LIGHT_HAZARD 可以高于 TURN_LIGHT_LEFT/RIGHT
 *   TURN_LIGHT_RIGHT 可以接入右侧灯条
 */
typedef enum {
  TURN_LIGHT_OFF = 0,
  TURN_LIGHT_LEFT,
  TURN_LIGHT_RIGHT,
  TURN_LIGHT_HAZARD
} TurnLightMode;

/*
 * app_uart 保存 main.c 传进来的 USART 句柄。
 * 所有串口调试都通过它发出去。
 */
static UART_HandleTypeDef *app_uart = NULL;

/*
 * app_i2c 保存 main.c 传进来的 I2C 句柄。
 * I2C 恢复时需要先 DeInit，再调用 CubeMX 生成的 MX_I2C1_Init() 重新拉起外设。
 */
static I2C_HandleTypeDef *app_i2c = NULL;

/* imu_ready 表示 IMU 是否初始化成功。失败时主任务直接返回。 */
static bool imu_ready = false;

/* imu_read_fail_count 统计连续 IMU 读取失败次数，成功读到一帧后清零。 */
static uint8_t imu_read_fail_count = 0U;

/*
 * imu_next_recover_ms 表示下一次允许尝试恢复 IMU 的应用层时间。
 *
 * 用途：
 *   - IMU 正常时它基本不起作用；
 *   - IMU 连续读失败或上电初始化失败后，系统不会每轮主循环都疯狂重试 I2C；
 *   - 到达该时间点后才做一次“总线解锁 + I2C重新初始化 + LSM6DSO重新配置”。
 */
static uint32_t imu_next_recover_ms = 0U;

/* posture_bad 表示当前是否处于“姿势不正”状态。 */
static bool posture_bad = false;

/* posture_voice_sent 用来防止姿势不正期间每 10ms 重复触发语音。 */
static bool posture_voice_sent = false;

/* posture_bad_start_ms 记录姿势不正连续保持的起点。 */
static uint32_t posture_bad_start_ms = 0U;

/*
 * posture_bad_candidate_start_ms 记录“疑似姿势不正”开始持续的时间点。
 *
 * 姿势不正不再使用单帧触发：
 *   单帧 pitch 超阈值可能只是颠簸、撞击或手抖。
 *   只有滤波后的 pitch 连续超过阈值一段时间，才真正置 posture_bad=true。
 */
static uint32_t posture_bad_candidate_start_ms = 0U;

/* posture_good_candidate_start_ms 记录“疑似已经恢复正常姿势”开始持续的时间点。 */
static uint32_t posture_good_candidate_start_ms = 0U;

/*
 * posture_invalid_start_ms 记录姿势判断开始暂停的时间点。
 *
 * 当前只有一种暂停原因：
 *   跌倒状态机正在等待/确认，此时姿势提醒应暂停，避免跌倒流程中误播姿势语音。
 *
 * 短暂暂停只暂停计时，不立刻清状态；持续暂停才清空。
 */
static uint32_t posture_invalid_start_ms = 0U;

/* posture_pitch_filtered_deg 是低通后的前后俯仰角，用于姿势不正判断。 */
static float posture_pitch_filtered_deg = 0.0f;

/* posture_filter_ready 表示低通滤波器是否已经拿到第一帧有效 pitch。 */
static bool posture_filter_ready = false;

/*
 * free_fall_detected 是“失重事件待处理标志”。
 *
 * 它由 EXTI 中断置位，也可能由轮询 ALL_INT_SRC 读到后置位。
 * 主循环会把它作为A事件取走，并与FIFO低g事件合并。
 */
static volatile bool free_fall_detected = false;

/*
 * fall_soft_freefall_ms 是软件低 g 失重入口的连续计时。
 *
 * 它不代替 LSM6DSO 硬件 free-fall，只是在硬件 free-fall 没有触发时，
 * 用 acc_norm_g 的连续低 g 状态做兜底。
 */
static uint32_t fall_soft_freefall_ms = 0U;

/*
 * 防止一次持续低g过程每隔30ms重复产生A事件。
 * 只有加速度模长恢复到 FALL_SOFT_FREEFALL_OFF_G 以上后，才允许下一次低g触发。
 */
static bool fall_soft_freefall_latched = false;

/*
 * sixd_orientation_changed 是“6D 姿态变化待处理标志”。
 *
 * LSM6DSO 的 6D 硬件检测被路由到 INT1。
 * EXTI 中断里只置位这个标志；真正读取 D6D_SRC、判断是否为 YH 正常姿态，
 * 仍然放在主循环里做，避免在中断里访问 I2C。
 */
static volatile bool sixd_orientation_changed = false;

/*
 * tick_pending 是 TIM6 节拍计数器。
 *
 * 每次 TIM6 中断到来，HelmetApp_OnTick10ms() 就让它加 1。
 * 主循环中 HelmetApp_Task() 会把它取走并清零。
 */
static volatile uint32_t tick_pending = 0;

/* fall_state 保存跌倒检测状态机的当前状态。 */
static FallState fall_state = FALL_IDLE;

/* A/B证据锁存及时间戳；两者允许任意顺序出现。 */
static bool fall_a_seen = false;
static bool fall_b_seen = false;
static uint32_t fall_a_time_ms = 0U;
static uint32_t fall_b_time_ms = 0U;

/* A、B配对成功的时刻，用于限制C姿态确认的总等待时间。 */
static uint32_t fall_ab_pair_time_ms = 0U;

/* 当前A/B候选期间观察到的最大碰撞峰值，单位g。 */
static float fall_impact_peak_g = 0.0f;

/*
 * 最近一次FIFO读取状态，仅用于串口调试：
 *   samples  : 本轮读到的加速度样本数；
 *   unread   : 读取前FIFO中积压的记录数；
 *   overrun  : 是否发生过覆盖；
 *   failures : FIFO I2C读取连续失败次数。
 */
static uint16_t fall_fifo_last_samples = 0U;
static uint16_t fall_fifo_last_unread = 0U;
static float fall_fifo_last_peak_g = 0.0f;
static bool fall_fifo_overrun = false;
static uint8_t fall_fifo_read_failures = 0U;

/*
 * fall_not_yh_start_ms 记录 6D 姿态开始“不处于 YH=1”的时间点。
 *
 * 跌倒确认不使用瞬时非YH，而是要求A、B配对成功后，
 * 6D姿态连续 FALL_NOT_YH_CONFIRM_MS 不处于YH=1。
 */
static uint32_t fall_not_yh_start_ms = 0U;

/*
 * fall_yh_recover_start_ms 记录“A、B配对后仍然保持/恢复YH=1”的时间点。
 *
 * 用途：
 *   如果A、B虽然配对，但头盔随后连续 FALL_NOT_YH_CONFIRM_MS 保持正常YH，
 *   就认为这次不是跌倒，状态机回到 FALL_IDLE。
 */
static uint32_t fall_yh_recover_start_ms = 0U;

/*
 * sixd_source 保存最近一次读到的硬件 6D 姿态源。
 *
 * sixd_data_valid:
 *   false 表示还没成功读过 D6D_SRC，此时不允许用 6D 去确认跌倒。
 *
 * sixd_normal_upright:
 *   true 表示当前 6D 姿态为 YH，也就是 X右、Y上、Z后的正常直立头盔姿态。
 */
static Lsm6dso6dSource sixd_source = {0};
static bool sixd_data_valid = false;
static bool sixd_normal_upright = true;

/* turn_state 保存左右转向灯状态。 */
static TurnState turn_state = TURN_NONE;

/* left_turn_hold_until_ms 记录左转灯延迟关闭的结束时间。 */
static uint32_t left_turn_hold_until_ms = 0;

/* right_turn_hold_until_ms 记录右转灯延迟关闭的结束时间。 */
static uint32_t right_turn_hold_until_ms = 0;

/* turn_active_start_ms 记录本次 IMU 自动转向灯开始时间，用于避免刚触发就立刻重置方向。 */
static uint32_t turn_active_start_ms = 0U;

/*
 * turn_rebase_score 记录“已经沿新方向直行”的置信度分数。
 *
 * 分数不是时间。
 * 这样做是为了适应真实走路/骑行中的颠簸：证据会一阵一阵出现，不适合用“连续 1 秒硬满足”。
 */
static uint32_t turn_rebase_score = 0U;

/*
 * 转向重置专用的加速度低通状态。
 *
 * acc_mounted 中包含重力和运动加速度。
 * 这里用一个很慢的低通估计 X/Z 轴的低频分量，再用原始值减去低通值，
 * 得到近似动态加速度，用于判断“横向小、前后有动作”的直行证据。
 */
static bool turn_acc_filter_ready = false;
static float turn_acc_x_lpf_g = 0.0f;
static float turn_acc_z_lpf_g = 0.0f;

static bool manual_hazard_enabled = false;
static TurnState voice_turn_latch_state = TURN_NONE;
/*
 * auto_hazard_muted 表示“语音关闭了当前这一轮自动双闪”。
 *
 * 它不是永久屏蔽。
 *
 * 典型场景：
 *   1. 雷达检测到后方靠近，自动双闪。
 *   2. 用户语音说“关闭双闪”，本次雷达靠近期间双闪停止。
 *   3. 等雷达目标离开后，auto_hazard_muted 自动清零。
 *   4. 下一次雷达重新靠近，仍然可以再次自动双闪。
 *
 * 跌倒场景下，语音关闭双闪会直接清掉当前 FALL_CONFIRMED，
 * 下一次重新出现 free-fall + impact + 非正常 6D 姿态时仍会再次确认跌倒。
 */
static bool auto_hazard_muted = false;
static bool fall_sos_prompt_pending = false;
static bool fall_voice_ask_sent = false;

/*
 * 雷达目标会话状态。
 *
 * radar_session_active:
 *   true 表示当前处于“一辆或一组后方目标正在靠近”的会话中。
 *
 * radar_session_last_seen_ms:
 *   最近一次看到 near/fast 任一雷达风险状态的时间。
 *   两类风险都消失超过 RADAR_SESSION_END_MS 后，才结束会话并允许下一轮重新播报。
 *
 * radar_voice_sent / radar_fast_voice_sent:
 *   这两个变量不再表示“当前 active 是否已经播报”，
 *   而是表示“当前雷达会话内是否已经播报过对应等级”。
 */
static bool radar_session_active = false;
static uint32_t radar_session_last_seen_ms = 0U;
static bool radar_voice_sent = false;
static bool radar_fast_voice_sent = false;

/*
 * separation_far_voice_pending 表示“手机人机分离报警待转发给 ASRPRO”。
 *
 * 触发链路：
 *   手机检测到人机分离过远 -> 蓝牙串口发送 0x1D -> 主控收到后置位本标志
 *   -> 主控通过 UART4 TX DMA 向 ASRPRO 发送 0x1D。
 *
 * 为什么使用 pending：
 *   UART4 语音串口同时还承担跌倒询问、姿势不正、雷达播报等命令。
 *   如果收到手机 0x1D 时 UART4 DMA 正忙，不能直接丢掉报警，而是下个周期继续尝试。
 */
static bool separation_far_voice_pending = false;

/*
 * sos_need_help_ble_pending 表示“摔倒确认需要帮助，待通知手机”。
 *
 * 触发链路：
 *   ASRPRO 询问用户是否需要帮助 -> 用户回答需要帮助
 *   -> ASRPRO 向主控发送 0x2B -> 主控通过 USART3 TX DMA 向蓝牙/手机发送 0x1C。
 */
static bool sos_need_help_ble_pending = false;

/* yaw_still_ms 记录水平扭头角速度接近 0 的持续时间。 */
static uint32_t yaw_still_ms = 0;

/* switch_blank_until_ms 记录左右灯切换空窗结束时间。 */
static uint32_t switch_blank_until_ms = 0;

/*
 * app_time_ms 是应用层自己的逻辑时间。
 *
 * 它不是实时读取 HAL_GetTick()，而是在每个 10ms tick 到来时累加。
 * 这样状态机时间和采样节拍对齐，更容易理解。
 */
static uint32_t app_time_ms = 0;

/* print_elapsed_ms 记录距离上次打印已经过去多久。 */
static uint32_t print_elapsed_ms = 0;

/*
 * yaw_angle_deg 是水平扭头角的短时积分结果。
 *
 * 注意：LSM6DSO 没有磁力计，所以它不是绝对航向角。
 * 它只表示“相对正前方，短时间向左/右扭了多少”。
 */
static float yaw_angle_deg = 0.0f;

/* last_yaw_rate_dps 保存上一次 yaw_rate，用于梯形积分。 */
static float last_yaw_rate_dps = 0.0f;

/* acc_norm_g 保存当前加速度模长，跌倒碰撞检测会用到它。 */
static float acc_norm_g = 0.0f;

/*
 * tx_dma_buffer 是 DMA 串口发送缓冲区。
 *
 * DMA 发送期间，缓冲区内容不能被覆盖，所以不能使用局部数组。
 * 这里用 static 全局缓冲，保证 DMA 传输完成前内存一直有效。
 */
static uint8_t tx_dma_buffer[1536];

/*
 * uart_tx_busy 表示当前 DMA 串口是否正在发送。
 *
 * true  : 上一帧日志还没发完，新日志直接丢弃。
 * false : 串口空闲，可以启动下一次 DMA 发送。
 */
static volatile bool uart_tx_busy = false;

/*
 * voice_tx_busy 表示 UART4 语音命令 DMA 是否正在发送。
 * 姿势不正只发 1 字节 0x3A，但仍然不能用局部变量给 DMA，因为 DMA 发送完成前局部变量会失效。
 */

/* UART4 DMA 使用的静态发送字节，目前 0x3A 表示“姿势不正，请注意”。 */

/*
 * 尝试启动一次 DMA 串口发送。
 *
 * 返回 true  表示 DMA 成功启动。
 * 返回 false 表示串口忙或参数无效或 HAL 启动失败。
 */
static bool UartTryTransmitDma(const uint8_t *data, uint16_t len)
{
  if (app_uart == NULL || data == NULL || len == 0U || uart_tx_busy)
  {
    return false;
  }

  if (len > sizeof(tx_dma_buffer))
  {
    len = sizeof(tx_dma_buffer);
  }

  memcpy(tx_dma_buffer, data, len);
  uart_tx_busy = true;

  if (HAL_UART_Transmit_DMA(app_uart, tx_dma_buffer, len) != HAL_OK)
  {
    uart_tx_busy = false;
    return false;
  }

  return true;
}

/* 发送固定字符串，不做格式化。 */
static void UartPrint(const char *text)
{
  size_t len;

  if (text == NULL)
  {
    return;
  }

  len = strlen(text);

  if (len > 65535U)
  {
    len = 65535U;
  }

  (void)UartTryTransmitDma((const uint8_t *)text, (uint16_t)len);
}

/* 格式化串口打印，类似 printf。 */
static void UartPrintf(const char *fmt, ...)
{
  va_list args;
  int len;

  if (uart_tx_busy)
  {
    return;
  }

  va_start(args, fmt);
  len = vsnprintf((char *)tx_dma_buffer, sizeof(tx_dma_buffer), fmt, args);
  va_end(args);

  if (len <= 0)
  {
    return;
  }

  if (len >= (int)sizeof(tx_dma_buffer))
  {
    len = sizeof(tx_dma_buffer) - 1;
  }

  uart_tx_busy = true;
  if (HAL_UART_Transmit_DMA(app_uart, tx_dma_buffer, (uint16_t)len) != HAL_OK)
  {
    uart_tx_busy = false;
  }
}

/*
 * 非阻塞发送语音模块命令。
 *
 * 返回 true  表示已经启动 UART4 DMA 发送。
 * 返回 false 表示 UART4 还在发送上一条命令，或者 HAL 启动失败。
 */
static bool VoiceSendCommandDma(uint8_t cmd)
{
  return VoiceService_SendCommandDma(cmd);
}

/*
 * 尝试发送跨模块联动命令。
 *
 * 这里统一处理“不是由 IMU 姿态直接产生，但需要跨串口转发”的报警：
 *   1. 手机蓝牙 0x1D -> ASRPRO 0x1D
 *   2. ASRPRO 0x2B -> 手机蓝牙 0x1C
 *
 * 放在主循环中做，而不是放在 UART 回调中做，原因：
 *   UART 回调应尽量短，只搬运状态；
 *   DMA 发送可能失败或 busy，需要 pending 重试；
 *   所有业务优先级集中在应用层，更容易维护。
 */
static void TrySendPendingLinkCommands(void)
{
  if (separation_far_voice_pending)
  {
    if (VoiceSendCommandDma(VOICE_TO_ASR_SEPARATION_FAR))
    {
      separation_far_voice_pending = false;
      UartPrint("[BLE->VOICE] separation far 0x1D sent\r\n");
    }
  }

  if (sos_need_help_ble_pending)
  {
    if (BleService_SendCommandDma(BLE_TO_PHONE_SOS_NEED_HELP))
    {
      sos_need_help_ble_pending = false;
      UartPrint("[VOICE->BLE] SOS need help 0x1C sent\r\n");
    }
  }
}

/* 姿势不正状态机复位函数。RecoverImuAfterReadFail() 会提前调用，所以这里先声明。 */
static void ClearPostureState(void);

/* 限幅工具函数，防止数值跑出合理范围。 */
static float ClampFloat(float value, float min_value, float max_value)
{
  if (value < min_value)
  {
    return min_value;
  }

  if (value > max_value)
  {
    return max_value;
  }

  return value;
}

/* 重置水平扭头积分器和相关状态。 */
static void ResetYawTracker(void)
{
  yaw_angle_deg = 0.0f;
  last_yaw_rate_dps = 0.0f;
  yaw_still_ms = 0U;
  switch_blank_until_ms = 0U;
}

/*
 * 把 I2C1 的 SCL/SDA 临时切成 GPIO 开漏输出。
 *
 * 为什么要用开漏：
 *   I2C 总线本来就是开漏结构。主机只能主动拉低，释放高电平依靠上拉电阻。
 *   恢复阶段继续用开漏，能避免 MCU 和外部器件发生“一个拉高、一个拉低”的硬冲突。
 */
static void ConfigureI2cPinsForBusClear(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(IMU_I2C_SCL_GPIO_PORT, IMU_I2C_SCL_GPIO_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(IMU_I2C_SDA_GPIO_PORT, IMU_I2C_SDA_GPIO_PIN, GPIO_PIN_SET);

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  GPIO_InitStruct.Pin = IMU_I2C_SCL_GPIO_PIN;
  HAL_GPIO_Init(IMU_I2C_SCL_GPIO_PORT, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = IMU_I2C_SDA_GPIO_PIN;
  HAL_GPIO_Init(IMU_I2C_SDA_GPIO_PORT, &GPIO_InitStruct);
}

/*
 * 手动释放 I2C 总线。
 *
 * 返回 true：
 *   SCL/SDA 最终都能回到高电平，总线已释放，可以重新初始化 I2C 外设。
 *
 * 返回 false：
 *   SCL 或 SDA 仍然被外部硬件拉低。此时继续初始化 I2C 大概率仍会 BUSY，
 *   应该让 IMU 暂时离线，稍后重试；若长期失败，硬件上需要给 IMU 断电重启。
 */
static bool ClearI2cBusByGpioClock(void)
{
  ConfigureI2cPinsForBusClear();

  HAL_Delay(I2C_BUS_CLEAR_DELAY_MS);

  /*
   * 如果 SCL 本身都被拉低，主控无法产生恢复时钟。
   * 这种情况通常是硬件短路、从机严重异常或上拉问题。
   */
  if (HAL_GPIO_ReadPin(IMU_I2C_SCL_GPIO_PORT, IMU_I2C_SCL_GPIO_PIN) == GPIO_PIN_RESET)
  {
    return false;
  }

  /*
   * SDA 低时，给 SCL 打若干个脉冲。
   * 9 个脉冲理论上足够释放一个字节+ACK，这里用 16 个给异常状态多一点余量。
   */
  for (uint32_t i = 0; i < I2C_BUS_CLEAR_CLOCK_PULSES; i++)
  {
    if (HAL_GPIO_ReadPin(IMU_I2C_SDA_GPIO_PORT, IMU_I2C_SDA_GPIO_PIN) == GPIO_PIN_SET)
    {
      break;
    }

    HAL_GPIO_WritePin(IMU_I2C_SCL_GPIO_PORT, IMU_I2C_SCL_GPIO_PIN, GPIO_PIN_RESET);
    HAL_Delay(I2C_BUS_CLEAR_DELAY_MS);
    HAL_GPIO_WritePin(IMU_I2C_SCL_GPIO_PORT, IMU_I2C_SCL_GPIO_PIN, GPIO_PIN_SET);
    HAL_Delay(I2C_BUS_CLEAR_DELAY_MS);
  }

  /*
   * 手动制造 STOP 条件：
   *   SDA 先低，SCL 保持高，然后释放 SDA 到高。
   * 这会让从机结束当前事务，回到空闲状态。
   */
  HAL_GPIO_WritePin(IMU_I2C_SDA_GPIO_PORT, IMU_I2C_SDA_GPIO_PIN, GPIO_PIN_RESET);
  HAL_Delay(I2C_BUS_CLEAR_DELAY_MS);
  HAL_GPIO_WritePin(IMU_I2C_SCL_GPIO_PORT, IMU_I2C_SCL_GPIO_PIN, GPIO_PIN_SET);
  HAL_Delay(I2C_BUS_CLEAR_DELAY_MS);
  HAL_GPIO_WritePin(IMU_I2C_SDA_GPIO_PORT, IMU_I2C_SDA_GPIO_PIN, GPIO_PIN_SET);
  HAL_Delay(I2C_BUS_CLEAR_DELAY_MS);

  return (HAL_GPIO_ReadPin(IMU_I2C_SCL_GPIO_PORT, IMU_I2C_SCL_GPIO_PIN) == GPIO_PIN_SET) &&
         (HAL_GPIO_ReadPin(IMU_I2C_SDA_GPIO_PORT, IMU_I2C_SDA_GPIO_PIN) == GPIO_PIN_SET);
}

/*
 * 运行期重新初始化 I2C1，但不调用 CubeMX 的 MX_I2C1_Init()。
 *
 * 原因：
 *   MX_I2C1_Init() 内部一旦 HAL_I2C_Init / Filter 配置失败，会直接 Error_Handler()，
 *   Error_Handler() 当前是关中断死循环。运行期恢复路径不能这样处理，否则一次 I2C BUSY
 *   就可能把整个头盔工程锁死。
 *
 * 这里复制 CubeMX 当前的 I2C1 参数，但把失败改成返回 false。
 */
static bool TryReinitI2c1Peripheral(void)
{
  if (app_i2c == NULL || app_i2c->Instance != I2C1)
  {
    return false;
  }

  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();

  app_i2c->Instance = I2C1;
  app_i2c->Init.Timing = 0x50916E9F;
  app_i2c->Init.OwnAddress1 = 0;
  app_i2c->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  app_i2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  app_i2c->Init.OwnAddress2 = 0;
  app_i2c->Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  app_i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  app_i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

  if (HAL_I2C_Init(app_i2c) != HAL_OK)
  {
    return false;
  }

  if (HAL_I2CEx_ConfigAnalogFilter(app_i2c, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    return false;
  }

  if (HAL_I2CEx_ConfigDigitalFilter(app_i2c, 0) != HAL_OK)
  {
    return false;
  }

  return true;
}

/*
 * 重新初始化 IMU。
 *
 * 参数 do_gyro_calibration 控制是否重新做 1 秒 gyro 零偏校准：
 *   true  : 上电初始化时使用，精度更好，但会有约 1 秒等待。
 *   false : 运行中 I2C 故障恢复时使用，恢复快，避免长时间阻塞主循环。
 */
static bool ReinitImu(bool do_gyro_calibration, uint8_t *who_am_i, float *gyro_y_bias)
{
  uint8_t local_who = 0U;
  float local_bias = 0.0f;
  bool ok;

  if (app_i2c == NULL)
  {
    return false;
  }

  ok = LSM6DSO_Init(app_i2c, &local_who);
  if (!ok)
  {
    if (who_am_i != NULL)
    {
      *who_am_i = local_who;
    }
    return false;
  }

  if (!LSM6DSO_ConfigFreeFall())
  {
    if (who_am_i != NULL)
    {
      *who_am_i = local_who;
    }
    return false;
  }

  ImuService_Reset();
  ResetYawTracker();

  if (do_gyro_calibration)
  {
    ok = ImuService_CalibrateGyroY(GYRO_BIAS_SAMPLE_COUNT,
                                   GYRO_BIAS_SAMPLE_DELAY_MS,
                                   &local_bias);
    if (!ok)
    {
      if (who_am_i != NULL)
      {
        *who_am_i = local_who;
      }
      if (gyro_y_bias != NULL)
      {
        *gyro_y_bias = local_bias;
      }
      return false;
    }
  }

  /*
   * 零偏校准结束后再启动FIFO。
   * 否则上电校准约1秒期间会积累大量静止样本，正式进入主循环后需要先清理旧数据。
   */
  if (!LSM6DSO_ConfigAccelFifo())
  {
    if (who_am_i != NULL)
    {
      *who_am_i = local_who;
    }
    return false;
  }

  if (who_am_i != NULL)
  {
    *who_am_i = local_who;
  }
  if (gyro_y_bias != NULL)
  {
    *gyro_y_bias = local_bias;
  }

  return true;
}

/*
 * 上电阶段 IMU 初始化前的 I2C 总线预清理。
 *
 * 为什么启动时也要做：
 *   运行期 RecoverImuAfterReadFail() 已经会在读失败后释放 I2C 总线。
 *   但如果上一次掉电/电源抖动让 LSM6DSO 停在异常 I2C 状态，MCU 重新启动时
 *   SDA/SCL 可能一开始就不是空闲高电平。此时直接读 WHO_AM_I，第一次访问就容易失败。
 *
 * 处理流程：
 *   1. 先 HAL_I2C_DeInit()，避免 I2C 外设继续占用 SCL/SDA；
 *   2. 把 SCL/SDA 临时改成 GPIO 开漏，手动打时钟并制造 STOP；
 *   3. 用 TryReinitI2c1Peripheral() 恢复 I2C1，但不调用 CubeMX 的 MX_I2C1_Init()。
 *
 * 返回 true：
 *   总线已释放且 I2C1 重新初始化成功，可以继续初始化 LSM6DSO。
 *
 * 返回 false：
 *   总线仍被外部硬件拉住，或者 I2C1 初始化失败。此时 HelmetApp_Init() 仍会继续尝试
 *   ReinitImu(true)，但失败后会进入 IMU 离线重试，不会卡住整机。
 */
static bool PrepareI2cBusBeforeImuInit(void)
{
  bool bus_released;

  if (app_i2c == NULL)
  {
    return false;
  }

  UartPrint("LSM6DSO startup I2C bus clear...\r\n");

  (void)HAL_I2C_DeInit(app_i2c);
  bus_released = ClearI2cBusByGpioClock();
  if (!bus_released)
  {
    UartPrint("LSM6DSO startup I2C bus stuck\r\n");
    return false;
  }

  if (!TryReinitI2c1Peripheral())
  {
    UartPrint("LSM6DSO startup I2C init failed\r\n");
    return false;
  }

  UartPrint("LSM6DSO startup I2C bus clear OK\r\n");
  return true;
}

/*
 * 清空一次跌倒候选的A/B/C证据，并回到空闲状态。
 *
 * 这个函数只重置跌倒业务状态，不清空FIFO本身。FIFO持续工作，后续新事件仍能被捕获。
 * 语音取消、IMU恢复、候选超时和上电初始化都统一调用它，避免漏清某个时间戳。
 */
static void ResetFallDetectionState(void)
{
  fall_state = FALL_IDLE;
  free_fall_detected = false;
  fall_soft_freefall_ms = 0U;
  fall_soft_freefall_latched = false;
  fall_a_seen = false;
  fall_b_seen = false;
  fall_a_time_ms = 0U;
  fall_b_time_ms = 0U;
  fall_ab_pair_time_ms = 0U;
  fall_impact_peak_g = 0.0f;
  fall_not_yh_start_ms = 0U;
  fall_yh_recover_start_ms = 0U;
}

/*
 * I2C/IMU 恢复流程。
 *
 * 连续读失败后执行：
 *   1. 停止继续相信当前 IMU 状态；
 *   2. 重新初始化 I2C1 外设；
 *   3. 重新写入 LSM6DSO 基础配置和 free-fall 配置；
 *   4. 清空姿态积分和状态机中容易被错误数据污染的部分。
 */
static void RecoverImuAfterReadFail(void)
{
  uint8_t who_am_i = 0U;
  bool bus_released;

  if (app_i2c == NULL)
  {
    imu_ready = false;
    imu_next_recover_ms = app_time_ms + IMU_RECOVER_RETRY_PERIOD_MS;
    return;
  }

  UartPrint("LSM6DSO recover I2C bus...\r\n");

  (void)HAL_I2C_DeInit(app_i2c);
  bus_released = ClearI2cBusByGpioClock();

  if (!bus_released)
  {
    imu_ready = false;
    imu_read_fail_count = 0U;
    imu_next_recover_ms = app_time_ms + IMU_RECOVER_RETRY_PERIOD_MS;
    UartPrint("LSM6DSO recover failed, I2C bus stuck\r\n");
    return;
  }

  if (!TryReinitI2c1Peripheral())
  {
    imu_ready = false;
    imu_read_fail_count = 0U;
    imu_next_recover_ms = app_time_ms + IMU_RECOVER_RETRY_PERIOD_MS;
    UartPrint("LSM6DSO recover failed, I2C init failed\r\n");
    return;
  }

  HAL_Delay(2U);

  imu_ready = ReinitImu(false, &who_am_i, NULL);
  imu_read_fail_count = 0U;
  imu_next_recover_ms = app_time_ms + IMU_RECOVER_RETRY_PERIOD_MS;
  ResetFallDetectionState();
  fall_fifo_last_samples = 0U;
  fall_fifo_last_unread = 0U;
  fall_fifo_last_peak_g = 0.0f;
  fall_fifo_overrun = false;
  fall_fifo_read_failures = 0U;
  sixd_orientation_changed = false;
  sixd_data_valid = false;
  sixd_normal_upright = true;
  if (imu_ready && LSM6DSO_Read6DSource(&sixd_source))
  {
    sixd_data_valid = true;
    sixd_normal_upright = sixd_source.y_high;
  }
  turn_state = TURN_NONE;
  manual_hazard_enabled = false;
  auto_hazard_muted = false;
  voice_turn_latch_state = TURN_NONE;
  left_turn_hold_until_ms = 0U;
  right_turn_hold_until_ms = 0U;
  turn_active_start_ms = 0U;
  turn_rebase_score = 0U;
  turn_acc_filter_ready = false;
  turn_acc_x_lpf_g = 0.0f;
  turn_acc_z_lpf_g = 0.0f;
  radar_session_active = false;
  radar_session_last_seen_ms = 0U;
  radar_voice_sent = false;
  radar_fast_voice_sent = false;
  ClearPostureState();

  if (imu_ready)
  {
    imu_next_recover_ms = 0U;
    UartPrintf("LSM6DSO recover OK, WHO_AM_I=0x%02X\r\n", who_am_i);
  }
  else
  {
    UartPrintf("LSM6DSO recover failed, WHO_AM_I=0x%02X\r\n", who_am_i);
  }
}

/*
 * 根据 yaw_rate_dps 更新水平扭头角。
 *
 * 这里采用的是梯形积分，不是简单的“角速度乘时间”。
 * 这样做的好处是稍微平滑一点，避免角速度瞬时噪声直接变成角度抖动。
 */
static void UpdateYawAngle(float yaw_rate_dps, uint32_t elapsed_ms)
{
  float dt_s = (float)elapsed_ms / 1000.0f;

  yaw_angle_deg += 0.5f * (last_yaw_rate_dps + yaw_rate_dps) * dt_s;
  yaw_angle_deg = ClampFloat(yaw_angle_deg, -YAW_ANGLE_LIMIT_DEG, YAW_ANGLE_LIMIT_DEG);
  last_yaw_rate_dps = yaw_rate_dps;

  if (fabsf(yaw_rate_dps) < YAW_STILL_RATE_DPS)
  {
    yaw_still_ms += elapsed_ms;
  }
  else
  {
    yaw_still_ms = 0U;
  }

  /*
   * 当已经回到正中附近且静止一段时间后，慢慢把 yaw_angle_deg 拉回 0。
   * 这个“缓慢归零”是为了抑制陀螺仪零偏积累。
   */
  if (fall_state == FALL_IDLE &&
      turn_state == TURN_NONE &&
      fabsf(yaw_angle_deg) < YAW_CENTER_OFF_DEG &&
      yaw_still_ms >= YAW_CENTER_ZERO_DELAY_MS)
  {
    yaw_angle_deg *= 0.70f;

    if (fabsf(yaw_angle_deg) < 0.5f)
    {
      yaw_angle_deg = 0.0f;
      last_yaw_rate_dps = 0.0f;
    }
  }
}

/*
 * 进入一次 IMU 自动转向灯动作。
 *
 * 参数：
 *   state  : TURN_LEFT 或 TURN_RIGHT。
 *   now_ms : 当前应用层时间。
 *
 * 设计目的：
 *   转向灯由“明显转头动作”触发。
 *   触发后只要头部仍保持转向姿态，灯就持续亮；只有回正或确认进入新直行方向才结束。
 */
static void StartAutoTurnSignal(TurnState state, uint32_t now_ms)
{
  turn_state = state;
  switch_blank_until_ms = 0U;
  turn_active_start_ms = now_ms;
  turn_rebase_score = 0U;

  if (state == TURN_LEFT)
  {
    left_turn_hold_until_ms = 0U;
    right_turn_hold_until_ms = 0U;
  }
  else if (state == TURN_RIGHT)
  {
    right_turn_hold_until_ms = 0U;
    left_turn_hold_until_ms = 0U;
  }
}

/*
 * 结束当前 IMU 自动转向动作，并把当前方向重新认定为正前方。
 *
 * 用途：
 *   转弯/掉头后继续直行，头盔不会回到旧 yaw=0°。
 *   此时通过 ResetYawTracker() 清掉旧积分，避免旧角度让转向灯一直保持。
 */
static void StopAutoTurnSignalAndRebase(uint32_t now_ms)
{
  turn_state = TURN_NONE;
  left_turn_hold_until_ms = 0U;
  right_turn_hold_until_ms = 0U;
  turn_active_start_ms = 0U;
  turn_rebase_score = 0U;
  ResetYawTracker();
  switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
}

/*
 * 语音关闭某一侧转向灯，并把当前头盔方向认定为新的正前方。
 *
 * 使用场景：
 *   你在路口或转弯后，头盔可能已经面向新的行驶方向。
 *   这时如果说“关闭左转”或“关闭右转”，用户意图通常不是“继续沿旧方向判断”，
 *   而是“当前方向就是新的正方向，先别再因为旧 yaw 积分继续亮灯”。
 *
 * 参数：
 *   state  : 要关闭的方向，只接受 TURN_LEFT 或 TURN_RIGHT。
 *   now_ms : 当前应用时间，用来设置一个很短的切换空窗，避免刚清零后马上抖动重触发。
 *
 * 处理内容：
 *   1. 清除对应方向的语音锁存灯；
 *   2. 如果 IMU 自动转向状态正好也是这个方向，则关闭自动转向状态；
 *   3. 清除对应方向的 2 秒保持尾灯；
 *   4. 重置 yaw 积分器，相当于把“当前朝向”作为新的 yaw=0；
 *   5. 清掉转弯/掉头重定向检测的历史分数和加速度滤波状态。
 *
 * 注意：
 *   如果当前正在亮相反方向的灯，本函数不会强行关闭相反方向。
 *   例如“关闭左转”只处理左转相关状态，不会误关右转。
 */
static void StopRequestedTurnByVoiceAndRebase(TurnState state, uint32_t now_ms)
{
  if (state != TURN_LEFT && state != TURN_RIGHT)
  {
    return;
  }

  if (voice_turn_latch_state == state)
  {
    voice_turn_latch_state = TURN_NONE;
  }

  if (turn_state == state)
  {
    turn_state = TURN_NONE;
    turn_active_start_ms = 0U;
  }

  if (state == TURN_LEFT)
  {
    left_turn_hold_until_ms = 0U;
  }
  else
  {
    right_turn_hold_until_ms = 0U;
  }

  turn_rebase_score = 0U;
  turn_acc_filter_ready = false;
  turn_acc_x_lpf_g = 0.0f;
  turn_acc_z_lpf_g = 0.0f;
  ResetYawTracker();
  switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
}

/*
 * 判断是否可以把当前方向认作“新的正前方”。
 *
 * 参数：
 *   pose       : 当前姿态数据，包含安装坐标下的加速度和 yaw_rate。
 *   elapsed_ms : 本次状态机步进时间。
 *
 * 判断原则：
 *   - 必须已经触发转向灯一段时间，避免刚扭头就重置；
 *   - yaw_rate 较小，说明头部水平转动基本停止；
 *   - 动态 X 不大，说明横向晃动/侧向运动没有明显主导；
 *   - 动态 Z 出现时给“直行证据”加分；
 *   - 动态 Z 暂时消失时只缓慢扣分，不会像旧逻辑一样立刻清零；
 *   - 明显继续转头或横向颠簸过大时快速扣分。
 *
 * 这样做的取舍：
 *   路口长时间扭头观察但没有明显前后运动加速度时，灯会继续亮；
 *   转弯/掉头后继续骑行产生前后加减速时，可以自动接受新方向。
 */
static bool UpdateTurnRebaseDetector(const ImuPose *pose, uint32_t elapsed_ms)
{
  float dynamic_x_g;
  float dynamic_z_g;
  bool base_allowed;
  bool yaw_quiet;
  bool lateral_ok;
  bool forward_seen;
  uint32_t delta_score;

  if (pose == NULL || turn_state == TURN_NONE)
  {
    turn_rebase_score = 0U;
    return false;
  }

  if (!turn_acc_filter_ready)
  {
    turn_acc_x_lpf_g = pose->acc_mounted_g.x;
    turn_acc_z_lpf_g = pose->acc_mounted_g.z;
    turn_acc_filter_ready = true;
  }

  turn_acc_x_lpf_g = (1.0f - TURN_REBASE_ACC_LPF_ALPHA) * turn_acc_x_lpf_g +
                     TURN_REBASE_ACC_LPF_ALPHA * pose->acc_mounted_g.x;
  turn_acc_z_lpf_g = (1.0f - TURN_REBASE_ACC_LPF_ALPHA) * turn_acc_z_lpf_g +
                     TURN_REBASE_ACC_LPF_ALPHA * pose->acc_mounted_g.z;

  dynamic_x_g = pose->acc_mounted_g.x - turn_acc_x_lpf_g;
  dynamic_z_g = pose->acc_mounted_g.z - turn_acc_z_lpf_g;

  base_allowed =
      (fall_state == FALL_IDLE) &&
      (turn_active_start_ms != 0U) &&
      ((app_time_ms - turn_active_start_ms) >= TURN_REBASE_MIN_ACTIVE_MS);

  yaw_quiet = fabsf(pose->yaw_rate_dps) <= TURN_REBASE_YAW_RATE_MAX_DPS;
  lateral_ok = fabsf(dynamic_x_g) <= TURN_REBASE_LATERAL_MAX_G;
  forward_seen = fabsf(dynamic_z_g) >= TURN_REBASE_FORWARD_MIN_G;

  if (base_allowed && yaw_quiet && lateral_ok && forward_seen)
  {
    delta_score = elapsed_ms * TURN_REBASE_SCORE_GAIN;
    if ((TURN_REBASE_SCORE_TRIGGER - turn_rebase_score) > delta_score)
    {
      turn_rebase_score += delta_score;
    }
    else
    {
      turn_rebase_score = TURN_REBASE_SCORE_TRIGGER;
    }
  }
  else if (base_allowed && yaw_quiet && lateral_ok)
  {
    delta_score = elapsed_ms * TURN_REBASE_SCORE_SOFT_DECAY;
    turn_rebase_score = (turn_rebase_score > delta_score) ? (turn_rebase_score - delta_score) : 0U;
  }
  else
  {
    delta_score = elapsed_ms * TURN_REBASE_SCORE_BAD_DECAY;
    turn_rebase_score = (turn_rebase_score > delta_score) ? (turn_rebase_score - delta_score) : 0U;
  }

  return turn_rebase_score >= TURN_REBASE_SCORE_TRIGGER;
}

/*
 * 根据 yaw_angle_deg 更新左右转向灯状态机。
 *
 * 当前策略：
 *   1. yaw_angle_deg >= +50° 触发左灯；
 *   2. yaw_angle_deg <= -50° 触发右灯；
 *   3. 头部持续保持转向姿态时，灯持续亮；
 *   4. 回正后再保持 TURN_LIGHT_HOLD_MS；
 *   5. 如果从左直接转向右，先关左灯并进入短暂空窗，再允许右灯触发。
 *
 * 转弯/掉头后的新方向重置由 UpdateTurnRebaseDetector() 完成。
 */
static void UpdateTurnSignal(uint32_t now_ms)
{
  if (turn_state == TURN_LEFT)
  {
    if (yaw_angle_deg <= YAW_RIGHT_ON_DEG)
    {
      turn_state = TURN_NONE;
      left_turn_hold_until_ms = 0U;
      turn_active_start_ms = 0U;
      turn_rebase_score = 0U;
      switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
      return;
    }

    if (yaw_angle_deg <= YAW_CENTER_OFF_DEG)
    {
      turn_state = TURN_NONE;
      left_turn_hold_until_ms = now_ms + TURN_LIGHT_HOLD_MS;
      turn_active_start_ms = 0U;
      turn_rebase_score = 0U;
      ResetYawTracker();
      switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
    }
    return;
  }

  if (turn_state == TURN_RIGHT)
  {
    if (yaw_angle_deg >= YAW_LEFT_ON_DEG)
    {
      turn_state = TURN_NONE;
      right_turn_hold_until_ms = 0U;
      turn_active_start_ms = 0U;
      turn_rebase_score = 0U;
      switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
      return;
    }

    if (yaw_angle_deg >= -YAW_CENTER_OFF_DEG)
    {
      turn_state = TURN_NONE;
      right_turn_hold_until_ms = now_ms + TURN_LIGHT_HOLD_MS;
      turn_active_start_ms = 0U;
      turn_rebase_score = 0U;
      ResetYawTracker();
      switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
    }
    return;
  }

  if (now_ms < switch_blank_until_ms)
  {
    return;
  }

  if (yaw_angle_deg >= YAW_LEFT_ON_DEG)
  {
    StartAutoTurnSignal(TURN_LEFT, now_ms);
  }
  else if (yaw_angle_deg <= YAW_RIGHT_ON_DEG)
  {
    StartAutoTurnSignal(TURN_RIGHT, now_ms);
  }
}

/* 清空姿势不正提醒状态。用于长时间无效样本或 IMU 恢复时做完整复位。 */
static void ClearPostureState(void)
{
  posture_bad = false;
  posture_voice_sent = false;
  posture_bad_start_ms = 0U;
  posture_bad_candidate_start_ms = 0U;
  posture_good_candidate_start_ms = 0U;
  posture_invalid_start_ms = 0U;
  posture_pitch_filtered_deg = 0.0f;
  posture_filter_ready = false;
}

/*
 * 根据前后俯仰角更新姿势不正状态。
 *
 * 参数 posture_sample_valid 表示当前是否允许姿势判断：
 *   true  : 跌倒状态机空闲，可以更新姿势状态机。
 *   false : 正在失重/撞击/跌倒等待/跌倒确认，本帧只暂停姿势判断。
 *
 * 设计重点：
 *   - 真实低头/仰头通常会持续较久，所以用连续时间确认。
 *   - 跌倒流程中不播姿势语音，防止和跌倒提醒串扰。
 *   - 跌倒流程持续超过 POSTURE_INVALID_CLEAR_MS，才认为姿势链路应复位。
 */
static void UpdatePosture(float pitch_fwd_deg, bool posture_sample_valid)
{
  float abs_pitch_deg;

  if (!posture_sample_valid)
  {
    posture_bad_candidate_start_ms = 0U;
    posture_good_candidate_start_ms = 0U;

    if (posture_invalid_start_ms == 0U)
    {
      posture_invalid_start_ms = app_time_ms;
    }

    if ((app_time_ms - posture_invalid_start_ms) >= POSTURE_INVALID_CLEAR_MS)
    {
      ClearPostureState();
    }

    return;
  }

  posture_invalid_start_ms = 0U;

  if (!posture_filter_ready)
  {
    posture_pitch_filtered_deg = pitch_fwd_deg;
    posture_filter_ready = true;
  }
  else
  {
    posture_pitch_filtered_deg =
        (1.0f - POSTURE_FILTER_ALPHA) * posture_pitch_filtered_deg +
        POSTURE_FILTER_ALPHA * pitch_fwd_deg;
  }

  abs_pitch_deg = fabsf(posture_pitch_filtered_deg);

  if (!posture_bad)
  {
    if (abs_pitch_deg > POSTURE_PITCH_ON_DEG)
    {
      if (posture_bad_candidate_start_ms == 0U)
      {
        posture_bad_candidate_start_ms = app_time_ms;
      }

      if ((app_time_ms - posture_bad_candidate_start_ms) >= POSTURE_BAD_CONFIRM_MS)
      {
        posture_bad = true;
        posture_voice_sent = false;
        posture_bad_start_ms = app_time_ms;
        posture_good_candidate_start_ms = 0U;
      }
    }
    else
    {
      posture_bad_candidate_start_ms = 0U;
    }
  }
  else
  {
    if (abs_pitch_deg < POSTURE_PITCH_OFF_DEG)
    {
      if (posture_good_candidate_start_ms == 0U)
      {
        posture_good_candidate_start_ms = app_time_ms;
      }

      if ((app_time_ms - posture_good_candidate_start_ms) >= POSTURE_GOOD_CONFIRM_MS)
      {
        posture_bad = false;
        posture_voice_sent = false;
        posture_bad_start_ms = 0U;
        posture_bad_candidate_start_ms = 0U;
        posture_good_candidate_start_ms = 0U;
      }
    }
    else
    {
      posture_good_candidate_start_ms = 0U;
    }

    if (posture_bad &&
        !posture_voice_sent &&
        ((app_time_ms - posture_bad_start_ms) >= POSTURE_VOICE_DELAY_MS))
    {
      if (VoiceSendCommandDma(VOICE_TO_ASR_POSTURE_BAD))
      {
        posture_voice_sent = true;
      }
    }
  }
}

static void HandleBleCommands(void)
{
  uint8_t cmd;

  while (BleService_ReadCommand(&cmd))
  {
    switch (cmd)
    {
      case BLE_FROM_PHONE_SEPARATION_FAR:
        /*
         * 手机端已经完成“人机分离距离过远”的判断。
         * 主控这里只做可靠转发：收到蓝牙 0x1D 后，尽快通过 UART4 DMA 发 0x1D 给 ASRPRO。
         */
        separation_far_voice_pending = true;
        UartPrint("[BLE] separation far 0x1D received\r\n");
        break;

      default:
        break;
    }
  }
}

static void HandleVoiceCommands(void)
{
  uint8_t cmd;

  while (VoiceService_ReadCommand(&cmd))
  {
    switch (cmd)
    {
      case VOICE_FROM_ASR_BATTERY_QUERY:
      {
        BatteryStatus battery;
        uint8_t battery_tx[2] = {VOICE_TO_ASR_BATTERY_PREFIX, 0U};

        /*
         * 语音查询电量时，先主动采样一次，再读取最近结果。
         *
         * ASRPRO 电量协议：
         *   第 1 字节：0x1A，表示“播报电量”；
         *   第 2 字节：0xXX，百分制电量，范围 0x00~0x63，也就是 0~99。
         *
         * 注意：
         *   即使 ADC 当前无效，也发送 0x1A + 0x00，让语音侧收到完整两字节帧。
         */
        (void)BatteryService_UpdateNow();
        if (BatteryService_GetStatus(&battery))
        {
          battery_tx[1] = (battery.percent > 99U) ? 99U : battery.percent;

          UartPrintf("[BAT] raw=%u sense=%.3fV pack=%.2fV cell=%.2fV percent=%u%%\r\n",
                     battery.raw_adc,
                     battery.sense_voltage_v,
                     battery.pack_voltage_v,
                     battery.cell_voltage_v,
                     battery.percent);
        }
        else
        {
          UartPrint("[BAT] ADC sample invalid\r\n");
        }

        (void)VoiceService_SendBytesDma(battery_tx, sizeof(battery_tx));
        break;
      }

      case VOICE_FROM_ASR_LEFT_TURN:
        manual_hazard_enabled = false;
        voice_turn_latch_state = TURN_LEFT;
        turn_state = TURN_NONE;
        left_turn_hold_until_ms = 0U;
        right_turn_hold_until_ms = 0U;
        turn_active_start_ms = 0U;
        turn_rebase_score = 0U;
        UartPrint("[VOICE] left turn\r\n");
        break;

      case VOICE_FROM_ASR_RIGHT_TURN:
        manual_hazard_enabled = false;
        voice_turn_latch_state = TURN_RIGHT;
        turn_state = TURN_NONE;
        right_turn_hold_until_ms = 0U;
        left_turn_hold_until_ms = 0U;
        turn_active_start_ms = 0U;
        turn_rebase_score = 0U;
        UartPrint("[VOICE] right turn\r\n");
        break;

      case VOICE_FROM_ASR_HAZARD_ON:
        manual_hazard_enabled = true;
        auto_hazard_muted = false;
        voice_turn_latch_state = TURN_NONE;
        turn_state = TURN_NONE;
        left_turn_hold_until_ms = 0U;
        right_turn_hold_until_ms = 0U;
        turn_active_start_ms = 0U;
        turn_rebase_score = 0U;
        UartPrint("[VOICE] hazard on\r\n");
        break;

      case VOICE_FROM_ASR_LEFT_TURN_OFF:
        StopRequestedTurnByVoiceAndRebase(TURN_LEFT, app_time_ms);
        UartPrint("[VOICE] left turn off, rebase yaw\r\n");
        break;

      case VOICE_FROM_ASR_RIGHT_TURN_OFF:
        StopRequestedTurnByVoiceAndRebase(TURN_RIGHT, app_time_ms);
        UartPrint("[VOICE] right turn off, rebase yaw\r\n");
        break;

      case VOICE_FROM_ASR_HAZARD_OFF:
        manual_hazard_enabled = false;
        if (fall_state == FALL_CONFIRMED)
        {
          ResetFallDetectionState();
          fall_sos_prompt_pending = false;
          fall_voice_ask_sent = false;
        }
        auto_hazard_muted = RadarService_IsApproachActive();
        UartPrint("[VOICE] hazard off\r\n");
        break;

      case VOICE_FROM_ASR_SOS_NEED_HELP:
        auto_hazard_muted = false;
        ResetFallDetectionState();
        fall_state = FALL_CONFIRMED;
        fall_sos_prompt_pending = false;
        fall_voice_ask_sent = true;
        sos_need_help_ble_pending = true;
        UartPrint("[VOICE] SOS need help\r\n");
        break;

      case VOICE_FROM_ASR_SOS_CANCEL:
        ResetFallDetectionState();
        auto_hazard_muted = RadarService_IsApproachActive();
        fall_sos_prompt_pending = false;
        fall_voice_ask_sent = false;
        UartPrint("[VOICE] SOS cancel\r\n");
        break;

      default:
        break;
    }
  }
}

static void UpdateVoiceReports(void)
{
  bool radar_active = RadarService_IsApproachActive();
  bool radar_fast_active = RadarService_IsFastApproachActive();
  bool radar_seen = radar_active || radar_fast_active;

  /*
   * 雷达目标会话维护。
   *
   * 旧逻辑的问题：
   *   radar_active / radar_fast_active 短暂掉到 false 时，会立刻清除已播报标志；
   *   下一帧再次 active=true，就会重复播报。
   *
   * 现在改为：
   *   - 看到任一雷达风险状态就进入/刷新会话；
   *   - 两类状态都消失并持续一段时间后，才真正结束会话；
   *   - 会话结束时才清除本会话播报标志。
   */
  if (radar_seen)
  {
    if (!radar_session_active)
    {
      radar_session_active = true;
      radar_voice_sent = false;
      radar_fast_voice_sent = false;
      UartPrint("[RADAR] session start\r\n");
    }

    radar_session_last_seen_ms = app_time_ms;
  }
  else if (radar_session_active &&
           (app_time_ms - radar_session_last_seen_ms) >= RADAR_SESSION_END_MS)
  {
    radar_session_active = false;
    radar_voice_sent = false;
    radar_fast_voice_sent = false;
    UartPrint("[RADAR] session end\r\n");
  }

  if (fall_sos_prompt_pending && !fall_voice_ask_sent)
  {
    if (VoiceSendCommandDma(VOICE_TO_ASR_FALL_ASK))
    {
      fall_voice_ask_sent = true;
      fall_sos_prompt_pending = false;
    }
    return;
  }

  /*
   * 雷达分级语音播报。
   *
   * 优先级：
   *   1. 10m 内普通靠近：发送 0x4A，“后方来车靠近请注意”。
   *   2. 10m~50m 快速靠近：发送 0x6A，“后方车速快请注意”。
   *
   * 这样车辆从远处高速接近时，会先播 0x6A；
   * 如果它继续进入 10m 内，再播原有 0x4A。
   */
  if (radar_active)
  {
    if (!radar_voice_sent)
    {
      if (VoiceSendCommandDma(VOICE_TO_ASR_REAR_APPROACH))
      {
        radar_voice_sent = true;
      }
    }
  }

  /*
   * 远距离快速靠近播报只在“尚未进入近距离提醒”时触发。
   *
   * 如果同一会话内已经播过 0x4A，说明目标已经进入近距离风险，
   * 后续距离又抖回 10m 外时不再补播 0x6A，避免语音顺序倒挂。
   */
  if (!radar_active && radar_fast_active && !radar_voice_sent)
  {
    if (!radar_fast_voice_sent)
    {
      if (VoiceSendCommandDma(VOICE_TO_ASR_REAR_FAST_APPROACH))
      {
        radar_fast_voice_sent = true;
      }
    }
  }
}

/*
 * 计算三轴加速度模长。
 *
 * acc_norm = sqrt(ax^2 + ay^2 + az^2)
 *
 * 正常静止时，这个值大约接近 1g。
 * 自由落体时，这个值会明显下降接近 0g。
 * 碰撞时，这个值会突然升高到大于 FALL_IMPACT_THRESHOLD_G。
 */
static float CalcAccNorm(const AxisFloat *acc_g)
{
  return sqrtf(acc_g->x * acc_g->x +
               acc_g->y * acc_g->y +
               acc_g->z * acc_g->z);
}

/*
 * 用一个加速度模长样本更新软件低g证据A。
 *
 * FIFO每条加速度样本约间隔5ms，因此这里按 sample_period_ms 累计真实样本时间，
 * 不再用10ms主循环周期粗略代替传感器采样时间。
 */
static void UpdateLowGEvidence(float norm_g,
                               uint32_t sample_period_ms,
                               bool *low_g_event)
{
  if (norm_g <= FALL_SOFT_FREEFALL_ON_G)
  {
    if (!fall_soft_freefall_latched &&
        fall_soft_freefall_ms < FALL_SOFT_FREEFALL_CONFIRM_MS)
    {
      fall_soft_freefall_ms += sample_period_ms;
    }

    if (!fall_soft_freefall_latched &&
        fall_soft_freefall_ms >= FALL_SOFT_FREEFALL_CONFIRM_MS)
    {
      fall_soft_freefall_latched = true;
      *low_g_event = true;
    }
  }
  else if (norm_g >= FALL_SOFT_FREEFALL_OFF_G)
  {
    fall_soft_freefall_ms = 0U;
    fall_soft_freefall_latched = false;
  }
}

/*
 * 清空并分析当前FIFO中的加速度样本。
 *
 * 这个函数解决旧实现的核心缺陷：旧代码每10ms只读取一次最新输出寄存器，
 * 208Hz传感器在两个读取时刻之间产生的短碰撞峰值可能被后续样本覆盖。
 * FIFO会保留这些中间样本，本函数逐条检查，因此任何一条超过阈值都会锁存B事件。
 */
static void ReadFallEvidenceFromFifo(float fallback_acc_norm_g,
                                     uint32_t elapsed_ms,
                                     FallFifoEvidence *evidence)
{
  AxisFloat fifo_samples[FALL_FIFO_MAX_SAMPLES_PER_TASK];
  Lsm6dsoFifoReadInfo fifo_info = {0};
  uint16_t sample_count = 0U;
  uint16_t i;

  evidence->low_g_event = false;
  evidence->impact_event = false;
  evidence->peak_g = 0.0f;

  if (!LSM6DSO_ReadAccelFifo(fifo_samples,
                             FALL_FIFO_MAX_SAMPLES_PER_TASK,
                             &sample_count,
                             &fifo_info))
  {
    /*
     * FIFO读取失败时保留旧的直接寄存器判断作为降级路径。
     * 这样一次FIFO I2C异常不会让跌倒检测完全失效。
     */
    if (fall_fifo_read_failures < 255U)
    {
      fall_fifo_read_failures++;
    }

    fall_fifo_last_samples = 0U;
    fall_fifo_last_unread = 0U;
    fall_fifo_last_peak_g = fallback_acc_norm_g;
    evidence->peak_g = fallback_acc_norm_g;
    evidence->impact_event =
        (fallback_acc_norm_g >= FALL_IMPACT_THRESHOLD_G);
    UpdateLowGEvidence(fallback_acc_norm_g, elapsed_ms, &evidence->low_g_event);
    return;
  }

  fall_fifo_read_failures = 0U;
  fall_fifo_last_samples = sample_count;
  fall_fifo_last_unread = fifo_info.unread_records;
  fall_fifo_overrun = fall_fifo_overrun || fifo_info.overrun;

  for (i = 0U; i < sample_count; i++)
  {
    float norm_g = CalcAccNorm(&fifo_samples[i]);

    if (norm_g > evidence->peak_g)
    {
      evidence->peak_g = norm_g;
    }

    if (norm_g >= FALL_IMPACT_THRESHOLD_G)
    {
      evidence->impact_event = true;
    }

    UpdateLowGEvidence(norm_g,
                       FALL_FIFO_SAMPLE_PERIOD_MS,
                       &evidence->low_g_event);
  }

  fall_fifo_last_peak_g = evidence->peak_g;
}

/*
 * 更新硬件 6D 姿态状态。
 *
 * 为什么即使没有 INT1 中断也周期性读取？
 *   1. INT1 是硬件事件输出，能证明芯片确实产生过 6D 姿态变化；
 *   2. 但跌倒判断需要的是“当前是不是正常姿态”，所以主循环直接读 D6D_SRC 更稳；
 *   3. 如果中断线焊接或 EXTI 配置有问题，周期性读取还能在调试阶段兜底。
 *
 * 当前正常姿态定义：
 *   X 轴向右，Y 轴向上，Z 轴向后，所以正常直立应为 YH。
 */
static void UpdateSixDPosture(void)
{
  Lsm6dso6dSource source;

  if (!LSM6DSO_Read6DSource(&source))
  {
    sixd_data_valid = false;
    sixd_normal_upright = true;
    return;
  }

  sixd_source = source;
  sixd_data_valid = true;
  sixd_normal_upright = source.y_high;
  sixd_orientation_changed = false;
}

/* 计算两个应用时间戳的绝对差；A、B配对窗口远小于uint32回绕周期。 */
static uint32_t AbsTimeDiffMs(uint32_t a_ms, uint32_t b_ms)
{
  return (a_ms >= b_ms) ? (a_ms - b_ms) : (b_ms - a_ms);
}

/*
 * 跌倒状态机：A/B无序配对，配对成功后再判断C。
 *
 * A：硬件free-fall或FIFO连续低g；
 * B：FIFO捕获到超过阈值的碰撞峰值；
 * C：A、B配对后，硬件6D连续非YH达到规定时间。
 *
 * A和B都使用“事件锁存 + 时间戳”，因此B先发生、A后发生同样有效。
 */
static void UpdateFallState(uint32_t now_ms,
                            bool event_a,
                            bool event_b,
                            float impact_peak_g,
                            bool sixd_valid,
                            bool sixd_posture_not_upright)
{
  bool new_evidence;
  bool starts_new_b_evidence;

  if (fall_state == FALL_CONFIRMED)
  {
    return;
  }

  /*
   * 除确认锁存态外，任何状态都持续接收新的A/B事件。
   *
   * 旧实现只在IDLE/WAIT_AB记录事件。如果一次颠簸先让状态机进入WAIT_C，
   * 随后又发生真实跌倒，真实跌倒产生的新A/B会被忽略，旧候选超时后就可能漏判。
   */
  new_evidence = event_a || event_b;
  starts_new_b_evidence = event_b &&
                          fall_state == FALL_WAIT_C &&
                          fall_b_time_ms <= fall_ab_pair_time_ms;

  if (event_a)
  {
    fall_a_seen = true;
    fall_a_time_ms = now_ms;
  }

  if (event_b)
  {
    fall_b_seen = true;
    fall_b_time_ms = now_ms;

    if (starts_new_b_evidence)
    {
      /* 新B属于旧配对之后的新候选，峰值从本次事件重新开始统计。 */
      fall_impact_peak_g = impact_peak_g;
    }
    else if (impact_peak_g > fall_impact_peak_g)
    {
      fall_impact_peak_g = impact_peak_g;
    }
  }

  if (fall_state == FALL_IDLE && (fall_a_seen || fall_b_seen))
  {
    fall_state = FALL_WAIT_AB;
  }

  if (fall_state == FALL_IDLE || fall_state == FALL_WAIT_AB)
  {
    /*
     * 每个未配对证据只保留一个配对窗口。过期证据单独清除，另一个较新的证据
     * 仍可继续等待，避免一次旧颠簸与很久之后的低g被错误拼接。
     */
    if (fall_a_seen && (now_ms - fall_a_time_ms) > FALL_AB_PAIR_WINDOW_MS)
    {
      fall_a_seen = false;
      fall_a_time_ms = 0U;
    }

    if (fall_b_seen && (now_ms - fall_b_time_ms) > FALL_AB_PAIR_WINDOW_MS)
    {
      fall_b_seen = false;
      fall_b_time_ms = 0U;
      fall_impact_peak_g = 0.0f;
    }

    if (fall_a_seen && fall_b_seen &&
        AbsTimeDiffMs(fall_a_time_ms, fall_b_time_ms) <= FALL_AB_PAIR_WINDOW_MS)
    {
      fall_state = FALL_WAIT_C;
      fall_ab_pair_time_ms = now_ms;
      fall_not_yh_start_ms = 0U;
      fall_yh_recover_start_ms = 0U;
    }
    else if (!fall_a_seen && !fall_b_seen)
    {
      ResetFallDetectionState();
    }
  }

  if (fall_state == FALL_WAIT_C)
  {
    if (fall_a_seen && fall_b_seen &&
        new_evidence &&
        fall_a_time_ms > fall_ab_pair_time_ms &&
        fall_b_time_ms > fall_ab_pair_time_ms &&
        AbsTimeDiffMs(fall_a_time_ms, fall_b_time_ms) <= FALL_AB_PAIR_WINDOW_MS)
    {
      /*
       * WAIT_C期间又完整出现一组新的A+B，认为发生了更新的跌倒候选。
       * 重新开始C计时，防止旧颠簸候选占住状态机而吞掉后续真实跌倒。
       */
      fall_ab_pair_time_ms = now_ms;
      fall_not_yh_start_ms = 0U;
      fall_yh_recover_start_ms = 0U;
    }

    if (sixd_valid && sixd_posture_not_upright)
    {
      if (fall_not_yh_start_ms == 0U)
      {
        fall_not_yh_start_ms = now_ms;
      }
      fall_yh_recover_start_ms = 0U;
    }
    else
    {
      fall_not_yh_start_ms = 0U;

      if (sixd_valid && fall_yh_recover_start_ms == 0U)
      {
        fall_yh_recover_start_ms = now_ms;
      }
    }

    if (fall_not_yh_start_ms != 0U &&
        (now_ms - fall_not_yh_start_ms) >= FALL_NOT_YH_CONFIRM_MS)
    {
      fall_state = FALL_CONFIRMED;
      fall_not_yh_start_ms = 0U;
      fall_yh_recover_start_ms = 0U;
      fall_sos_prompt_pending = true;
      fall_voice_ask_sent = false;
    }
    else if ((fall_yh_recover_start_ms != 0U &&
              (now_ms - fall_yh_recover_start_ms) >= FALL_NOT_YH_CONFIRM_MS) ||
             (now_ms - fall_ab_pair_time_ms) >= FALL_C_TOTAL_WINDOW_MS)
    {
      bool pending_a = fall_a_seen &&
                       fall_a_time_ms > fall_ab_pair_time_ms &&
                       (now_ms - fall_a_time_ms) <= FALL_AB_PAIR_WINDOW_MS;
      bool pending_b = fall_b_seen &&
                       fall_b_time_ms > fall_ab_pair_time_ms &&
                       (now_ms - fall_b_time_ms) <= FALL_AB_PAIR_WINDOW_MS;
      uint32_t pending_a_time_ms = fall_a_time_ms;
      uint32_t pending_b_time_ms = fall_b_time_ms;
      float pending_peak_g = fall_impact_peak_g;

      /*
       * 旧C候选取消时，不丢弃它之后产生、但尚未配对的新证据。
       * 有新证据则退回WAIT_AB继续等待；没有新证据才完整回到IDLE。
       */
      ResetFallDetectionState();

      if (pending_a || pending_b)
      {
        fall_a_seen = pending_a;
        fall_b_seen = pending_b;
        fall_a_time_ms = pending_a ? pending_a_time_ms : 0U;
        fall_b_time_ms = pending_b ? pending_b_time_ms : 0U;
        fall_impact_peak_g = pending_b ? pending_peak_g : 0.0f;
        fall_state = FALL_WAIT_AB;
      }
    }
  }
}

/* 把当前状态映射到输出。 */
static void UpdateLeds(void)
{
  TurnLightMode turn_light_mode = TURN_LIGHT_OFF;
  bool auto_hazard_requested;
  bool radar_active = RadarService_IsApproachActive();

  /*
   * 转向灯保持逻辑：
   *   1. turn_state 仍为 LEFT/RIGHT 时，说明头部还保持转向姿态，持续刷新 2 秒保持时间；
   *   2. 头部回正后，UpdateTurnSignal() 会把 turn_state 置为 NONE，此后不再刷新；
   *   3. 因此灯会在回正后继续亮 TURN_LIGHT_HOLD_MS，然后自动熄灭；
   *   4. 如果转弯/掉头后没有回旧方向，则由 UpdateTurnRebaseDetector() 判断是否接受新方向。
   *
   * 以后做双闪时，应先判断双闪请求，直接得到 TURN_LIGHT_HAZARD，优先级最高。
   */
  if (turn_state == TURN_LEFT)
  {
    left_turn_hold_until_ms = app_time_ms + TURN_LIGHT_HOLD_MS;
    right_turn_hold_until_ms = 0U;
  }
  else if (turn_state == TURN_RIGHT)
  {
    right_turn_hold_until_ms = app_time_ms + TURN_LIGHT_HOLD_MS;
    left_turn_hold_until_ms = 0U;
  }

  if (app_time_ms < left_turn_hold_until_ms)
  {
    turn_light_mode = TURN_LIGHT_LEFT;
  }
  else if (app_time_ms < right_turn_hold_until_ms)
  {
    turn_light_mode = TURN_LIGHT_RIGHT;
  }

  /*
   * 自动双闪来源。
   *
   * 触发来源有两个：
   *   1. fall_state==FALL_CONFIRMED，摔倒确认后双闪锁存。
   *   2. 雷达检测到后方目标正在靠近，即 RadarService_IsApproachActive() 为 true。
   *
   * auto_hazard_muted 只压住当前这一轮自动双闪。
   * 如果雷达目标已经离开，就释放静音，让下一次雷达靠近能重新触发双闪。
   */
  if (!radar_active && fall_state != FALL_CONFIRMED)
  {
    auto_hazard_muted = false;
  }

  auto_hazard_requested =
      ((fall_state == FALL_CONFIRMED) || radar_active) &&
      !auto_hazard_muted;

  if (auto_hazard_requested)
  {
    turn_light_mode = TURN_LIGHT_HAZARD;
  }

  /*
   * 语音灯光覆盖层，优先级最高。
   *
   * 放在最后统一覆盖，是为了保证：
   *   - 语音打开双闪能压过姿态/转向/雷达/跌倒；
   *   - 语音左转/右转能压过跌倒或雷达双闪；
   *   - 语音关闭双闪后，只关闭当前这一轮自动双闪；
   *     下一次跌倒或下一次雷达靠近仍能重新触发。
   */
  if (manual_hazard_enabled)
  {
    turn_light_mode = TURN_LIGHT_HAZARD;
  }
  else if (voice_turn_latch_state == TURN_LEFT)
  {
    turn_light_mode = TURN_LIGHT_LEFT;
  }
  else if (voice_turn_latch_state == TURN_RIGHT)
  {
    turn_light_mode = TURN_LIGHT_RIGHT;
  }

  Ws2812Service_SetHazard(turn_light_mode == TURN_LIGHT_HAZARD);
  Ws2812Service_SetLeftTurn(turn_light_mode == TURN_LIGHT_LEFT);
  Ws2812Service_SetRightTurn(turn_light_mode == TURN_LIGHT_RIGHT);
}

/*
 * 串口打印当前整机调试快照。
 *
 * 设计原则：
 *   1. 固定 PRINT_PERIOD_MS 周期打印；
 *   2. 每个周期只启动一次 USART2 DMA 发送；
 *   3. 一帧里按模块换行，避免 IMU、雷达、电池、语音状态分散输出；
 *   4. 只读取各服务层已经维护好的状态，不在打印函数里触发新的硬件动作。
 *
 * 这样串口助手里看到的是“同一时刻”的完整状态，适合对照功能展示文档：
 *   - IMU/POSE：姿态感知与扭头转向；
 *   - POSTURE：姿势不正语音提醒；
 *   - FALL/6D：摔倒检测状态机；
 *   - RADAR：后方来车分级预警；
 *   - VOICE：语音控制联动状态；
 *   - BAT：电池电量检测。
 */
static void PrintPose(const Lsm6dsoSample *sample, const ImuPose *pose)
{
  uint32_t not_yh_ms = 0U;
  uint32_t yh_recover_ms = 0U;
  uint32_t ab_delta_ms = 0U;
  BatteryStatus battery = {0};
  RadarDebugStatus radar = {0};
  bool battery_valid;
  bool radar_valid;

  if (fall_not_yh_start_ms != 0U)
  {
    not_yh_ms = app_time_ms - fall_not_yh_start_ms;
  }

  if (fall_yh_recover_start_ms != 0U)
  {
    yh_recover_ms = app_time_ms - fall_yh_recover_start_ms;
  }

  if (fall_a_seen && fall_b_seen)
  {
    ab_delta_ms = AbsTimeDiffMs(fall_a_time_ms, fall_b_time_ms);
  }

  if (fall_state == FALL_CONFIRMED)
  {
    not_yh_ms = FALL_NOT_YH_CONFIRM_MS;
  }

  battery_valid = BatteryService_GetStatus(&battery);
  radar_valid = RadarService_GetDebugStatus(&radar);

  UartPrintf("\r\n[DBG] t=%lums period=%lums\r\n"
             "[IMU] ready=%d fail=%u acc_g X=%.3f Y=%.3f Z=%.3f norm=%.3f gyro_dps X=%.1f Y=%.1f Z=%.1f\r\n"
             "[POSE] pitch=%.1f pitch_f=%.1f roll=%.1f yaw_rate=%.1f yaw_angle=%.1f turn=%d voice_turn=%d rebase_score=%lu\r\n"
             "[POSTURE] bad=%d voice_sent=%d bad_cand=%d good_cand=%d paused=%d\r\n"
             "[FALL] state=%d A=%d B=%d dt_ab=%lums C_ms=%lu peak=%.2fg soft_ff_ms=%lu ff_pending=%d yh_recover_ms=%lu ask_pending=%d ask_sent=%d\r\n"
             "[FIFO] samples=%u unread=%u batch_peak=%.2fg overrun=%d read_fail=%u\r\n"
             "[6D] valid=%d raw=0x%02X XL=%d XH=%d YL=%d YH=%d ZL=%d ZH=%d normal_YH=%d int1=%d\r\n"
             "[RADAR] valid=%d frames=%lu rx_len=%u targets=%u alarm=%d target=%d dist=%um dir=0x%02X speed=%ukm/h snr=%u near=%d fast=%d active=%d fast_active=%d session=%d voice_near=%d voice_fast=%d conf=%u/%u\r\n"
             "[VOICE] manual_hazard=%d auto_hazard_muted=%d sep_voice_pending=%d sos_ble_pending=%d\r\n"
             "[BAT] valid=%d raw=%u sense=%.3fV pack=%.2fV cell=%.2fV percent=%u%%\r\n",
             (unsigned long)app_time_ms,
             (unsigned long)PRINT_PERIOD_MS,
             imu_ready ? 1 : 0,
             imu_read_fail_count,
             sample->acc_g.x, sample->acc_g.y, sample->acc_g.z, acc_norm_g,
             sample->gyro_dps.x, sample->gyro_dps.y, sample->gyro_dps.z,
             pose->pitch_fwd_deg, posture_pitch_filtered_deg,
             pose->roll_right_deg, pose->yaw_rate_dps,
             yaw_angle_deg,
             (int)turn_state,
             (int)voice_turn_latch_state,
             (unsigned long)turn_rebase_score,
             posture_bad ? 1 : 0,
             posture_voice_sent ? 1 : 0,
             posture_bad_candidate_start_ms != 0U ? 1 : 0,
             posture_good_candidate_start_ms != 0U ? 1 : 0,
             posture_invalid_start_ms != 0U ? 1 : 0,
             (int)fall_state,
             fall_a_seen ? 1 : 0,
             fall_b_seen ? 1 : 0,
             (unsigned long)ab_delta_ms,
             (unsigned long)not_yh_ms,
             fall_impact_peak_g,
             (unsigned long)fall_soft_freefall_ms,
             free_fall_detected ? 1 : 0,
             (unsigned long)yh_recover_ms,
             fall_sos_prompt_pending ? 1 : 0,
             fall_voice_ask_sent ? 1 : 0,
             fall_fifo_last_samples,
             fall_fifo_last_unread,
             fall_fifo_last_peak_g,
             fall_fifo_overrun ? 1 : 0,
             fall_fifo_read_failures,
             sixd_data_valid ? 1 : 0,
             sixd_source.raw,
             sixd_source.x_low ? 1 : 0,
             sixd_source.x_high ? 1 : 0,
             sixd_source.y_low ? 1 : 0,
             sixd_source.y_high ? 1 : 0,
             sixd_source.z_low ? 1 : 0,
             sixd_source.z_high ? 1 : 0,
             (sixd_data_valid && sixd_normal_upright) ? 1 : 0,
             sixd_orientation_changed ? 1 : 0,
             radar_valid ? 1 : 0,
             (unsigned long)radar.frame_count,
             radar.last_rx_len,
             radar.target_count,
             radar.alarm ? 1 : 0,
             radar.target_valid ? 1 : 0,
             radar.distance_m,
             radar.speed_dir,
             radar.speed_kmh,
             radar.snr,
             radar.near_approach ? 1 : 0,
             radar.fast_approach ? 1 : 0,
             radar.approach_active ? 1 : 0,
             radar.fast_approach_active ? 1 : 0,
             radar_session_active ? 1 : 0,
             radar_voice_sent ? 1 : 0,
             radar_fast_voice_sent ? 1 : 0,
             radar.approach_confirm_count,
             radar.fast_confirm_count,
             manual_hazard_enabled ? 1 : 0,
             auto_hazard_muted ? 1 : 0,
             separation_far_voice_pending ? 1 : 0,
             sos_need_help_ble_pending ? 1 : 0,
             battery_valid ? 1 : 0,
             battery.raw_adc,
             battery.sense_voltage_v,
             battery.pack_voltage_v,
             battery.cell_voltage_v,
             battery.percent);
}

/*
 * 应用层初始化。
 *
 * 只调用一次，通常在 main.c 完成外设初始化后执行。
 */
void HelmetApp_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart)
{
  uint8_t who_am_i = 0;
  float gyro_y_bias = 0.0f;

  /* 保存 UART 句柄，后续所有日志都通过它输出。 */
  app_uart = huart;
  app_i2c = hi2c;

  /*
   * 应用时间必须在 IMU 初始化前就建立。
   *
   * 如果上电时 I2C 总线已经异常，ReinitImu(true) 可能失败并提前返回。
   * 此时仍需要 app_time_ms 继续作为“下一次恢复重试”的时间基准。
   */
  app_time_ms = HAL_GetTick();
  print_elapsed_ms = 0U;
  imu_next_recover_ms = 0U;

  /* 第一条启动提示，用于验证串口 DMA 路径是否可用。 */
  UartPrint("BOOT UART DMA TEST 115200 8N1\r\n");

  /*
   * 初始化 LSM6DSO 前先释放一次 I2C 总线。
   *
   * 这是针对“电源不稳后 reset 无法恢复、必须重新上电”的软件缓解措施：
   *   如果 IMU 只是卡在 I2C 字节传输中，手动 SCL 脉冲和 STOP 有机会把它释放；
   *   如果 IMU 已经进入硬件深度锁死，函数会打印失败，后续仍按离线重试处理。
   */
  (void)PrepareI2cBusBeforeImuInit();

  /* 上电后要求静止，开始 gyro Y 零偏校准。 */
  UartPrint("Keep helmet still, calibrating gyro Y...\r\n");

  /* 初始化 LSM6DSO，确认 WHO_AM_I，配置 free-fall，并做一次上电零偏校准。 */
  imu_ready = ReinitImu(true, &who_am_i, &gyro_y_bias);
  if (!imu_ready)
  {
    UartPrintf("LSM6DSO ERROR, WHO_AM_I=0x%02X\r\n", who_am_i);
    Ws2812Service_SetLeftTurn(false);
    Ws2812Service_SetRightTurn(false);
    imu_next_recover_ms = app_time_ms + IMU_RECOVER_RETRY_PERIOD_MS;
    return;
  }

  UartPrint("LSM6DSO free-fall INT2, 6D INT1 and accel FIFO enabled\r\n");

  /* 初始化所有状态机状态。 */
  turn_state = TURN_NONE;
  left_turn_hold_until_ms = 0U;
  right_turn_hold_until_ms = 0U;
  ClearPostureState();
  ResetFallDetectionState();
  fall_fifo_last_samples = 0U;
  fall_fifo_last_unread = 0U;
  fall_fifo_last_peak_g = 0.0f;
  fall_fifo_overrun = false;
  fall_fifo_read_failures = 0U;
  sixd_orientation_changed = false;
  sixd_data_valid = false;
  sixd_normal_upright = true;
  imu_read_fail_count = 0U;
  manual_hazard_enabled = false;
  auto_hazard_muted = false;
  voice_turn_latch_state = TURN_NONE;
  turn_active_start_ms = 0U;
  turn_rebase_score = 0U;
  turn_acc_filter_ready = false;
  turn_acc_x_lpf_g = 0.0f;
  turn_acc_z_lpf_g = 0.0f;
  fall_sos_prompt_pending = false;
  fall_voice_ask_sent = false;
  radar_session_active = false;
  radar_session_last_seen_ms = 0U;
  radar_voice_sent = false;
  radar_fast_voice_sent = false;
  separation_far_voice_pending = false;
  sos_need_help_ble_pending = false;

  /* IMU 初始化成功，清除恢复重试时间。 */
  imu_next_recover_ms = 0U;

  /* 水平扭头积分器清零。 */
  ResetYawTracker();

  UartPrintf("LSM6DSO %s, WHO_AM_I=0x%02X gyro_y_bias=%.2f dps\r\n",
             imu_ready ? "OK" : "GYRO_CAL_ERROR", who_am_i, gyro_y_bias);
}

/*
 * TIM6 10ms 节拍回调。
 *
 * 这个函数必须很短，只做“记账”。
 * 不要在这里读 I2C，不要在这里 printf，不要在这里做复杂状态判断。
 */
void HelmetApp_OnTick10ms(void)
{
  if (tick_pending < 100U)
  {
    tick_pending++;
  }
}

/*
 * 主循环任务函数。
 *
 * main.c 里 while(1) 会不断调用它。
 * 但它只有在 tick_pending > 0 时才真正执行一次业务更新。
 */
void HelmetApp_Task(void)
{
  uint32_t ticks;
  uint32_t elapsed_ms;
  Lsm6dsoSample sample;
  ImuPose pose;
  FallFifoEvidence fifo_evidence;
  bool ff_flag = false;
  bool hardware_freefall_event;
  bool fall_event_a;
  bool fall_idle_before_update;

  /*
   * 取走 tick_pending 并清零。
   *
   * 这段是临界区，因为 tick_pending 可能正在 TIM6 中断里被加 1。
   */
  __disable_irq();
  ticks = tick_pending;
  tick_pending = 0U;
  __enable_irq();

  if (ticks == 0U)
  {
    return;
  }

  /* 正常情况下 ticks = 1，也就是 10ms。 */
  elapsed_ms = ticks * APP_TICK_MS;

  /* 累加应用时间。 */
  app_time_ms += elapsed_ms;
  print_elapsed_ms += elapsed_ms;

  HandleBleCommands();
  HandleVoiceCommands();
  TrySendPendingLinkCommands();

  /*
   * IMU 离线时不要卡住整机。
   *
   * 这里仍然让 HelmetApp_Task() 按 10ms 节拍运行，原因有三点：
   *   1. 语音命令仍然可以被处理；
   *   2. app_time_ms 继续前进，恢复重试周期才有效；
   *   3. 雷达、蓝牙、灯条服务在 main.c 里仍会继续执行。
   */
  if (!imu_ready)
  {
    if (app_time_ms >= imu_next_recover_ms)
    {
      RecoverImuAfterReadFail();
    }
    return;
  }

  /* 读取一帧 LSM6DSO 原始数据。 */
  if (!LSM6DSO_ReadSample(&sample))
  {
    if (imu_read_fail_count < 255U)
    {
      imu_read_fail_count++;
    }

    UartPrint("LSM6DSO read failed\r\n");

    if (imu_read_fail_count >= IMU_READ_FAIL_RECOVER_COUNT)
    {
      RecoverImuAfterReadFail();
    }
    return;
  }

  imu_read_fail_count = 0U;

  /* 计算三轴加速度模长，用于跌倒碰撞检测。 */
  acc_norm_g = CalcAccNorm(&sample.acc_g);

  /*
   * 清空本轮FIFO，逐条提取软件低g事件A和碰撞事件B。
   * 直接寄存器样本仍用于姿态计算，FIFO专门负责不漏掉两个10ms任务之间的瞬时峰值。
   */
  ReadFallEvidenceFromFifo(acc_norm_g, elapsed_ms, &fifo_evidence);

  /* 读取硬件 6D 姿态源，用 YH 判断头盔当前是否仍处于正常直立姿态。 */
  UpdateSixDPosture();

  /*
   * 双保险读 free-fall：
   *   1. EXTI 中断会直接把 free_fall_detected 置位。
   *   2. 这里再轮询 ALL_INT_SRC 的 ff_ia，防止中断线没接好时漏掉事件。
   */
  if (LSM6DSO_ReadFreeFallFlag(&ff_flag) && ff_flag)
  {
    free_fall_detected = true;
  }

  /*
   * 原子地取走硬件free-fall事件。
   * 如果退出临界区后INT2再次到来，标志会保留到下一轮，不会被本轮清除覆盖。
   */
  __disable_irq();
  hardware_freefall_event = free_fall_detected;
  free_fall_detected = false;
  __enable_irq();

  fall_event_a = hardware_freefall_event || fifo_evidence.low_g_event;

  /* IMU 服务层把原始数据转换成姿态量。 */
  ImuService_Update(&sample, elapsed_ms, &pose);

  /* 更新水平扭头积分角。 */
  UpdateYawAngle(pose.yaw_rate_dps, elapsed_ms);

  /* 更新左右转向灯状态机。 */
  UpdateTurnSignal(app_time_ms);

  /*
   * 转弯/掉头后的方向基准重置。
   *
   * 该逻辑不替代“回正后保持 2 秒”的旧逻辑。
   * 它只在头部未回到旧中心、但 IMU 证据显示已经沿新方向直行时生效。
   */
  if (UpdateTurnRebaseDetector(&pose, elapsed_ms))
  {
    StopAutoTurnSignalAndRebase(app_time_ms);
  }

  /*
   * 先更新姿势不正，再处理本帧 free-fall。
   *
   * 如果A或B让跌倒状态机离开空闲态，下一帧开始暂停姿势提醒，
   * 防止A/B配对和C确认期间误播“姿势不正”。
   */
  fall_idle_before_update = (fall_state == FALL_IDLE);
  UpdatePosture(pose.pitch_fwd_deg, fall_idle_before_update);

  /*
   * 更新跌倒状态机。
   *
   * A和B都来自事件锁存，不限制先后；只有两者在配对窗口内均出现后，
   * 状态机才进入连续非YH姿态C判断。
   */
  UpdateFallState(app_time_ms,
                  fall_event_a,
                  fifo_evidence.impact_event,
                  fifo_evidence.peak_g,
                  sixd_data_valid,
                  sixd_data_valid && !sixd_normal_upright);

  /* 把状态映射成 GPIO 输出。 */
  UpdateLeds();

  UpdateVoiceReports();

  /* 控制串口打印频率，不让日志抢走太多 CPU 时间。 */
  if (print_elapsed_ms >= PRINT_PERIOD_MS)
  {
    print_elapsed_ms = 0U;
    PrintPose(&sample, &pose);
  }
}

/*
 * EXTI 回调。
 *
 * G474 工程里：
 *   LSM6DSO INT1 -> PC4 / EXTI4    : 6D 姿态变化
 *   LSM6DSO INT2 -> PC5 / EXTI9_5  : free-fall 失重事件
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == LSM6DSO_INT1_Pin)
  {
    /*
     * 这里只记录“6D 中断来过”。
     * D6D_SRC 需要通过 I2C 读取，I2C 访问放在主循环 UpdateSixDPosture() 中完成。
     */
    sixd_orientation_changed = true;
  }

  if (GPIO_Pin == LSM6DSO_INT2_Pin)
  {
    /*
     * 这里只置位 free_fall_detected，不直接做语音或灯条输出。
     *
     * 原因：
     *   跌倒检测不是“失重就算跌倒”，而是“A失重与B碰撞在窗口内配对，再确认C姿态”。
     *   所以后续反馈必须交给 UpdateFallState() 和 UpdateLeds() 统一控制。
     */
    free_fall_detected = true;
  }
}

/*
 * UART DMA 发送完成回调。
 *
 * DMA 发送结束后，HAL 会调用这里。
 * 这里的任务只有一个：把 uart_tx_busy 清掉，让下一条日志能发。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == app_uart)
  {
    uart_tx_busy = false;
  }

  VoiceService_OnTxComplete(huart);
  BleService_OnTxComplete(huart);
}

/*
 * UART ReceiveToIdle DMA 接收事件回调。
 *
 * 雷达 USART1 和蓝牙 USART3 都使用 ReceiveToIdle DMA。
 * HAL 只提供一个全局回调，所以这里做统一分发。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  RadarService_OnRxEvent(huart, Size);
  BleService_OnRxEvent(huart, Size);
  VoiceService_OnRxEvent(huart, Size);
}

/*
 * UART 错误回调。
 *
 * 一旦串口发生错误，也要清 busy。
 * 否则系统会误以为串口永远忙着，后续日志全部丢弃。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == app_uart)
  {
    uart_tx_busy = false;
  }

  RadarService_OnUartError(huart);
  BleService_OnUartError(huart);
  VoiceService_OnUartError(huart);
}
