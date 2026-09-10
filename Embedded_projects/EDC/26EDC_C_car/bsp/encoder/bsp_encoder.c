/**
 ******************************************************************************
 * @file    bsp_encoder.c
 * @author  Xun Wei
 * @brief   底盘左右轮编码器BSP实现
 ******************************************************************************
 */

#include "bsp_encoder.h"

#include "quadrature_encoder.h"
#include "ti_msp_dl_config.h"

/**
 * @brief 单个板级编码器运行实例
 */
typedef struct
{
    GPIO_Regs *port;          /**< GPIO端口，由芯片外设持有，生命周期覆盖整个程序 */
    uint32_t pin_a;           /**< A相引脚位掩码 */
    uint32_t pin_b;           /**< B相引脚位掩码 */
    uint32_t interrupt_a;     /**< A相GPIO中断索引 */
    uint32_t interrupt_b;     /**< B相GPIO中断索引 */
    volatile int32_t count;   /**< 中断累计增量，由中断写入、主循环原子读取 */
} BSP_EncoderInstance;

static BSP_EncoderInstance bsp_encoder_left = {
    .port = ENC2_PORT,
    .pin_a = ENC2_ENC2A_PIN,
    .pin_b = ENC2_ENC2B_PIN,
    .interrupt_a = ENC2_ENC2A_IIDX,
    .interrupt_b = ENC2_ENC2B_IIDX,
    .count = 0,
};

static BSP_EncoderInstance bsp_encoder_right = {
    .port = ENC1_PORT,
    .pin_a = ENC1_ENC1A_PIN,
    .pin_b = ENC1_ENC1B_PIN,
    .interrupt_a = ENC1_ENC1A_IIDX,
    .interrupt_b = ENC1_ENC1B_IIDX,
    .count = 0,
};

/**
 * @brief 处理一个实例的指定边沿
 * @param instance 编码器运行实例，不允许为空
 * @param pendingInterrupt 当前GPIO中断索引
 * @retval true 中断属于该实例并已处理
 * @retval false 中断不属于该实例
 */
static bool BSP_Encoder_ProcessEdge(
    BSP_EncoderInstance *instance,
    uint32_t pendingInterrupt)
{
    QuadratureEncoder_Channel_e channel;
    uint32_t interrupt_pin;
    uint8_t level_a;
    uint8_t level_b;

    if (pendingInterrupt == instance->interrupt_a) {
        channel = QUADRATURE_ENCODER_CHANNEL_A;
        interrupt_pin = instance->pin_a;
    } else if (pendingInterrupt == instance->interrupt_b) {
        channel = QUADRATURE_ENCODER_CHANNEL_B;
        interrupt_pin = instance->pin_b;
    } else {
        return false;
    }

    level_a = (DL_GPIO_readPins(instance->port, instance->pin_a) != 0U) ? 1U : 0U;
    level_b = (DL_GPIO_readPins(instance->port, instance->pin_b) != 0U) ? 1U : 0U;
    instance->count += QuadratureEncoder_DecodeEdge(channel, level_a, level_b);
    DL_GPIO_clearInterruptStatus(instance->port, interrupt_pin);
    return true;
}

void BSP_Encoder_Reset(void)
{
    bsp_encoder_left.count = 0;
    bsp_encoder_right.count = 0;
}

void BSP_Encoder_ProcessGPIOAInterrupt(void)
{
    uint32_t handled_count = 0U;

    while (handled_count < 64U) {
        uint32_t pending_interrupt = DL_GPIO_getPendingInterrupt(GPIOA);

        if (pending_interrupt == DL_GPIO_IIDX_NO_INTR) {
            return;
        }
        handled_count++;

        if (BSP_Encoder_ProcessEdge(&bsp_encoder_left, pending_interrupt)) {
            continue;
        }
        if (BSP_Encoder_ProcessEdge(&bsp_encoder_right, pending_interrupt)) {
            continue;
        }

        /* 当前GPIOA只配置编码器中断；清除未知的已使能源，避免中断无法退出。 */
        DL_GPIO_clearInterruptStatus(
            GPIOA,
            DL_GPIO_getEnabledInterruptStatus(GPIOA, UINT32_MAX));
    }
}

bool BSP_Encoder_GetAndClear(int32_t *leftDelta, int32_t *rightDelta)
{
    uint32_t primask;

    if ((leftDelta == NULL) || (rightDelta == NULL)) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *leftDelta = bsp_encoder_left.count;
    *rightDelta = bsp_encoder_right.count;
    bsp_encoder_left.count = 0;
    bsp_encoder_right.count = 0;
    __set_PRIMASK(primask);
    return true;
}
