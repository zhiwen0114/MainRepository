/**
 ******************************************************************************
 * @file    bsp_spi.c
 * @author  Xun Wei
 * @brief   SPI 板级多实例接口实现
 * @note    当前实现复用 SeekFree SPI 驱动，并使用普通 GPIO 软件控制每个设备的 CS。
 *          总线私有状态按硬件 SPI 控制器静态保存，设备实例存储由调用者持有。
 ******************************************************************************
 */

#include "bsp_spi.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "semphr.h"

#include "bsp_rtos.h"

/**
 * @brief 单个硬件 SPI 控制器的共享运行状态
 */
typedef struct
{
    spi_sck_pin_enum sck_pin;                          /**< 当前控制器绑定的 SCK 引脚 */
    spi_mosi_pin_enum mosi_pin;                        /**< 当前控制器绑定的 MOSI 引脚 */
    spi_miso_pin_enum miso_pin;                        /**< 当前控制器绑定的 MISO 引脚 */
    gpio_pin_enum cs_pins[BSP_SPI_MAX_DEVICE_PER_BUS]; /**< 已注册设备的低有效 CS 引脚 */
    SemaphoreHandle_t mutex;                           /**< 共享总线互斥量，由 FreeRTOS 堆持有 */
    BSP_SPI_Mode_e applied_mode;                       /**< 最近一次应用到硬件的 SPI 模式 */
    uint32_t applied_baudrate_hz;                      /**< 最近一次应用到硬件的速率，单位 Hz */
    uint8_t device_count;                              /**< 已注册设备数，范围 0..4 */
    uint8_t hardware_config_valid;                     /**< 0 表示需重新配置硬件，非 0 表示缓存有效 */
    uint8_t is_initialized;                            /**< 0 表示控制器未绑定，非 0 表示已经绑定 */
} BSP_SPI_Bus_Context_s;

static BSP_SPI_Bus_Context_s bsp_spi_bus_contexts[SPI_NUM] = {0}; /**< BSP 私有静态 SPI 总线表 */

/**
 * @brief  从 SPI 复用引脚枚举中提取硬件控制器编号
 * @param  pin_value SPI 引脚枚举的整数值
 * @retval 硬件 SPI 控制器编号
 */
static uint8_t BSP_SPI_Get_Bus_Index(uint32_t pin_value)
{
    return (uint8_t)((pin_value >> SPI_INDEX_OFFSET) & SPI_INDEX_MASK);
}

/**
 * @brief  将 BSP SPI 模式转换为底层驱动模式
 * @param  mode BSP SPI 模式
 * @retval SeekFree SPI 模式
 */
static spi_mode_enum BSP_SPI_Convert_Mode(BSP_SPI_Mode_e mode)
{
    static const spi_mode_enum mode_map[4] = {
        SPI_MODE0,
        SPI_MODE1,
        SPI_MODE2,
        SPI_MODE3};

    return mode_map[(uint8_t)mode];
}

/**
 * @brief  检查 SPI 设备初始化配置是否合法
 * @param  config SPI 设备初始化配置单
 * @param  bus_index 输出硬件 SPI 控制器编号，不允许为空
 * @retval 1 表示合法，0 表示非法
 */
static uint8_t BSP_SPI_Is_Config_Valid(const BSP_SPI_Init_Config_s* config, uint8_t* bus_index)
{
    uint8_t sck_index = 0U;
    uint8_t mosi_index = 0U;
    uint8_t miso_index = 0U;

    if ((config == NULL) || (bus_index == NULL))
    {
        return 0U;
    }

    if ((config->mode > BSP_SPI_MODE_3) || (config->baudrate_hz == 0U) || (config->baudrate_hz > BSP_SPI_MAX_BAUDRATE_HZ) || (config->cs_pin >= GPIO_MAX) || (config->miso_pin == SPI_MISO_NULL))
    {
        return 0U;
    }

    sck_index = BSP_SPI_Get_Bus_Index((uint32_t)config->sck_pin);
    mosi_index = BSP_SPI_Get_Bus_Index((uint32_t)config->mosi_pin);
    miso_index = BSP_SPI_Get_Bus_Index((uint32_t)config->miso_pin);

    if ((sck_index >= SPI_NUM) || (sck_index != mosi_index) || (sck_index != miso_index))
    {
        return 0U;
    }

    *bus_index = sck_index;
    return 1U;
}

/**
 * @brief  判断配置的通信引脚是否与已绑定总线完全一致
 * @param  bus 已初始化的总线上下文
 * @param  config 待注册设备配置单
 * @retval 1 表示完全一致，0 表示存在引脚冲突
 */
static uint8_t BSP_SPI_Is_Same_Pin_Group(
    const BSP_SPI_Bus_Context_s* bus,
    const BSP_SPI_Init_Config_s* config)
{
    return ((bus->sck_pin == config->sck_pin) && (bus->mosi_pin == config->mosi_pin) && (bus->miso_pin == config->miso_pin)) ? 1U : 0U;
}

/**
 * @brief  判断共享总线是否已经占用目标 CS
 * @param  bus 已初始化的总线上下文
 * @param  cs_pin 待检查的普通 GPIO 片选引脚
 * @retval 1 表示已经占用，0 表示尚未占用
 */
static uint8_t BSP_SPI_Is_CS_Registered(const BSP_SPI_Bus_Context_s* bus, gpio_pin_enum cs_pin)
{
    uint8_t index = 0U;

    for (index = 0U; index < bus->device_count; index++)
    {
        if (bus->cs_pins[index] == cs_pin)
        {
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief  初始化设备实例的低有效 CS GPIO
 * @param  instance SPI 设备运行实例
 * @param  cs_pin 设备独占 CS 引脚
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示 GPIO 初始化失败
 */
static uint8_t BSP_SPI_Init_CS(BSP_SPIInstance* instance, gpio_pin_enum cs_pin)
{
    BSP_GPIO_Init_Config_s gpio_config = {0};

    gpio_config.pin = cs_pin;
    gpio_config.direction = GPO;
    gpio_config.initial_level = GPIO_HIGH;
    gpio_config.mode = GPO_PUSH_PULL;

    return (BSP_GPIO_Register(&instance->cs_gpio, &gpio_config) == BSP_GPIO_STATUS_OK) ?
               BSP_SPI_STATUS_OK :
               BSP_SPI_STATUS_GPIO_ERROR;
}

/**
 * @brief  获取共享总线互斥量
 * @param  bus 已初始化的总线上下文
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示互斥量异常
 * @note   调度器启动前不存在任务并发，因此不调用 FreeRTOS 阻塞接口。
 */
static uint8_t BSP_SPI_Lock_Bus(BSP_SPI_Bus_Context_s* bus)
{
    if (bus->mutex == NULL)
    {
        return BSP_SPI_STATUS_LOCK_ERROR;
    }

    if ((BSP_RTOS_Is_Scheduler_Running() != 0U) && (xSemaphoreTake(bus->mutex, portMAX_DELAY) != pdTRUE))
    {
        return BSP_SPI_STATUS_LOCK_ERROR;
    }

    return BSP_SPI_STATUS_OK;
}

/**
 * @brief  释放共享总线互斥量
 * @param  bus 已初始化的总线上下文
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示互斥量异常
 */
static uint8_t BSP_SPI_Unlock_Bus(BSP_SPI_Bus_Context_s* bus)
{
    if (BSP_RTOS_Is_Scheduler_Running() == 0U)
    {
        return BSP_SPI_STATUS_OK;
    }

    return (xSemaphoreGive(bus->mutex) == pdTRUE) ? BSP_SPI_STATUS_OK : BSP_SPI_STATUS_LOCK_ERROR;
}

/**
 * @brief  按设备实例要求更新 SPI 硬件模式和速率
 * @param  instance 已注册的 SPI 设备运行实例
 * @param  bus 实例关联的共享总线上下文
 * @note   仅在模式或速率变化时重新初始化底层控制器，通信引脚始终保持不变。
 */
static void BSP_SPI_Apply_Device_Config(
    const BSP_SPIInstance* instance,
    BSP_SPI_Bus_Context_s* bus)
{
    if ((bus->hardware_config_valid != 0U) && (bus->applied_mode == instance->mode) && (bus->applied_baudrate_hz == instance->baudrate_hz))
    {
        return;
    }

    spi_init(
        (spi_index_enum)instance->bus_index,
        BSP_SPI_Convert_Mode(instance->mode),
        instance->baudrate_hz,
        instance->sck_pin,
        instance->mosi_pin,
        instance->miso_pin,
        SPI_CS_NULL);

    bus->applied_mode = instance->mode;
    bus->applied_baudrate_hz = instance->baudrate_hz;
    bus->hardware_config_valid = 1U;
}

/**
 * @brief  注册一个 SPI 设备实例
 * @param  instance SPI 设备运行实例指针，调用者提供并长期持有存储空间
 * @param  config SPI 设备初始化配置单，只在调用期间读取
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示配置、资源或总线冲突错误
 */
uint8_t BSP_SPI_Register(BSP_SPIInstance* instance, const BSP_SPI_Init_Config_s* config)
{
    BSP_SPI_Bus_Context_s* bus = NULL;
    SemaphoreHandle_t new_mutex = NULL;
    uint8_t bus_index = 0U;
    uint8_t cs_status = BSP_SPI_STATUS_OK;

    if ((instance == NULL) || (config == NULL))
    {
        return BSP_SPI_STATUS_NULL;
    }

    if (instance->is_initialized != 0U)
    {
        return BSP_SPI_STATUS_ALREADY_INIT;
    }

    if (BSP_SPI_Is_Config_Valid(config, &bus_index) == 0U)
    {
        return BSP_SPI_STATUS_INVALID;
    }

    bus = &bsp_spi_bus_contexts[bus_index];

    if (bus->is_initialized != 0U)
    {
        if (BSP_SPI_Is_Same_Pin_Group(bus, config) == 0U)
        {
            return BSP_SPI_STATUS_BUS_CONFLICT;
        }

        if (BSP_SPI_Is_CS_Registered(bus, config->cs_pin) != 0U)
        {
            return BSP_SPI_STATUS_CS_CONFLICT;
        }

        if (bus->device_count >= BSP_SPI_MAX_DEVICE_PER_BUS)
        {
            return BSP_SPI_STATUS_BUS_FULL;
        }
    } else
    {
        new_mutex = xSemaphoreCreateMutex();
        if (new_mutex == NULL)
        {
            return BSP_SPI_STATUS_NO_MEMORY;
        }
    }

    cs_status = BSP_SPI_Init_CS(instance, config->cs_pin);
    if (cs_status != BSP_SPI_STATUS_OK)
    {
        if (new_mutex != NULL)
        {
            vSemaphoreDelete(new_mutex);
        }
        return cs_status;
    }

    if (bus->is_initialized == 0U)
    {
        bus->sck_pin = config->sck_pin;
        bus->mosi_pin = config->mosi_pin;
        bus->miso_pin = config->miso_pin;
        bus->mutex = new_mutex;
        bus->device_count = 0U;
        bus->hardware_config_valid = 0U;
        bus->is_initialized = 1U;
    }

    instance->sck_pin = config->sck_pin;
    instance->mosi_pin = config->mosi_pin;
    instance->miso_pin = config->miso_pin;
    instance->mode = config->mode;
    instance->baudrate_hz = config->baudrate_hz;
    instance->bus_index = bus_index;
    instance->is_initialized = 1U;

    bus->cs_pins[bus->device_count] = config->cs_pin;
    bus->device_count++;

    BSP_SPI_Apply_Device_Config(instance, bus);
    return BSP_SPI_STATUS_OK;
}

/**
 * @brief  检查 SPI 传输公共参数并取得总线上下文
 * @param  instance SPI 设备运行实例
 * @param  write_buffer 发送缓冲区
 * @param  length 传输元素数量
 * @param  bus 输出总线上下文指针
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示参数或实例状态异常
 */
static uint8_t BSP_SPI_Prepare_Transfer(
    BSP_SPIInstance* instance,
    const void* write_buffer,
    uint32_t length,
    BSP_SPI_Bus_Context_s** bus)
{
    if ((instance == NULL) || (write_buffer == NULL) || (bus == NULL))
    {
        return BSP_SPI_STATUS_NULL;
    }

    if (instance->is_initialized == 0U)
    {
        return BSP_SPI_STATUS_NOT_INIT;
    }

    if ((length == 0U) || (instance->bus_index >= SPI_NUM))
    {
        return BSP_SPI_STATUS_INVALID;
    }

    *bus = &bsp_spi_bus_contexts[instance->bus_index];
    if ((*bus)->is_initialized == 0U)
    {
        return BSP_SPI_STATUS_NOT_INIT;
    }

    return BSP_SPI_STATUS_OK;
}

/**
 * @brief  执行一次 8 位全双工 SPI 事务
 * @param  instance 已注册的 SPI 设备运行实例指针
 * @param  write_buffer 发送缓冲区，不允许为空
 * @param  read_buffer 接收缓冲区，允许为空
 * @param  length 传输长度，单位 byte，必须大于 0
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示参数、状态、GPIO 或互斥错误
 */
uint8_t BSP_SPI_Transfer_8Bit(
    BSP_SPIInstance* instance,
    const uint8_t* write_buffer,
    uint8_t* read_buffer,
    uint32_t length)
{
    BSP_SPI_Bus_Context_s* bus = NULL;
    uint8_t status = BSP_SPI_Prepare_Transfer(instance, write_buffer, length, &bus);

    if (status != BSP_SPI_STATUS_OK)
    {
        return status;
    }

    status = BSP_SPI_Lock_Bus(bus);
    if (status != BSP_SPI_STATUS_OK)
    {
        return status;
    }

    BSP_SPI_Apply_Device_Config(instance, bus);
    if (BSP_GPIO_Write(&instance->cs_gpio, GPIO_LOW) != BSP_GPIO_STATUS_OK)
    {
        (void)BSP_SPI_Unlock_Bus(bus);
        return BSP_SPI_STATUS_GPIO_ERROR;
    }

    spi_transfer_8bit((spi_index_enum)instance->bus_index, write_buffer, read_buffer, length);

    if (BSP_GPIO_Write(&instance->cs_gpio, GPIO_HIGH) != BSP_GPIO_STATUS_OK)
    {
        (void)BSP_SPI_Unlock_Bus(bus);
        return BSP_SPI_STATUS_GPIO_ERROR;
    }

    return BSP_SPI_Unlock_Bus(bus);
}

/**
 * @brief  执行一次 16 位全双工 SPI 事务
 * @param  instance 已注册的 SPI 设备运行实例指针
 * @param  write_buffer 发送缓冲区，不允许为空
 * @param  read_buffer 接收缓冲区，允许为空
 * @param  length 传输长度，单位 uint16_t，必须大于 0
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示参数、状态、GPIO 或互斥错误
 */
uint8_t BSP_SPI_Transfer_16Bit(
    BSP_SPIInstance* instance,
    const uint16_t* write_buffer,
    uint16_t* read_buffer,
    uint32_t length)
{
    BSP_SPI_Bus_Context_s* bus = NULL;
    uint8_t status = BSP_SPI_Prepare_Transfer(instance, write_buffer, length, &bus);

    if (status != BSP_SPI_STATUS_OK)
    {
        return status;
    }

    status = BSP_SPI_Lock_Bus(bus);
    if (status != BSP_SPI_STATUS_OK)
    {
        return status;
    }

    BSP_SPI_Apply_Device_Config(instance, bus);
    if (BSP_GPIO_Write(&instance->cs_gpio, GPIO_LOW) != BSP_GPIO_STATUS_OK)
    {
        (void)BSP_SPI_Unlock_Bus(bus);
        return BSP_SPI_STATUS_GPIO_ERROR;
    }

    spi_transfer_16bit((spi_index_enum)instance->bus_index, write_buffer, read_buffer, length);

    if (BSP_GPIO_Write(&instance->cs_gpio, GPIO_HIGH) != BSP_GPIO_STATUS_OK)
    {
        (void)BSP_SPI_Unlock_Bus(bus);
        return BSP_SPI_STATUS_GPIO_ERROR;
    }

    return BSP_SPI_Unlock_Bus(bus);
}
