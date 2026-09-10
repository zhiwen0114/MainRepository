# MSPM0G3507 UART RX DMA 接入与排坑指南

## 1. 设计目标

本文用于在 MSPM0G3507 上为任意 UART 实例增加 RX DMA，约定：

- RX 使用 DMA 循环双缓冲。
- TX 保持阻塞式发送。
- 只使用完整传输完成中断，禁用半传输中断。
- UART 中断向量进入 BSP，再由实例执行无参数回调。
- BSP 只搬运原始字节，不识别帧头、帧长、CRC 或设备协议。
- UART、DMA 通道、缓冲区和回调使用静态实例一一对应。

推荐通知链：

```text
UARTx_IRQHandler
    → BSP_UART_DMA_RX_IRQHandler(UART_x)
        → uart_instance->callback()
            → module_instance处理原始字节流
                → module_instance->callback()
                    → application处理业务数据
```

## 2. 新增 UART DMA 前的资源检查

每增加一个 UART 实例，必须确认：

1. TX、RX 引脚属于目标 UART。
2. UART RX DMA 触发源正确。
3. UART CPU 中断号正确。
4. DMA 通道未被其他外设占用。
5. DMA 通道支持需要的 Repeat 模式。
6. 缓冲区位于 DMA 可访问的 RAM。
7. 传输长度不超过 DMA 计数范围和 BSP 静态容量。

UART 硬件资源应使用显式映射表：

| UART 实例 | 寄存器 | CPU 中断号 | RX DMA 触发源 |
|---|---|---|---|
| UART0 | `UART0` | `UART0_INT_IRQn` | `DMA_UART0_RX_TRIG` |
| UART1 | `UART1` | `UART1_INT_IRQn` | `DMA_UART1_RX_TRIG` |
| UART2 | `UART2` | `UART2_INT_IRQn` | `DMA_UART2_RX_TRIG` |
| UART3 | `UART3` | `UART3_INT_IRQn` | `DMA_UART3_RX_TRIG` |

不要通过 UART 编号参与算术来推导寄存器、IRQ 或触发源。不同芯片或 SDK 版本中的枚举值不一定连续。

## 3. FULL 与 BASIC DMA 通道

在 MSPM0G3507 当前 DriverLib 定义下：

- DMA 通道 0～2 按 FULL 通道使用，支持 Early Interrupt 和 Repeat 相关能力。
- DMA 通道 3～6 按 BASIC 通道使用，能力与 FULL 通道不同。

持续 UART RX 应优先分配 FULL 通道，并使用：

```c
DL_DMA_FULL_CH_REPEAT_SINGLE_TRANSFER_MODE
```

BASIC 通道需要软件重装时，必须单独验证重装窗口内的 UART FIFO、DMA 请求和数据连续性，不能直接沿用 FULL Repeat 通道的结论。

## 4. RX DMA 通用配置

```c
const DL_DMA_Config dma_config =
{
    .transferMode  = DL_DMA_FULL_CH_REPEAT_SINGLE_TRANSFER_MODE,
    .extendedMode  = DL_DMA_NORMAL_MODE,
    .destIncrement = DL_DMA_ADDR_INCREMENT,
    .srcIncrement  = DL_DMA_ADDR_UNCHANGED,
    .destWidth     = DL_DMA_WIDTH_BYTE,
    .srcWidth      = DL_DMA_WIDTH_BYTE,
    .trigger       = uart_rx_dma_trigger,
    .triggerType   = DL_DMA_TRIGGER_TYPE_EXTERNAL
};
```

配置原则：

- 源地址固定为目标 UART 的 `RXDATA`。
- 目标地址按字节递增。
- 源宽度和目标宽度均为 byte。
- 触发源必须是目标 UART 的 RX DMA 请求。
- FULL 通道使用 Repeat 模式实现硬件循环。

源地址示例：

```c
DL_DMA_setSrcAddr(
    DMA,
    dma_channel,
    (uint32_t)&uart_registers[uart_index]->RXDATA);
```

禁止在通用注册函数中写死某个 UART 的寄存器地址或 DMA 触发源。

## 5. 双缓冲内存布局

ping/pong 应建立在连续存储区上：

```c
volatile uint8_t rx_storage[2U * MAX_BLOCK_SIZE];
volatile uint8_t* rx_buffer[2];

rx_buffer[0] = &rx_storage[0];
rx_buffer[1] = &rx_storage[block_size];
```

FULL Repeat 模式一次循环覆盖完整 ping+pong 区域时：

```c
destination = rx_buffer[0];
transfer_size = block_size * 2U;
```

不要使用下面的二维布局承载可变块长：

```c
uint8_t rx_buffer[2][MAX_BLOCK_SIZE];
```

当 `block_size < MAX_BLOCK_SIZE` 时，从第一行连续写入 `2 * block_size` 字节不会自动跳到第二行起始地址，软件中的 pong 指针会与 DMA 实际写入位置不一致。

## 6. 完整传输中断与半传输中断

### 6.1 只保留一个完整传输通知源

推荐使用 UART 的 RX DMA 完成事件：

```c
DL_UART_Main_enableDMAReceiveEvent(
    uart_register,
    DL_UART_DMA_INTERRUPT_RX);

DL_UART_Main_enableInterrupt(
    uart_register,
    DL_UART_MAIN_INTERRUPT_DMA_DONE_RX);
```

UART 中断索引返回以下值时进入 BSP：

```c
DL_UART_IIDX_DMA_DONE_RX
```

使用 UART `DMA_DONE_RX` 后，应关闭 DMA 控制器自身的 CPU 通道完成中断，避免同一次传输产生两次上层回调。

如果改为使用 DMA 控制器通道完成中断，则必须关闭 UART `DMA_DONE_RX`。两种完成通知源只能保留一种。

### 6.2 显式禁用半传输中断

FULL 通道的半传输或提前通知属于 Early Interrupt/Threshold 机制。不使用时必须同时：

```c
DL_DMA_Full_Ch_setEarlyInterruptThreshold(
    DMA,
    dma_channel,
    DL_DMA_EARLY_INTERRUPT_THRESHOLD_DISABLED);

DL_DMA_disableInterrupt(DMA, early_interrupt_mask);
DL_DMA_clearInterruptStatus(DMA, early_interrupt_mask);
```

不能只是不处理 Early Interrupt；阈值、使能位和遗留状态都要关闭或清除。

### 6.3 完成中断中的状态清除

完整传输完成后应清除：

1. 当前 DMA 通道的完整传输原始状态。
2. 当前 UART 锁存的 `DMA_DONE_RX` 状态。

```c
DL_DMA_clearInterruptStatus(DMA, dma_complete_mask);

DL_UART_Main_clearInterruptStatus(
    uart_register,
    DL_UART_MAIN_INTERRUPT_DMA_DONE_RX);
```

即使 DMA 控制器 CPU 中断没有使能，也应清除 DMA 原始完成状态。

## 7. UART 中断向量接入

每个启用 RX DMA 的 UART 中断向量都要处理 `DMA_DONE_RX`。以 UART2 为例：

```c
void UART2_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART2))
    {
        case DL_UART_IIDX_DMA_DONE_RX:
            BSP_UART_DMA_RX_IRQHandler(UART_2);
            break;

        default:
            break;
    }
}
```

如果原中断向量还处理 UART 错误、超时或其他事件，应保留原分支，通过 `IIDX` 区分。

复制 UART 中断代码时重点检查：

- `getPendingInterrupt()` 使用目标 UART 寄存器。
- BSP 入口接收目标 UART 枚举。
- NVIC 使能目标 UART IRQ。
- DMA 配置使用目标 UART RX 触发源。

## 8. 推荐初始化顺序

1. 校验 UART 编号、引脚、DMA 通道和块长度。
2. 检查 UART 实例和 DMA 通道是否已经占用。
3. 从静态池取得实例并建立 UART—DMA 映射。
4. 初始化 UART 通信参数和引脚。
5. 临时关闭 UART。
6. 配置 UART FIFO 和 RX FIFO 阈值。
7. 开启 UART RX DMA 事件。
8. 清除 UART 旧的 `DMA_DONE_RX` 状态。
9. 开启 UART `DMA_DONE_RX` 完整传输中断。
10. 配置 DMA 模式、触发源、地址、宽度和传输长度。
11. 禁用并清除 DMA Early/半传输中断。
12. 禁用并清除不使用的 DMA 控制器 CPU 完成中断。
13. 启动 DMA 通道。
14. 重新使能 UART。
15. 最后使能目标 UART 的 NVIC 中断。

配置 FIFO、DMA 事件或控制字段前先关闭 UART，避免运行中修改控制寄存器。启动 DMA 和 NVIC 前先清除旧状态，避免初始化后立即进入伪中断。

## 9. 新 UART 实例注册模板

```c
static BSP_UARTInstance* uart2_instance = NULL;

static void UART2_RX_Callback(void)
{
    uint8_t completed_buffer =
        uart2_instance->completed_buffer_index;

    const volatile uint8_t* raw_data =
        uart2_instance->rx_buffer[completed_buffer];

    /* 把原始DMA块交给对应module，不在BSP回调中判断协议。 */
}

void UART2_Device_Init(void)
{
    const BSP_UART_Init_Config_s config =
    {
        .uart_index = UART_2,
        .baudrate = device_baudrate,
        .tx_pin = selected_uart2_tx_pin,
        .rx_pin = selected_uart2_rx_pin,
        .dma_channel = selected_free_full_dma_channel,
        .rx_buffer_size = selected_dma_block_size,
        .callback = UART2_RX_Callback
    };

    uart2_instance = BSP_UART_Register(&config);
}
```

波特率、引脚、DMA 通道和块长度都属于实例配置，不应通过复制 BSP 私有实现来修改。

无参数回调需要上层保存注册返回的实例指针。静态实例池必须保证每个 UART 和 DMA 通道只归属于一个实例。

## 10. BSP 与协议 module 的边界

DMA 不能保证：

- DMA 第一个字节是协议帧头。
- DMA 块长度等于协议帧长度。
- 一帧不会跨越 ping/pong。
- MCU 与外部设备同时启动。
- 复位后仍保持原来的帧边界。

BSP 应只提供：

- 当前完成的缓冲区编号。
- 当前块起始地址。
- 当前块长度。
- 缓冲区有效生命周期。

协议 module 负责：

- 从连续字节流中搜索帧头。
- 跨 DMA 块保存不完整数据。
- 按协议长度收集候选帧。
- 校验 CRC、校验和或结束标志。
- 校验失败后重新同步。
- 解析成功后执行上层注册回调。

禁止在 BSP 中加入某个设备的帧头、地址、命令字、CRC 或结构体解释。

## 11. 中断回调约束

回调运行在 UART 中断上下文时，应当：

- 只做有限长度复制、状态推进或轻量解析。
- 不执行阻塞式 UART 发送。
- 不执行 `printf` 等耗时日志。
- 不动态分配内存。
- 不等待互斥量、信号量或事件。
- 不调用未声明为中断安全的 RTOS 接口。
- 不长期持有 DMA 缓冲区指针。

Repeat DMA 会继续写入下一轮数据。上层必须在对应区域再次被覆盖前处理完成，或立即复制到 module 自有静态缓冲区。

DMA 块长度需要综合考虑：

- 中断频率。
- 通知延迟。
- 单次回调最坏执行时间。
- 再次覆盖同一缓冲区前的时间余量。
- RAM 占用。

块长度是 UART 实例配置，不应写死为某个协议的帧长。

## 12. 常见问题与规避方法

| 问题 | 常见现象 | 规避方法 |
|---|---|---|
| DMA 触发源错误 | UART 有数据但 DMA 缓冲区不变化 | 使用显式 UART→RX DMA 触发源映射 |
| 引脚与 UART 实例不匹配 | 引脚无波形或只有单向通信 | 注册时校验 TX/RX 引脚所属 UART |
| DMA 通道重复占用 | 两个外设互相破坏配置 | 建立 DMA 通道静态占用表，重复注册直接失败 |
| 同时开启 UART 和 DMA 完成中断 | 一次传输出现两次回调 | 只保留一个完整传输通知源 |
| 半传输未彻底关闭 | 完整传输前提前进入中断 | 禁用 Early 阈值、屏蔽并清除 Early 状态 |
| 启动前未清除旧状态 | NVIC 刚使能就进入伪中断 | 启动 DMA/NVIC 前清除 UART 和 DMA 状态 |
| 把 DMA 块当协议帧 | 复位或错峰启动后无法解析 | BSP 输出字节流，module 自行找帧和重同步 |
| 二维缓冲区步长错误 | ping 正常、pong 为零或旧数据 | 使用连续存储区，按实际块长计算 pong 地址 |
| 中断中只修改 Repeat 当前目标地址 | 下一轮仍回到旧地址 | 使用连续重复区域，不假定当前地址等于重载地址 |
| BASIC 通道软件重装 | 块边界重复字节或丢字节 | 优先 FULL Repeat；BASIC 通道单独验证 FIFO 和重装窗口 |
| 回调执行过慢 | 高速或多 UART 时出现覆盖、CRC 错误 | 缩短 ISR，测量最坏耗时，必要时复制后交给任务 |
| 回调上下文混用 | UART2 数据进入 UART1 module | 每个 UART 保存独立实例指针和独立回调 |

## 13. 每个 UART 实例的验证清单

UART2 等新实例必须独立验证，不能用其他 UART 的结果代替：

1. 通信参数和引脚正确。
2. DMA 只响应目标 UART。
3. DMA 源地址、目标地址和传输数量正确。
4. 只进入完整传输中断，不进入 Early/半传输中断。
5. 一次完整传输只产生预期回调。
6. ping/pong 顺序稳定。
7. 外部发送端先运行、MCU 后复位时仍能持续接收字节流。
8. 使用已知连续数据检查块边界没有丢字节或重复字节。
9. 长时间运行时没有超时、覆盖或实例串用。
10. 多 UART 同时运行时 DMA 通道不冲突，最坏中断耗时仍满足覆盖时间要求。

只有目标 UART 完成板上验证后，才能确认该 UART 的 DMA 配置可用。

## 14. 移植时需要重新核对的内容

移植到其他 MSPM0 型号或其他 MCU 时，需要重新实现或确认：

- UART 寄存器和 IRQ 映射。
- UART RX DMA 触发源。
- FULL/BASIC DMA 通道划分。
- Repeat 模式能力。
- Early/半传输中断关闭方法。
- UART 与 DMA 完成状态清除方法。
- DMA 可访问内存区域。

以下设计原则可以保持：

- RX DMA、TX 阻塞发送。
- 静态实例池。
- UART 与 DMA 通道一一对应。
- 连续 ping/pong 存储区。
- 只保留一个完整传输通知源。
- 显式禁用半传输中断。
- BSP 只提供原始字节块。
- module 负责协议同步与解析。
- 通过无参数实例回调逐级通知上层。
