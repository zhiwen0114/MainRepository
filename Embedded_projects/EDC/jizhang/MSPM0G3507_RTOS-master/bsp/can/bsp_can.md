# CAN BSP 使用说明

## 1. 模块定位

`bsp/can` 封装 MSPM0G3507 的 CANFD0 外设，为 `module` 和 `application` 提供与 TI DriverLib 隔离的经典 CAN 接口。

当前实现固定使用以下配置：

| 项目 | 配置 |
| --- | --- |
| MCU 外设 | CANFD0 |
| 发送引脚 | PA26 / CANFD0_CANTX / PINCM59 |
| 接收引脚 | PA27 / CANFD0_CANRX / PINCM60 |
| 工作模式 | 正常总线模式 |
| 帧格式 | 经典 CAN 数据帧 |
| 标识符 | 29 位扩展 ID |
| 波特率 | 1 Mbps |
| CAN 内核时钟 | 40 MHz HFCLK |
| 时间量子 | 40 TQ/bit |
| 采样点 | 87.5% |
| 发送资源 | 专用 TX Buffer 0 |
| 接收资源 | RX FIFO0，2 个元素 |
| 实例池容量 | 2 个接收实例 |

本 BSP 不支持运行时切换波特率、标准帧、CAN FD、远程帧或内部回环。上述差异应在移植目标的 BSP 实现中处理，禁止放入 StepMotor 等 module。

## 2. 文件组成

| 文件 | 职责 |
| --- | --- |
| `bsp_can.h` | 声明状态码、注册配置、运行实例、接收回调、发送接口和诊断接口 |
| `bsp_can.c` | 实现 CANFD0 时钟、引脚、消息 RAM、位时序、中断、发送和接收分发 |

## 3. 硬件连接

CANFD0 的 TX/RX 逻辑信号必须经过 CAN 收发器后才能连接 CANH/CANL。以 TJA1044T 为例：

| TJA1044T 引脚 | 连接要求 |
| --- | --- |
| TXD | 连接 PA26 |
| RXD | 连接 PA27 |
| VCC | 连接 5 V，工作范围以器件数据手册为准 |
| GND | 与 MCU 和其他 CAN 节点共地 |
| STB | 拉低进入正常模式，悬空会因内部上拉进入 Standby |
| CANH/CANL | 与总线上同名信号连接，禁止反接 |

总线两端各使用一个 120 Ω 终端电阻时，断电测量 CANH 与 CANL 之间约为 60 Ω。普通逻辑分析仪的数字阈值不适合判断 CANH/CANL 的模拟幅值，建议在 PA26/TXD 或 PA27/RXD 上解码，使用示波器检查差分总线电平。

## 4. 初始化与实例注册

CAN 硬件不提供独立的公开初始化函数。第一次调用 `CAN_Register()` 时，BSP 自动完成 CANFD0 初始化；后续注册复用同一硬件外设。

```c
static void Device_CAN_Rx_Callback(CANInstance* instance)
{
    /* 本函数在CANFD0中断上下文执行，只能进行非阻塞处理。 */
    DeviceInstance* device = (DeviceInstance*)instance->owner_id;

    if (device == NULL)
    {
        return;
    }

    /* instance->rx_header和instance->rx_data保存最近一次匹配帧。 */
}

CAN_Init_Config_s can_config = {
    .rx_id = 0x0100U,
    .callback = Device_CAN_Rx_Callback,
    .owner_id = &device_instance,
};

CANInstance* can_instance = CAN_Register(&can_config);
if (can_instance == NULL)
{
    /* 配置无效、ID重复、实例池耗尽或硬件初始化失败。 */
}
```

注册约束：

- `rx_id` 范围为 `0..0x1FFFFFFF`。
- 同一个扩展接收 ID 只能注册一次。
- 静态实例池容量为 2，池耗尽时返回空指针。
- `callback` 和 `owner_id` 允许为空。
- 实例由 BSP 静态池持有，无注销接口，注册成功后在系统生命周期内有效。

## 5. 发送接口

```c
const uint8_t data[5] = {0xF3U, 0xABU, 0x01U, 0x00U, 0x6BU};
CAN_Status_e status = CAN_Send_Ext(can_instance, 0x0100U, data, 5U);
```

`CAN_Send_Ext()` 只发送经典 CAN 扩展数据帧，数据长度范围为 1..8 字节。返回值含义：

| 返回值 | 含义 |
| --- | --- |
| `CAN_STATUS_OK` | 帧已经成功写入发送缓冲区并提交发送请求，不代表已经收到总线 ACK |
| `CAN_STATUS_ERROR` | 底层提交发送请求失败 |
| `CAN_STATUS_TIMEOUT` | 上一帧长期占用 TX Buffer 0，等待空闲超时 |
| `CAN_STATUS_INVALID_PARAM` | 实例、数据指针、ID或数据长度无效，或CAN硬件尚未初始化 |

当前启用 CAN 协议自动重发。总线上没有其他主动节点时，逻辑分析仪不会产生 ACK，首帧会保持 Pending 并自动重发；后续发送调用可能返回 `CAN_STATUS_TIMEOUT`，发送错误计数也会升高。这不等同于帧未产生物理波形。

发送接口使用单个专用 TX Buffer，当前未提供任务间互斥保护。多个任务不得并发调用，业务层应从同一发送任务串行下发命令。

## 6. 接收与回调

所有非匹配扩展数据帧进入 RX FIFO0，BSP 在 CANFD0 中断中读取帧，并按注册实例的 `rx_id` 进行软件分发。

匹配成功后更新：

- `rx_header.id`：最近一次匹配帧的29位扩展 ID。
- `rx_header.dlc`：最近一次匹配帧的数据长度。
- `rx_data[8]`：最近一次匹配帧的数据。
- `rx_tick`：扩展后的接收时间戳，在当前 1 Mbps 配置下单位为 us。

随后在 CANFD0 中断上下文调用注册回调。回调中禁止阻塞、延时、动态分配内存或调用非中断安全接口；需要复杂处理时，应只保存状态或通知上层任务。

## 7. 诊断状态

`CAN_Get_Diagnostics()` 返回调用时刻的控制器诊断快照：

| 字段 | 含义 |
| --- | --- |
| `last_interrupt_status` | 最近一次 MCAN 协议中断状态 |
| `rx_fifo_lost_count` | RX FIFO0 消息丢失累计次数 |
| `tx_error_count` | 发送错误计数 |
| `rx_error_count` | 接收错误计数 |
| `error_passive` | 非0表示错误被动状态 |
| `warning_status` | 非0表示错误计数达到警告阈值 |
| `bus_off` | 非0表示进入 Bus-Off |
| `last_error_code` | 最近一次经典 CAN 协议错误码 |

当前没有实现 Bus-Off 自动恢复或发送请求主动取消。业务层发现错误状态后应停止继续下发，并在独立测试确认恢复策略后再补充相应接口。

## 8. 当前验证状态

已经完成：

- CANFD0 消息 RAM、位时序、TX Buffer、RX FIFO0、中断和回调的100帧内部回环测试，用户已确认阶段一通过。
- 正常模式下，PA26经TJA1044T产生1 Mbps经典CAN扩展帧物理波形。
- 逻辑分析仪已解码出测试数据 `F3 AB 01 00 6B`。

尚未完成：

- 主控与外部主动 CAN 节点之间的 ACK 验证。
- 外部节点向主控发送帧后的 RX FIFO0、回调和数据内容验证。
- StepMotor module 对当前 BSP 接口的适配、编译和真实电机收发测试。
- Bus-Off恢复、多任务并发发送以及长期总线压力测试。

因此，当前只能确认 CAN BSP 的内部链路和物理发送波形，不能宣称完整外部收发或步进电机通信已经通过。

## 9. 移植说明

移植到其他 MCU 或开发板时，应重新实现或核对：

- `bsp_can.c` 中的外设实例、引脚复用、时钟源、中断号和消息 RAM 布局。
- 目标 CAN 时钟对应的 1 Mbps 位时序。
- 收发器供电、使能/Standby控制和终端电阻。
- 厂商驱动返回值、中断清除方式和接收时间戳单位。

只要继续提供 `CAN_Register()`、`CAN_Send_Ext()` 和相同的实例/回调语义，`module` 与 `application` 不应包含 MSPM0 或 TI DriverLib 依赖。
