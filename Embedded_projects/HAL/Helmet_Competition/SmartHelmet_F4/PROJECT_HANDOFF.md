# SmartHelmet_F4 工程交接说明

这份文件用于让新的 Codex/API 账号快速接手当前智能头盔验证工程。新账号开始工作前，优先阅读本文件，然后再读源码。

## 1. 当前工程位置

工程目录：

`D:\Mycodes\Embedded_projects\HAL\SmartHelmet_F4\SmartHelmet_F4`

当前阶段是验证阶段，主控暂时使用 `STM32F407ZGT6`。后续目标主控是 `STM32G474RET6`。

开发方式：

- CubeMX 图形化配置外设。
- STM32 HAL 库函数编程。
- CMake 工程。

## 2. 外部资料和驱动位置

用户此前提供或提到过这些资料，后续接手时要优先参考：

- `D:\0_学习资料\元器件手册\LSM6DSO_数据手册_Rev3.pdf`
- `D:\0_学习资料\元器件手册\lsm6dso官方详细使用说明中文版.pdf`
- `D:\0_学习资料\元器件手册\嵌赛开发板(STM32G474)用户手册.pdf`
- 用户此前还发过原理图/硬件连接相关资料。若新账号看不到旧对话附件，应让用户重新上传或指明原理图路径，再核对电源、I2C 上拉、INT 引脚、电平和 LED 驱动方式。
- LSM6DSO 官方 C 驱动例程：
  `D:\Mycodes\Embedded_projects\HAL\SmartHelmet_F4\LSM6DSO官方驱动文件\STMems_Standard_C_drivers\lsm6dso_STdC`

官方例程中尤其值得参考：

- `examples\lsm6dso_read_data_polling.c`
- `examples\lsm6dso_free_fall.c`
- `examples\lsm6dso_wake_up.c`
- `examples\lsm6dso_tilt.c`
- `examples\lsm6dso_orientation.c`
- `examples\lsm6dso_fsm.c`
- `examples\lsm6dso_fifo.c`

## 3. 当前硬件连接

当前验证板：

- MCU：`STM32F407ZGT6`
- IMU：`LSM6DSO`
- 左转向灯：`PD12`，CubeMX 标签 `LED_LEFT`
- 右转向灯：`PD13`，CubeMX 标签 `LED_RIGHT`
- 跌倒判断灯：`PD14`，CubeMX 标签 `LED_FALL`
- LSM6DSO INT1：`PE2 / EXTI2`
- LSM6DSO INT2：`PE3 / EXTI3`
- I2C1：
  - `PB8 -> SCL`
  - `PB9 -> SDA`
  - 当前为 Fast Mode，约 `400kHz`
- USART1：
  - `PA9 -> TX`
  - `PA10 -> RX`
  - `115200 8N1`
  - TX 使用 DMA
- TIM6：
  - 配置为 `10ms` 周期中断

## 4. CubeMX 当前关键配置

当前 `.ioc` 文件是：

`SmartHelmet_F4.ioc`

关键配置：

- `SYSCLK = 168MHz`
- 时钟源当前为外部 HSE，经 PLL 到 168MHz。
- `TIM6.Prescaler = 8399`
- `TIM6.Period = 99`
- 因为 APB1 定时器时钟为 84MHz，所以 TIM6 周期为 10ms。
- `USART1.BaudRate = 115200`
- `USART1_TX DMA = DMA2_Stream7`
- `DMA2_Stream7_IRQn` 已使能。
- `USART1_IRQn` 已使能。
- `EXTI2_IRQn` 已使能，用于 LSM6DSO INT1。
- `EXTI3_IRQn` 已使能，用于 LSM6DSO INT2。
- `TIM6_DAC_IRQn` 已使能。

重要提醒：

- CubeMX 重新生成代码后，必须检查 `main.c` 里的 `USER CODE` 区域是否仍然调用：
  - `HAL_TIM_Base_Start_IT(&htim6);`
  - `HelmetApp_Init(&hi2c1, &huart1);`
  - `HelmetApp_Task();`
  - `HAL_TIM_PeriodElapsedCallback()` 里是否调用 `HelmetApp_OnTick10ms();`
- 如果串口乱码，优先检查时钟树和晶振参数。此前用户改成 HSI 内部晶振 168MHz 后串口恢复正常，说明当时 HSE 参数或实际外部晶振频率不匹配，导致 USART 分频算错。

## 5. 绝对不能弄错的 IMU 坐标系

这是本工程最容易出错的地方。

当前头盔真实安装坐标约定：

- `X` 轴：向右为正。
- `Y` 轴：向上为正。
- `Z` 轴：向后为正。

用户强调：左右转向灯检测的是“水平方向扭头”，不是歪头。

也就是说：

- 左右转向灯应使用绕竖直 `Y` 轴的水平转头信息。
- 不能把左右灯写成 roll/歪头检测。
- 不能把低头、仰头、左右歪头混进转向灯逻辑。

代码里目前由 `imu_service.c` 统一处理安装坐标映射。若以后 IMU 实物贴装方向改变，应优先改 `ApplyMountTransform()`，不要到处改业务逻辑。

## 6. 当前源码分层

主要文件：

- `Core/Src/main.c`
  - CubeMX 主入口。
  - 只做外设初始化、启动 TIM6、初始化应用层、循环调用应用任务。
- `Core/Src/bsp_lsm6dso.c`
  - LSM6DSO 底层寄存器和 I2C 读写。
  - 负责 WHO_AM_I、加速度/陀螺仪采样、free-fall 配置。
- `Core/Src/imu_service.c`
  - IMU 服务层。
  - 负责坐标映射、pitch/roll/yaw_rate 计算、gyro Y 零偏校准和简单滤波。
- `Core/Src/helmet_app.c`
  - 头盔应用层。
  - 负责左右转向灯、姿势不正、跌倒检测、串口调试输出。
- `Core/Inc/*.h`
  - 对应模块接口。
- `CMakeLists.txt`
  - CMake 构建文件，新增 `.c` 文件时要加入。

注意：部分源码中文注释在某些终端里可能显示乱码，通常是编码/终端显示问题，不一定是源码逻辑坏了。新账号接手时若要大改注释，建议统一保存为 UTF-8。

## 7. 当前已经完成的功能

已经完成或正在验证的功能：

- I2C 读取 LSM6DSO `WHO_AM_I`，正常值应为 `0x6C`。
- 串口打印加速度、陀螺仪、姿态和状态机信息。
- 使用当前安装坐标系输出姿态数据。
- 使用 gyro Y 做水平扭头相关判断。
- 左右转向灯：
  - 左转头亮左灯。
  - 右转头亮右灯。
  - 回正灭灯。
  - 用户已反馈目前偏头亮灭灯和姿态不正检测已完成。
- 姿势不正检测：
  - 只检测前后幅度。
  - 触发后左右两个灯一起亮。
  - 回正后熄灭。
- free-fall 硬件检测：
  - LSM6DSO 检测 free-fall。
  - INT2 输出到 `PE3 / EXTI3`。
  - STM32 中断回调置位 `free_fall_detected`。
- 跌倒检测当前思路：
  - 先检测 free-fall。
  - 再进入 3 秒碰撞等待窗口。
  - 窗口内如果 `acc_norm > 2.5g`，认为跌倒确认。
  - 确认后点亮 `PD14`。

## 8. 当前跌倒检测流程

用户要求的跌倒检测流程是：

1. LSM6DSO 检测到失重。
2. INT2 输出中断。
3. STM32 收到中断，置 `free_fall_detected`。
4. 主循环看到 `free_fall_detected`。
5. 进入 `FALL_WAIT_IMPACT`。
6. 3 秒内持续读取 `acc_norm`。
7. 如果 `acc_norm > 2.5g`。
8. 进入 `FALL_CONFIRMED`。
9. 点亮 `PD14`。
10. 如果 3 秒内没有冲击，回到 `FALL_IDLE`。

当前 `helmet_app.c` 中有 `FallState`：

- `FALL_IDLE`
- `FALL_WAIT_IMPACT`
- `FALL_CONFIRMED`

当前参数：

- `FALL_IMPACT_WINDOW_MS = 3000U`
- `FALL_IMPACT_THRESHOLD_G = 2.5f`

重要代码风险：

- `HAL_GPIO_EXTI_Callback()` 当前在收到 INT2 后会直接把 `PD14` 点亮，用作最快硬件反馈。
- 这和“只有碰撞确认后才点亮 PD14”的严格流程略有冲突。
- 如果用户下一步要求严格按流程，应该删掉中断回调里直接点亮 `PD14` 的语句，只保留：
  `free_fall_detected = true;`

## 9. LSM6DSO free-fall 配置要点

`bsp_lsm6dso.c` 当前做了这些关键配置：

- `CTRL3_C`
  - `BDU = 1`
  - `IF_INC = 1`
- `CTRL1_XL`
  - 加速度计约 `208Hz`
  - 量程 `+/-4g`
- `CTRL2_G`
  - 陀螺仪约 `208Hz`
  - 量程 `+/-500dps`
- `TAP_CFG0.lir = 1`
  - 让中断锁存，避免 MCU 没来得及响应时脉冲丢失。
- `FREE_FALL`
  - 设置 free-fall 阈值和持续时间。
- `MD2_CFG.int2_ff = 1`
  - 将 free-fall 路由到 INT2。
- `TAP_CFG2.interrupts_enable = 1`
  - 这是非常容易遗漏的总开关。

如果 free-fall 仍不触发，应重点查：

- INT2 是否真的接到 `PE3`。
- `PE3` 是否配置为 GPIO_EXTI3。
- EXTI 触发边沿是否与 LSM6DSO INT 输出极性匹配。
- `TAP_CFG2.interrupts_enable` 是否写入成功。
- `MD2_CFG.int2_ff` 是否写入成功。
- `ALL_INT_SRC.ff_ia` 是否能轮询读到。
- 测试方法是否真的产生了短时接近 0g 的失重。手拿着快速向下移动通常不等于自由落体，可能不会触发。

## 10. 串口和 DMA 现状

串口使用 USART1 + DMA 非阻塞输出。

启动提示一般会打印：

`BOOT UART DMA TEST 115200 8N1`

DMA 发送逻辑：

- `tx_dma_buffer[512]` 是全局静态缓冲区。
- `uart_tx_busy` 表示 DMA 是否正在发送。
- 若 DMA 忙，新日志会被丢弃，这是有意设计，避免主循环阻塞。
- `HAL_UART_TxCpltCallback()` 里清除 `uart_tx_busy`。
- `HAL_UART_ErrorCallback()` 里也清除 `uart_tx_busy`。

如果串口不发：

- 先查 USART1 TX/RX 引脚。
- 查 CH340 上位机波特率是否为 `115200 8N1`。
- 查 `DMA2_Stream7_IRQHandler()` 是否调用 `HAL_DMA_IRQHandler(&hdma_usart1_tx)`。
- 查 `USART1_IRQHandler()` 是否调用 `HAL_UART_IRQHandler(&huart1)`。
- 查 `HAL_UART_TxCpltCallback()` 是否存在且能清 busy。
- 查时钟树，尤其是 HSE 外部晶振实际频率和 CubeMX 填写值是否一致。

## 11. 当前算法理解

### 左右转向灯

用户最终想要的是：

- 头盔左转头时迅速亮左灯。
- 回正时迅速灭灯。
- 如果直接从左转到右，也要经历：
  - 左灯亮
  - 都不亮
  - 右灯亮
- 不要在还没回正时直接从左灯跳到右灯。
- 不要频闪。
- 不要把功能写成歪头检测。

当前实现采用 gyro Y 角速度积分出短时 `yaw_angle_deg`，再用阈值和状态机控制灯。

由于 LSM6DSO 没有磁力计，yaw 角不能长期绝对稳定，只能做短时相对角。长时间漂移是物理限制，不是单纯代码问题。若以后要绝对朝向，需要加入磁力计、视觉、UWB、编码器或其他外部参考。

### 姿势不正

姿势不正只看前后幅度，用 `pitch_fwd_deg` 判断。触发后左右灯一起亮，回正后熄灭。

### 跌倒检测

当前是 free-fall + impact 两段式。

后续更可靠的跌倒检测可以加入第三段：

- impact 后检测一段静止或异常姿态。
- 例如 1 到 2 秒内角速度很小，并且姿态角明显异常，再确认跌倒。

但用户当前明确要求暂时按 free-fall + 3 秒内碰撞方案做。

## 12. 新账号接手时建议第一步做什么

建议新账号先执行：

```powershell
cd D:\Mycodes\Embedded_projects\HAL\SmartHelmet_F4\SmartHelmet_F4
cmake --build build/Debug
```

如果构建失败，先看是不是中文注释编码或 CubeMX 重新生成导致的 `USER CODE` 区缺失。

然后检查：

- `Core/Src/main.c`
- `Core/Src/helmet_app.c`
- `Core/Src/bsp_lsm6dso.c`
- `Core/Src/imu_service.c`
- `Core/Inc/main.h`
- `SmartHelmet_F4.ioc`

不要先大规模重构。当前工程是验证阶段，用户更需要稳定可观察、容易调参、容易教学理解的代码。

## 13. 给新账号的接手提示词

如果用户切换账号，可以把下面这段直接发给新账号：

> 请先阅读工程根目录的 `PROJECT_HANDOFF.md`。当前工程路径是 `D:\Mycodes\Embedded_projects\HAL\SmartHelmet_F4\SmartHelmet_F4`。这是 STM32F407ZGT6 + LSM6DSO 的智能头盔验证工程，CubeMX + HAL + CMake。注意 IMU 当前真实坐标系是 `X 向右、Y 向上、Z 向后`，左右转向灯检测的是绕 Y 轴的水平扭头，不是歪头。当前已经完成左右转向灯、姿势不正、free-fall + impact 跌倒检测雏形。继续工作前先检查 `main.c`、`helmet_app.c`、`bsp_lsm6dso.c`、`imu_service.c` 和 `.ioc` 配置，不要覆盖 CubeMX 的 USER CODE 区。

## 14. 当前待办和注意事项

短期待办：

- 构建一次确认当前工程是否通过。
- 如果用户要求严格跌倒流程，移除 EXTI 中断里直接点亮 `PD14` 的代码。
- 实机观察串口中的 `acc_norm` 和 `fall_state`：
  - `0 = FALL_IDLE`
  - `1 = FALL_WAIT_IMPACT`
  - `2 = FALL_CONFIRMED`
- 根据实测调：
  - `FALL_IMPACT_THRESHOLD_G`
  - `FALL_IMPACT_WINDOW_MS`
  - LSM6DSO free-fall 阈值和持续时间。
- 若后续要更可靠，加入 impact 后静止/姿态确认。

重要注意：

- 当前验证项目所在 Git 仓库可能包含很多无关工程的修改，不要随便 `git reset --hard`，也不要清理不相关文件。
- 修改代码时只动本工程目录下的文件。
- 用户是新手，解释要面向操作和原因，不要只给结论。
