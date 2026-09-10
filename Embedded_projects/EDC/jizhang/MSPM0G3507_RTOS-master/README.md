# MSPM0G3507 RTOS 通用小车工程

本工程是一个基于 TI MSPM0G3507 的电赛小车通用固件框架，已移植 FreeRTOS，面向底盘、云台以及底盘云台混合系统复用。工程重点不是把某一辆车的业务写死，而是把外设、协议、算法和应用任务拆成清晰层级，方便后续按比赛题目快速组合。

当前工程已经逐步补齐了 GPIO、ADC、UART、CAN、SPI、全局时间戳、消息中心、步进电机、八路灰度、ICM45686、IMU 预处理、静态倾角、四元数 EKF、通用 Kalman Filter 和 PID 等模块。部分模块已有独立板上测试入口，提交记录中也保留了对应阶段的测试结论。

## 工程定位

本工程适用于：

- 单独作为小车底盘工程，组合灰度、编码器、CAN 电机、PID 和任务调度。
- 单独作为云台工程，组合步进电机、IMU、姿态解算、CAN 通信和闭环控制。
- 作为底盘与云台混合工程，在同一个 FreeRTOS 工程中拆分不同任务周期和优先级。
- 作为 MSPM0G3507 项目的通用模板，在 `application/` 下替换业务逻辑，在 `module/` 下复用算法和设备抽象。

工程遵循三层结构：

```text
application -> module -> bsp -> 芯片 SDK / 底层驱动
```

`application/` 负责项目业务，`module/` 负责可复用设备和算法，`bsp/` 负责板级外设和芯片差异。

## 当前能力总览

### BSP 层

| 模块 | 路径 | 能力 | 当前状态 |
| --- | --- | --- | --- |
| UART | `bsp/uart/` | 多 UART 注册、接收环形缓冲、缓冲发送、清空接收区 | 已实现，早期 IMU 串口通信使用 |
| RTOS | `bsp/rtos/` | 判断调度器状态、临界区封装、毫秒延时适配 | 已实现，消息中心和任务中使用 |
| GPIO | `bsp/gpio/` | GPIO 实例注册、输出电平写入 | 已实现，LED 调试任务使用 |
| ADC | `bsp/adc/` | ADC 实例注册、单次读取、均值读取 | 已实现，带 application 测试入口 |
| CAN | `bsp/can/` | CAN 实例注册、29 位扩展帧发送、接收回调、诊断信息 | 已实现，提交记录包含回环和基本测试 |
| SPI | `bsp/spi/` | 多 SPI 设备实例、8/16 位全双工事务、片选管理 | 已实现，提交记录标记测试通过 |
| Time | `bsp/time/` | TIM12 全局微秒时间戳 | 已实现，提交记录记录 10 分钟误差约 50 ms |

当前仓库尚未看到独立 `bsp/iic/`、`bsp/pwm/` 目录。若后续补齐 IIC、PWM 或其他外设，应继续放在 `bsp/`，并先通过最小板上测试。

### Module 层

| 模块 | 路径 | 能力 | 当前状态 |
| --- | --- | --- | --- |
| 消息中心 | `module/message_center/` | 最新值发布订阅、发布者/订阅者注册、注册表冻结、未消费最新消息读取 | 已实现，提交记录标记测试通过 |
| 步进电机公共层 | `module/motor/stepmotor/` | 静态实例池、CAN 绑定、统一控制命令、反馈状态缓存、协议分发 | 已实现 |
| Emm_V5 步进协议 | `module/motor/stepmotor/Emm_V5/` | Emm_V5 固件协议组帧 | 已实现 |
| ZDT_X42_V2 步进协议 | `module/motor/stepmotor/X42_V2/` | ZDT_X42_V2 固件协议组帧 | 已实现 |
| PID | `module/algorithm/pid/` | PID 初始化、复位、计算、积分/输出限幅和优化标志 | 已移植 |
| Kalman Filter | `module/algorithm/kalman/` | 固定容量矩阵、预测/更新框架、回调扩展点 | 已适配 |
| QuaternionEKF | `module/algorithm/kalman/QuaternionEKF.*` | 六轴 IMU 四元数 EKF、欧拉角输出、置信度和错误计数 | 已适配，提交记录标记效果较好 |
| ICM45686 | `module/imu/icm45686/` | SPI 轮询驱动、六轴与温度读取、初始化和通信诊断 | 已实现，提交记录标记基本通信和正常使用 |
| IMU 预处理 | `module/imu/imu_preprocess/` | 坐标轴映射、角速度零偏校准、单位换算、预处理输出 | 已实现 |
| IMU 静态倾角 | `module/imu/imu_attitude/` | 使用机体系加速度计算静态 Roll/Pitch | 已实现 |
| IMU 串口通信 | `module/imu/imu_uart_comm/` | 旧 IMU 串口 yaw 协议解析、CRC 统计、调试期数据读取 | 已实现，偏调试链路 |
| GS08RA 灰度 | `module/gs08ra/` | 八通道 ADC 扫描读取 | 已实现，提交记录标记测试通过 |

当前仓库尚未看到视觉上位机通信协议和光流模块的落盘代码。README 不把它们声明为已实现能力；后续新增时建议分别放入 `module/vision/`、`module/optic_flow/` 或更贴合现有命名的目录。

### Application 层

| 模块 | 路径 | 能力 | 当前状态 |
| --- | --- | --- | --- |
| 机器人入口 | `application/robot.c/.h` | 初始化消息中心、IMU 串口调试链、ICM45686 测试链、全局时间戳、CAN 测试链和 RTOS 任务 | 已实现 |
| RTOS 任务 | `application/robot_task.c/.h` | LED、Motor Control、INS、Robot、Vision、Deamon 任务创建和周期调度 | 已实现 |
| ADC 测试 | `application/test/robot_adc_test.*` | BSP ADC 调试期测试入口 | 已实现 |
| CAN 测试 | `application/test/robot_can_test.*` | BSP CAN 外部总线发送测试入口 | 已实现 |
| GS08RA 测试 | `application/test/robot_gs08ra_test.*` | GS08RA 连续扫描和基准捕获测试入口 | 已实现，当前任务注释中提示因测试引脚冲突暂时停用 |
| ICM45686 测试 | `application/test/robot_icm45686_test.*` | ICM45686 轮询、预处理、EKF 更新和 INS 周期统计观察 | 已实现 |
| SPI 测试 | `application/test/robot_spi_test.*` | BSP SPI 多实例交替访问测试入口 | 已实现 |
| Time 测试 | `application/test/robot_time_test.*` | 全局时间戳调试期测试入口 | 已实现 |

`Vision_Task` 目前是应用任务框架中的预留任务，当前仓库尚未看到视觉协议 module 与完整业务代码。

## 目录结构

```text
.
├── application/                 # 应用层：初始化入口、RTOS 任务、板上测试入口
│   └── test/                    # 调试期/阶段性板上测试入口
├── bsp/                         # 板级支持层：外设实例、引脚和芯片差异
│   ├── adc/
│   ├── can/
│   ├── gpio/
│   ├── rtos/
│   ├── spi/
│   ├── time/
│   └── uart/
├── module/                      # 可复用模块层：设备、协议、算法和控制器
│   ├── algorithm/
│   │   ├── kalman/
│   │   └── pid/
│   ├── gs08ra/
│   ├── imu/
│   │   ├── icm45686/
│   │   ├── imu_attitude/
│   │   ├── imu_preprocess/
│   │   └── imu_uart_comm/
│   ├── message_center/
│   └── motor/
├── Core/                        # 工程入口、中断、FreeRTOSConfig 等
├── Device/                      # MSPM0G3507 启动文件、链接脚本、SysConfig 输出
├── Drivers/                     # TI DriverLib、CMSIS、SeekFree 库
├── Middlewares/                 # FreeRTOS
├── cmake/                       # arm-none-eabi-gcc 工具链配置
├── CMakeLists.txt               # CMake 构建入口
├── AGENTS.md                    # Agent 开发规则
└── README.md                    # 工程说明
```

## 构建方式

工程使用 CMake 和 `arm-none-eabi-gcc` 构建。固件目标名为：

```text
mspm0g3507_firmware
```

常用命令：

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
```

构建后会生成：

- `mspm0g3507_firmware.elf`
- `mspm0g3507_firmware.hex`
- `mspm0g3507_firmware.bin`
- `mspm0g3507_firmware.map`

根 `CMakeLists.txt` 会递归收集 `application/`、`module/`、`bsp/` 下的源码和头文件目录。因此在这三个目录中新增用户代码后，通常不需要手动修改根 CMake 文件。

## 运行与任务框架

应用入口在 `Robot_Init()`：

```text
Robot_Init()
    -> MessageCenter_Init()
    -> 初始化当前启用的调试期测试链
    -> MessageCenter_Freeze_Registry()
    -> OSTask_Init()
```

当前 RTOS 任务框架：

| 任务 | 周期 | 当前用途 |
| --- | --- | --- |
| LED_Task | 约 500 ms 翻转节奏 | GPIO/调度运行观察 |
| Motor_Control_Task | 2 ms | 电机控制任务框架 |
| INS_Task | 2 ms | ICM45686 轮询、IMU 预处理、QuaternionEKF 更新和周期统计 |
| Robot_Task | 2 ms | IMU 串口调试链、CAN 测试更新 |
| Vision_Task | 10 ms | 视觉任务预留框架 |
| Deamon_Task | 100 ms | 后台守护任务预留框架 |

任务创建结果可通过 `OSTask_Get_Create_Flags()` 观察。

## 已验证记录

根据当前 git 提交记录，以下阶段已经有明确测试结论：

| 提交摘要 | 结论 |
| --- | --- |
| `添加adc，bsp` | 新增 ADC BSP 和测试入口 |
| `添加gpio，bsp` | 新增 GPIO BSP |
| `添加module，motor` | 新增步进电机 module |
| `pid与kalman filter移植但暂未适配` | PID 和 Kalman 初次移植，提交信息标注当时尚未适配 |
| `以TIM12替代DWT外设进行全局时间戳，经测试十分钟误差在50ms左右` | 全局时间戳经过长时间误差测试 |
| `can回环模式测试通过` | CAN 回环测试通过 |
| `新增消息中心，已通过测试` | 消息中心测试通过 |
| `can测试基本通过` | CAN 基本测试通过 |
| `灰度传感器测试通过` | GS08RA 灰度测试通过 |
| `spi_bsp测试通过` | SPI BSP 测试通过 |
| `icm45686基本通信测试通过` | ICM45686 基本通信测试通过 |
| `icm45686能够正常使用` | ICM45686 轮询链路可用 |
| `kalman filter成功适配，效果还不错` | Kalman/QuaternionEKF 适配完成并有正向效果反馈 |

硬件测试结论以实际提交记录和测试者反馈为准。后续 README 中新增“已通过”状态时，应先完成对应板上验证。

## 开发流程

新增功能按以下顺序推进：

1. 明确当前阶段边界：`bsp`、`module` 或 `application`。
2. 定义最小可验证测试用例，并确认输入、观察方式和通过标准。
3. 在 `application/test/` 或对应应用入口中放置当前阶段测试入口。
4. 完成能让测试通过的最小实现。
5. 编译并执行 Agent 能完成的静态检查。
6. 给出烧录、操作和观察步骤。
7. 由用户完成板上测试并反馈结果。
8. 前一阶段通过后，再进入下一层。

示例：新增一个 IIC 设备驱动时，应先实现并验证 `bsp/iic/` 的通信能力，再在 `module/` 中实现设备协议，最后由 `application/` 周期任务组合使用。

## 移植说明

移植到其他 MSPM0G3507 开发板时，通常需要重新确认：

- `Device/ti_msp_dl_config.*` 中的 SysConfig 外设配置。
- `bsp/` 中的引脚、外设实例、中断号、定时器、CAN 控制器、SPI 片选和 ADC 通道。
- `application/test/` 中的测试接线说明和观察变量。

移植到其他 MCU 时，通常需要重写：

- 启动文件、链接脚本和工具链配置。
- 芯片 SDK / DriverLib 适配。
- `bsp/` 中直接依赖芯片、寄存器或厂商库的实现。

通常可以保留：

- `module/message_center/`
- `module/algorithm/pid/`
- `module/algorithm/kalman/`
- 不直接依赖具体芯片外设的 IMU 预处理、姿态解算、步进协议组帧和上层业务框架。

## 编码规范

本工程遵循 `AGENTS.md`：

- 先确认测试用例，再实现代码。
- 依赖方向保持 `application -> module -> bsp`。
- 芯片、引脚、外设实例和厂商 SDK 差异收敛到 `bsp/`。
- `module/` 不直接包含或调用 MSPM0、TI DriverLib、具体寄存器或具体引脚。
- 公开接口使用标准 C 类型和显式枚举。
- 注释统一使用中文 Doxygen 风格。
- 调试期接口、结构体、变量、宏和成员必须明确标注“调试期”。
- C 代码采用“配置单 + 运行实例 + 公开方法 + 私有静态函数”的 C-OOP 风格。
- 优先使用静态内存，避免无必要的动态内存分配。

## 后续建议

建议按当前工程进度继续推进：

1. 补齐独立 IIC、PWM BSP，并建立最小板上测试。
2. 整理视觉上位机通信协议和光流 module，接入 `Vision_Task`。
3. 将 GS08RA 测试从“因引脚冲突暂时停用”状态恢复为可选启用。
4. 为步进电机建立 application 级云台测试入口，验证 Emm_V5 与 ZDT_X42_V2 实际电机动作。
5. 将 ICM45686 + 预处理 + QuaternionEKF 链路从调试期测试入口收敛为正式 INS module/application 接口。
6. 为 PID、Kalman、消息中心保留可重复运行的最小测试说明。

