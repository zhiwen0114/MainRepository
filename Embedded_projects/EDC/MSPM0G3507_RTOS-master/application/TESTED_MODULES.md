# 已通过真实硬件测试的模块清单

本文件只记录用户已经在真实硬件上测试通过并明确收敛的用例。每个条目描述的是其明确写出的测试边界，不表示关联模块的全部功能、全部参数组合或其他使用方式均已通过。

## BSP_ADC_B25_12Bit_HighLow_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 用户明确反馈 BSP ADC 能按约定标准完成并确认通过；原始板测日期未注明。2026-07-25 用户再次确认 ADC 测试可以收敛并要求登记。
- **真实硬件对象和关键参数：** MSPM0G3507 的 `ADC0_CH4_B25`，12 位分辨率，输出范围 `0..4095`；单次采样和 5 次均值采样。
- **测试输入或操作步骤：** 将 B25 分别安全连接至 GND 和 3.3 V，读取单次 ADC 值和均值 ADC 值，并重复切换确认稳定性。
- **观察方式：** 调试器观察独立 ADC 调试期状态变量。
- **实际结果：** 用户确认接 GND 和 3.3 V 时均达到约定阈值；原始记录未保留两端的具体读数。
- **通过标准：** GND 读数不大于 80，3.3 V 读数不小于 4000。
- **覆盖范围：** 覆盖 `BSP_ADC_Register`、`BSP_ADC_Read`、`BSP_ADC_Read_Mean`，以及 B25 上 ADC0 通道4的12位采样能力。
- **关联调用链：** `application` 独立 ADC 调试入口 -> `bsp/adc` -> 逐飞 ADC 底层驱动。
- **对应代码：** `bsp/adc/bsp_adc.c`、`bsp/adc/bsp_adc.h`。
- **边界与限制：** 未覆盖其他 ADC 引脚、其他分辨率、多 ADC 实例并发、DMA、连续转换及不同参考电压。
- **调试期代码清理：** `application/test/robot_adc_test.c`、`application/test/robot_adc_test.h` 及其主流程引用已于 2026-07-25 删除；正式 `bsp/adc` 保留。

## BSP_GPIO_GS08RA_Select_Pin_Toggle_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 用户使用 LED 和逻辑分析仪完成板上测试并确认 GPIO 通过；原始板测日期未注明。测试中曾发现板卡未插稳，重新插稳后输出恢复正常。
- **真实硬件对象和关键参数：** GS08RA 选择线 `S0=B24`、`S1=B20`、`S2=A14`，普通推挽输出，高低电平切换；逻辑分析阶段按约 4 s 间隔翻转观察。
- **测试输入或操作步骤：** 分别驱动三根 GPIO 输出高低电平，通过 LED 初步观察，再使用逻辑分析仪确认周期性翻转。
- **观察方式：** LED 亮灭和逻辑分析仪数字波形。
- **实际结果：** 板卡重新插稳后，B24、B20、A14 均能输出并完成高低电平翻转。
- **通过标准：** 三根引脚均出现与程序操作一致的稳定高低电平，不存在固定无输出的选择线。
- **覆盖范围：** 覆盖 BSP GPIO 实例注册和普通推挽输出写入能力，以及三个实际选择线引脚。
- **关联调用链：** `application` GPIO 调试任务 -> `bsp/gpio` -> 逐飞 GPIO 底层驱动。
- **对应代码：** `bsp/gpio/bsp_gpio.c`、`bsp/gpio/bsp_gpio.h`。
- **边界与限制：** 未覆盖 GPIO 输入、上下拉、开漏输出、中断、其他引脚及高频翻转时序；A14 存在板级复用电路，后续改动复用配置时需重新验证。
- **调试期代码清理：** 原选择线慢速翻转测试已不作为 GS08RA 正式运行逻辑；当前 GPIO BSP 正式接口保留。

## GS08RA_8Channel_Scan_And_Mapping_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 用户完成黑白表面和逐路遮挡测试后明确回复 GS08RA module 可以通过；原始板测日期未注明。
- **真实硬件对象和关键参数：** 单个 GS08RA 八路灰度传感器；`S0=B24`、`S1=B20`、`S2=A14`、`OUT=ADC0_CH4_B25`；12 位 ADC；每通道 5 次均值；输出采用 `4095 - ADC均值`。
- **测试输入或操作步骤：** 先记录整体黑色和整体白色读数，再按 `1`、`12`、`123`、`1234` 以及 `8`、`78`、`678`、`5678` 的顺序累计遮挡物理探头。
- **观察方式：** 调试器观察 `latest_values[8]`，对比黑白读数并核对遮挡位置对应的数组下标。
- **实际结果：**
  - 黑色：`[262, 306, 304, 311, 325, 296, 308, 276]`
  - 白色：`[1578, 1856, 1982, 2068, 2153, 1914, 1901, 1628]`
  - 白减黑：`[1316, 1550, 1678, 1757, 1828, 1618, 1593, 1352]`
  - 物理探头 `1..8` 对应数组下标 `[0]..[7]`；重新插稳板卡后不再出现固定成对重复通道。
- **通过标准：** 每路白色值减黑色值不小于 300；八路能够分别选通；物理探头与数组顺序一致。
- **覆盖范围：** 覆盖三位模拟选择器寻址、八通道同步扫描、BSP GPIO 写入、BSP ADC 五次均值读取、12位反相换算和单实例初始化。
- **关联调用链：** `application/test/robot_gs08ra_test` -> `module/gs08ra` -> `bsp/gpio` + `bsp/adc` -> 逐飞 GPIO/ADC 底层驱动。
- **对应代码：** `module/gs08ra/gs08ra.c`、`module/gs08ra/gs08ra.h`、`bsp/gpio/`、`bsp/adc/`。
- **边界与限制：** 仅验证一个 GS08RA 实例；未验证并发调用、其他选择线接法、其他 ADC 分辨率、环境光极端变化、安装高度变化、标定持久化和循迹位置算法。
- **调试期代码清理：** `application/test/robot_gs08ra_test.*` 仍保留用于历史诊断，但当前 `Robot_Init` 和任务主流程不再调用该入口。

## Application_GS08RA_ContinuousScan_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-19 用户反馈多次测试未发现问题，并提供调试器截图确认连续扫描计数和错误计数。
- **真实硬件对象和关键参数：** 与 module 用例相同的单个 GS08RA；测试版本由 application 任务周期调用 `Robot_GS08RA_Test_Update`，任务配置周期为 2 ms，每次调用同步读取八个通道，每通道 5 次 ADC 均值。
- **测试输入或操作步骤：** 烧录测试版本后连续运行，多次切换黑白表面并观察八路值、扫描状态、成功计数和累计失败计数。
- **观察方式：** 调试器观察 `robot_gs08ra_test_state`。
- **实际结果：** `init_status=0`、`scan_status=0`；截图记录 `scan_count=5850`、`scan_error_count=0`、`min_delta=300`；用户确认多次测试无异常。
- **通过标准：** 初始化和扫描状态均为成功，`scan_count` 持续递增，`scan_error_count` 保持为 0，八路值能够随黑白表面变化。
- **覆盖范围：** 覆盖 application 初始化配置注入、RTOS 任务周期调用、GS08RA module 八路扫描及累计状态观察。
- **关联调用链：** 测试版本 `Robot_Init`/`Robot_Task` -> `application/test/robot_gs08ra_test` -> `module/gs08ra` -> `bsp/gpio` + `bsp/adc`。
- **对应代码：** `application/test/robot_gs08ra_test.c`、`application/test/robot_gs08ra_test.h`、`module/gs08ra/`、`bsp/gpio/`、`bsp/adc/`。
- **边界与限制：** 通过结论只适用于当时的连续扫描测试版本，不代表循迹算法、控制器或当前正式任务链已经通过；2 ms 是任务延时配置，不等同于传感器必然达到 500 Hz 有效更新率。
- **调试期代码清理：** GS08RA 调试文件仍保留，但当前正式初始化和任务主流程已停用其调用。后续接入循迹任务、修改任务周期或改变引脚后，必须重新定义用例并完成硬件复测。

## BSP_SPI0_MultiInstance_SharedBus_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 用户在真实硬件调试器中确认测试完成，截图记录连续 1000 次访问全部正确并同意进入后续 ICM45686 module 阶段；原始板测日期未注明。2026-07-25 用户确认该调试测试可以收敛并要求按规则补录。
- **真实硬件对象和关键参数：** MSPM0G3507 的 SPI0；公共引脚 `SCK=B18`、`MOSI=A14`、`MISO=B19`；ICM45686 使用 `CS=B25`、SPI Mode 0、1 MHz、VDD/VDDIO 3.3 V；模拟屏幕实例使用 `CS=A7`、SPI Mode 3、4 MHz。
- **测试输入或操作步骤：** 注册两份具有相同 SCK/MOSI/MISO、不同 CS/模式/速率的 SPI 实例；每轮先通过模拟屏幕实例发送一个字节，再通过 ICM45686 实例读取 `WHO_AM_I`；累计执行 1000 轮。
- **观察方式：** 调试器观察 SPI 测试状态中的注册状态、传输状态、读取次数、正确次数、错误次数、首次错误位置和最新 `WHO_AM_I`。
- **实际结果：** `read_count=1000`、`correct_count=1000`、`error_count=0`、`latest_who_am_i=0xE9`、`test_complete=1`，未记录到首次错误。
- **通过标准：** 两个实例注册成功；1000 次交替访问均成功；ICM45686 每次返回 `WHO_AM_I=0xE9`；累计错误为 0。
- **覆盖范围：** 覆盖 SPI0 设备注册、按 SCK/MOSI/MISO 判断共享总线、不同 CS 设备隔离、访问前切换 SPI 模式和速率、8 位同步传输以及低有效片选控制。
- **关联调用链：** 已删除的 `application` SPI 多实例测试入口 -> `bsp/spi` -> MSPM0 SPI/GPIO 底层。
- **对应代码：** `bsp/spi/bsp_spi.c`、`bsp/spi/bsp_spi.h`、`bsp/board/bsp_board_config.h`。
- **边界与限制：** 模拟屏幕实例只验证总线配置切换与发送返回状态，不代表任何实际屏幕型号或显示协议通过；未覆盖 DMA、异步传输、中断传输、16 位帧、其他 SPI 控制器、不同公共引脚组合以及真实两个外设同时连接时的电气负载。
- **调试期代码清理：** `application/test/robot_spi_test.c` 和 `application/test/robot_spi_test.h` 已于 2026-07-25 删除；正式通用 `bsp/spi` 和板级 INS SPI 配置保留。

## ICM45686_SPI_Polling_Driver_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 用户在真实 ICM45686 上观察初始化、寄存器回读和连续原始数据后确认结果正确并允许继续姿态处理；原始板测日期未注明。
- **真实硬件对象和关键参数：** ICM45686，VDD/VDDIO 3.3 V；SPI0 `B18/A14/B19/B25`，Mode 0，1 MHz；加速度量程 ±16 g，陀螺仪量程 ±2000 deg/s，低噪声模式 ODR 800 Hz；INT1/INT2 未连接，使用任务轮询。
- **测试输入或操作步骤：** 通过 SPI 注册并复位 ICM45686；校验 `WHO_AM_I`；写入并回读端序、加速度、陀螺仪和电源管理配置；持续轮询14字节温度、加速度和角速度数据；静止放置并手动改变姿态观察数据响应。
- **观察方式：** 调试器观察初始化/更新状态、通信错误计数、`WHO_AM_I`、配置寄存器、14字节原始帧、原始值、物理量换算值及加速度模长。
- **实际结果：** 最终记录 `init_status=0`、`update_status=0`、`communication_error_count=0`、`WHO_AM_I=0xE9`、`ACCEL_CONFIG0=0x16`、`GYRO_CONFIG0=0x16`、`PWR_MGMT0=0x0F`、`SREG_CTRL=0x02`；轮询计数与有效样本计数同步增加，静止加速度模长约为 1 g，角速度接近 0 并能随转动变化。
- **通过标准：** 初始化和连续更新返回成功；身份及关键配置回读一致；通信错误保持为 0；温度、三轴加速度和三轴角速度随实际运动合理变化。
- **覆盖范围：** 覆盖 ICM45686 SPI复位、身份校验、间接寄存器端序配置、量程/ODR/低噪声模式配置、关键寄存器回读验证、14字节轮询读取、大端原始数据解析及物理量换算。
- **关联调用链：** 当时的 `application` ICM45686 调试入口 -> `module/imu/icm45686` -> `bsp/spi` -> MSPM0 SPI/GPIO 底层。
- **对应代码：** `module/imu/icm45686/icm45686.c`、`module/imu/icm45686/icm45686.h`、`module/imu/icm45686/icm45686reg.h`、`bsp/spi/`、`bsp/board/bsp_board_config.h`。
- **边界与限制：** 仅验证当前量程、ODR、Mode 0 和 1 MHz 组合；未覆盖 INT1/INT2、FIFO、DMA、高速 SPI、其他量程/ODR、低功耗模式、自检、温度补偿和异常掉线恢复。
- **调试期代码清理：** 原 `application/test/robot_icm45686_test.c` 和 `.h` 已删除；ICM45686 正式驱动由 `application/ins` 继续使用。

## IMU_Preprocess_StaticBias_And_BodyAxis_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 用户在真实硬件上完成静止校准、校准后验证和三轴方向测试，截图显示校准与验证完成，并在调整最终方向后明确回复“现在对了”；原始板测日期未注明。
- **真实硬件对象和关键参数：** ICM45686 实时数据；预热 100 个样本、连续静止校准 1000 个样本、校准后验证 500 个样本；静止加速度模长范围 `0.9..1.1 g`，静止角速度模长上限 `5 deg/s`；最终机体映射为传感器 X 正向、Y 反向、Z 反向。
- **测试输入或操作步骤：** 上电后保持传感器静止；等待预热、1000个连续静止样本校准和500个样本验证；观察零偏修正前后角速度；随后分别绕机体 X/Y/Z 轴转动，核对 Roll/Pitch/Yaw 方向。
- **观察方式：** 调试器观察校准状态、丢弃/接受/验证样本计数、三轴 `gyro_bias_dps`、`gyro_corrected_dps`、`corrected_mean_dps`、机体三轴输出和静止判据。
- **实际结果：** 最终记录 `calibration_discarded_count=100`、`calibration_accepted_count=1000`、`verification_sample_count=500`、`calibration_complete=1`、`calibration_test_complete=1`；一次验证记录的修正后均值约为 `[0.001951, 0.001036, -0.003049] deg/s`，加速度模长约为 1 g；最终三轴姿态方向由用户确认正确。
- **通过标准：** 静止期间完成1000样本零偏计算和500样本验证；校准后角速度均值接近0；运动时相应机体轴角速度和姿态方向与最终约定一致。
- **覆盖范围：** 覆盖静止判定、运动时校准样本重置、三轴陀螺静态零偏均值计算、逐样本零偏扣除、校准后均值验证以及传感器坐标到机体坐标的轴向与符号映射。
- **关联调用链：** 当时的 ICM45686 application 调试入口 -> `module/imu/imu_preprocess`，当前正式链为 `application/ins` -> ICM45686 -> IMU preprocess。
- **对应代码：** `module/imu/imu_preprocess/imu_preprocess.c`、`module/imu/imu_preprocess/imu_preprocess.h`、`application/ins/ins.c`。
- **边界与限制：** 零偏在上电静止校准完成后固定，不包含运行中重新校零、温度补偿、跨上电持久化和振动环境标定；最终 Y/Z 符号结论只适用于当前传感器安装方向。
- **调试期代码清理：** 预处理正式实例和状态保留在 `application/ins`；原独立校准观察状态随 ICM45686 调试测试文件一并删除。

## Application_INS_7ms_QuaternionEKF_Attitude_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 用户在真实硬件上多次观察姿态波形、静态漂移、运动耦合和任务周期，最终明确反馈当前效果不错、7 ms 周期可接受并要求开始收敛；原始板测日期未注明。
- **真实硬件对象和关键参数：** MSPM0G3507 + ICM45686 六轴 IMU；轮询式采集；INS任务采用 `xTaskDelayUntil` 固定 7 ms 调用；四元数 EKF 参数 `Q_quaternion=10`、`Q_bias=0.001`、`R_accel=1000000`、渐消因子 `0.9996`；加速度有效范围 `0.8..1.2 g`；Roll绕X，Pitch绕Y且最终反向，Yaw绕Z且最终反向。
- **测试输入或操作步骤：** 静止等待零偏校准完成；分别进行Roll、Pitch、Yaw运动；观察约30°及接近±90°姿态；长时间静止记录Yaw漂移；同时记录INS实际调度周期与EKF计算耗时。
- **观察方式：** 调试器变量和波形工具观察四元数、Roll、Pitch、Yaw、YawTotal、三轴角速度、实际 `dt`、EKF更新时间及任务周期统计。
- **实际结果：**
  - Roll、Pitch和Yaw最终方向由用户确认正确，常用约30°范围内姿态结果良好。
  - 用户实测静态Yaw约6分钟漂移1°；Pitch运动引起的Yaw微小变化随动作幅度变化且约在2°以内。
  - 最终7 ms版本周期记录 `min=6992 us`、`max=7006 us`、`average=6999 us`、`overrun=0`。
  - 一次最终版本记录 EKF更新时间约 `5732 us`、最大约 `5784 us`，满足当时7 ms任务预算。
- **通过标准：** 静态校准后姿态持续有效；三轴角度和角速度方向符合最终约定；当前动态效果和静态漂移由用户接受；任务周期稳定在约7 ms且无超期。
- **覆盖范围：** 覆盖 ICM45686轮询、IMU静态预处理、机体轴映射、真实时间间隔输入、六轴四元数EKF、Roll/Pitch/Yaw/YawTotal计算、姿态与角速度整合以及FreeRTOS 7 ms周期调度。
- **关联调用链：** `application/robot_task` -> `application/ins` -> `module/imu/icm45686` + `module/imu/imu_preprocess` + `module/imu/imu_attitude` + `module/algorithm/kalman` -> `bsp/spi` + `bsp/time`。
- **对应代码：** `application/ins/`、`application/robot_task.c`、`module/imu/icm45686/`、`module/imu/imu_preprocess/`、`module/imu/imu_attitude/`、`module/algorithm/kalman/`、`bsp/spi/`、`bsp/time/`。
- **边界与限制：** 通过结论仅适用于当前7 ms任务周期和已记录参数；ICM45686配置ODR为800 Hz不代表姿态有效更新达到800 Hz，当前轮询任务有效更新约142.9 Hz；六轴方案没有磁力计或其他绝对航向参考，Yaw仍会漂移；EKF在线残余零偏只估计X/Y，Z轴主要依赖上电静态校零；欧拉角在Pitch接近±90°时存在固有奇异性；未验证1 kHz姿态任务、飞行振动环境和温度全范围。
- **调试期代码清理：** 大型ICM45686/EKF观察状态和独立测试入口均已删除；正式 `INS_Init`、`INS_Task`、运行实例、必要诊断、姿态输出与消息发布保留。

## Application_INS_Message_Publish_Subscribe_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 用户在真实硬件调试中对比发布端和独立订阅端数据后明确反馈“具体接收没什么问题”，随后同意删除订阅调试文件并收敛为正式消息发布；原始板测日期未注明。
- **真实硬件对象和关键参数：** 正式话题名 `"ins"`；载荷固定24字节，字段依次为 `yaw_total_deg`、`pitch_deg`、`roll_deg`、`body_gyro_dps[3]`；发布者由7 ms INS任务更新，测试订阅者曾由2 ms Robot任务轮询。
- **测试输入或操作步骤：** 初始化消息中心；注册INS发布者和独立测试订阅者；冻结注册表后启动任务；保持静止并分别转动三轴；持续比较发布源数据与订阅端最近一次成功接收的数据。
- **观察方式：** 调试器同时观察正式 `ins_output` 和独立订阅测试状态中的 `received_output`、成功接收计数、无新消息计数及状态码。
- **实际结果：** 发布计数持续增加，发布者注册、INS更新、输出读取和发布状态均成功；用户确认订阅得到的YawTotal、Pitch、Roll和三轴角速度与发布输出一致；2 ms消费者在两次7 ms发布之间出现 `MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE`，按最新值语义确认为正常。
- **通过标准：** 24字节话题注册成功；每次取得新消息时六个float字段与发布端一致；成功接收计数持续增加；没有新消息不视为通信错误。
- **覆盖范围：** 覆盖消息中心初始化、同名同长度发布者/订阅者注册、注册表冻结、24字节最新值发布、较高频消费者读取、版本更新判断和无新消息语义。
- **关联调用链：** `application/ins` 发布 `INS_Output_s` -> `module/message_center` -> 当时的 `application/test/robot_ins_message_test` 订阅。
- **对应代码：** `application/ins/ins.c`、`application/robot_def.h`、`module/message_center/message_center.c`、`module/message_center/message_center.h`。
- **边界与限制：** 消息中心只保存最新值，不保证保留每一个中间样本；未覆盖FIFO、多个正式控制消费者、跨MCU通信、消息持久化和中断上下文发布；后续消费者必须只在成功取得新消息时更新依赖新姿态的外环。
- **调试期代码清理：** `application/test/robot_ins_message_test.c` 和 `.h` 已删除；发布端调试状态和计数已删除；正式 `"ins"` 话题、24字节消息类型和发布逻辑保留。

## BSP_UART1_RX_DMA_Repeat_DoubleBuffer_Stream_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 2026-07-25 用户在真实硬件调试器中观察最终状态后反馈“这么看好像就没什么问题了”，随后明确要求结束验证并将 UART DMA 改动收敛为正式版本。
- **真实硬件对象和关键参数：** MSPM0G3507 的 UART1，MCU `B04` 配置为 TX、`B05` 配置为 RX；测试仅由外部发送器 TX 连接 B05 并与 MCU 共地，不使用自发自收；UART 参数为 115200 bps、8 数据位、无校验、1 停止位；RX 使用 DMA 通道1的 FULL Repeat 模式；ping/pong 单块32字节，连续重复接收区域共64字节；只使用 UART `DMA_DONE_RX` 完整传输中断，DMA Early/半传输中断关闭。
- **测试输入或操作步骤：** 外部驱动板以33 Hz持续发送固定21字节数据帧；每帧为 `0A 03 10`、16字节数据和低字节在前的CRC16/Modbus，其中16字节依次表示4个大端有符号16位编码器值和4个大端有符号16位速度值。发送端先持续运行，再启动或复位 MCU，使 DMA 从任意字节位置接入；DMA按32字节任意分块搬运，临时application解析器跨ping/pong块搜索帧头、收集完整帧并校验CRC，累计到1000个有效帧。
- **观察方式：** 调试器观察临时全局状态 `robot_uart_dma_test_state` 中的DMA回调数、有效帧数、ping/pong计数、初始丢弃字节数、首次同步前CRC候选拒绝数、同步后CRC错误数、失步数、缓冲区顺序错误数、回调超时数、最近CRC、测试完成标志和同步状态。
- **实际结果：** `callback_count=657`、`valid_frame_count=1000`、`ping_complete_count=329`、`pong_complete_count=328`、`discarded_byte_count=21`、`search_crc_reject_count=0`、`crc_error_count=0`、`sync_loss_count=0`、`buffer_sequence_error_count=0`、`callback_timeout_count=0`；`first_error_frame=UINT32_MAX`；最近一次CRC计算值与接收值均为31810；`init_ok=1`、`test_complete=1`、`test_passed=1`、`active_phase=2`、`is_synchronized=1`。
- **通过标准：** 自动从任意DMA起点找到帧头并累计1000个CRC正确帧；同步后CRC错误、失步、ping/pong顺序错误和回调超时均为0；ping/pong完成次数差不超过1；测试完成、通过和同步标志均为1。启动阶段丢弃不完整旧帧字节属于允许的自动同步行为。
- **覆盖范围：** 覆盖UART1 BSP静态实例注册、UART与DMA通道独占映射、B04/B05引脚校验、UART1 RX DMA触发源、UART `RXDATA` 到连续ping/pong内存的byte搬运、DMA1 FULL Repeat完整区域循环、Early/半传输关闭、UART1 `DMA_DONE_RX` 中断入口、完整传输状态清除、无参数BSP回调、跨DMA块保存残帧、帧头搜索、CRC16/Modbus校验、大端有符号16位解析和失步重同步。
- **关联调用链：** 测试版本 `Robot_Init`/`Robot_Task` -> 已删除的 `application/test/robot_uart_dma_test` -> `bsp/uart` -> UART1 + DMA1；UART1中断向量调用 `BSP_UART_DMA_RX_IRQHandler(UART_1)`；临时解析器调用 `module/algorithm/crc` 的 `CRC16_Modbus_Calculate`。
- **对应代码：** `bsp/uart/bsp_uart.c`、`bsp/uart/bsp_uart.h`、`Core/src/isr.c`、`module/algorithm/crc/crc16.c`、`module/algorithm/crc/crc16.h`；测试时使用的 `application/test/robot_uart_dma_test.c` 和 `.h` 已在收敛时删除。
- **边界与限制：** 仅验证UART1、B04/B05、115200 8N1、DMA通道1 FULL Repeat、32字节单块和当时的外部数据流；未覆盖UART0/UART2/UART3、DMA通道0/2、BASIC通道3～6、其他引脚、其他通信参数、其他块长、更高连续吞吐、多UART并发、DMA发送或UART阻塞发送。临时协议解析器位于application测试层，其通过不代表任何正式设备module或application业务链已经验收；半传输功能本身未测试，只验证其关闭后没有产生额外回调。
- **调试期代码清理：** `application/test/robot_uart_dma_test.c`、`application/test/robot_uart_dma_test.h`、对应application初始化/任务调用、调试状态和协议测试宏均已删除；正式 `bsp/uart`、UART0～UART3的 `DMA_DONE_RX`分支、通用CRC16/Modbus算法和UART DMA接入指南保留。旧 `module/imu/imu_uart_comm` 未参与本用例，收敛时也未修改或恢复其application初始化。

## BSP_Global_Microsecond_Timestamp_10Minute_Rollover_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 2026-07-22 用户在真实MSPM0G3507上完成约10分钟连续运行测试，提供调试器结果并明确反馈“刚好十分钟误差在一秒内”；随后同意继续使用该全局时间戳作为Daemon底层时基。
- **真实硬件对象和关键参数：** MSPM0G3507的TIMG12；总线时钟80 MHz，经硬件时钟除8得到10 MHz原始计数，1个tick为0.1 us；32位周期向上计数；BSP读取时扩展为64位tick并换算为`uint64_t`微秒时间戳。10 MHz下32位计数器约429.497 s回绕一次，因此10分钟测试实际跨越了至少一次硬件回绕。
- **测试输入或操作步骤：** 初始化BSP全局时间戳；由application调试入口持续读取时间戳，并约每1 s记录一次当前值、相邻差值、单调性和误差判定；从测试起点连续运行约10分钟，对比外部计时并检查跨越32位计数器回绕后时间戳是否继续增加。
- **观察方式：** 调试器直接观察`robot_time_test_state`中的`current_us`、`delta_us`、`sample_count`、`pass_count`、`failure_count`、`init_status`、`monotonic`、`delta_in_range`和`latest_passed`。
- **实际结果：** 最终一次准确10分钟测试记录`current_us=600058345 us`、`delta_us=1000000 us`、`sample_count=600`、`pass_count=599`、`failure_count=1`、`init_status=0`、`monotonic=1`、`delta_in_range=1`、`latest_passed=1`；用户确认总时间与10分钟的误差小于1 s。最终时间戳超过单次32位硬件计数周期对应的约429.497 s，回绕后未发生倒退或停滞。
- **通过标准：** BSP初始化成功；时间戳在连续运行及32位硬件计数器回绕前后保持单调递增；准确10分钟外部计时对比误差小于1 s；最终1 s采样差值处于`998000..1002000 us`范围。测试中累计出现1次单周期误差判定失败，未将其扩大解释为所有600个采样间隔均满足±2 ms。
- **覆盖范围：** 覆盖TIMG12时钟与周期计数初始化、10 MHz原始计数读取、32位硬件计数回绕识别、64位epoch扩展、tick到微秒换算，以及任务/中断共享回绕状态时的临界区保护。
- **关联调用链：** `application/test/robot_time_test` -> `bsp/time` -> MSPM0G3507 TIMG12/TI DriverLib定时器底层。
- **对应代码：** 正式实现位于`bsp/time/bsp_time.c`和`bsp/time/bsp_time.h`；测试时使用的`application/test/robot_time_test.c`和`.h`已在后续时间接口收敛时删除。
- **边界与限制：** 只验证当前80 MHz系统时钟、除8得到10 MHz、TIMG12和微秒输出组合；未覆盖其他系统频率、其他定时器、低功耗停钟、时钟动态切换、多次连续回绕之间超过约7.16分钟完全不读取时间戳、断电保持或外部高精度频率标定。`BSP_Time_Get_Us()`依赖在每个硬件回绕周期内至少读取一次才能识别所有回绕。
- **调试期代码清理：** `application/test/robot_time_test.c/.h`、`Robot_Time_Test_Init()`、`Robot_Time_Test_Update()`、调试状态及application任务调用已于2026-07-26删除；`BSP_Time_Init()`迁移到正式`Robot_Init()`初始化序列，`bsp/time`全局微秒时间戳接口保留。

## BSP_Time_Get_Delta_T_FixedPeriod_DualCaller_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 2026-07-26 用户在真实MSPM0G3507上运行独立时间测试任务，提供最终调试器截图；截图满足约定的双调用者比较条件后，用户明确回复“可以，收敛吧”。
- **真实硬件对象和关键参数：** MSPM0G3507的TIMG12全局微秒时基；系统时钟80 MHz、定时器时钟除8后为10 MHz；FreeRTOS tick为1 ms。调试期独立任务使用`xTaskDelayUntil()`按10 ms名义周期运行，优先级为1；主调用者每次任务运行调用一次`BSP_Time_Get_Delta_T()`，第二调用者每5次主比较调用一次；两个调用者分别持有独立的`uint64_t`微秒基准。
- **测试输入或操作步骤：** 初始化BSP时间戳；将两个调用者的时间基准清零并分别执行首次调用；随后由独立任务持续运行，主调用者完成1000次有效比较，第二调用者完成200次有效比较。每次调用同时使用`BSP_Time_Get_Us()`手工计算独立参考间隔，将`Get_Delta_T`返回的float秒值换算为微秒后比较，允许绝对误差不大于100 us；累计实测完成时长及任务实际周期最小值、最大值。
- **观察方式：** 调试器观察当时的`robot_time_test_state`，包括两路参考间隔、误差、float秒值、累计比较次数、首次失败序号、首次返回零标志、累计耗时、任务周期范围以及完成/通过标志。
- **实际结果：** 测试完成时`test_elapsed_us=9992472 us`；主调用者`delta_t_compare_count=1000`、最近参考间隔`7041 us`、返回值`0.00704200007 s`、绝对误差`1 us`；第二调用者`second_compare_count=200`、最近参考间隔`49010 us`、返回值`0.049008999 s`、绝对误差`1 us`。独立任务最近实测周期为`7041 us`，最小`6956 us`、最大`16286 us`，反映低优先级任务受高优先级业务任务抢占后的实际调度抖动；`delta_t_failure_count=0`、`first_failure_index=UINT32_MAX`、`init_status=0`、`delta_t_first_zero=1`、`delta_t_latest_passed=1`、`delta_t_test_complete=1`、`delta_t_test_passed=1`。截图中的旧1秒测试`failure_count=267`和`delta_in_range=0`不属于本用例判据，未计入本次DeltaT通过结论。
- **通过标准：** 两个清零基准的首次调用均返回`0.0f`；主、第二调用者分别完成1000和200次比较；全部比较绝对误差不大于100 us；累计失败数为0、首次失败序号保持`UINT32_MAX`；实测完成时长约10 s；测试完成和通过标志均为1。
- **覆盖范围：** 覆盖`BSP_Time_Get_Delta_T()`使用调用者自持时间基准的首次调用行为、正常相邻时间差计算、微秒到float秒换算、两个不同调用频率调用者之间的基准隔离，以及FreeRTOS实际非均匀调度间隔下返回真实`dt`。关联硬件仅为TIMG12时间戳能力，不涉及UART、SPI、CAN、DMA或其他外设；没有正式module或业务application参与，application仅提供已删除的板上测试入口。
- **关联调用链：** 已删除的独立`application/test/robot_time_test`任务入口 -> `bsp/time`的`BSP_Time_Get_Delta_T()`和`BSP_Time_Get_Us()` -> MSPM0G3507 TIMG12/TI DriverLib定时器底层。
- **对应代码：** `bsp/time/bsp_time.c`、`bsp/time/bsp_time.h`；测试时使用的`application/test/robot_time_test.c/.h`和独立时间测试任务已在本次收敛时删除。
- **边界与限制：** 本用例只验证两个调用者、约7～16 ms主调用实际间隔、约49 ms第二调用实际间隔及约10 s持续时间；任务实测周期范围不表示正式业务任务具有严格10 ms截止期。未独立验证空指针、时间戳未初始化、人工制造时间倒退、一次相邻调用跨越32位硬件回绕、长时间隔下float精度、ISR上下文调用或更多调用者并发；底层64位全局时间戳的32位硬件回绕能力由上一条10分钟用例单独覆盖，不能据此扩大为本用例已经跨回绕。
- **调试期代码清理：** `application/test/robot_time_test.c/.h`、`robot_time_test_state`、独立10 ms时间测试任务、任务句柄/栈/优先级/创建标志、`Robot_Time_Test_Init()`、`Robot_Time_Test_Update()`及调试调用已于2026-07-26删除；`BSP_Time_Init()`迁移到正式`Robot_Init()`初始化序列，正式`BSP_Time_Get_Delta_T()`、`BSP_Time_Get_Us()`和TIMG12 BSP实现保留。

## Application_INS_Daemon_DelayedStart_OfflineRecovery_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-22 用户在真实硬件上观察自动测试波形及最终状态后明确回复“可以判定通过”，随后要求将Daemon自动测试逻辑收敛为正式INS监测接口。
- **真实硬件对象和关键参数：** MSPM0G3507 + ICM45686；INS任务固定7 ms周期；INS上电执行预热、1000样本静态零偏校准、500样本验证和首次EKF更新；Daemon运行期超时50 ms；Daemon集中检测周期10 ms；时间戳来自TIMG12全局微秒时基；测试对象为单个INS Daemon实例。
- **测试输入或操作步骤：** 上电后保持IMU静止；零偏校准和首次有效姿态输出完成前不注册Daemon；首次有效姿态成功发布后注册INS看门狗；正常喂狗3 s；测试入口自动停止喂狗200 ms但保持INS任务继续运行；随后自动恢复喂狗并继续正常运行。
- **观察方式：** 调试器观察当时的`robot_daemon_test_state`及变量波形，核对看门狗启动标志、自动测试阶段、Daemon状态、喂狗计数、在线/离线转换计数和各接口状态码；波形中确认喂狗计数出现一次平台后恢复增长。
- **实际结果：** 用户确认零偏校准阶段看门狗未启动，首次有效姿态发布后启动；自动停喂期间进入离线，持续离线未重复累计离线转换；恢复喂狗后重新在线；最终满足`watchdog_started=1`、自动测试阶段完成、`state=ONLINE`、`offline_transition_count=1`、`online_transition_count=1`、注册/喂狗/集中检测/诊断状态均成功，并且`feed_count`恢复持续增加。
- **通过标准：** 校准完成前不得注册或产生启动阶段误离线；首次有效姿态发布后成功注册；停止喂狗50～60 ms附近能够由10 ms检测任务发现离线，200 ms停喂期间离线转换只记录一次；恢复首次有效喂狗后只记录一次在线转换；自动测试结束后状态保持在线且喂狗计数继续增加。
- **覆盖范围：** 覆盖`INS_Task()`以完整采集、预处理、EKF输出和消息发布成功作为喂狗条件；校准未完成时的延迟注册；Daemon静态实例注册、时间戳喂狗、集中超时检测、ONLINE/OFFLINE状态转换、重复离线抑制、恢复在线及诊断读取；跨INS任务和Daemon任务访问时的BSP临界区；全局微秒时间戳在软件看门狗中的实际使用。
- **关联调用链：** 测试版本`application/robot_task` -> `application/ins` + 已删除的`application/test/robot_daemon_test` -> `module/daemon` -> `bsp/time` + `bsp/rtos`；INS有效输出链同时经过`module/imu/icm45686`、`module/imu/imu_preprocess`、`module/algorithm/kalman`和`module/message_center`。
- **对应代码：** `module/daemon/daemon.c`、`module/daemon/daemon.h`、`module/daemon/daemon.md`、`bsp/time/`、`bsp/rtos/`、`application/ins/`、`application/robot_task.c`；测试时使用的`application/test/robot_daemon_test.c`和`.h`已删除，后续正式接口位于`application/daemon/robot_daemon.c`和`.h`。
- **边界与限制：** 仅验证一个INS实例、7 ms生产周期、50 ms超时、10 ms检测周期和一次200 ms自动停喂/恢复；未独立验证空指针、零超时、16实例池耗尽、时间戳倒退、多个实例并发、状态回调中执行实际恢复动作、校准永久无法完成时的启动阶段超时、任务调度完全停止或MCU硬件看门狗复位。关联的IMU、EKF和消息中心只按本用例的有效输出判定链参与，不代表其所有功能或参数组合在本用例中重新独立验收。
- **调试期代码清理：** 自动停喂状态机、`pause_feed`、`robot_daemon_test_state`及`application/test/robot_daemon_test.*`已经删除；正式接口已收敛到`application/daemon/robot_daemon.*`，离线时只记录状态，不重启INS或MCU。由于收敛后application实现发生变化，原测试结论不自动覆盖正式wrapper的一分钟连续运行；该正式版本仍需完成用户已确认用例中的连续运行复测后才能另行登记或更新适用范围。

## BSP_CANFD0_Classic_Extended_Internal_Loopback_100Frame_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 用户在真实MSPM0G3507调试器中检查最终状态后明确回复“阶段一通过”；原始测试日期未注明。2026-07-25用户要求按照已通过真实硬件测试规则补录。
- **真实硬件对象和关键参数：** MSPM0G3507的CANFD0控制器；CAN内核时钟40 MHz；经典CAN、1 Mbps、29位扩展帧；内部回环模式；测试ID为`0x0100`，DLC为5，数据为`F3 AB 01 00 6B`；连续发送100帧。内部回环不经过PA26/PA27和外部CAN收发器。
- **测试输入或操作步骤：** application调试入口注册扩展ID `0x0100`的CAN实例和接收回调；CANFD0以内部回环模式初始化；连续提交100帧固定扩展数据帧；每帧等待RX FIFO0中断和回调后比对ID、DLC及5字节数据；完成后读取控制器诊断状态。
- **观察方式：** 调试器观察当时的`robot_can_test_state`，包括发送尝试/成功次数、回调次数、帧内容比对次数、等待超时、最近接收帧和CAN错误状态。
- **实际结果：** `send_attempt_count=100`、`send_success_count=100`、`rx_callback_count=100`、`compare_success_count=100`、`compare_failure_count=0`、`wait_timeout_count=0`；最近接收ID为`0x0100`、DLC为5、数据为`F3 AB 01 00 6B`；`init_ok=1`、`last_send_status=0`、`test_finished=1`、`test_passed=1`；RX FIFO丢失、发送错误、接收错误、Error Passive、Warning和Bus-Off均为0。
- **通过标准：** 100次发送请求、接收回调和帧内容比对全部成功；无等待超时、FIFO丢失或CAN协议错误；初始化、测试完成和通过标志均有效。
- **覆盖范围：** 覆盖CANFD0电源/时钟启动、消息RAM初始化、40 MHz下1 Mbps位时序、经典扩展数据帧组帧、专用TX Buffer 0、RX FIFO0、中断入口、扩展ID软件分发、接收回调以及固定容量CAN实例注册。
- **关联调用链：** 已删除的`application/test/robot_can_test` -> `bsp/can` -> MSPM0G3507 CANFD0/TI DriverLib。
- **对应代码：** `bsp/can/bsp_can.c`、`bsp/can/bsp_can.h`、`bsp/can/bsp_can.md`；测试时使用的`application/test/robot_can_test.c`和`.h`已经删除。
- **边界与限制：** 仅验证测试版本的内部回环、单个接收ID、固定帧内容和100帧长度；未经过PA26/PA27、TJA1044T、CANH/CANL、终端电阻或其他CAN节点，不覆盖外部ACK、真实总线接收、标准帧、CAN FD、远程帧、多个实例、并发发送、Bus-Off恢复和StepMotor。收敛后正式BSP已删除内部回环模式及模式配置字段，因此该结论是测试版本的历史证据，不能代替当前正式版本的外部总线复测。
- **调试期代码清理：** `application/test/robot_can_test.c`、`application/test/robot_can_test.h`、application初始化/周期调用、调试观察状态、`CAN_Mode_e`及内部回环分支均已删除；正式BSP固定为1 Mbps经典CAN正常模式。

## BSP_CANFD0_Classic_Extended_NormalMode_Physical_TX_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 用户使用逻辑分析仪确认正常模式下存在CAN发送波形，并确认扩展板集成收发器的CANL也有信号；随后明确要求收敛CAN测试，2026-07-25要求按照规则补录。原始波形测试日期未注明。
- **真实硬件对象和关键参数：** MSPM0G3507 CANFD0，`PA26=CANFD0_CANTX`、`PA27=CANFD0_CANRX`；40 MHz CAN内核时钟；经典CAN、1 Mbps、29位扩展帧；测试ID为`0x0100`，DLC为5，数据为`F3 AB 01 00 6B`；测试过程中先使用外置CAN收发模块取得可解码波形，随后确认扩展板集成TJA1044T的CANL存在发送活动。总线上没有接入电机、USB-CAN或其他能够产生ACK的主动节点。
- **测试输入或操作步骤：** CANFD0以正常模式初始化；由application任务周期提交固定测试帧并持续运行；逻辑分析仪分别观察外置收发模块输出和扩展板集成收发器的总线侧信号；结合调试器检查无ACK条件下的发送Pending和错误状态。
- **观察方式：** 逻辑分析仪解码CAN波形和固定数据；调试器观察发送尝试次数、发送请求返回状态、TX Buffer等待超时、发送错误计数、Error Passive、Warning和Bus-Off状态。
- **实际结果：** 外置CAN收发模块的逻辑分析仪截图能够连续解码出`F3 AB 01 00 6B`；扩展板集成收发器的CANL确认存在发送信号。由于没有主动CAN节点，首个发送请求进入TX Buffer后持续自动重发，后续调用出现`CAN_STATUS_TIMEOUT`，发送错误计数上升并进入Error Passive/Warning，部分测试运行进入Bus-Off；这些状态与无ACK测试前置条件一致。
- **通过标准：** CANFD0正常模式能够经PA26和CAN收发器产生1 Mbps经典扩展帧物理波形；逻辑分析仪能够识别固定测试数据；不要求无ACK环境下发送计数无错误，也不把逻辑分析仪视为ACK节点。
- **覆盖范围：** 覆盖CANFD0正常模式、PA26发送引脚复用、专用TX Buffer提交、自动重发、1 Mbps经典扩展帧物理输出，以及外置收发模块上的可解码波形；对扩展板集成TJA1044T仅覆盖CANL存在活动信号。
- **关联调用链：** 已删除的`application/test/robot_can_test`周期发送入口 -> `bsp/can` -> CANFD0 PA26 -> CAN收发器 -> 逻辑分析仪。
- **对应代码：** `bsp/can/bsp_can.c`、`bsp/can/bsp_can.h`、`bsp/can/bsp_can.md`；测试时使用的`application/test/robot_can_test.c`和`.h`已经删除。
- **边界与限制：** 未接入任何主动CAN节点，因此未验证ACK、发送成功完成、PA27/RXD、RX FIFO0、外部接收回调、电机协议或StepMotor；普通逻辑分析仪无法可靠比较CANH/CANL模拟幅值，集成TJA1044T的CANH差分幅值和完整差分波形未由示波器确认；未验证终端电阻、长期总线稳定性、多个发送者、并发调用和Bus-Off恢复。收敛后正式BSP删除了测试模式字段和自动周期发送入口，尚未对收敛后的正式版本执行带主动节点的硬件复测。
- **调试期代码清理：** CAN自动周期发送入口、固定测试帧、调试状态结构体和application调用均已删除；`CAN_Init_Config_s`不再包含测试模式字段，正式BSP保留`CAN_Register()`、`CAN_Send_Ext()`、接收回调和诊断接口。

## BSP_RTOS_Critical_PreScheduler_And_Runtime_NestedRestore_Test

- **所属层级：** `bsp`
- **用户确认依据及日期：** 2026-07-18 用户在真实硬件调试器中检查调度器启动前和启动后的临界区状态，截图显示全部检查通过，并明确同意进入消息中心后续测试；同日提交 `b6b8a28` 记录为“新增消息中心，已通过测试”。
- **真实硬件对象和关键参数：** MSPM0G3507 + FreeRTOS；使用 BSP RTOS 临界区接口保存和恢复中断状态；分别在调度器启动前和普通任务运行期间执行两层嵌套临界区测试；运行期截图累计执行 27 次。
- **测试输入或操作步骤：** 在中断初始开启状态下采样初始状态；进入外层临界区并再次采样；进入和退出内层临界区；采样退出内层后的状态；退出外层临界区并采样最终状态。调度器启动前执行一次，调度器启动后由普通任务重复执行。
- **观察方式：** 调试器观察历史调试变量 `robot_rtos_critical_test_state` 中的进入前、临界区内、嵌套进入、退出内层、退出外层状态，以及调度器状态、完成标志、通过标志和失败计数。
- **实际结果：** 调度器启动前状态依次为 `0、1、1、1、0`，运行期状态同样为 `0、1、1、1、0`；`pre_restore_passed=1`、`pre_disabled_passed=1`、`pre_nested_passed=1`、`runtime_restore_passed=1`、`runtime_disabled_passed=1`、`runtime_nested_passed=1`、`scheduler_running=1`、`pre_complete=1`、`runtime_complete=1`、`all_passed=1`；`runtime_test_count=27`、`failure_count=0`。
- **通过标准：** 初始中断开启；进入外层后保持关闭；退出内层时不得提前开启；退出最外层后恢复原开启状态；调度器启动前和普通任务运行期结果一致；全部通过标志为1且失败计数为0。
- **覆盖范围：** 覆盖 `BSP_RTOS_Enter_Critical()`、`BSP_RTOS_Exit_Critical()` 对原中断状态的保存与恢复、两层嵌套顺序，以及 `BSP_RTOS_Is_Scheduler_Running()` 在任务运行期的状态判断。
- **关联调用链：** 已删除的 `application/test/robot_rtos_critical_test` -> `bsp/rtos` -> FreeRTOS Cortex-M0+ 临界区接口。
- **对应代码：** `bsp/rtos/bsp_rtos.c`、`bsp/rtos/bsp_rtos.h`；历史测试实现可由提交 `b6b8a28` 查阅。
- **边界与限制：** 仅验证初始中断开启、两层嵌套、调度器启动前和普通任务上下文；未验证中断服务函数内调用、更多嵌套层数、长时间压力、异常退出顺序或其他 MCU/FreeRTOS 端口。
- **调试期代码清理：** `application/test/robot_rtos_critical_test.c`、`application/test/robot_rtos_critical_test.h`、调试状态和调用入口已于 2026-07-18 删除；正式 `bsp/rtos` 临界区接口保留并由消息中心使用。

## Module_MessageCenter_Basic_LatestValue_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-18 用户在真实硬件调试器中提供消息中心基本收发状态截图，确认结果正确并同意继续四任务拓扑测试；同日提交 `b6b8a28` 保存测试版本。
- **真实硬件对象和关键参数：** MSPM0G3507 + FreeRTOS工程；单个话题 `"mc_basic_u32"`；一个发布者和一个订阅者；载荷为4字节 `uint32_t`；依次发布 `0x11223344` 和 `0x55667788`，两次发布之间不读取。
- **测试输入或操作步骤：** 初始化消息中心；注册一个4字节发布者和一个同名同长度订阅者；连续发布两个不同值；第一次读取并检查是否直接取得第二个值；不再发布，立即执行第二次读取；检查话题数和订阅者数。
- **观察方式：** 调试器观察历史调试变量 `robot_message_center_test_state` 中的初始化、注册、两次发布、两次读取状态，实际接收值、资源数量、各检查标志和失败计数。
- **实际结果：** `received_value=1432778632（0x55667788）`、`topic_count=1`、`subscriber_count=1`；初始化、发布者注册、订阅者注册、两次发布和第一次读取状态均为 `MESSAGE_CENTER_STATUS_OK（0）`；第二次读取状态为 `MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE（10）`；最新值、无新消息、资源数量和总结果通过标志均为1，`failure_count=0`。
- **通过标准：** 同一话题连续发布两次后，订阅者第一次读取只能取得最新的第二个值；没有新发布时再次读取必须返回 `NO_NEW_MESSAGE`；资源数量为1个话题和1个订阅者；全部操作无失败。
- **覆盖范围：** 覆盖消息中心初始化、同名同长度发布者/订阅者注册、4字节最新值覆盖发布、首次读取、订阅者独立已读版本推进、无新消息状态和静态资源计数。
- **关联调用链：** 已删除的 `application/test/robot_message_center_test` -> `module/message_center` -> `bsp/rtos` 临界区。
- **对应代码：** `module/message_center/message_center.c`、`module/message_center/message_center.h`、`bsp/rtos/`；历史测试实现可由提交 `b6b8a28` 查阅。
- **边界与限制：** 仅验证单话题、单发布者、单订阅者和4字节载荷；未覆盖并发任务、多个订阅者、不同载荷长度、非法名称、长度不匹配、静态池耗尽、中断上下文、版本号回绕或 FIFO 语义。
- **调试期代码清理：** `application/test/robot_message_center_test.c`、`application/test/robot_message_center_test.h`、测试状态及资源计数观察接口已于 2026-07-18 删除；正式消息中心只保留初始化、冻结、注册、发布和读取接口。

## Module_MessageCenter_RegistryFreeze_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-18 用户在真实硬件调试器中提供冻结测试截图，确认 `freeze_status`、`registry_frozen`、`freeze_test_passed` 和 `topology_ready` 均符合预期，并同意继续运行完整拓扑。
- **真实硬件对象和关键参数：** MSPM0G3507 + FreeRTOS工程；消息中心预先注册3个话题、3个发布者和3个订阅者；注册发生在各模拟模块初始化过程中；冻结发生在全部模块初始化完成之后、创建任务之前，并位于全局中断关闭与重新开启之间。
- **测试输入或操作步骤：** 关闭全局中断；初始化消息中心；依次注册 Vision、INS、Robot 三个发布者及 Robot 的两个订阅者和 Motor 的一个订阅者；调用 `MessageCenter_Freeze_Registry()`；读取当时的冻结状态和注册资源数量；随后创建任务并重新开启中断。
- **观察方式：** 调试器观察历史 `robot_message_center_topology_test_state` 中的冻结返回状态、冻结标志、资源数量、拓扑就绪和冻结检查通过标志。
- **实际结果：** `freeze_status=MESSAGE_CENTER_STATUS_OK（0）`、`registry_frozen=1`、`freeze_test_passed=1`、`topology_ready=1`，冻结前后均保持 `topic_count=3`、`subscriber_count=3`。
- **通过标准：** 三话题三订阅者拓扑先完成注册；冻结调用返回成功；冻结标志置1；冻结不改变已经注册的话题和订阅者数量。
- **覆盖范围：** 覆盖 `MessageCenter_Freeze_Registry()` 在“初始化并完成注册、任务尚未创建、全局中断关闭”生命周期位置的成功调用，以及冻结状态和已有资源保持。
- **关联调用链：** 测试版本 `Robot_Init` -> 已删除的 `Robot_Message_Center_Topology_Test_Init/Freeze` -> `module/message_center` -> `bsp/rtos`。
- **对应代码：** `application/robot.c`、`module/message_center/message_center.c`、`module/message_center/message_center.h`、`bsp/rtos/`；历史测试实现可由提交 `b6b8a28` 查阅。
- **边界与限制：** 本用例没有在冻结后再次调用发布者或订阅者注册接口，因此只验证冻结成功和状态保持，不单独证明冻结后注册一定返回 `MESSAGE_CENTER_STATUS_REGISTRY_FROZEN`；未覆盖未初始化时冻结、重复冻结或并发冻结。
- **调试期代码清理：** 冻结状态查询、话题数量查询、订阅者数量查询等调试观察接口，以及拓扑测试入口均已于 2026-07-18 删除；正式初始化流程仍保留“消息中心初始化 -> 各模块注册 -> 冻结 -> 创建任务”的生命周期。

## Application_MessageCenter_SimulatedFourTask_ThreeTopic_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-18 用户在真实硬件上持续运行四任务消息链，提供完整调试器状态截图并明确回复“这些都是对的”；随后要求清理测试函数、测试成员和测试文件，同日提交 `0677250` 完成收敛。
- **真实硬件对象和关键参数：** MSPM0G3507 + FreeRTOS；使用模拟数据而非真实视觉、姿态或电机业务数据。Vision任务每10 ms发布8字节序号/反码数据；INS任务每1 ms发布同格式数据；Robot任务每2 ms订阅两者并发布16字节整合数据；Motor_Control任务每2 ms订阅整合数据。三个测试话题分别为 `"mc_vision_to_robot"`、`"mc_ins_to_robot"`、`"mc_robot_to_motor"`；整合校验种子为 `0xA5A5A5A5`。
- **测试输入或操作步骤：** 初始化消息中心并在模拟模块初始化中注册3个发布者和3个订阅者；冻结注册表后创建并启动任务；Vision和INS各自持续递增发布序号及按位反码；Robot读取两类最新值，检查反码和序号单调性，允许跳过INS中间样本，并发布包含Robot/Vision/INS序号及异或校验值的整合消息；Motor读取整合消息并检查校验值和Robot序号单调性；持续运行至各关键成功计数均不小于100。
- **观察方式：** 调试器观察历史 `robot_message_center_topology_test_state` 中的发布/接收序号、成功计数、跳过更新计数、完整性错误、单调性错误、注册和操作错误、状态码、资源数量、冻结状态及总通过标志。
- **实际结果：** 最终截图记录 Vision发布序号/次数为207，INS发布序号/次数为9908，Robot最近接收Vision序号207、INS序号9882，Robot发布序号/次数207，Motor最近接收Robot/Vision/INS序号分别为207/207/9882，Motor接收次数207；`robot_vision_receive_count=207`、`robot_ins_receive_count=208`、`ins_skipped_update_count=9674`、Vision和Motor跳过计数均为0；三类完整性错误、三类单调性错误、注册错误、各任务操作错误及汇总失败计数均为0；初始化、注册、发布和冻结状态均为成功，`topic_count=3`、`subscriber_count=3`、`topology_ready=1`、`freeze_test_passed=1`、`all_passed=1`。
- **通过标准：** 三话题三订阅者注册成功并完成冻结；Vision、INS、Robot发布和Motor接收成功次数均不小于100；INS高频生产、Robot低频消费时允许且实际出现跳过中间更新；所有载荷完整性、序号单调性、注册和运行操作错误均为0；总通过标志为1。
- **覆盖范围：** 覆盖四个FreeRTOS任务之间的三段最新值消息传递、多个话题和订阅者、不同生产/消费频率、低频消费者跳过中间样本、高频消费者等待下一份新样本、Robot复用最近有效输入完成整合发布、8/16字节载荷复制、跨任务临界区保护、序号单调性和数据完整性检查。
- **关联调用链：** 测试版本 `Vision_Task` + `INS_Task` -> 已删除的 `application/test/robot_message_center_topology_test` -> `module/message_center` -> `Robot_Task` -> `module/message_center` -> `Motor_Control_Task`，共享状态保护经过 `bsp/rtos`。
- **对应代码：** `module/message_center/message_center.c`、`module/message_center/message_center.h`、`bsp/rtos/`、`application/robot.c`、`application/robot_task.c`；历史测试实现位于提交 `b6b8a28`，清理记录位于提交 `0677250`。
- **边界与限制：** 仅验证模拟序号和校验值，不代表真实上位机通信、ICM45686姿态数据、Robot业务整合或电机控制已经通过；当时1 ms INS周期只属于模拟发布测试，不能替代当前已验证的真实INS 7 ms周期；消息中心只保留最新值，未验证FIFO、中断上下文、版本号回绕、超过5小时连续运行、任务挂起恢复或静态池耗尽。
- **调试期代码清理：** `application/test/robot_message_center_topology_test.c/.h`、模拟话题数据结构、测试状态、四任务测试调用及三个诊断查询接口已于 2026-07-18 删除；正式 `module/message_center`、`bsp/rtos` 临界区和初始化/冻结生命周期保留。

## Module_CRC16_Modbus_KnownVector_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-25 用户在真实 MSPM0G3507 上通过调试器观察六组 CRC16/Modbus 结果，提供状态截图并明确回复“OK没问题，把测试收敛”。
- **真实硬件对象和关键参数：** MSPM0G3507 主控运行 `module/algorithm/crc` 的位运算 CRC16/Modbus 实现；初始值 `0xFFFF`，反射多项式 `0xA001`，发送时 CRC 低字节在前、高字节在后。
- **测试输入或操作步骤：** 固件启动时执行一次调试期 CRC 测试，依次计算标准字符串 `"123456789"`、进入闭环命令 CRC 前数据、四电机零速命令 CRC 前数据、四编码器清零命令 CRC 前数据、原文档13字节编码器反馈格式的 CRC 前数据和零长度空数据。
- **观察方式：** 调试器观察调试期全局状态 `robot_crc16_test_state` 中的六个计算结果、`pass_count` 和 `failure_mask`。
- **实际结果：** `ascii_crc=0x4B37`、`closed_loop_crc=0xB3C8`、`zero_speed_crc=0x7DFD`、`clear_encoder_crc=0xB20C`、`encoder_feedback_crc=0xF3B0`、`empty_data_crc=0xFFFF`、`pass_count=6`、`failure_mask=0`。
- **通过标准：** 六组结果全部与预期值一致，`pass_count=6` 且 `failure_mask=0`。
- **覆盖范围：** 覆盖 `CRC16_Modbus_Calculate` 对非空已知向量和零长度输入的计算，以及协议数值到线序低字节、高字节的解释；该用例不涉及 UART、DMA 或真实驱动板通信。
- **关联调用链：** 已删除的 `application/test/robot_crc16_test` -> `module/algorithm/crc`。
- **对应代码：** `module/algorithm/crc/crc16.c`、`module/algorithm/crc/crc16.h`。
- **边界与限制：** 反馈向量使用的是原文档13字节格式，仅验证 CRC 算法，不代表该旧反馈格式正确；当前驱动板实际21字节反馈及其解析由独立 UART DMA/设备 module 用例验证。未独立覆盖空指针且长度非零、超长输入、并发调用和其他 CRC16 参数变体。
- **调试期代码清理：** `application/test/robot_crc16_test.c`、`application/test/robot_crc16_test.h` 及 `Robot_Init` 中的测试调用已于 2026-07-25 删除；正式 CRC16/Modbus 算法接口保留。

## Module_MSPMotorDriver_21Byte_DMAFeedback_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-26 用户在真实 MSPM0G3507 主控和电机驱动板上运行反馈接收测试，提供调试器状态截图；截图显示 `test_complete=1`、`test_passed=1`，确认当前接收阶段达到约定的收敛条件。
- **真实硬件对象和关键参数：** MSPM0G3507 主控通过 UART1 接收电机驱动板主动反馈；`TX=B04`、`RX=B05`、115200 bps、8N1、DMA1、双缓冲单块长度32字节；驱动板约33 Hz发送21字节反馈，帧格式为 `0A 03 10`、四路大端有符号16位累计编码器、四路大端有符号16位速度、CRC_L和CRC_H。
- **测试输入或操作步骤：** 连接驱动板TX至主控B05并共地，驱动板持续主动发送反馈；module逐块消费UART BSP已经完成的32字节DMA缓冲，不要求DMA块边界与21字节协议帧边界一致；application中的2 ms调试任务持续读取最新有效反馈，并分别复算包头、CRC16/Modbus和八个有符号大端字段映射，运行至module有效帧数不少于1000。
- **观察方式：** 调试器观察 `robot_msp_motor_driver_test_state` 中的初始化状态、最新反馈、接收统计、原始帧、反馈序号、三类错误计数及完成/通过标志。
- **实际结果：** 截图记录 `observed_sequence=1301`、`new_feedback_count=427`、`unstable_snapshot_skip_count=0`、`header_error_count=0`、`crc_compare_error_count=0`、`mapping_error_count=0`；`init_ok=1`、`feedback_status=0`、`raw_frame_status=0`、`header_valid=1`、`crc_valid=1`、`mapping_valid=1`、`test_complete=1`、`test_passed=1`。根据测试入口的置位条件，`test_complete=1` 表示module有效帧计数已经不小于1000，`test_passed=1` 同时表示已同步后的接收CRC错误和协议失步计数均为0。
- **通过标准：** module至少解析1000个CRC正确的21字节反馈帧；初始化、正式反馈读取和调试原始帧读取成功；最新稳定快照的包头、CRC和八个字段映射正确；application三类错误计数、module已同步后的CRC错误计数及协议失步计数均为0。
- **覆盖范围：** 覆盖UART1 B05接收、DMA1双缓冲完成回调、32字节DMA块的连续消费、跨DMA块协议组帧、`0A 03 10`包头搜索、21字节定长帧、CRC16/Modbus低字节在前校验、CRC失败丢弃与重新找帧路径、四路累计编码器和四路速度的大端有符号16位解析、ISR与任务之间的一致快照保护，以及上层按反馈序号识别最新值。
- **关联调用链：** 测试版本 `application/robot`初始化和电机任务 -> 已删除的 `application/test/robot_msp_motor_driver_test` -> `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/uart` + `bsp/rtos` -> MSPM0 UART1/DMA1底层。
- **对应代码：** `module/motor/msp_motor_driver/msp_motor_driver.c`、`module/motor/msp_motor_driver/msp_motor_driver.h`、`module/algorithm/crc/crc16.c`、`module/algorithm/crc/crc16.h`、`bsp/uart/`、`bsp/rtos/`。
- **边界与限制：** 本条目只验证驱动板主动反馈接收；进入闭环和四电机速度发送由下一条独立用例覆盖，设置极性、清零编码器等其他发送指令仍未验证。未验证其他UART实例、引脚、波特率、DMA通道或DMA块长度。协议没有传输序号，无法仅靠反馈内容证明一帧未被整帧静默丢失；上层采用最新值语义，因此 `new_feedback_count` 小于module有效帧数属于允许行为。编码器和速度仅按协议原始 `int16_t` 输出，速度物理单位、溢出回绕、离线超时、多个驱动板实例、长时间压力和异常电气环境未覆盖。
- **调试期代码清理：** `application/test/robot_msp_motor_driver_test.c/.h`、`robot_msp_motor_driver_test_state`、`MSPMotorDriver_Debug_Get_Last_Frame`、module内部原始帧调试快照，以及 `Robot_Init`/电机任务中的测试调用已于2026-07-26删除；正式反馈结构体、接收统计及module注册/读取接口保留。

## Module_MSPMotorDriver_ClosedLoop_And_FourSpeed_TX_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-26 用户在真实电机驱动板上确认能够进入闭环，并确认速度定义范围为 `-50..50`、实际接入的电机通道为数组下标0和2；使用最终测试版本观察到这两个电机转动后，明确表示“不用再测试了，可以直接收敛了”。
- **真实硬件对象和关键参数：** MSPM0G3507主控通过UART1连接电机驱动板，`TX=B04`、`RX=B05`、115200 bps、8N1；实际连接两台电机，分别位于四电机数组下标0和2。测试版本的电机任务每100 ms调用一次，启动阶段累计发送5次进入闭环指令，相邻闭环调用间隔10次任务更新、约1 s；随后发送四电机速度 `[40, 0, 40, 0]`，速度协议有效范围由用户确认为 `-50..50`。
- **测试输入或操作步骤：** 上电后由application调试入口调用 `MSPMotorDriver_Register`；周期任务先通过 `MSPMotorDriver_Enter_Closed_Loop` 重复发送5次固定闭环帧，再调用 `MSPMotorDriver_Set_Four_Speeds` 发送 `[40, 0, 40, 0]`；观察实际连接在下标0和2通道的电机动作。
- **观察方式：** 实际观察两台车轮转动；联调过程中同时通过调试状态确认闭环与速度发送接口已被调用。
- **实际结果：** 驱动板能够进入闭环；发送 `[40, 0, 40, 0]` 后，用户确认实际接入的下标0和2两台电机均转动。
- **通过标准：** 重复闭环指令后驱动板进入闭环；发送四速度指令后，下标0和2两台已接入电机产生转动，下标1和3保持零速度指令。
- **覆盖范围：** 覆盖 `MSPMotorDriver_Register`、`MSPMotorDriver_Enter_Closed_Loop`、`MSPMotorDriver_Set_Four_Speeds`，UART1 B04阻塞发送，固定8字节闭环帧，17字节写四保持寄存器速度帧，四路速度的大端有符号16位编码，以及CRC16/Modbus低字节在前发送。
- **关联调用链：** 测试版本 `application/robot`初始化和100 ms电机任务 -> 已删除的 `application/test/robot_msp_motor_driver_test` -> `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/uart` -> MSPM0 UART1底层。
- **对应代码：** `module/motor/msp_motor_driver/msp_motor_driver.c`、`module/motor/msp_motor_driver/msp_motor_driver.h`、`module/algorithm/crc/crc16.c`、`module/algorithm/crc/crc16.h`、`bsp/uart/`。
- **边界与限制：** 只实测速度值40和零值组合，不代表 `-50..50` 内所有速度、负速度、边界值或越界输入行为均已验证；module按用户确认的协议范围要求调用者传入 `-50..50`，当前不执行自动限幅。未验证电机转向、实际反馈速度是否等于指令速度、动态跟踪误差、加减速过程、堵转、负载、掉线重发、停止响应、多个任务并发发送或其他UART配置。进入闭环指令重复发送5次是针对当前驱动板偶发接收不灵敏的测试策略，不属于module单次发送接口内部行为。
- **调试期代码清理：** `application/test/robot_msp_motor_driver_test.c/.h`、自动重复闭环/自动速度发送状态、调试全局变量及 `Robot_Init`/电机任务中的自动启动调用已于2026-07-26删除；正式注册、闭环发送、四速度发送和反馈读取接口保留。收敛后固件不会因本测试入口而上电自动转动，后续由正式底盘application决定初始化和发送时机。

## Application_PID_InternalDt_DualInstance_Switch_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-26 用户在真实 MSPM0G3507 上运行PID双实例自动切换测试，提供最终调试器状态截图；截图满足约定通过标准后，用户明确回复“可以收敛了”。
- **真实硬件对象和关键参数：** MSPM0G3507 + FreeRTOS；正式PID算法使用两个独立 `PIDInstance`，分别模拟循迹PID和角度PID；两者均配置 `kp=1.0`、`ki=1.0`、`kd=0.0`、`max_out=100.0`、`deadband=0.0`、`improve=PID_IMPROVE_NONE`；固定模拟输入 `measure=0.0`、`ref=1.0`。Robot任务以2 ms配置周期轮询测试；循迹模式每次任务运行均计算，角度模式只有在其PID内部时间基准显示距离上次计算不少于7000 us时才计算；每种模式持续约2 s。
- **测试输入或操作步骤：** 初始化BSP全局微秒时间戳和两个PID实例，初始进入循迹模式；循迹PID持续使用固定模拟误差计算约2 s；随后切换为角度模式，对即将启用的角度PID调用一次 `PID_Reset()`，切换当次不计算，后续按不小于7 ms的实际间隔计算；约2 s后以相同步骤切回循迹PID；重复切换并持续观察至少4次，最终实际记录19次切换。
- **观察方式：** 调试器观察已删除的调试期全局状态 `robot_pid_switch_test_state`，包括当前模式、模式起始时间、两个PID的当前/最小/最大 `dt`、P/I/D/总输出、计算次数、切换和复位检查次数、dt与数值错误计数以及完成/通过标志。
- **实际结果：** 最终截图记录 `tracking_calculate_count=4754`、`angle_calculate_count=1615`、`switch_count=19`、`reset_check_count=19`、`reset_error_count=0`、`dt_error_count=0`、`numeric_error_count=0`、`current_mode=1`、`initialized=1`、`test_complete=1`、`test_passed=1`。循迹PID记录 `tracking_dt_s=0.007004 s`、`tracking_min_dt_s=0.001300 s`、`tracking_max_dt_s=0.007298 s`、`tracking_pout=1.0`、`tracking_iout=1.994992`、`tracking_dout=0.0`、`tracking_out=2.994992`；角度PID记录 `angle_dt_s=0.014010 s`、`angle_min_dt_s=0.007012 s`、`angle_max_dt_s=0.053916 s`、`angle_pout=1.0`、`angle_iout=0.167992`、`angle_dout=0.0`、`angle_out=1.167992`。截图时当前角度模式已运行 `380203265-380035253=168012 us`，其积分输出约0.167992，与实际累计时间一致；上一循迹阶段积分输出约1.994992，与约2 s模式时长一致。
- **通过标准：** 至少完成4次模式切换；两个PID计算次数均持续增加；每次切换都检查目标PID复位状态且复位错误为0；实际 `dt` 为正、有限且不大于0.1 s；角度PID最小内部 `dt` 不小于0.007 s；PID计算不出现NAN或Inf；最终 `test_complete=1` 且 `test_passed=1`。
- **覆盖范围：** 覆盖 `PID_Init()`、`PID_Calculate()`、`PID_Reset()`，两个PID实例的配置与运行状态隔离，PID内部通过 `BSP_Time_Get_Us()`取得相邻计算入口真实时间间隔，微秒差值到秒的换算，不规则任务调度间隔下的积分累计，循迹/角度模式反复切换，以及切换时对即将启用实例执行Reset并刷新其时间基准。该调用链实际使用了已通过硬件测试的TIMG12全局微秒时间戳能力。
- **关联调用链：** 测试版本 `application/robot`初始化 -> 已删除的 `application/test/robot_pid_switch_test` -> 2 ms配置周期的 `Robot_Task` -> `module/algorithm/pid` -> `bsp/time` -> TIMG12。
- **对应代码：** `module/algorithm/pid/controller.c`、`module/algorithm/pid/controller.h`、`bsp/time/bsp_time.c`、`bsp/time/bsp_time.h`；板上调试入口 `application/test/robot_pid_switch_test.c/.h` 和确定性主机入口 `application/test/robot_pid_time_host_test.c` 已在本次收敛时删除。
- **边界与限制：** 本用例只使用固定模拟输入，不包含真实GS08RA灰度数据、真实INS姿态消息、循迹误差计算、目标角度生成、电机反馈或执行机构输出，因此不代表灰度循迹闭环、90°转向、断线续行、真实角度闭环、环路参数整定或电机控制已经通过。测试使用 `kd=0` 且未启用任何PID优化策略，未覆盖微分冲击、梯形积分、变速积分、积分限幅、微分先行、比例先行、输出/微分滤波和堵转错误处理。记录到的任务间隔只证明PID使用真实 `dt` 后数值一致，不证明当前Robot任务满足2 ms实时截止期，也不把角度模式最大约53.916 ms解释为正式角度环允许延迟。切换策略只验证“切换时Reset”，未验证保持积分状态的无扰切换。
- **调试期代码清理：** `application/test/robot_pid_switch_test.c`、`application/test/robot_pid_switch_test.h`、`application/test/robot_pid_time_host_test.c`、`robot_pid_switch_test_state`、两个模拟PID实例、调试期枚举/宏/接口，以及 `Robot_Init`和`Robot_Task`中的PID测试调用均已于2026-07-26删除；正式 `module/algorithm/pid` 和 `bsp/time` 保留。后续接入真实循迹或角度闭环时必须重新按层级定义测试用例。

## Application_Chassis_RearMotor_Channel_Mapping_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-26 用户在真实差速底盘上通过持续四路速度调试入口分别观察两个后轮，明确反馈“0对应右后轮，2对应左后轮”，随后确认该映射测试可以收敛；收敛后又明确确认通道0和2发送`-10`时两个后轮均能稳定反转。
- **真实硬件对象和关键参数：** MSPM0G3507主控、MSP串口电机驱动板和两后轮差速底盘；前部两个轮子为无动力辅助万向轮，后部两个轮子由驱动板通道0和2驱动；UART1使用`TX=B04`、`RX=B05`、115200 bps、8N1和DMA通道1；测试电机任务每40 ms调用一次，启动阶段发送5次进入闭环指令，相邻闭环指令间隔约40 ms，满足用户确认的至少20 ms间隔要求；速度协议有效范围为`-50..50`。
- **测试输入或操作步骤：** 上电后先连续发送5次进入闭环指令；随后电机任务每40 ms持续发送调试期`target_speed[4]`，初始值为`[10, 0, 0, 0]`；用户通过调试器修改四路速度，分别使通道0和通道2输出正速度，并观察对应后轮的位置和转动方向。
- **观察方式：** 直接观察架空底盘两个后轮的物理位置和转动方向；调试器可同时观察`target_speed[4]`、闭环发送次数、速度发送状态、反馈速度和反馈序号。
- **实际结果：** 用户确认驱动板数组下标0对应右后轮、数组下标2对应左后轮；两个后轮的速度命令大于0时均向底盘前进方向转动，发送`-10`时均能稳定反转。
- **通过标准：** 通道0和2均能对应到唯一且稳定的物理后轮；通道0确定为右后轮，通道2确定为左后轮；两个通道的正速度命令均对应车轮向前，`-10`命令均对应车轮稳定反转。
- **覆盖范围：** 覆盖application对正式电机驱动module的注册和周期调用、上电后5次进入闭环指令及约40 ms发送间隔、四路速度数组持续发送、通道0/2到左右后轮的物理映射，以及两个已连接通道的正速度前进和`-10`反转。关联调用链实际经过`MSPMotorDriver_Register`、`MSPMotorDriver_Enter_Closed_Loop`、`MSPMotorDriver_Set_Four_Speeds`、UART1阻塞发送和驱动板内部电机闭环。
- **关联调用链：** 测试版本`Robot_Init` -> 已删除的`application/test/robot_chassis_motor_mapping_test` -> 40 ms电机任务 -> `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/uart` -> MSPM0 UART1。
- **对应代码：** `module/motor/msp_motor_driver/msp_motor_driver.c`、`module/motor/msp_motor_driver/msp_motor_driver.h`、`bsp/board/bsp_board_config.h`、`bsp/uart/`、`module/algorithm/crc/`；调试期测试实现曾位于`application/test/robot_chassis_motor_mapping_test.c/.h`。
- **边界与限制：** 本用例只确认通道0/2的物理左右映射、正速度前进方向和`-10`稳定反转；未覆盖其他负速度、`-50..50`全部取值、命令速度与反馈速度的一致性、左右轮速度对称性、轮径和轮距、落地负载、直线行驶、原地旋转、加减速过程、堵转、急停、通信掉线、姿态角速度闭环或角度闭环。通道1和3未连接实际电机，不属于通过范围。5次进入闭环属于当前驱动板上电通信约束，不表示单次闭环命令已经具有可靠重试保证。
- **调试期代码清理：** `application/test/robot_chassis_motor_mapping_test.c`、`application/test/robot_chassis_motor_mapping_test.h`、`robot_chassis_motor_mapping_test_state`以及`Robot_Init`和40 ms电机任务中的测试调用已于2026-07-26删除；收敛后固件不再自动注册驱动板或发送速度。正式`bsp_board_config.h`电机UART配置、`module/motor/msp_motor_driver`和CRC/UART依赖保留，供后续正式底盘application使用。

## Application_INS_10ms_MotorEvent_CoScheduling_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-26 用户确认将INS任务改为10 ms的协同测试用例，烧录到真实硬件运行后明确反馈“没问题”；本条只按已确认用例收敛10 ms姿态发布与事件唤醒电机更新的调度结果。
- **真实硬件对象和关键参数：** MSPM0G3507主控、ICM45686六轴IMU、MSP串口电机驱动板和两后轮差速底盘；FreeRTOS总堆配置12 KB；INS任务优先级4、固定周期10 ms，电机任务优先级3；INS成功发布后通过任务通知唤醒电机任务，等待通知超时为50 ms；电机通道0为右后轮、通道2为左后轮。
- **测试输入或操作步骤：** 烧录10 ms版本固件，架空后轮并上电；保持IMU静止直至零偏校准和首次姿态发布完成；由INS任务每10 ms执行采集、预处理、EKF、消息发布和电机任务通知，电机任务在每份成功发布的新姿态到达后读取最新消息、计算调试期角速度PID并发送四路速度；连续运行至少60 s。
- **观察方式：** 调试器观察`ins_instance.diagnostics.ekf_dt_s`、`ekf_update_time_us`以及`robot_chassis_yaw_rate_test_state`中的`pid_dt_s`、`pid_calculate_count`、`speed_send_count`、`message_error_count`、`speed_send_error_count`和`ins_timeout_active`；同时观察任务是否持续运行及是否进入FreeRTOS断言。
- **实际结果：** 用户确认约定的10 ms协同运行测试没有问题；INS与电机更新持续运行，未反馈周期失稳、计数停止、消息/速度发送错误、姿态超时、FreeRTOS断言或程序卡死。此次未保留各变量的最终截图和精确极值，因此不记录未经用户提供的具体数值。
- **通过标准：** 连续运行至少60 s；`ekf_dt_s`和`pid_dt_s`约为9～11 ms；PID计算与速度发送计数持续增加且差值不持续扩大；消息错误和速度发送错误计数为0；稳定运行时`ins_timeout_active=0`；程序不进入断言或卡死。
- **覆盖范围：** 覆盖FreeRTOS 10 ms `xTaskDelayUntil`姿态调度、ICM45686轮询、IMU预处理、使用真实时间间隔的四元数EKF、24字节INS最新值消息发布与读取、INS成功发布后的任务通知、电机任务事件唤醒、角速度PID按新姿态样本计算、通道0/2差速速度发送，以及50 ms无通知超时检查在正常运行时不误触发。
- **关联调用链：** `application/robot_task`的INS任务 -> `application/ins` -> `module/imu/icm45686` + `module/imu/imu_preprocess` + `module/algorithm/kalman` -> `module/message_center` -> 电机任务通知 -> `application/test/robot_chassis_yaw_rate_test` -> `module/algorithm/pid` + `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/spi` + `bsp/uart` + `bsp/time` + `bsp/rtos`。
- **对应代码：** `application/robot_task.c`、`application/ins/`、`application/test/robot_chassis_yaw_rate_test.c`、`application/test/robot_chassis_yaw_rate_test.h`、`module/imu/`、`module/algorithm/kalman/`、`module/algorithm/pid/`、`module/message_center/`、`module/motor/msp_motor_driver/`、`module/algorithm/crc/`、`bsp/spi/`、`bsp/uart/`、`bsp/time/`和`bsp/rtos/`。
- **边界与限制：** 本用例只证明当前硬件和参数下10 ms姿态任务与事件驱动电机更新能够协同持续运行，不重新扩大原7 ms姿态测试对姿态动态精度、静态漂移和全部姿态范围的结论，也不代表当前角速度PID参数已经完成闭环性能整定。未验证落地负载下的目标角速度跟踪误差、超调、稳态误差、扰动恢复、急停、通信断线、长时间压力、不同任务优先级或其他周期；从约142.9 Hz降为100 Hz后的控制性能仍应在独立角速度闭环用例中验收。
- **调试期代码清理：** `application/test/robot_chassis_yaw_rate_test.c/.h`、`robot_chassis_yaw_rate_test_state`、固定目标角速度与PID参数、`Robot_Chassis_Yaw_Rate_Test_Init()`、`Robot_Chassis_Yaw_Rate_Test_Update()`以及电机任务中的调试调用仍保留，用于后续角速度闭环调参与验收；只有在该闭环用例由用户确认通过并收敛为正式底盘控制后才能删除或替换。

## Application_Chassis_YawRate_ClosedLoop_Negative90dps_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-26 用户在真实差速底盘上完成角速度内环调试后明确反馈“现在角速度闭环已通过”，并要求保留当前参数；本条保存最终通过版本的参数和最小验证边界。
- **真实硬件对象和关键参数：** MSPM0G3507主控、ICM45686六轴IMU、MSP串口电机驱动板和两后轮差速底盘；INS及角速度PID按每份成功发布的新姿态约10 ms更新。最终固定目标角速度为`-90.0 deg/s`，其中俯视顺时针为正、逆时针为负；PID参数为`Kp=0.4`、`Ki=0.0`、`Kd=0.0`、`deadband=0.0`、`improve=PID_IMPROVE_NONE`，差速输出绝对值上限为`30.0`。通道0为右后轮且命令为`-turn_output`，通道2为左后轮且命令为`turn_output`，通道1和3保持0。
- **测试输入或操作步骤：** 烧录最终参数版本；上电后至少发送5次进入闭环指令，相邻成功尝试间隔不小于20 ms；保持IMU静止直至校准和首次姿态发布完成；随后持续给定`-90.0 deg/s`目标，由角速度PID使用INS机体Z轴角速度反馈计算差速输出并驱动底盘旋转，用户在真实底盘上完成参数调节并观察最终闭环响应。
- **观察方式：** 直接观察底盘旋转方向和闭环运动表现；调试器观察`robot_chassis_yaw_rate_test_state`中的`target_yaw_rate_dps`、`measured_yaw_rate_dps`、`yaw_rate_error_dps`、`turn_output`、`pid_dt_s`、`motor_speed[4]`、PID计算/速度发送计数、消息与发送状态以及INS超时标志。
- **实际结果：** 最终源码参数为目标`-90.0 deg/s`、`Kp=0.4`、`Ki=0.0`、`Kd=0.0`、输出限幅`30.0`；用户完成实际调试后确认当前角速度闭环通过。用户未提供最终波形截图、稳态误差、超调量、上升时间或调节时间的数值，因此本记录不补写未经测量的性能指标。
- **通过标准：** 在当前硬件、10 ms更新周期和`-90.0 deg/s`固定目标下，底盘按约定负Yaw方向旋转；角速度反馈能够形成有效闭环，响应不发散且无用户不可接受的持续振荡；电机速度发送持续成功，运行期间不因INS消息中断进入超时零速；最终闭环表现由用户确认可接受。
- **覆盖范围：** 覆盖真实INS机体Z轴角速度反馈、最新值消息读取、PID实际时间间隔、纯比例角速度控制、输出限幅、负目标角速度、左右后轮差速符号、通道0/2速度发送及实际底盘旋转闭环。当前参数可作为后续Yaw角度外环输出到角速度内环时的已验证基准参数。
- **关联调用链：** `application/robot_task`的INS任务 -> `application/ins` -> `module/imu` + `module/algorithm/kalman` -> `module/message_center` -> 电机任务通知 -> `application/test/robot_chassis_yaw_rate_test` -> `module/algorithm/pid` -> `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/spi` + `bsp/uart` + `bsp/time` + `bsp/rtos` -> 电机驱动板和差速后轮。
- **对应代码：** `application/robot_task.c`、`application/ins/`、`application/test/robot_chassis_yaw_rate_test.c`、`application/test/robot_chassis_yaw_rate_test.h`、`module/algorithm/pid/`、`module/message_center/`、`module/motor/msp_motor_driver/`、`module/algorithm/crc/`、`module/imu/`、`bsp/spi/`、`bsp/uart/`、`bsp/time/`和`bsp/rtos/`。
- **边界与限制：** 参数只对当前底盘、电机、电池电压和负载条件、轮径轮距、IMU安装方向、10 ms更新周期及`-90.0 deg/s`测试点具有已确认依据；未验证其他正负目标角速度、目标阶跃范围、不同地面、电池电压变化、负载变化、堵转和外力扰动。`Ki=0`和`Kd=0`表示当前实际通过的是纯比例角速度环，不代表积分或微分项无效。由于没有量化波形，本条不能推导具体带宽、稳态误差、超调或调节时间，也不代表Yaw角度外环已经通过。
- **调试期代码清理：** 最终参数已在本记录中保留一份；`application/test/robot_chassis_yaw_rate_test.c/.h`及其调试状态、固定目标和任务入口暂时继续保留，供下一阶段接入Yaw角度外环。后续迁移到正式底盘application时，应将本参数作为初始基准写入正式配置，并在正式调用链上重新完成受影响的硬件复测后再删除调试期入口。

## Application_Chassis_YawAngle_YawRate_Cascade_RelativeNegative90_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-27 用户在真实差速底盘上完成Yaw角度外环与角速度内环串级测试后明确反馈“角度双环已通过验证没有问题，这个测试可以收敛”。
- **真实硬件对象和关键参数：** MSPM0G3507主控、ICM45686六轴IMU、MSP串口电机驱动板和两后轮差速底盘；INS及两级PID由每份成功发布的新姿态约10 ms触发更新。相对Yaw目标为`-90.0 deg`，俯视顺时针为正、逆时针为负；角度外环参数为`Kp=1.0`、`Ki=0.0`、`Kd=0.0`、`deadband=0.0`、`improve=PID_IMPROVE_NONE`，目标角速度输出限幅为`±90.0 deg/s`；角速度内环参数为`Kp=0.4`、`Ki=0.0`、`Kd=0.0`、`deadband=0.0`、`improve=PID_IMPROVE_NONE`，差速输出限幅为`±30.0`。通道0为右后轮且命令为`-turn_output`，通道2为左后轮且命令为`turn_output`。
- **测试输入或操作步骤：** 将底盘放在平整地面并预留转动空间；上电后至少发送5次进入闭环指令，相邻发送间隔不小于20 ms；保持IMU静止直至校准和首次姿态发布完成；首次取得有效INS消息时以连续`yaw_total_deg`记录初始Yaw并建立`initial_yaw_deg-90.0 deg`目标，复位角度和角速度PID并发送一次零速；后续每份新姿态先由角度外环计算限幅目标角速度，再由角速度内环计算差速输出并持续保持目标角度。
- **观察方式：** 直接观察底盘逆时针旋转、接近目标时减速以及到位后的保持表现；调试器观察`robot_chassis_yaw_rate_test_state`中的`target_captured`、`initial_yaw_deg`、`target_yaw_deg`、`measured_yaw_deg`、`yaw_angle_error_deg`、`target_yaw_rate_dps`、`measured_yaw_rate_dps`、`yaw_rate_error_dps`、`turn_output`、`motor_speed[4]`、两级PID的`dt`和计算计数、消息/速度发送错误以及INS超时状态。
- **实际结果：** 用户确认当前角度双环在真实硬件上验证通过且没有问题，测试可以收敛；按已确认用例，底盘能够完成相对逆时针90°旋转、接近目标时降低目标角速度并保持目标，运行中未反馈持续旋转、发散、不可接受的持续振荡、消息/速度发送错误或INS超时。本次未提供最终波形截图及角度误差、超调量、调节时间的精确数值，因此不补写未经记录的量化结果。
- **通过标准：** 底盘按俯视逆时针方向转动；`target_yaw_deg`等于`initial_yaw_deg-90.0 deg`；角度外环目标角速度始终处于`±90.0 deg/s`，内环差速输出始终处于`±30.0`；最终相对角度误差不超过`±5 deg`并连续保持至少5 s；不出现用户不可接受的持续振荡；消息与速度发送错误计数为0，稳定运行时INS超时标志为0。用户明确确认本用例通过。
- **覆盖范围：** 覆盖连续Yaw相对目标建立、无需`±180 deg`折返的角度误差、两个独立PID实例的串级计算、角度外环目标角速度限幅、已通过角速度内环的动态目标输入、两级PID实际时间间隔、首次目标建立时的双PID复位和零速发送、通道0/2差速符号、真实底盘相对逆时针90°旋转及目标保持；50 ms INS超时路径在正常运行时未误触发。
- **关联调用链：** `application/robot_task`的INS任务 -> `application/ins` -> `module/imu` + `module/algorithm/kalman` -> `module/message_center` -> 电机任务通知 -> `application/test/robot_chassis_yaw_rate_test`的角度外环与角速度内环 -> `module/algorithm/pid` + `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/spi` + `bsp/uart` + `bsp/time` + `bsp/rtos` -> 电机驱动板和差速后轮。
- **对应代码：** `application/robot.c`、`application/robot_task.c`、`application/ins/`、`application/test/robot_chassis_yaw_rate_test.c`、`application/test/robot_chassis_yaw_rate_test.h`、`module/algorithm/pid/`、`module/message_center/`、`module/motor/msp_motor_driver/`、`module/algorithm/crc/`、`module/imu/`、`bsp/spi/`、`bsp/uart/`、`bsp/time/`和`bsp/rtos/`。
- **边界与限制：** 本用例只验证当前硬件、安装方向、电池与负载条件、10 ms更新周期以及相对`-90.0 deg`测试点；未验证正方向角度、其他角度范围、跨多圈目标、不同地面与负载、电池电压变化、外力扰动、急停、堵转、通信断线恢复或正式运动模式切换。两级PID当前均为纯比例控制，不能据此推导积分、微分或其他优化策略的效果；未记录量化波形，因此不能声明具体带宽、超调、稳态误差或调节时间。
- **调试期代码清理：** 本次已将通过结论和两级PID参数完整保留在本记录中。`application/test/robot_chassis_yaw_rate_test.c/.h`、`robot_chassis_yaw_rate_test_state`、固定相对目标、两级PID调试实例和`Robot_Chassis_Yaw_Rate_Test_Init/Update()`仍由当前固件调用，尚未删除；原因是`application/chassis/chassis.c`为用户正在修改的正式底盘草稿，本次不覆盖该文件。后续迁移到正式`Chassis`接口时必须先确认独立复测用例，迁移完成并由用户在真实硬件复测通过后，才能删除调试期入口并更新本条适用代码。

## Module_LineTracker_8Channel_BlackLine_Position_Deterministic_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-27 用户将确定性位置解算测试固件烧录到真实MSPM0G3507，提供调试器状态截图；截图记录全部八个用例通过，随后用户明确回复“可以收敛”。
- **真实硬件对象和关键参数：** MSPM0G3507主控；算法固定处理八路输入，通道`[0]..[7]`按用户确认的车体左侧到右侧排列，位置权重为`[-3.5,-2.5,-1.5,-0.5,0.5,1.5,2.5,3.5]`，丢线最小总强度为`0.5`。本用例没有读取真实GS08RA，历史黑色数据`[262,306,304,311,325,296,308,276]`和白色数据`[1578,1856,1982,2068,2153,1914,1901,1628]`只作为确定性输入夹具，不作为后续正式标定值。
- **测试输入或操作步骤：** 在`Robot_Init`中初始化位置解算实例；依次构造通道`0+1`、`1+2`、`2+3`、`3+4`、`4+5`、`5+6`、`6+7`取各自黑色夹具值且其余通道取白色夹具值的七个相邻双通道黑线输入；最后输入八路全白夹具值；测试期间不初始化或发送电机命令。
- **观察方式：** 调试器观察已删除的`robot_line_tracker_test_state`，包括初始化状态、八个用例记录、通过位图、通过数量、完成标志和总通过标志；同时确认测试固件未驱动电机。
- **实际结果：** 用户截图记录`pass_mask=0x00FF`、`init_status=0`、`passed_count=8`、`test_complete=1`、`all_passed=1`。按测试判定逻辑，七个双通道用例的位置分别在`-3,-2,-1,0,1,2,3`的`±0.1`误差内，全白用例返回`LINE_TRACKER_STATUS_LOST_LINE`；用户确认本用例可以收敛。
- **通过标准：** 七个双通道位置用例全部返回成功，位置分别为`-3,-2,-1,0,1,2,3`且绝对误差不超过`0.1`；通道`3+4`位置绝对值不超过`0.1`；全白输入明确返回丢线且不发生除零、NAN或无穷值；最终`pass_mask=0x00FF`、`passed_count=8`、`test_complete=1`、`all_passed=1`。
- **覆盖范围：** 覆盖`LineTracker_Init`的有效黑白配置复制，八路逐通道黑白归一化，归一化结果`0..1`限幅，固定左右权重的黑线强度质心，双通道对称位置计算，总强度累加，最小总强度丢线判断，以及目标MCU上的单精度浮点计算。实际调用链没有经过GPIO、ADC、GS08RA module、消息中心、PID、INS或电机。
- **关联调用链：** 测试版本`Robot_Init` -> 已删除的`application/test/robot_line_tracker_test` -> `module/algorithm/line_tracker`。
- **对应代码：** `module/algorithm/line_tracker/line_tracker.c`、`module/algorithm/line_tracker/line_tracker.h`；板上调试入口曾位于`application/test/robot_line_tracker_test.c/.h`。
- **边界与限制：** 本用例只验证固定双通道黑线和全白丢线的确定性算法输入，不代表真实GS08RA安装后的黑白标定、实时扫描、环境光和安装高度变化、模拟中间灰度、噪声抖动、单通道或三通道覆盖、全黑/十字线、边缘丢线、动态赛道位置、任务周期、消息发布、循迹PID、目标Yaw角速度、左右轮差速或整车循迹闭环已经通过。历史黑白数据必须按用户要求在当前实际安装和赛道环境中重新标定后，才能作为后续真实位置解算配置。
- **调试期代码清理：** `application/test/robot_line_tracker_test.c`、`application/test/robot_line_tracker_test.h`、`robot_line_tracker_test_state`、确定性输入夹具、调试期结构体/宏/接口及`Robot_Init`测试调用已于2026-07-27删除；正式`module/algorithm/line_tracker`保留。电机控制application当前仍未启用，电机任务只周期让出处理器，避免下一阶段测试前发生非预期运动。

## Module_LineTracker_RealCalibration_Deadband_Position_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-27 用户将实测标定固定数组测试固件烧录到真实MSPM0G3507，提供调试器状态及四组强度截图；截图满足约定通过标准后，用户回复“可以”，确认本用例可以收敛并同意进入实时application测试。
- **真实硬件对象和关键参数：** MSPM0G3507主控；八路输入按车体左侧到右侧排列，位置权重为`[-3.5,-2.5,-1.5,-0.5,0.5,1.5,2.5,3.5]`；实测全黑均值为`[1728,1989,2144,2186,2167,1990,2005,1782]`，实测全白均值为`[2992,3338,3504,3609,3656,3431,3516,3164]`；黑线强度死区为`0.20`且死区以上重新映射到`0..1`，丢线最小总强度为`0.3`。
- **测试输入或操作步骤：** 在`Robot_Init`中运行一次固定数组测试；依次输入左侧黑线均值`[2394,2231,2744,3442,3704,3416,3425,3072]`、中间黑线均值`[2917,3244,3247,2762,2633,3001,3438,3131]`、右侧黑线均值`[2815,3255,3402,3483,3527,2796,2298,2428]`和全白均值；测试期间电机控制application保持停用。
- **观察方式：** 调试器观察`robot_line_tracker_real_test_state`中的四组`outputs`、`statuses`、`init_status`、`pass_mask`、`passed_count`、`test_complete`和`all_passed`，并展开各组`line_strength`。
- **实际结果：** 左、中、右三组均返回`LINE_TRACKER_STATUS_OK`，总强度分别为约`1.5657`、`1.2258`、`1.4741`，位置分别为约`-2.4316`、`+0.1973`、`+2.5780`；全白组八路强度、总强度和位置均为0并返回`LINE_TRACKER_STATUS_LOST_LINE`。最终`statuses=[0,0,0,4]`、`init_status=0`、`pass_mask=0x0F`、`passed_count=4`、`test_complete=1`、`all_passed=1`。
- **通过标准：** 左侧位置位于`[-3.0,-1.8]`，中间位于`[-0.5,+0.5]`，右侧位于`[+1.8,+3.0]`，三组均返回成功；全白返回丢线；最终四个用例全部通过且不发生除零、NAN或无穷值。
- **覆盖范围：** 覆盖当前实测逐通道黑白标定、强度限幅、`0.20`弱响应死区移除与重新映射、八路强度累加、固定权重质心、`0.3`总强度丢线判断及目标MCU单精度浮点执行。实际调用链没有在本用例运行期间读取GPIO、ADC或GS08RA，也没有经过PID、INS或电机。
- **关联调用链：** 测试版本`Robot_Init` -> `application/test/robot_line_tracker_real_test` -> `module/algorithm/line_tracker`。
- **对应代码：** `module/algorithm/line_tracker/line_tracker.c`、`module/algorithm/line_tracker/line_tracker.h`；板上调试入口曾位于`application/test/robot_line_tracker_real_test.c/.h`。
- **边界与限制：** 固定输入取自当前安装和光照条件下的实测均值，但本用例自身只验证这些数组进入算法后的确定性结果；不代表实时GS08RA扫描、光照显著变化、安装高度变化、车体运动、弯道、十字线、边缘丢线、任务实时性、循迹PID、差速输出或整车闭环已经通过。后续若修改标定值、死区、丢线阈值或位置权重，必须重新验证受影响用例。
- **调试期代码清理：** `application/test/robot_line_tracker_real_test.c`、`application/test/robot_line_tracker_real_test.h`、`robot_line_tracker_real_test_state`、固定输入夹具及`Robot_Init`测试调用已于2026-07-27删除；正式`module/algorithm/line_tracker`和已验证配置结论保留，下一阶段改用独立实时application调试入口。

## Module_GS08RA_Channel7_To_Channel0_Settling_Discard_Test

- **所属层级：** `module`
- **用户确认依据及日期：** 2026-07-27 用户在真实MSPM0G3507与GS08RA上完成全白和仅最右侧通道7覆盖黑线的两次连续采样，提供调试器统计截图；通道0跨场景均值差满足约定标准后，用户回复“可以”，确认本用例可以收敛并继续最终安装状态全黑标定。
- **真实硬件对象和关键参数：** MSPM0G3507主控 + GS08RA八路灰度传感器；S0=B22、S1=B11、S2=B26、OUT=B24/ADC0_CH5；12位ADC；每次选通一个通道后先执行并丢弃一次阻塞式ADC转换，再使用5次ADC转换均值作为该通道结果；数组通道顺序为0到7；每个场景累计1000次成功八通道扫描。
- **测试输入或操作步骤：** 第一次保持八路全部位于白色区域并完成1000次统计；第二次保持相同安装高度与光照，让最右侧通道7覆盖黑线且通道0仍位于白色区域，再完成1000次统计。修复前右侧黑线实时测试曾重复记录通道0值约2373到2389、死区处理后假黑线强度约0.35，作为切换残留基线。
- **观察方式：** 调试器观察`robot_gs08ra_test_state`中的`mean_values`、`range_values`、`sample_count`、`scan_error_count`和时间统计；重点比较两场景的通道0均值，并确认通道7对黑线产生明显响应。
- **实际结果：** 丢弃首样本后，全白均值为`[2461,3007,3129,3230,3370,3013,3122,2654]`；通道7黑线场景均值为`[2453,2960,3060,3144,3253,2898,2836,1746]`，各通道极差为`[15,13,13,14,13,15,14,12]`。通道0跨场景均值差为`abs(2461-2453)=8`；通道7均值下降`2654-1746=908`。通道7黑线场景记录`sample_count=1000`、`scan_error_count=0`、采样间隔`1997512 us`；全白截图中的均值已由测试代码在1000次成功扫描完成后生成。
- **通过标准：** 通道0全白均值与通道7黑线场景均值的绝对差不超过100；通道7必须产生明显黑白变化；1000次统计过程中不出现扫描错误。
- **覆盖范围：** 覆盖GS08RA从通道7回绕切换到通道0以及其余逐通道切换、每次切换后丢弃一次ADC转换、随后5次均值读取、12位反相换算、1000次连续扫描稳定性、GPIO三位选通和B24 ADC输入。该用例实际使用当前B22/B11/B26/B24接线，并证明原通道0右侧假响应主要来自切换后立即采样，而不是需要单独修改通道0标定。
- **关联调用链：** 测试版本`Robot_Init`/`Robot_Task` -> `application/test/robot_gs08ra_test` -> `module/gs08ra` -> `bsp/gpio` + `bsp/adc` -> 逐飞GPIO/ADC底层驱动。
- **对应代码：** `module/gs08ra/gs08ra.c`、`module/gs08ra/gs08ra.h`、`bsp/gpio/`、`bsp/adc/`、`application/test/robot_gs08ra_test.c`和`application/test/robot_gs08ra_test.h`。
- **边界与限制：** 只验证当前接线、12位ADC、丢弃1次转换和5次均值的组合；未比较丢弃更多转换或固定微秒建立时间，未覆盖其他ADC引脚、其他均值次数、其他GS08RA实例、并发扫描、显著光照变化、安装高度变化和动态车体振动。本次全白值相对上一轮标定整体变化，因此旧黑白标定不能直接沿用，必须在当前最终安装条件下重新采集全部八路黑色参考后再复测实时循迹。
- **调试期代码清理：** `robot_gs08ra_test_state`、表面选择宏和连续采样入口当前继续保留，用于紧接着完成最终安装状态全黑标定；实时循迹调试入口暂时保留但不在当前固件调用。完成黑白标定并迁回实时链路后，应删除或停用本统计入口。

## Application_GS08RA_FinalInstallation_BlackWhite_Calibration_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-27 用户在真实硬件最终安装状态下分别完成全白和全黑1000次连续采样，提供调试器统计截图；八路黑白间隔和采样极差满足约定标准后，用户明确回复“可以收敛，更新实时标定”。
- **真实硬件对象和关键参数：** MSPM0G3507主控 + GS08RA八路灰度传感器；S0=B22、S1=B11、S2=B26、OUT=B24/ADC0_CH5；12位ADC；每个通道切换后丢弃一次ADC转换，再取5次转换均值；每种表面累计1000次成功八通道扫描；传感器保持最终安装高度和当时赛道光照。
- **测试输入或操作步骤：** 源码先选择全白场景，将八个探头全部置于白色区域，重新编译烧录并完成1000次统计；随后源码选择全黑场景，使用足够宽的黑色区域覆盖全部八个探头，重新编译烧录并完成1000次统计；测试期间电机控制application保持停用。
- **观察方式：** 调试器观察`robot_gs08ra_test_state`中的`mean_values`、`range_values`、`sample_count`、`scan_error_count`、`test_complete`和`test_passed`，将两次固件的逐通道均值配对计算黑白间隔。
- **实际结果：** 最终全白均值为`[2461,3007,3129,3230,3370,3013,3122,2654]`；最终全黑均值为`[1636,2009,2059,2024,2131,1668,1666,1403]`；逐通道白减黑间隔为`[825,998,1070,1206,1239,1345,1456,1251]`，最小间隔为825。全黑极差为`[13,16,12,12,15,14,12,13]`，范围12到16；1000次成功扫描间隔约`1997512 us`。用户确认错误计数符合通过条件并允许收敛。
- **通过标准：** 两个场景均完成1000次成功扫描且扫描错误为0；每个通道白色均值减黑色均值不小于300；各通道连续采样极差不大于30。
- **覆盖范围：** 覆盖当前最终安装和光照条件下的八路全白/全黑参考采集、每通道丢弃首个ADC转换、5次均值、1000次连续扫描统计、B22/B11/B26选择线和B24 ADC输入，并形成后续实时`LineTracker`配置使用的逐通道黑白数组。
- **关联调用链：** 测试版本`Robot_Init`/`Robot_Task` -> `application/test/robot_gs08ra_test` -> `module/gs08ra` -> `bsp/gpio` + `bsp/adc` -> 逐飞GPIO/ADC底层驱动。
- **对应代码：** `application/test/robot_gs08ra_test.c`、`application/test/robot_gs08ra_test.h`、`module/gs08ra/`、`bsp/gpio/`和`bsp/adc/`。
- **边界与限制：** 标定仅适用于当前传感器、接线、安装高度和相近光照；显著改变高度、环境光、赛道材料、供电或传感器后必须重新采集。该用例只建立参考数据，不代表新标定下的实时丢线、左中右位置、任务周期、循迹PID或整车闭环已经通过。旧实时循迹截图使用上一轮标定，不能作为新配置的通过依据。
- **调试期代码清理：** `robot_gs08ra_test_state`、表面选择宏和1000次统计入口继续保留在源码中用于重新标定，但已从当前`Robot_Init`和`Robot_Task`调用链退出；当前固件重新启用独立实时循迹调试入口。正式标定管理接口完成后应删除或收敛这些调试期成员。

## Application_GS08RA_LineTracker_FinalCalibration_Live_Position_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-27 用户将最终安装状态的黑白标定写入实时循迹固件，在真实MSPM0G3507、GS08RA和白底黑线赛道上依次完成全白、左侧黑线、中间黑线和右侧黑线测试并提供调试器截图；用户同意将右侧通过范围按算法物理输出范围修正为`[+1.5,+3.5]`后，明确回复“可以收敛”。
- **真实硬件对象和关键参数：** MSPM0G3507主控 + GS08RA八路灰度传感器；从车尾向车头看，数组通道`[0]..[7]`按车体左侧到右侧排列；S0=B22、S1=B11、S2=B26、OUT=B24/ADC0_CH5；12位ADC；每通道切换后丢弃一次ADC转换，再取5次转换均值。`LineTracker`黑色标定为`[1636,2009,2059,2024,2131,1668,1666,1403]`，白色标定为`[2461,3007,3129,3230,3370,3013,3122,2654]`，位置权重为`[-3.5,-2.5,-1.5,-0.5,+0.5,+1.5,+2.5,+3.5]`，黑线强度死区为`0.20`并在死区以上重新映射到`0..1`，丢线最小总强度为`0.3`。Robot任务配置2 ms延时并连续执行实时扫描和位置解算，电机控制未启用。
- **测试输入或操作步骤：** 烧录最终实时标定固件，保持传感器安装高度和环境光基本不变；先将八路探头全部置于白色区域，再将约覆盖两路探头宽度的黑线分别置于阵列左侧、中间和右侧；每个场景保持静止并等待连续扫描计数稳定递增，测试期间不发送电机命令。
- **观察方式：** 调试器观察`robot_line_tracker_live_test_state`中的`latest_values[8]`、逐通道`line_strength[8]`、`total_strength`、`position`、`scan_success_count`、`scan_error_count`、`position_valid_count`、`lost_line_count`、`calculate_error_count`、各级状态码和`initialized`。
- **实际结果：**
  - 全白场景原始值为`[2469,2999,3119,3205,3269,2877,2991,2551]`，八路黑线强度均为0，`total_strength=0`、`position=0`，连续扫描成功计数记录为3788，`scan_error_count=0`，按`LINE_TRACKER_STATUS_LOST_LINE`处理。
  - 左侧黑线原始值为`[2208,2017,2026,2908,3367,3010,3074,2538]`，主要响应位于通道1和2，`total_strength≈2.2071`、`position≈-2.0314`，连续扫描成功计数记录为5315，`scan_error_count=0`。
  - 中间黑线主要响应强度为通道3约`0.3615`、通道4为`1.0`、通道5约`0.3420`，`total_strength≈1.7035`、`position≈+0.4885`，连续扫描成功计数记录为1392，`scan_error_count=0`；截图在变量更新过程中暂停，`position_valid_count=1391`比`scan_success_count`少1，不作为扫描或计算错误。
  - 右侧黑线主要响应强度为通道6约`0.6420`、通道7为`1.0`，通道0强度保持0，`total_strength≈1.6420`、`position≈+3.1090`，`scan_success_count=position_valid_count=3090`，`scan_error_count=0`、`calculate_error_count=0`。
- **通过标准：** 全白场景八路强度和总强度为0并返回丢线；左侧位置位于`[-3.0,-1.5]`，中间位置位于`[-0.6,+0.6]`，右侧位置位于`[+1.5,+3.5]`；三个黑线场景均取得有效位置；扫描错误和位置计算错误保持为0；右侧黑线时通道0不得再次出现由通道7切换残留造成的假黑线响应。右侧上限由原计划`+3.0`修正为算法固定权重允许的`+3.5`，本次实际值`+3.1090`由用户确认接受并收敛。
- **覆盖范围：** 覆盖当前最终黑白标定在实时传感器输入上的全白丢线、左中右静态位置方向与范围、八路逐通道强度归一化、`0.20`死区移除和重新映射、固定权重强度质心、`0.3`总强度丢线判断、通道7切换到通道0时丢弃首个ADC转换、5次均值、B22/B11/B26选通、B24 ADC输入以及Robot任务中的连续组合调用。结果同时验证右侧场景的通道0切换残留问题在当前链路中不再出现。
- **关联调用链：** `application/robot`初始化 -> `application/robot_task`的Robot任务 -> `application/test/robot_line_tracker_live_test` -> `module/gs08ra` + `module/algorithm/line_tracker` -> `bsp/gpio` + `bsp/adc` -> 逐飞GPIO/ADC底层驱动。
- **对应代码：** `application/robot.c`、`application/robot_task.c`、`application/test/robot_line_tracker_live_test.c`、`application/test/robot_line_tracker_live_test.h`、`module/gs08ra/`、`module/algorithm/line_tracker/`、`bsp/gpio/`和`bsp/adc/`。
- **边界与限制：** 本用例只验证当前传感器、接线、安装高度、相近光照和静止人工摆放的白底黑线场景；2 ms是任务配置延时，不代表完整八路扫描必然达到500 Hz。中间实测位置约`+0.4885`，说明当前几何中心、摆线位置或通道响应仍存在固定右偏，本条只确认其落在约定中间范围内，不代表零偏已经消除。未覆盖显著光照或高度变化、车体运动和振动、直线动态误差、弯道、急弯、交叉线、断线后搜索、全黑、多线选择、赛道边缘、PID、目标Yaw角速度、左右轮差速、电机输出或整车循迹闭环；修改接线、标定值、死区、丢线阈值、位置权重、采样方式或任务调用关系后必须重新验证受影响用例。
- **调试期代码清理：** `application/test/robot_line_tracker_live_test.c/.h`、`robot_line_tracker_live_test_state`、实时初始化/更新接口及其计数和状态成员仍作为调试期代码由当前固件调用，用于下一阶段在电机禁用条件下接入循迹控制器并观察输入输出；`application/test/robot_gs08ra_test.c/.h`中的表面选择宏和1000次标定统计入口仍保留但未进入当前调用链。正式循迹application和标定管理接口完成、且其独立真实硬件用例通过后，应删除或收敛这些调试期入口与成员。

## Application_LineTracker_PID_CenterCompensation_Output_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-27 用户在真实MSPM0G3507、GS08RA和白底黑线赛道上完成电机禁用的实时循迹PID输出观察；先确认无补偿时黑线偏左输出为正、偏右输出为负、居中方向符合预期且丢线输出为0，随后报告本轮物理居中位置为正值约`+0.18`。源码将中心参考修改为`+0.18`并重新烧录后，用户确认约定的居中、左右、丢线、有效标志和错误计数条件均符合，明确回复“可以收敛”。
- **真实硬件对象和关键参数：** MSPM0G3507主控 + GS08RA八路灰度传感器；S0=B22、S1=B11、S2=B26、OUT=B24/ADC0_CH5；12位ADC；每通道切换后丢弃一次ADC转换，再取5次转换均值；黑色标定为`[1636,2009,2059,2024,2131,1668,1666,1403]`，白色标定为`[2461,3007,3129,3230,3370,3013,3122,2654]`，强度死区`0.20`，丢线最小总强度`0.3`。位置PID中心参考为`+0.18`，`Kp=1.0`、`Ki=0.0`、`Kd=0.0`、`deadband=0.0`、`improve=PID_IMPROVE_NONE`，输出限幅`±3.5`；PID误差和转向观察输出均为`target_position-output.position`，正值定义为向左修正，负值定义为向右修正。Robot任务配置2 ms延时，测试代码不注册电机实例、不发送电机命令。
- **测试输入或操作步骤：** 保持传感器安装高度和环境光基本不变，将约覆盖两路探头宽度的黑线依次放在阵列物理中间、左侧和右侧，并将全部探头放到白色区域形成丢线；每个场景保持静止，观察实时位置和PID输出。首次无补偿观察得到本轮物理居中位置约`+0.18`后，将源码中心参考改为`+0.18`，重新编译烧录并重复四个场景。
- **观察方式：** 调试器观察`robot_line_tracker_live_test_state`中的`output.position`、`target_position`、`position_error`、`steering_correction`、`pid_dt_s`、`pid_calculate_count`、`pid_reset_count`、`control_output_valid`、`line_tracker_status`、`scan_error_count`和`calculate_error_count`；同时确认真实底盘没有因本测试产生电机动作。
- **实际结果：** 无补偿阶段用户确认黑线偏左时PID输出为正、偏右时输出为负、未找到黑线时输出为0，居中时方向关系符合预期；本轮物理居中位置为正值约`+0.18`。补偿后`target_position=+0.18`，用户在被明确询问全部通过条件后确认居中输出位于约定范围、左右输出符号保持正确、丢线输出与有效标志正确，`scan_error_count=0`且`calculate_error_count=0`，并允许用例收敛。用户未提供补偿后四个场景的精确浮点截图，因此本记录不补写未经记录的具体输出数值。
- **通过标准：** 物理居中时`steering_correction`位于`[-0.10,+0.10]`；黑线偏左时输出为正，偏右时输出为负；有效黑线时`control_output_valid=1`；全白丢线时`steering_correction=0`且`control_output_valid=0`；`scan_error_count=0`、`calculate_error_count=0`。电机保持禁用，不产生实际运动。
- **覆盖范围：** 覆盖最终实时GS08RA与LineTracker输出进入通用PID的application组合、`+0.18`固定中心参考、目标减测量的误差符号、纯比例输出、`±3.5`限幅、PID实际调用时间间隔记录、有效位置触发PID计算，以及扫描失败、丢线或位置异常时执行`PID_Reset`并清零转向观察输出。覆盖的是静态左中右方向关系和丢线安全输出，不包含转向观察值到Yaw目标或电机速度的映射。
- **关联调用链：** `application/robot`初始化 -> `application/robot_task`的Robot任务 -> `application/test/robot_line_tracker_live_test` -> `module/gs08ra` + `module/algorithm/line_tracker` + `module/algorithm/pid` -> `bsp/gpio` + `bsp/adc` + `bsp/time` -> 逐飞GPIO/ADC底层驱动。
- **对应代码：** `application/robot.c`、`application/robot_task.c`、`application/test/robot_line_tracker_live_test.c`、`application/test/robot_line_tracker_live_test.h`、`module/gs08ra/`、`module/algorithm/line_tracker/`、`module/algorithm/pid/`、`bsp/gpio/`、`bsp/adc/`和`bsp/time/`。
- **边界与限制：** `+0.18`只是在本轮物理居中摆放、当前安装高度、光照、赛道材料和供电条件下确认的固定参考，不代表此前其他摆放中记录的`+0.4885`位置数据无效，也不代表偏置在动态行驶或环境变化时恒定。当前PID实际通过的是`Kp=1.0`的纯比例静态输出关系，未验证`Ki`、`Kd`、输出滤波、死区或其他优化策略；2 ms是任务延时配置，不等同于500 Hz有效采样或控制频率。未覆盖车体运动、振动、直线稳定性、弯道、急弯、丢线搜索、多线选择、目标Yaw角速度、左右轮差速、电机输出、不同速度下参数调节或整车循迹闭环。后续一旦将输出映射到电机，必须先定义独立测试用例并从低速限幅开始验证方向和安全停机。
- **调试期代码清理：** `application/test/robot_line_tracker_live_test.c/.h`、`robot_line_tracker_live_test_state`、`ROBOT_LINE_TRACKER_LIVE_TEST_TARGET_POSITION`、纯比例PID调试实例、转向观察值、有效标志、计数成员以及实时初始化/更新接口继续保留，供下一阶段电机禁用或低速接入测试使用；这些内容均已标注“调试期”。正式循迹application完成并在真实硬件上重新验证完整调用链后，应将必要参数迁入正式配置，并删除或收敛上述调试期入口和成员。

## Application_LineTracker_LiftedWheel_SteeringSign_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-27 用户将循迹纯转向固件烧录到真实MSPM0G3507、GS08RA、电机驱动板和差速底盘，在后轮架空条件下完成左侧黑线、右侧黑线、居中黑线和全白丢线测试；核对约定的轮速方向、限幅、丢线零速和错误状态后明确反馈“没问题”，本用例按已确认的最小边界收敛。
- **真实硬件对象和关键参数：** MSPM0G3507主控 + GS08RA八路灰度传感器 + MSP串口电机驱动板 + 两后轮差速底盘；通道0为右后轮、通道2为左后轮，两个通道正速度均为车轮前进，通道1和3未连接实际电机。电机UART1使用`TX=B04`、`RX=B05`、115200 bps和DMA通道1；上电后发送5次进入闭环指令，相邻指令间隔至少20 ms。GS08RA使用S0=B22、S1=B11、S2=B26、OUT=B24/ADC0_CH5、12位ADC、切换后丢弃首次转换并取5次均值；黑白标定、`0.20`强度死区和`0.3`丢线阈值沿用最终实时标定。循迹中心参考`+0.18`，位置PID为`Kp=1.0`、`Ki=0.0`、`Kd=0.0`、输出限幅`±3.5`。纯转向速度按`round(steering_correction*10/3.5)`映射并限幅到`[-10,+10]`，有效速度命令最小发送间隔10 ms，不叠加基础前进速度。
- **测试输入或操作步骤：** 将两个后轮可靠架空后烧录并上电；等待电机驱动注册成功且5次进入闭环指令发送完成；把约覆盖两路探头宽度的黑线依次放在传感器阵列左侧、右侧和物理中间，再将全部探头置于白色区域形成丢线；每个场景保持稳定并观察两后轮方向和调试状态。
- **观察方式：** 直接观察架空右后轮和左后轮的转动方向；调试器观察`robot_line_tracker_live_test_state`中的`output.position`、`steering_correction`、`turn_speed`、`motor_speed[4]`、`control_output_valid`、`closed_loop_send_count`、`closed_loop_status`、`speed_send_status`、`speed_send_error_count`、`scan_error_count`和`calculate_error_count`。
- **实际结果：** 用户确认四个约定场景均没有问题：黑线偏左时循迹修正为正，通道0右后轮为正速度、通道2左后轮为负速度，形成向左纯转向；黑线偏右时命令符号相反，形成向右纯转向；居中时映射轮速为0；全白丢线时PID观察输出、映射转向速度和四路电机命令均清零。用户同时确认启动闭环、单轮`±10`限幅及约定错误状态符合通过条件。本次未提供最终调试器截图和各计数精确值，因此不补写未经记录的具体数值。
- **通过标准：** 黑线偏左时`steering_correction>0`、`turn_speed>0`、`motor_speed[0]>0`且`motor_speed[2]<0`；黑线偏右时四项符号全部相反；物理居中时`turn_speed=0`且两个后轮命令为0；全白丢线时`control_output_valid=0`、`steering_correction=0`、`turn_speed=0`且`motor_speed[0..3]`全部为0；任一电机命令不得超出`[-10,+10]`；5次闭环指令完成，速度发送、GS08RA扫描和位置计算错误状态不出现异常；用户明确确认物理轮向正确。
- **覆盖范围：** 覆盖最终GS08RA实时扫描与标定、LineTracker黑线位置、`+0.18`中心参考、纯比例位置PID、循迹正值左转语义到已验证姿态闭环顺时针正语义的反号转换、浮点PID输出到有符号整数轮速的线性映射与四舍五入、单轮`±10`限幅、通道0/2左右后轮映射、5次进入闭环指令、10 ms速度发送节流，以及丢线、扫描失败或位置计算异常时的PID复位和四路零速请求。实际硬件验收覆盖的是架空条件下左、右、居中和全白四种静态输入的纯转向链路。
- **关联调用链：** `application/robot`初始化 -> `application/robot_task`的Robot任务 -> `application/test/robot_line_tracker_live_test` -> `module/gs08ra` + `module/algorithm/line_tracker` + `module/algorithm/pid` + `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/gpio` + `bsp/adc` + `bsp/uart` + `bsp/time` -> GS08RA、电机驱动板和架空差速后轮。
- **对应代码：** `application/robot.c`、`application/robot_task.c`、`application/test/robot_line_tracker_live_test.c`、`application/test/robot_line_tracker_live_test.h`、`module/gs08ra/`、`module/algorithm/line_tracker/`、`module/algorithm/pid/`、`module/motor/msp_motor_driver/`、`module/algorithm/crc/`、`bsp/gpio/`、`bsp/adc/`、`bsp/uart/`、`bsp/time/`和`bsp/board/bsp_board_config.h`。
- **边界与限制：** 本用例只验证车轮架空、无基础前进速度、静态人工摆线和单轮绝对值不超过10的纯转向方向及丢线停机，不代表底盘已经能够落地循迹。未验证基础速度叠加、落地负载、直线稳定性、弯道、急弯、车体振动、轮速不对称、转向增益整定、电池变化、制动距离、电机反馈闭环、任务卡死后的独立急停、通信中断后的驱动板硬件超时、丢线搜索或完整赛道。任务若在非零命令后停止运行，当前application不能保证继续发送零速，因此下一阶段落地前仍需独立定义低速前进和安全策略测试。
- **调试期代码清理：** `application/test/robot_line_tracker_live_test.c/.h`、`robot_line_tracker_live_test_state`及其电机命令、闭环状态、发送计数和错误成员，纯转向映射/发送静态函数，`ROBOT_LINE_TRACKER_LIVE_TEST_MOTOR_MAX_SPEED`、闭环次数与发送间隔宏，以及`Robot_Line_Tracker_Live_Test_Init/Update()`均继续作为调试期代码保留。正式循迹application完成且在真实底盘上重新验证传感器到电机的完整调用链后，应迁移必要配置并删除或收敛这些调试期内容。

## Application_LineTracker_BaseSpeed5_GroundStraight_Test

- **所属层级：** `application`
- **用户确认依据及日期：** 2026-07-27 用户将加入基础前进速度5的循迹固件烧录到真实MSPM0G3507、GS08RA、电机驱动板和差速底盘，先完成架空居中、左右偏线及全白丢线复核，再将小车对准白底黑线完成首次低速落地直线循迹；随后明确反馈“当前测试没问题”，本用例按已确认的基础速度5最小落地边界收敛。
- **真实硬件对象和关键参数：** MSPM0G3507主控 + GS08RA八路灰度传感器 + MSP串口电机驱动板 + 两后轮差速底盘；通道0为右后轮、通道2为左后轮，通道1和3未连接实际电机。GS08RA接线、12位ADC、切换后丢弃首次转换、5次均值、最终黑白标定、`0.20`强度死区和`0.3`丢线阈值保持不变；循迹中心参考为`+0.18`，位置PID为`Kp=1.0`、`Ki=0.0`、`Kd=0.0`、输出限幅`±3.5`。源码宏`ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED=5.0`，差速量最大绝对值为5，单轮最终限幅为`0..10`；右后轮命令为`clamp(base_speed+turn_speed,0,10)`，左后轮命令为`clamp(base_speed-turn_speed,0,10)`，有效速度命令最小发送间隔10 ms；上电先按至少20 ms间隔发送5次进入闭环指令。
- **测试输入或操作步骤：** 烧录基础速度5版本并架空后轮；黑线居中时检查两个后轮均向前且命令约为5，将黑线分别移到左侧和右侧检查对应差速方向，将八路探头全部置于白色区域检查四路零速；架空四种场景确认后，将小车放到平整地面的直线黑线上，使传感器物理居中并沿赛道方向对正，上电运行约定的至少5 s或约2 m低速直线测试。
- **观察方式：** 架空时直接观察两个后轮方向，落地时观察车辆前进、左右纠偏、是否持续向单侧偏离或出现发散振荡；调试器观察`robot_line_tracker_live_test_state`中的`latest_values`、`output.position`、`steering_correction`、`base_speed`、`turn_speed`、`motor_speed[4]`、`control_output_valid`、各状态码以及扫描、计算和速度发送错误计数。
- **实际结果：** 用户确认当前测试没有问题。按已确认用例，居中时通道0和2均得到基础前进命令约5；黑线偏左时右轮命令大于左轮并向左修正，黑线偏右时左轮命令大于右轮并向右修正；有效黑线下两轮命令保持在`0..10`且不反转；全白丢线时四路命令清零；小车落地后能够在约定的低速直线范围内前进和纠偏，未出现用户不可接受的持续单侧偏离或发散振荡，未反馈扫描、计算或速度发送异常。本次未提供调试器截图、精确行驶距离、时间或偏差波形，因此不补写未经记录的量化数值。
- **通过标准：** 架空居中时`turn_speed=0`且`motor_speed[0]≈motor_speed[2]≈5`；黑线偏左时`steering_correction>0`且右轮命令大于左轮，黑线偏右时关系相反；所有有效轮速始终处于`0..10`且不出现倒转；全白丢线时`control_output_valid=0`并且`motor_speed[0..3]`全部为0；落地连续运行至少5 s或约2 m，不冲出直线黑线、不持续向单侧偏离、不出现发散振荡；扫描、位置计算和速度发送错误状态不出现异常；用户明确确认本用例没有问题。
- **覆盖范围：** 覆盖最终GS08RA实时扫描与黑线位置解算、`+0.18`中心参考、纯比例位置PID、循迹正值左转符号、PID输出到最大绝对值5差速量的映射、可在源码中修改并重新烧录的基础速度宏、基础速度与差速量的左右轮合成、单轮`0..10`限幅和整数化、居中双轮前进、左右静态纠偏、全白丢线零速，以及真实底盘基础速度5下的低速落地直线运动。调用链同时实际经过5次电机闭环启动、UART速度发送、CRC计算、GPIO选通、ADC采样和Robot任务连续更新。
- **关联调用链：** `application/robot`初始化 -> `application/robot_task`的Robot任务 -> `application/test/robot_line_tracker_live_test` -> `module/gs08ra` + `module/algorithm/line_tracker` + `module/algorithm/pid` + `module/motor/msp_motor_driver` -> `module/algorithm/crc` + `bsp/gpio` + `bsp/adc` + `bsp/uart` + `bsp/time` -> GS08RA、电机驱动板和落地差速底盘。
- **对应代码：** `application/robot.c`、`application/robot_task.c`、`application/test/robot_line_tracker_live_test.c`、`application/test/robot_line_tracker_live_test.h`、`module/gs08ra/`、`module/algorithm/line_tracker/`、`module/algorithm/pid/`、`module/motor/msp_motor_driver/`、`module/algorithm/crc/`、`bsp/gpio/`、`bsp/adc/`、`bsp/uart/`、`bsp/time/`和`bsp/board/bsp_board_config.h`。
- **边界与限制：** 本用例只验证当前硬件、安装高度、相近光照、当前供电和地面条件下，基础速度固定为5、最大差速量5、单轮`0..10`且禁止反转的短距离直线循迹。未验证修改基础速度后的其他速度点、长直线量化偏差、不同电池电压和负载、轮速不对称补偿、弯道、连续弯、急弯、交叉线、断线搜索、赛道边缘、多线选择、车体振动、制动距离、任务卡死后的独立急停、通信中断后的驱动板硬件超时或完整赛道。当前没有量化波形，不能声明具体横向误差、振荡频率、控制带宽或最大可用速度；后续修改基础速度、转向增益、差速限幅、任务周期或传感器配置后必须重新验证受影响用例。
- **调试期代码清理：** `application/test/robot_line_tracker_live_test.c/.h`、`robot_line_tracker_live_test_state`及其基础速度、差速量、轮速、状态和计数成员，`ROBOT_LINE_TRACKER_LIVE_TEST_BASE_SPEED`、`ROBOT_LINE_TRACKER_LIVE_TEST_TURN_MAX_SPEED`、`ROBOT_LINE_TRACKER_LIVE_TEST_MOTOR_MAX_SPEED`和发送周期宏，差速映射、轮速限幅与发送静态函数，以及`Robot_Line_Tracker_Live_Test_Init/Update()`继续作为调试期代码保留，供后续独立弯道测试使用。正式循迹application完成并在完整赛道上重新验证后，应迁移必要配置并删除或收敛这些调试期内容。
