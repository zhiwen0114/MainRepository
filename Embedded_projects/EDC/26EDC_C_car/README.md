# 车载滚球平衡控制系统固件

基于 **TI MSPM0G3507**（Cortex-M0+）的裸机竞赛小车固件，实现两轮循迹底盘与
摆杆滚球平衡的协同控制。工程从 TI CCS 示例工程迁移，使用 CMake + Ninja +
`arm-none-eabi-gcc` 交叉编译，主机端另配有一套不依赖开发板的单元测试。

## 功能概览

通过板上按键在多个竞赛程序间切换（Key3 切换、Key2 启停）：

- **程序 0**：步进电机台架调试，Key1/Key4 点动 ±100 脉冲
- **程序 2**：循迹一圈停车，基于编码器里程在终点前线性减速
- **程序 3**：静止底盘下的滚球控制：小球从 O 点到 ±5 cm 目标点往复
- **程序 4**：小球保持在 O 点的同时完成一圈加追加路段循迹
- **程序 5**：与程序 4 共用底盘流程，叠加各自的滚球目标逻辑

核心运行模型：TIMA0 定时中断只置位节拍标志，主循环以 **10 ms 固定周期**
完成视觉解析、控制计算与执行器输出；I2C 刷新和串口遥测（VOFA 18 通道，
100 ms 一帧）与控制节拍错开，避免阻塞。

## 硬件组成

- 主控：TI **MSPM0G3507** LaunchPad（LP-MSPM0G3507）
- 底盘：TB6612 驱动的两路直流电机 + 正交编码器 + 红外循迹传感器
- 滚球执行器：摆杆（水管轴）由 Emm V5.0 闭环步进电机通过 UART 控制
- 视觉：K230 摄像头模块，UART 帧协议上报小球位置
- 人机接口：OLED 显示屏、4 个独立按键；调试期通过 VOFA+ 观测曲线

## 代码结构

```
26EDC_C_car/
├── main.c                  # 主循环调度：10 ms 节拍、按键、OLED、遥测
├── application/            # 各竞赛程序业务层
│   ├── program0_stepper/   #   步进电机台架调试
│   ├── line_follow/        #   循迹一圈（app + 速度 profiles）
│   ├── program3_balance/   #   静止滚球控制（app + 程序3 PID 参数）
│   ├── program45_balance/  #   程序4/5 独立的滚球 PID 参数
│   └── program4_chassis/   #   程序4/5 共用的底盘循迹
├── module/                 # 纯逻辑模块，不依赖 MCU 寄存器，可主机单测
│   ├── control/            #   循迹控制器、滚球平衡控制器
│   ├── emm_stepper/        #   Emm 步进协议解析
│   ├── k230_vision/        #   K230 视觉帧协议
│   ├── encoder/            #   正交编码器抽象
│   ├── line_tracker/       #   红外数字循迹
│   ├── line_follow_course/ #   赛道路段规划
│   ├── motor_calibration/  #   电机标定
│   ├── water_pipe_axis/    #   摆轴运动控制
│   └── program_selector/   #   程序选择器
├── bsp/                    # 板级适配（编码器、步进电机、K230 视觉）
├── User/                   # 外设驱动（OLED、红外、电机、VOFA）
├── tests/                  # 10 个主机单元测试 + 运行脚本
├── Debug/                  # SysConfig 生成的 ti_msp_dl_config.{c,h}（已跟踪）
├── third_party/mspm0-support/  # TI DriverLib、CMSIS、启动文件、链接脚本
└── empty.syscfg            # SysConfig 引脚/外设配置
```

分层约定：`module/` 保持纯逻辑、可在 PC 上编译运行；所有寄存器访问收敛在
`bsp/` 与 `User/`；`application/` 只做业务编排。程序 4/5 与程序 3 复用同一
滚球控制器，仅通过 `program3_balance_pid.c` / `program45_balance_pid.c`
提供不同的 PID 参数。

## 构建与烧录

环境要求：CMake ≥ 3.24、Ninja、`arm-none-eabi-gcc`。TI DriverLib、CMSIS、
启动文件与链接脚本已随仓库放在 `third_party/mspm0-support`，无需安装
MSPM0 SDK 即可编译。

```bash
cmake --preset debug          # 或 release
cmake --build --preset debug
```

产物为 `car.elf` / `car.hex` / `car.bin`。连接 DAPLink 后烧录：

```bash
cmake --build --preset flash-debug
```

烧录目标通过 OpenOCD 完成，`OPENOCD_EXECUTABLE` 与 `OPENOCD_CONFIG` 两个
CMake 缓存变量分别指向 openocd 可执行文件和 MSPM0G3507 配置文件。

使用 CLion 开发（预设、烧录、GDB 调试配置）见 [CLION.md](CLION.md)。

## 主机单元测试

`module/` 下的协议解析与控制器均有主机单元测试，不依赖开发板，需要 PATH
中有本地 `gcc`：

```powershell
powershell -ExecutionPolicy Bypass -File tests\run_host_tests.ps1
```

脚本将 10 个测试逐一编译到临时目录并运行，任一失败即返回非零退出码。

## SysConfig 说明

引脚与外设配置定义在 `empty.syscfg`。仓库跟踪了已生成的
`Debug/ti_msp_dl_config.c` / `.h`，当前构建不依赖 SysConfig 工具；如需修改
引脚分配，需安装对应的 MSPM0 SDK 与 SysConfig 重新生成这两个文件。

## 文档

- `docs/技术报告/`：赛题技术报告
- `CLION.md`：CLion 开发环境说明（构建、烧录、调试配置）
