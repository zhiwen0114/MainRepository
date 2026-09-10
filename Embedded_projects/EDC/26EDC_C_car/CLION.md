# CLion 开发说明

## 项目简介

基于 TI MSPM0G3507（Cortex-M0+）的裸机竞赛小车固件，功能为两轮循迹底盘加
摆杆滚球平衡控制。使用 CMake + Ninja + `arm-none-eabi-gcc` 交叉编译，从原
CCS 工程迁移而来，SysConfig 引脚配置见 `empty.syscfg`。

代码分为三层，修改时请遵循该边界：

- `main.c`：10 ms 控制节拍调度、按键、OLED 界面、VOFA 遥测、程序分发
- `application/`：各竞赛程序业务层（程序0步进调试、程序2循迹、程序3滚球、程序4/5底盘+滚球）
- `module/`：纯逻辑模块（控制器、协议解析、状态机），不依赖 MCU 寄存器，可在主机上单测
- `bsp/` 与 `User/`：硬件适配层（编码器、步进电机、K230 视觉、OLED、红外、电机驱动）
- `third_party/mspm0-support/`：TI DriverLib、CMSIS、启动文件和链接脚本，随仓库提供

## 打开工程

在 CLion 中打开工程根目录即可。CLion 检测到 `CMakePresets.json` 后，选择
`debug` 或 `release` 配置，构建目标选择 `car`。生成文件位于：

```text
D:\EmbeddedBuild\26EDC_C_car\debug
D:\EmbeddedBuild\26EDC_C_car\release
```

主要输出为 `car.elf`、`car.hex` 和 `car.bin`。

命令行等价操作：

```powershell
cmake --preset debug
cmake --build --preset debug
```

## 烧录

连接 DAPLink 后，在 CLion 的 CMake 目标中构建 `flash`，也可以执行
`flash-debug` 构建预设。该目标使用：

```text
D:\Mycodes\DevConfigs\OpenOCD\Daplink_mspm0g3507.cfg
```

## 调试

在 CLion 中新增 `Embedded GDB Server` 运行配置：

- Target：`car`
- Executable：`D:\EmbeddedBuild\26EDC_C_car\debug\car.elf`
- GDB：`D:\arm-gnu-toolchain\bin\arm-none-eabi-gdb.exe`
- GDB server：`D:\OpenOCD-20260121-0.12.0\bin\openocd.exe`
- GDB server arguments：`-f D:/Mycodes/DevConfigs/OpenOCD/Daplink_mspm0g3507.cfg`
- Target remote args：`localhost:3333`

## 主机单元测试

`module/` 下的纯逻辑模块在 `tests/` 中配有主机单元测试，共 10 个，不依赖
开发板，改动协议解析或控制器后建议运行：

```powershell
powershell -ExecutionPolicy Bypass -File tests\run_host_tests.ps1
```

脚本用 PATH 中的本地 `gcc` 编译各测试到临时目录并逐个运行，任一测试失败
即返回非零退出码。

## SysConfig 限制

原工程的 `empty.syscfg` 来自 MSPM0 SDK 2.10.00.04 和 SysConfig 1.28.0，但这两个工具目前
未安装在本机。CMake 使用原 CCS 构建目录中已有的 `Debug/ti_msp_dl_config.c` 和
`Debug/ti_msp_dl_config.h`（这两个生成文件已被 git 跟踪），因此可以正常编辑、编译、烧录和
调试现有工程；如需改变引脚或外设配置，需要先安装对应版本的 SDK/SysConfig，再重新生成
这两个文件。

工程编译所需的 DriverLib、CMSIS、GCC 启动文件和链接脚本位于
`third_party/mspm0-support`，构建不依赖其他工程目录。
