# MSPM0 GCC support files

本目录保存 `car` CMake 构建所需的 TI DriverLib、CMSIS、MSPM0G3507 GCC 启动文件和
GNU ld 链接脚本。文件来自本机已验证可由 GNU Arm 14.3 编译的 MSPM0G3507 工程依赖。

`empty.syscfg` 与原 CCS 生成的 `Debug/ti_msp_dl_config.c/.h` 仍属于工程根目录，未在本目录
重复保存。
