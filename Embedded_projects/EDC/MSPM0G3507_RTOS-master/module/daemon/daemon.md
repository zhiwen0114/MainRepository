# Daemon 软件守护说明

## 1. 模块职责

`module/daemon` 提供与具体设备和业务无关的软件守护能力，用于判断某个被监测对象是否在规定时间内持续产生有效活动。

本模块只负责：

- 使用调用者传入的单调递增微秒时间戳记录最近一次有效活动；
- 管理多个独立的守护实例；
- 判断实例由在线转为离线或由离线恢复在线；
- 保存喂狗次数、状态转换次数和最近喂狗时间等诊断信息；
- 在配置了回调时通知上层状态变化。

本模块不负责：

- 初始化或读取具体MCU定时器；
- 判断传感器数据本身是否有效；
- 决定离线后复位设备、停止电机还是复位MCU；
- 替代MCU的独立硬件看门狗或窗口看门狗。

## 2. 分层关系

```text
application/ins
    │ 返回本次姿态更新及发布结果
    ▼
application/daemon/robot_daemon
    │ 决定何时注册、何时喂狗以及离线策略
    ▼
module/daemon
    │ 使用调用者传入的uint64_t微秒时间戳判断超时
    ├── bsp/time：提供全局单调时间戳
    └── bsp/rtos：提供跨任务临界区
```

`module/daemon` 不包含INS、IMU、电机或其他application头文件。新增监测对象时，应由对应application或设备module判断“本次活动是否有效”，然后调用通用Daemon接口。

## 3. 核心设计

### 3.1 静态实例池

模块使用容量为 `DAEMON_MAX_INSTANCE_COUNT` 的固定静态实例池，当前上限为16个实例，不使用 `malloc`。池满后 `Daemon_Register()` 返回 `DAEMON_STATUS_POOL_FULL`。

实例存储由Daemon module持有。调用者只保存 `DaemonInstance*`，不得释放或直接访问实例内部成员。

### 3.2 时间戳超时

每个实例保存：

- `timeout_us`：配置的超时时间；
- `last_feed_us`：最近一次注册或有效喂狗时间；
- `state`：当前在线或离线状态。

集中检测条件为：

```c
current_us - last_feed_us >= timeout_us
```

因此超时含义不依赖Daemon任务被调用了多少次。Daemon任务周期只影响发现超时的附加延迟。例如50 ms超时、10 ms检测周期时，通常会在停止喂狗后50～60 ms内发现离线。

调用者必须传入单调递增时间戳。时间戳小于最近喂狗时间时，接口返回 `DAEMON_STATUS_TIME_ROLLBACK`，并保留原有状态。

### 3.3 状态转换

```text
注册成功
   │
   ▼
ONLINE ──达到timeout_us──> OFFLINE
   ▲                         │
   └────收到下一次有效喂狗──┘
```

离线回调只在 `ONLINE -> OFFLINE` 时触发一次，持续离线期间不会重复触发。恢复回调只在 `OFFLINE -> ONLINE` 时触发一次。

### 3.4 并发约束

INS任务可以调用 `Daemon_Feed()`，Daemon任务可以同时调用 `Daemon_Update_All()`。模块通过 `BSP_RTOS_Enter_Critical()` 和 `BSP_RTOS_Exit_Critical()` 保护32位MCU上的64位时间戳及共享状态，避免撕裂读取。

状态回调在退出临界区后执行。回调不得阻塞，并应避免在回调内部执行长时间初始化、延时或等待其他任务的操作。

Daemon公开接口当前禁止在中断上下文中调用。

## 4. 公开接口

```c
Daemon_Status_e Daemon_Register(
    const Daemon_Init_Config_s* config,
    uint64_t current_us,
    DaemonInstance** instance);

Daemon_Status_e Daemon_Feed(
    DaemonInstance* instance,
    uint64_t current_us);

Daemon_Status_e Daemon_Update_All(uint64_t current_us);

Daemon_Status_e Daemon_Get_Diagnostics(
    const DaemonInstance* instance,
    Daemon_Diagnostics_s* diagnostics);
```

推荐流程：

1. 确认被监测对象已经进入正常运行阶段；
2. 使用当前全局时间戳注册实例；
3. 仅在一次有效活动完成后喂狗；
4. 由单一Daemon任务周期调用 `Daemon_Update_All()`；
5. application根据诊断或状态回调决定故障处理策略。

## 5. 当前INS接入策略

正式接入位于 `application/daemon/robot_daemon.c`。

INS上电后需要依次完成预热、静态零偏校准、校准验证和首次EKF更新。在此之前 `INS_Task()` 返回 `INS_STATUS_OUTPUT_NOT_READY`，INS看门狗保持未注册状态，不会产生启动阶段误报。

首次满足以下全部条件时才注册INS看门狗：

- IMU采集成功；
- 预处理成功；
- 零偏校准已经完成；
- EKF已经产生有效姿态输出；
- INS消息已经成功发布。

注册后，只有 `INS_Task()` 返回 `INS_STATUS_OK` 才喂狗。当前配置如下：

```text
INS任务周期：       7 ms
INS超时时间：      50 ms
Daemon检测周期：   10 ms
离线处理：          只记录状态，不复位INS或MCU
```

如果采集、预处理、EKF或消息发布连续失败达到超时时间，INS实例会进入离线状态。下一次完整INS更新成功后，实例自动恢复在线。

## 6. application调用顺序

初始化阶段：

```c
Robot_Daemon_Init();
```

INS任务每7 ms调用：

```c
uint8_t ins_status = INS_Task();
Robot_Daemon_Feed_INS(ins_status);
```

Daemon任务每10 ms调用：

```c
Robot_Daemon_Update();
```

读取正式诊断：

```c
Robot_Daemon_INS_Diagnostics_s diagnostics = {0};
uint8_t status = Robot_Daemon_Get_INS_Diagnostics(&diagnostics);
```

校准期间getter返回 `ROBOT_DAEMON_STATUS_INS_NOT_STARTED`，同时仍会填写最近INS状态和启动阶段信息。看门狗注册后返回 `ROBOT_DAEMON_STATUS_OK`。

## 7. 已完成验证

当前已经完成以下板上验证：

- 全局微秒时间戳持续运行和32位硬件计数回绕扩展；
- INS零偏校准完成前不启动看门狗；
- 首次有效姿态发布后启动50 ms看门狗；
- 正常7 ms更新期间持续在线；
- 自动停止喂狗200 ms后只产生一次离线转换；
- 恢复喂狗后只产生一次在线转换；
- 自动测试结束后喂狗计数继续增加。

板上验证完成后，自动停止喂狗代码和调试期观察结构已经从正式工程中删除。

## 8. 当前限制

- 如果零偏校准始终不能完成，INS运行期看门狗不会启动。启动阶段超时需要单独设计和测试；
- 当前离线只记录状态，没有执行传感器重初始化、任务重建或整机复位；
- 当前不是硬件看门狗，任务调度完全停止时无法自行复位MCU；
- 超时阈值应结合生产周期、允许连续失败次数及检测任务周期确定，不能直接复用到其他设备。

## 9. 移植说明

移植到其他MCU或RTOS时：

- 重新实现 `bsp/time`，保证提供单调递增的 `uint64_t` 微秒时间戳；
- 重新实现 `bsp/rtos` 的短临界区接口；
- `module/daemon/daemon.c` 和 `daemon.h` 可以保持不变；
- `application/daemon/robot_daemon.c` 只有在业务启动条件、周期或超时策略变化时才需要调整。
