# 工创赛智能搬运 · STM32F407VET6 v1.0

这版用于 FreeRTOS 单板、设备和 X 型麦轮架空联调。复位后启动六个业务任务和内核空闲任务，只开启 USART1 调试终端。默认不发电机指令，不输出舵机脉冲。

CY-Lidar01 雷达、车头扫码摄像头和夹爪上方摄像头均接树莓派。树莓派负责扫描、图像处理和二维码解码。F407 负责底盘、姿态及任务码校验，机械臂支持三轴分别读取、点动和手动示教。两板之间的物理接口和通信协议尚未确定。

- **Windows 上位机**可双击根目录的 `Gongxun.exe`，或用[启动上位机.cmd](启动上位机.cmd)首次编译并打开。见[操作说明](Host/README.md)和[扩展计划](Docs/上位机扩展计划.md)。
- [机械臂标定与示教](Docs/机械臂标定与示教.md)用于 5 回转、6 升降、7 伸缩的单轴检查、示教和返回。
- [麦轮标定与台架联调](Docs/麦轮标定与台架联调.md)包含 JY901S 静置与方向检查、平移保向对比、定角转动和参数记录方法。
- [引脚与接线检查](Docs/硬件与接线.md)记录核心板 H1、扩展板插座和待核对项。
- [比赛任务与分阶段验收](Docs/比赛任务与验收.md)说明两批物料的处理顺序和后续开发边界。
- [Keil 工程](gongxun_v1.uvprojx)的目标为 `gongxun_v1`，位于工程根目录，不依赖旧工程路径。

## 编译和电脑测试

本机使用 Keil MDK 的 ARM Compiler 5.06 update 7、STM32F4xx_DFP 3.1.1 和 MinGW GCC。用 µVision 打开工程并执行 Rebuild，或在本目录运行以下命令。两个脚本都不会烧录设备。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Tools\build.ps1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Tools\test.ps1
```

- 编译结果位于 `Build/gongxun_v1.hex`、`Build/gongxun_v1.axf` 和 `Build/gongxun_v1.map`。脚本将输出保存在 `Build/rebuild.log`，找不到 µVision 时可传 `-UV4 'D:\Program Files (x86)\MDK\UV4\UV4.exe'`。
- 测试覆盖 IMU、步进、任务码、麦轮控制和终端联测。联测模拟寄存器、时钟和串口字节，调用工程实际的 IRQ、环形缓冲、命令解析、状态机、控制和组帧函数。FreeRTOS 队列和通知由同步测试接口代替。`Tests/bench` 的模拟头文件仅供电脑测试。电脑测试按确定顺序调用任务函数，板上调度、时钟、串口电平、时序和机械动作仍需实测。
- `Build` 可删后再生成。脚本会在重新编译前移除旧 HEX，避免把上次构建误作本次结果。

## 第一次上板

1. 先只接核心板和无线 DAP，核对供电和方向。用核心板 H1 的 SWD 下载，µVision 中按实际设备选择 CMSIS-DAP 和 SW 端口，确认识别到目标及正确的 Flash 算法。H1 的 USART1 用于收发调试文本。详细脚号见接线表。
2. 在上位机选择 DAP 的虚拟串口，默认 `115200 8N1`，点击“打开串口”。可使用快捷按钮或发送小写 ASCII 命令。每次一行，自动追加 CRLF。最长 79 字符，半行静置超过 3 秒或串口溢出后会丢弃至行末。
3. 复位。预期看到 `BOOT GONGXUN v1.0`、状态行和每秒一次的 `ALIVE`。PC0 每 500 ms 翻转。错过开机消息时直接发 `ping` 和 `status`。
4. 确认 `clock=PLL sys=168000000 hclk=168000000 pclk1=42000000 pclk2=84000000`。启动会等待 8 MHz HSE 晶振与 PLL 就绪。若冷启动没有串口输出，通过 SWD 查看 `Board/board.c` 的启动位置，并核对晶振与板型。
5. 先用以下命令验收。再断电、逐件接入设备，复位后再次检查。最后做一次脱离调试器的独立上电测试。

| 输入 | 预期结果 |
|---|---|
| `ping` | `PONG` |
| `rtos` | 内核版本、tick、监控计数、任务最大轮询间隔、六任务历史最小剩余栈 |
| `status` | 毫秒数、时钟、复位标志、按键值。CN4 接地为位 0，CN5 接地为位 1 |
| `ports` | 第 1 路为 115200，其余未启用时 `baud=0`。`err` 为串口错误，`lost` 为接收队列溢出，`busy` 为发送拒绝数 |
| `alive off` / `alive on` | 关闭或恢复每秒日志，指示灯继续翻转 |
| `code 156+123+516+231` | `TASK 156+123+516+231 storage2=213` |
| `help` | 显示命令列表 |

## 逐件联调

| 设备 | 操作顺序与通过条件 |
|---|---|
| [JY901S](Devices/Imu/README.md) | `imu on` 从 9600 开始，或 `imu on 115200` 按实物设置。间隔片刻多次执行 `imu`。看有效帧增加、`bad` 是否持续增加。`angle_fresh` 和 `gyro_fresh` 各自表示最近 500 ms 收到对应帧。`yaw_md` 除以 1000 得度，`gyro_z_mdps` 除以 1000 得度每秒。只接收，不改模块参数 |
| [张大头 XS](Devices/Stepper/README.md) | 初次只接一台，确认地址、接口、波特率和固定尾字节 6B。若地址为 1，逐条发送 `zdt 1 ver`、`zdt 1 mv`、`zdt 1 flags`。其余查询为 `enc`、`speed`、`pos`、`homeflags`、`opt`、`both`、`hb`、`cfg`。等上条回包后再发，普通查询超时 50 ms，Emm 配置查询超时 60 ms。输出原始十进制值，速度和位置的单位取决于 X / Emm 模式 |
| U12 台架输入 | `qr 9600` 仅开启 U12 接收，波特率可改。测试输入为一行 15 字符任务码，末尾带换行。仅接受任务码，不执行终端指令。树莓派上的两路摄像头均不占用此口 |
| 舵机 | 四路默认锁定。执行 `pwm 1 1500` 应显示 `ERR PWM disabled/busy/out of limits`。核实频率、行程与线序后再在 [servo_pwm.c](Board/servo_pwm.c) 按插座填写上下限并重编译。只支持单路测试，debug 任务约 1 秒后关输出，也可用 `pwm off`。停发脉冲不保证卸力或断电 |

环境未确认时不要把旧车的轴号、限位、零点、方向或速度直接套进本工程。底盘接受短时试验命令，也可以用上位机按住方向按钮连续移动。尚未实现自动回零、按距离导航、抓取或比赛自主运行。

## 代码从哪里看

[main.c](App/main.c) 初始化时钟和 GPIO，[runtime.c](App/runtime.c) 创建静态队列与任务，再启动调度器。SysTick 每 1 ms 为 FreeRTOS 计一次 tick，运行时 `Board_Millis()` 直接读取 tick。串口中断只搬运字节。各端口收发环形缓冲各 1024 字节，保留一个空位。空间不足时拒绝整帧。

| 任务 | 优先级 / 栈大小 | 唤醒条件与职责 |
|---|---|---|
| safety | 6 / 256 字 | 每 50 ms 巡检。总线超过 30 ms、调试或姿态任务超过 100 ms 未运行，向总线请求中止当前事务。调度器停摆时此任务也无法运行 |
| motor_bus | 5 / 1024 字 | 每轮后等待 1 tick。[总线服务](Service/motor_bus.c) 独占 USART3，处理预检、反馈、组帧、发送、超时与停车 |
| control | 4 / 768 字 | 等待控制请求。[底盘控制](Control/drive.c) 根据目标和姿态快照计算轴指令，返回状态和观测值，不操作串口 |
| sensor | 3 / 512 字 | 每轮后等待 1 tick。[姿态服务](Service/attitude.c) 解析 USART6 的 JY901S 数据，发布姿态与时间戳，运行静置测试 |
| mission | 2 / 384 字 | 等待一条已解码的任务码。[任务状态机](Mission/mission.c) 校验、返回结果、复位等待。无运动出口 |
| debug | 1 / 1024 字 | 每轮后等待 1 tick。[调试入口](App/bench.c) 处理 USART1、选开的 U12、日志、指示灯和原有 PWM 台架命令 |

`rtos` 保留原字段名。`bench_max_ms`、`motion_max_ms` 分别是 debug 和 motor_bus 的最大轮询间隔。`stack_words` 依次对应 debug、motor_bus、safety，`control_sensor_mission` 依次对应 control、sensor、mission。数值是历史最小剩余栈，单位为 32 位字。优先级越大越高，表中未计入内核空闲任务。

### 跟一次底盘操作

1. [debug_motion.c](App/debug_motion.c) 把上位机指令解析为 [DriveGoal](Control/drive.h)。方向、转速、脉冲数、角度分开传递。方向符号和增益随本次请求复制，下一次改参不会影响在途动作。复位后须重新确认 `signs +-+-`。
2. 总线只接受一个在途事务，忙时拒绝新动作。`stop` 使用独立标志，能取消等待中的请求。预检通过后，总线把目标和 IMU 快照按值交给 control。控制完成通知带序号，到 3 tick 仍未得到匹配结果就进入停车流程。
3. [chassis.c](Control/chassis.c) 做麦轮解算、斜坡和里程计数学计算。[heading.c](Control/heading.c) 做保向和定角转动。[drive.c](Control/drive.c) 输出逻辑轴目标。距离仍以已有的相对脉冲数调试，里程计尚未接入自动行驶。
4. [axis_pack.c](Service/axis_pack.c) 按 [robot_config.h](Config/robot_config.h) 的地址表封包。左前、右前、左后、右后为 1、2、3、4，回转、升降、伸缩依次为 5、6、7。总线发出后把事件交回 debug 打印。手动操作保留 300 ms 续期和原有四轮停车流程。

### 跟一次机械臂操作

[debug_arm.c](App/debug_arm.c) 校验 `arm` 命令。[motor_bus.c](Service/motor_bus.c) 把本次事务交给 [arm_link.c](Service/arm_link.c) 逐帧预检、收取回执、轮询状态。只有总线任务操作 USART3。[arm.c](Control/arm.c) 计算相对目标、限制点动范围并判定到位。三个轴分别记点，单次仅允许一个轴运动。机械臂与底盘互斥，舵机仍禁用。

### 跟一次任务码校验

`code 156+123+516+231` 与原有 U12 输入共用 [调试适配](App/debug_devices.c)。一条 [MissionInput](Mission/mission.h) 包含 15 字符和结束符，通过 [Dispatch_SubmitCode](App/dispatch.h) 复制入队。mission 调用 [TaskCode_Parse](Mission/task_code.c) 检查两批颜色和工位，算出第二批同色码垛位置。debug 读结果队列并打印 `storage2=213` 或错误。合法和非法输入均不会启动车辆。

树莓派链路确定后，只需将解码出的完整任务码交给同一入口。F407 不接收原始图像。现阶段没有启用树莓派串口、避障、自动搬运或机械臂联动。任务拆分的参考见[往届方案对比](Docs/往届方案对比与2027电控选型.md)。

`Board/` 管时钟、引脚、串口中断和 PWM。`Devices/` 管电机和 IMU 协议。`Startup/` 和 `Vendor/` 提供 ST 启动文件、CMSIS、FreeRTOS V10.3.1 内核子集与 RVDS ARM_CM4F 移植层，保留相应许可证。`Tests/` 和 `Tools/` 分别放电脑测试与构建脚本。
