# 2027 工创赛智能搬运 · STM32F407VET6 v3.0

[七轴 X/Emm 切换、5 轴末段限速与粗加工示教](Docs/七轴双模式联调.md) · 固件和上位机需配套更新，旧档默认全 Emm。


当前开发基线。F407 管运动与执行保护，树莓派接双摄和雷达。台架由上位机显式启动，复位不发车。正式比赛的车上启动入口仍待落实，见[比赛要求](../docs/01_比赛规则与需求.md)。

## 现场联调

按[现场联调手册](../docs/12_现场联调.md)从「设备连接与视频」开始。雷达、底盘、放置和原料抓取页均可展开实测记录。通过[现场 Q/R 服务](Pi/FIELD.md)接入摄像头和雷达。带柱巡航在上位机核图后收回雷达，再单独确认发车。地图为静态，障碍物变化须停机重测。

## 新工作台

双击本目录的 [启动上位机.cmd](启动上位机.cmd)。首页的任务码、批次和件次用于选择测试，整场实车仍由扫码确定任务。只选入口不发车。

- 底盘运动 → 分段与地图 → 核对姿态、终点和限速 → 分段准备。空场没有实时避障。
- 原料抓取 → 取料单件，或在侧栏「⑤ 原料抓取」对照中央点和左右候选点。先核对所选颜色与车槽，视觉链路用 Q/R。单件功能沿用原执行器，未增加无人值守三件抓取。
- 物料放置 → 粗加工六步。这里单独选车槽和环。按任务码测加工放、取回、暂存或码垛请点对应单件入口。
- 整场比赛 → 整场与演练。可从左侧“整场与单件”随时返回完整控制布局。切页会撤销已有页面的运动授权，请确认实车停稳。
- 顶栏停止或 Esc 发送软件停止请求。它无法代替物理断电措施。兼容原 .gx2 档案，文件头仍保留 gongxun_v2。

## 第一次打开

- **现场采点与联调**。按[现场联调顺序](Docs/现场联调顺序.md)先测 FP 和双摄，再量距离、采集工位与执行器标签，最后测单段避障（5–200 电机 RPM）。

- **不用接车**。双击根目录 `Gongxun.exe` 或 [启动上位机.cmd](启动上位机.cmd)，直接进“整场与单件”，选择“中心有柱”，点“电脑演练”。示例码 `156+123+516+231` 应结束在抓入车 12、放置 12。“估”显示累计预计用时，超时会标红。实车耗时以整车和裁判计时为准。
- **打开固件**。双击 [gongxun_v3.uvprojx](gongxun_v3.uvprojx)，选 `gongxun_v3` 并 Rebuild。下载和文件说明见 [Keil 配置](Docs/Keil使用与工程文件.md)。
- **接车前**。先看 [实车标定手册](Docs/实车标定手册.html) 和 [现车差异](../docs/03_硬件与接线.md)。备份 .gx2，核对已应用参数及三轴零点，先单件后整场。旧说明里的 KEY、CN4 启动步骤不适用于这台车。
- **分工**。查看 [比赛任务与验收](Docs/比赛任务与验收.md)、[车载串口屏](Docs/车载串口屏.md)、[给树莓派同学的协议](Docs/树莓派联调.md)。`Pi/` 仅保留为独立参考，下面的构建和电脑演练均不依赖它。
- **树莓派联调**。本车用 U10 / UART5 接树莓派 GPIO14（物理 8 脚）、GPIO15（物理 10 脚）及 GND，115200、8N1。现用备份原生支持 FP 协议，先用“整车比赛 → 树莓派 FP”做双向静态测试。操作见[树莓派端](../rpi_backup/gx_ws/操作手册.md#与-f407-做静态通信测试)和[上位机端](Host/README.md#树莓派-fp)。
- **屏幕与调试**。默认 U14 / UART4，PC10 接屏 RX，PC11 接屏 TX。U15、U16 与无线 DAP 共用 USART1，留空。旧屏口 5 已禁用，按[屏口迁移说明](Docs/车载串口屏.md)点击“恢复实车插座”改为 4，复测后下发保存。

## 先从这几处读代码

| 想了解什么 | 推荐顺序 |
|---|---|
| 两批物料如何搬完 | [match.c](Mission/match.c) 的 schedule、Match_Transfer、Match_Commit，再看 [task_code.c](Mission/task_code.c) 的同色位置 |
| 一件如何抓放 | [recipe.c](Mission/recipe.c) 的 Recipe_Transfer 依次列出动作，[vision_gate.c](Mission/vision_gate.c) 检查观测 |
| 下一步什么时候发出 | [race.c](Mission/race.c) 每次只给一条带编号的指令，[route.c](Mission/route.c) 生成直线段 |
| 真机与模拟如何共用流程 | [race_app.c](App/race_app.c) 负责启动和停止。[race_io.c](Service/race_io.c) 执行实际设备操作，[rehearsal.c](Mission/rehearsal.c) 只给模拟反馈 |
| 改参数和调试页面 | [race_fields.def](Config/race_fields.def) 同时生成固件参数表与上位机编辑项。[race_config.c](Config/race_config.c) 检查跨字段关系。[Host/README](Host/README.md) 说明如何改界面 |
| 单独试设备 | [底盘与姿态](Docs/麦轮标定与台架联调.md)、[机械臂](Docs/机械臂标定与示教.md)、[JY901S](Devices/Imu/README.md)、[张大头](Devices/Stepper/README.md) |

## 编译和电脑测试

本机使用 Keil MDK 的 ARM Compiler 5.06 update 7、STM32F4xx_DFP 3.1.1 和 MinGW GCC。用 µVision 打开工程并执行 Rebuild，或在本目录运行以下命令。以下命令均不会烧录设备。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Tools\build.ps1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Tools\test.ps1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Host\build.ps1 -Test
```

- 编译结果位于 `Build/gongxun_v3.hex`、`Build/gongxun_v3.axf` 和 `Build/gongxun_v3.map`。脚本将输出保存在 `Build/rebuild.log`，找不到 µVision 时可传 `-UV4 'D:\Program Files (x86)\MDK\UV4\UV4.exe'`。
- 测试覆盖 IMU、步进、25,920 种合法任务码、麦轮控制、双启停区、24 个单件、屏幕与虚拟整车故障联测。联测模拟寄存器、时钟和串口字节，调用工程实际的 IRQ、环形缓冲、命令解析、状态机、控制和组帧函数。FreeRTOS 队列和通知由同步测试接口代替。`Tests/bench` 的模拟头文件仅供电脑测试。电脑测试按确定顺序调用任务函数，板上调度、时钟、串口电平、时序和机械动作仍需实测。
- 可选运行 [GX407 源码对照](Tools/compare_gx407.ps1)，详见[对照范围与结果](Docs/比赛任务与验收.md)。只有这个附加测试要用到旁边的 GX407_Control。
- `Build` 内的固件、测试产物可以重新生成。若保留有手工备份或日志，清理前请先另存。脚本会在重新编译前移除旧 HEX，避免把上次构建误作本次结果。

## 第一次上板

1. 先只接核心板和无线 DAP，核对供电和方向。用核心板 H1 的 SWD 下载，µVision 中按实际设备选择 CMSIS-DAP 和 SW 端口，确认识别到目标及正确的 Flash 算法。H1 的 USART1 用于收发调试文本。详细脚号见接线表。
2. 在上位机选择 DAP 的虚拟串口，默认 `115200 8N1`，点击“打开串口”。可使用快捷按钮或发送小写 ASCII 命令。每次一行，自动追加 CRLF。最长 79 字符，半行静置超过 3 秒或串口溢出后会丢弃至行末。
3. 复位。预期看到 `BOOT GONGXUN v3.0`、状态行和每秒一次的 `ALIVE`。PC0 普通心跳每 500 ms 翻转，待赛就绪时每两秒闪一次或两次，对应 1 区或 2 区。错过开机消息时直接发 `ping` 和 `status`。
4. 确认 `clock=PLL sys=168000000 hclk=168000000 pclk1=42000000 pclk2=84000000`。启动会等待 8 MHz HSE 晶振与 PLL 就绪。若冷启动没有串口输出，通过 SWD 查看 `Board/board.c` 的启动位置，并核对晶振与板型。
5. 先用以下命令验收。再断电、逐件接入设备，复位后再次检查。最后做一次脱离调试器的独立上电测试。

| 输入 | 预期结果 |
|---|---|
| `ping` | `PONG` |
| `rtos` | 内核版本、tick、监控计数、任务最大轮询间隔、六任务历史最小剩余栈 |
| `status` | 毫秒数、时钟、复位标志和当前选定的单个启动输入。`keys=0` 松开，`keys=1` 按下 |
| `ports` | 第 1 路为 115200，其余未启用时 `baud=0`。`err` 为串口错误，`lost` 为接收队列溢出，`busy` 为发送拒绝数 |
| `alive off` / `alive on` | 关闭或恢复每秒日志，指示灯继续翻转 |
| `code 156+123+516+231` | `TASK 156+123+516+231 storage2=213` |
| `help` | 显示命令列表 |

## 逐件联调

| 设备 | 操作顺序与通过条件 |
|---|---|
| [JY901S](Devices/Imu/README.md) | `imu on` 默认用 115200 接收，本车模块已设 100 Hz。间隔片刻多次执行 `imu`。看有效帧增加、`bad` 是否持续增加。`angle_fresh` 和 `gyro_fresh` 各自表示最近 500 ms 收到对应帧。`yaw_md` 除以 1000 得度，`gyro_z_mdps` 除以 1000 得度每秒。只接收，不改模块参数 |
| [张大头 XS](Devices/Stepper/README.md) | 初次只接一台，确认地址、接口、波特率和固定尾字节 6B。若地址为 1，逐条发送 `zdt 1 ver`、`zdt 1 mv`、`zdt 1 flags`。其余查询为 `enc`、`speed`、`pos`、`homeflags`、`opt`、`both`、`hb`、`cfg`。等上条回包后再发，普通查询超时 50 ms，X/Emm 配置查询超时 60 ms。raw 保留驱动原值，1–7 轴速度和位置另提供 norm（RPM、65536 计数/圈） |
| U12 台架输入 | `qr 9600` 仅开启 U12 接收，波特率可改。测试输入为一行 15 字符任务码，末尾带换行。仅接受任务码，不执行终端指令。U12 作备选屏口时不能再接台架输入 |
| 舵机 | [接线](Docs/硬件与接线.md)按 1 号 PB4 雷达伸缩、2 号 PB5 夹爪、3 号 PB6 旋转料盘、4 号 PB7 预留。安全脉宽待实测，四路默认锁定。执行 `pwm 1 1500` 应显示 `ERR PWM disabled/busy/out of limits`。核实频率、行程与线序后，用上位机下发各路脉宽范围，在“舵机测试”中通过 `cfg pulse` 进行单路测试。测试输出 1 秒后关闭，也可用 `pwm off`。停发脉冲不保证卸力或断电 |

环境未确认时不要把旧车的轴号、限位、零点、方向或速度直接套进本工程。底盘接受短时试验命令，也可以用上位机按住方向按钮连续移动。当前采用人工设零、编码器定距与 IMU 保向，没有外部绝对定位或自动回零。

## 代码从哪里看

[main.c](App/main.c) 初始化时钟和 GPIO，[runtime.c](App/runtime.c) 创建静态队列与任务，再启动调度器。SysTick 每 1 ms 为 FreeRTOS 计一次 tick，运行时 `Board_Millis()` 直接读取 tick。串口中断只搬运字节。各端口收发环形缓冲各 1024 字节，保留一个空位。空间不足时拒绝整帧。

| 任务 | 优先级 / 栈大小 | 唤醒条件与职责 |
|---|---|---|
| safety | 6 / 256 字 | 每 50 ms 巡检。总线超过 30 ms、调试、姿态或比赛任务超过 100 ms 未运行，向总线请求中止当前事务。调度器停摆时此任务也无法运行 |
| motor_bus | 5 / 1024 字 | 每轮后等待 1 tick。[总线服务](Service/motor_bus.c) 独占 USART3，处理预检、反馈、组帧、发送、超时与停车 |
| control | 4 / 768 字 | 等待控制请求。[底盘控制](Control/drive.c) 根据目标和姿态快照计算轴指令，返回状态和观测值，不操作串口 |
| sensor | 3 / 512 字 | 每轮后等待 1 tick。[姿态服务](Service/attitude.c) 解析 USART6 的 JY901S 数据，发布姿态与时间戳，运行静置测试 |
| mission | 2 / 1536 字 | 每轮后等待 1 tick。负责自动任务和比赛期间的 UART5 树莓派链路与串口屏。原有台架任务码独立校验 |
| debug | 1 / 1024 字 | 每轮后等待 1 tick。[调试入口](App/bench.c) 处理 USART1、选开的 U12、日志、指示灯和原有 PWM 台架命令 |

`rtos` 保留原字段名。`bench_max_ms`、`motion_max_ms` 分别是 debug 和 motor_bus 的最大轮询间隔。`stack_words` 依次对应 debug、motor_bus、safety，`control_sensor_mission` 依次对应 control、sensor、mission。数值是历史最小剩余栈，单位为 32 位字。优先级越大越高，表中未计入内核空闲任务。

### 跟一次底盘操作

1. [debug_motion.c](App/debug_motion.c) 把上位机指令解析为 [DriveGoal](Control/drive.h)。方向、转速、脉冲数、角度分开传递。方向符号和增益随本次请求复制，下一次改参不会影响在途动作。整表恢复轮向，台架 `signs +-+-` 只作临时覆盖。
2. 总线只接受一个在途事务，忙时拒绝新动作。`stop` 使用独立标志，能取消等待中的请求。预检通过后，总线把目标和 IMU 快照按值交给 control。控制完成通知带序号，到 3 tick 仍未得到匹配结果就进入停车流程。
3. [chassis.c](Control/chassis.c) 做麦轮解算、斜坡和里程计数学计算。[heading.c](Control/heading.c) 做保向和定角转动。[drive.c](Control/drive.c) 输出逻辑轴目标。定距使用四轮编码器和航向。比赛时停稳后检查横向误差，下一段沿对应方向补偿残差。
4. [axis_pack.c](Service/axis_pack.c) 按 [robot_config.h](Config/robot_config.h) 的地址表封包。左前、右前、左后、右后为 1、2、3、4，回转、升降、伸缩依次为 5、6、7。总线发出后把事件交回 debug 打印。手动操作保留 300 ms 续期和原有四轮停车流程。

### 跟一次机械臂操作

[debug_arm.c](App/debug_arm.c) 校验 `arm` 命令。[motor_bus.c](Service/motor_bus.c) 把本次事务交给 [arm_link.c](Service/arm_link.c) 逐帧预检、收取回执、轮询状态。只有总线任务操作 USART3。[arm.c](Control/arm.c) 计算相对目标、限制点动范围并判定到位。三个轴分别记点，单次仅允许一个轴运动。初版底盘与机械臂互斥，舵机支持多路保持。

### 跟一次任务码校验

`code 156+123+516+231` 与原有 U12 输入共用 [调试适配](App/debug_devices.c)。一条 [MissionInput](Mission/mission.h) 包含 15 字符和结束符，通过 [Dispatch_SubmitCode](App/dispatch.h) 复制入队。mission 调用 [TaskCode_Parse](Mission/task_code.c) 检查两批颜色和工位，算出第二批同色码垛位置。debug 读结果队列并打印 `storage2=213` 或错误。合法和非法输入均不会启动车辆。

实车不走这个台架入口。[pi_link.c](Service/pi_link.c) 只在本轮扫码请求内接受有效结果。[scoreboard.c](Service/scoreboard.c) 负责写屏与读回。参考设计及取舍见[比赛任务与验收](Docs/比赛任务与验收.md)。

`Board/` 管时钟、引脚、串口中断和 PWM。`Devices/` 管电机和 IMU 协议。`Startup/` 和 `Vendor/` 提供 ST 启动文件、CMSIS、FreeRTOS V10.3.1 内核子集与 RVDS ARM_CM4F 移植层，保留相应许可证。`Tests/` 和 `Tools/` 分别放电脑测试与构建脚本。
