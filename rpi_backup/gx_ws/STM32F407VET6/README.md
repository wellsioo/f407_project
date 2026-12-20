# STM32F407VET6 主控接入

[返回 ROS 2 操作手册](../操作手册.md)

适用于当前工程的 8 口步进板接线方案。以下是应用层 C 模块。未包含整板 .ioc、启动文件、链接脚本、HAL 库及其他业务模块，不能直接烧录。请先对照手中 PCB 版本、原理图和实际跳线核查引脚复用。

## 文件与用途

| 头文件 | 实现 | 用途 |
|---|---|---|
| [chassis.h](Core/Inc/chassis.h) | [chassis.c](Core/Src/chassis.c) | 四轮里程计、航向融合、逆运动学、离线速度编码 |
| [chassis_hal.h](Core/Inc/chassis_hal.h) | [chassis_hal.c](Core/Src/chassis_hal.c) | 位置查询、中断接收、超时恢复 |
| [field_link.h](Core/Inc/field_link.h) | [field_hal.c](Core/Src/field_hal.c) | FP 位姿帧、航点应答、JY901S 解码、USART2 DMA |

## 1　接口核对

- 树莓派 USB 单独连接雷达。另一路 USB 转 3.3 V TTL 串口连接主控。断电核对 U12 插头方向。按已有 8 口板记录，1 脚 5V 留空，2 脚 PD6 接转换器 TX，3 脚 PD5 接 RX，4 脚共地。不同版次以实板网络为准。
- USART2 使用 PD5 TX、PD6 RX，AF7，115200 8N1。RX 设 DMA1 Stream5 Channel4、Circular、字节宽度、内存自增，检查 DMA 冲突。启用对应 DMA 和 USART2 中断，TX 采用中断方式。不要复用为日志串口。
- USART3 计划使用 PD8 TX、PD9 RX，115200 8N1，电机位置查询协议按 X 固件、0x36 命令和 0x6B 帧尾实现。先逐台核实固件和地址，1 左前、2 右前、3 左后、4 右后。模块不会自动设置地址。确认驱动器支持所用总线接法后再联机。
- UART4 计划使用 PC10 TX、PC11 RX，波特率匹配 JY901S，启用 0x55 0x53 角度帧，建议至少 20 Hz。USART3 和 UART4 均需启用接收中断及 NVIC。

## 2　加入 CubeMX 工程

备份原工程，保留板级时钟、启动及现有外设配置。把 Core/Inc 三个头文件加入头文件搜索路径，Core/Src 三个 C 文件加入构建。使用工程生成的 main.h、huart2、huart3、huart4 和 IRQ 处理函数，链接数学库。不要引入 gongxun_tests/mock/main.h。

在 main.c 的用户代码区加入声明。已有回调时只合并函数体，避免重复定义。

```c
#include "chassis_hal.h"
#include "field_link.h"
extern FieldLink field_link;
void Field_Error(UART_HandleTypeDef *h);

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    Drive_Rx(h);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    Drive_Error(h);
    Field_Error(h);
}
```

完成 GPIO、DMA、各 UART 初始化后，在主循环每 1 至 5 ms 调用一次 `Drive_Poll();`。它内部已调用 Field_Poll。保持非阻塞，USART2 轮询间隔超过 35 ms 会触发恢复。

确认车辆静止且起始点已知时，调用一次 `Drive_Home(g, x_mm, y_mm, heading_deg)` 并检查返回值。g 为实测 Geometry，轮径和转向力臂单位 mm，核对减速比、横移系数、四轮符号及陀螺仪符号。BENCH_GEOMETRY 仅供台架参考。航向顺时针为正，单位度。勿在每个循环重置。首轮完整反馈建立基准，定位丢失后须重新确认实际位置再归位。

## 3　台架验收

1. 禁止执行运动，检查四个地址依次返回 8 字节位置帧，观察 missing[0..3] 和 chassis.errors 是否持续增长。单地址等待 15 ms。
2. 检查 chassis.yaw、gyro_ms、fix_ms 和 baseline。建立基准后角度或位置超过 150 ms 未更新会撤销就绪。掉线恢复后核实位置再调用 Drive_Home。
3. USART2 最快每 50 ms 上报一帧。FP 帧共 14 字节，前两字节为 ASCII FP，类型 1 上报、2 建议，随后为序号、X、Y、航向各两字节小端，有效位一字节和 CRC 两字节。CRC 对前 12 字节计算，初值 0xFFFF，多项式 0x1021。XY 单位 mm，航向为百分之一度，建议帧航向保留为零。
4. 树莓派先保持 advisory 关闭，核对 /chassis/pose 的方向和单位。后续检查航点需同时判断定位和 fp_ready(&field_link, HAL_GetTick())，超过或等于 300 ms 的建议无效。现有模块没有自动跟踪、制动或急停执行逻辑。

## 4　维护

本目录是主控集成副本，COLCON_IGNORE 避免 ROS 构建误扫。五个共享文件来自树莓派 src/gongxun_tests/firmware，field_hal.c 来自主控源目录。修改后同步维护测试副本。可在本目录执行 `sha256sum -c SHA256SUMS` 核对交付版本。USART2 DMA 需另行在目标板编译、烧录和实测。
