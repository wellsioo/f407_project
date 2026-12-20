# JY901S 姿态接收

本模块按维特的 [WIT 标准串口协议](https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/wit-standard-communication-protocol) 编写。只接收二进制主动上报帧，不写传感器寄存器。模块型号、波特率与输出项目仍需上板核对。按扩展板原理图，模块 TX 接 PC7（USART6_RX），模块 RX 接 PC6（USART6_TX）。

在主循环消费串口接收队列时调用 `JY901S_Feed(&imu, byte, now_ms)`，使用同一毫秒时基。初始化和已知的接收队列溢出后调用 `JY901S_Init(&imu)`。如发生接收溢出，应先清除旧队列。协议层没有中断锁，读取和解析在同一执行上下文完成。

| 返回值 | 有效数据 | 时间 |
|---|---|---|
| 0x51 | `accel_g[3]`，XYZ 加速度，g | `accel_ms` |
| 0x52 | `gyro_dps[3]`，XYZ 角速度，°/s | `gyro_ms` |
| 0x53 | `angle_deg[3]`，滚转、俯仰、偏航，° | `angle_ms` |
| 0 | 无新样本 | 不更新 |

使用前调用 `JY901S_AngleFresh(&imu, now_ms, max_age_ms)`。三种数据分帧更新，只有角度帧能刷新航向时效。各时间记录的是传入末字节的时间，不能用来推断相机曝光时刻或传感器测量延迟。

`yaw_unwrapped_deg` 以每两次角度上报之间转动小于 180° 为前提。驱动按最短角差展开航向。两次角度上报相隔超过 500 ms 时，`yaw_epoch` 增加，展开航向从新值重新起算。跨段不能直接计算累计转角。控制层另需标定传感器安装方向、车体正方向与初始角。字节间隔超过 100 ms 时放弃半包。这两个时间是台架调试参数，后续可按实际输出频率调整。

在工程根目录运行主机测试

```powershell
gcc -std=c99 -Wall -Wextra -Werror -pedantic -IDevices/Imu Tests/imu/test_jy901s.c Devices/Imu/jy901s.c -o Tests/imu/jy901s_test.exe
& '.\Tests\imu\jy901s_test.exe'
```

实物验收时先观察静止状态和缓慢旋转时的输出，再拔下信号线确认角度失效。过期后重新连接，检查首帧能否重新建立航向段。最后在电机通电时复查航向稳定性和磁干扰。
