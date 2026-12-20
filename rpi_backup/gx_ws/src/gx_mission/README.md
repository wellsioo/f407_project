# GX 双轮搬运任务监督

在树莓派 ~/gx_ws 中使用 ROS 2 Jazzy。此包独立于 gongxun，未连接电机和机械臂，不发送 /goal_pose 或串口命令。每次启动只接受一个有效任务，故障或完成后需重启节点。

## 隔离回放

在树莓派终端运行以下命令。脚本在独立域和 /gx_test 下启动临时节点，退出时只结束本次启动的进程。

```bash
cd ~/gx_ws
bash src/gx_mission/check.sh
```

任务码 156+123+516+231 表示首轮取色 156，加工和暂存环位 123，第二轮取色 516，加工环位 231。根据第一层颜色，第二层依次放入 213。取料槽号从 1 开始。每轮经过原料、加工、暂存，每站离开前确认收臂，最后确认回到终点。扫码在计步之前完成。

## 观察模式

在两个终端分别加载环境。相机必须先确认实际设备路径、分辨率、抓取基准点及各工位从左至右的环号。示例数字仅用于演示参数格式。

```bash
cd ~/gx_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

终端一运行监督节点。省略 cx 或 cy 将阻止视觉放行。

```bash
ros2 run gx_mission mission --ros-args -p cx:=320 -p cy:=240 -p tolerance:=10
```

终端二接入单个 V4L2 相机。环位顺序未确认时省略两个 order 参数。必须同时看到三个分离的环，局部视野不支持推算编号。

```bash
ros2 run gx_mission vision.py --ros-args -p device:=/dev/video0 -p process_order:="'123'" -p storage_order:="'321'"
```

通过 ros2 topic echo /mission/status 观察状态。单独启动相机与监督节点会在等待到站确认时停住，30 秒后锁定故障。

| 相对话题 | 消息 | 含义 |
|---|---|---|
| mission/vision | UInt8MultiArray | 每条一帧 Vision v3.2，0x10 任务、0x11 物料、0x16 环位。角度和距离占位为零，不用于控制 |
| mission/status | String | 状态、步号、动作、工位、圈数、槽号、颜色、环号。idle、fault、done 只含前两项 |
| mission/result | String | 步号后接空格和 ok 或 fail，仅用于监督验证。重复旧步号被忽略 |

视觉步骤需三次连续命中，间隔至少 20 ms，超过 300 ms 重置。当前回执必须在视觉有效时到达。训练或调试使用的回放程序只能在 /gx_test 中运行。真实执行前还需加入任务唯一标识、动作启动和完成分离、到站位姿核验、抓取检测及急停联锁。第二层环位目前按任务码计算，未验证底层实际颜色和遮挡。

## 代码来源

任务映射依据 gongxun_v4.6 的 freertos.c、QR_code.c、action.c。视觉算法和协议位于从 Vision.zip 选取的 pi_vision 目录。对准思路参考 stow_test.c。GX407 的 USART2 已用于定位通信，因此未移植示例串口初始化、直流电机配置或机械臂示例行程。
