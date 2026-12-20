# Keil 使用与工程文件

2026-12-16 已安装 Keil.STM32F4xx_DFP 3.1.1，并在 µVision 确认 STM32F407VETx。

双击根目录 [gongxun_v2.uvprojx](../gongxun_v2.uvprojx)。工程移到根目录后，源码、头文件、输出与构建脚本路径已同步修正。以后请移动整个文件夹以保留相对路径。

使用 ARM Compiler 5.06 update 7、8 MHz HSE 配置。通过 [Tools/build.ps1](../Tools/build.ps1) 调用 µVision Rebuild。查本机生成的 `Build/rebuild.log` 和 `Build/gongxun_v2.hex`。若复制目录中还留有旧版 HEX 或窗口布局，下载时以当前目标 gongxun_v2 生成的文件为准。

下载使用 CMSIS-DAP Debugger、SW 端口，初始频率设为 1 MHz。Utilities 使用当前调试器。算法为 STM32F4xx 512kB Flash，范围 0x08000000–0x0807FFFF。启用扇区擦除、Program、Verify、Reset and Run。调试加载程序并运行至 main。

**保留板上标定档案**。该工程把 IROM1 设为 `0x08000000` 起、长度 `0x20000`，应用程序使用扇区 0–4。扇区 5 和 6（分别从 `0x08020000`、`0x08040000` 开始）轮换保存整车参数、实测勾选和上电方式，扇区 7（`0x08060000` 起）留给故障记录。详见 [分区常量](../Board/flash_store.h) 与 [存档实现](../Service/profile_store.c)。

下载时保留 **Erase Sectors**，先另存 `.gx2` 备份。全片擦除或写入覆盖保留扇区的镜像会丢失数据。升级后先点“查存档”和“读回主控”，核对版本、数值和启动方式。下载后的复位不能代替重新对齐后的冷启动试验。

本轮执行了软件构建，未连接或写入目标板。首次下载前用无线 DAP 核对目标 ID、Flash 算法与供电。

| 文件 | 用途 | 保留方式 |
|---|---|---|
| .uvprojx | 芯片、源文件、编译路径 | 主工程文件，保留 |
| .uvoptx | 调试器、SWD、Flash 算法与调试选项 | 已纳入 Git 可跟踪范围，和主工程一起保存 |
| .uvguix.用户名 | 窗口布局和个人界面状态 | Keil 可重建，Git 忽略 |
| Build | 编译产物、测试和日志 | 可重新生成，Git 忽略 |

个人窗口布局由 µVision 按工程名生成。项目文件、调试选项和 DebugConfig 中本目标的配置一起保留。
