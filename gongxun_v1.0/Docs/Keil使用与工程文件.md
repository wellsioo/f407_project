# Keil 使用与工程文件

2026-12-16 已安装 Keil.STM32F4xx_DFP 3.1.1，并在 µVision 确认 STM32F407VETx。

双击根目录 [gongxun_v1.uvprojx](../gongxun_v1.uvprojx)。工程移到根目录后，源码、头文件、输出与构建脚本路径已同步修正。以后请移动整个文件夹以保留相对路径。

使用 ARM Compiler 5.06 update 7、8 MHz HSE 配置。已在 Keil 窗口执行完整 Rebuild，0 错误、0 警告。[GUI 编译记录](../Build/gongxun_v1.build_log.htm)包含实际器件包版本。

下载使用 CMSIS-DAP Debugger、SW 端口，初始频率设为 1 MHz。Utilities 使用当前调试器。算法为 STM32F4xx 512kB Flash，范围 0x08000000–0x0807FFFF。启用扇区擦除、Program、Verify、Reset and Run。调试加载程序并运行至 main。

本次未检测到 DAP，设置窗口显示 No Debug Unit Device found。配置已核对，实际识别与烧录仍需接入无线 DAP 和核心板后验证。

| 文件 | 用途 | 保留方式 |
|---|---|---|
| .uvprojx | 芯片、源文件、编译路径 | 主工程文件，保留 |
| .uvoptx | 调试器、SWD、Flash 算法与调试选项 | 已纳入 Git 可跟踪范围，和主工程一起保存 |
| .uvguix.用户名 | 窗口布局和个人界面状态 | Keil 可重建，Git 忽略 |
| Build | 编译产物、测试和日志 | 可重新生成，Git 忽略 |

新生成的两个选项文件属正常文件，不改变 C 源码。此前失效的是移动后仍保留的 ../App 等相对路径，目前已修复。原工程文件备份在 Build/Keil-before-fix。
