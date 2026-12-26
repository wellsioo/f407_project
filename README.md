# 2027 工创智能搬运车

**当前运行基线为 [gongxun_v2.0](gongxun_v2.0/README.md)。v3.0 处于设计阶段。** 先看[已知问题](docs/10_已知问题.md)，FP 对照测试尚未通过。未确认版本、标定与现场条件前仅做离线验证。

| 今天要做什么 | 入口 |
|---|---|
| 接手项目 | [项目总览](docs/00_项目总览.md) · [开发规则](AGENTS.md) · [文档目录](docs/README.md) |
| 查目前进展 | [任务与依赖](docs/08_开发进度.md) · [决策记录](docs/09_设计决策记录.md) |
| 设计下一版 | [系统架构](docs/02_系统架构.md) · [接口契约](docs/04_通信协议.md) |
| 验证当前版本 | [离线命令与实车验收](docs/07_测试与验收.md) · [经验库](docs/11_工程经验库/README.md) |
| 找现场资料 | [接线](docs/03_硬件与接线.md) · [标定](docs/05_标定参数.md) · [互锁](docs/06_安全与互锁.md) |

在 Windows PowerShell 中从仓库根目录运行下列命令构建并离线测试上位机。生成的 Gongxun.exe 在 gongxun_v2.0 下，不随 Git 分发。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\gongxun_v2.0\Host\build.ps1 -Test
```
