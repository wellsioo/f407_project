# 2027 工创智能搬运车

**队友拉取 main 后先看 [机械臂提速与超时排查](docs/15_机械臂提速与超时排查.md)。** 短行程受加减速限制，5、6、7 轴的 Emm 加速度已可在「参数标定 → 转盘抓取」调整。7 轴仍在逼近时可追加等待，已停稳但略有偏差时再考虑放宽容差。上位机和主控固件需配套更新。

**无雷达五页工作台请从[现场操作和标定](docs/13_无雷达联调.md)开始。** 路段手选，树莓派扫码与规划，主控执行动作，旧雷达流程只用于兼容回归。

**当前开发入口为 [gongxun_v3.0](gongxun_v3.0/README.md)。** 从修复 FP 后的 [v2.0](gongxun_v2.0/) 完整迁移，原 v3 保存在 [future](future/)。[已知问题](docs/10_已知问题.md)列出尚未实车验证的部分。

| 今天要做什么 | 入口 |
|---|---|
| 现场跑车 | [v3 现场联调手册](docs/12_现场联调.md) · [树莓派 Q/R 服务](gongxun_v3.0/Pi/FIELD.md) |
| 接手项目 | [项目总览](docs/00_项目总览.md) · [开发规则](AGENTS.md) · [文档目录](docs/README.md) |
| 查目前进展 | [任务与依赖](docs/08_开发进度.md) · [决策记录](docs/09_设计决策记录.md) |
| 查看架构 | [系统架构](docs/02_系统架构.md) · [接口契约](docs/04_通信协议.md) |
| 验证当前版本 | [离线命令与实车验收](docs/07_测试与验收.md) · [经验库](docs/11_工程经验库/README.md) |
| 找现场资料 | [接线](docs/03_硬件与接线.md) · [标定](docs/05_标定参数.md) · [互锁](docs/06_安全与互锁.md) |

在 Windows PowerShell 中从仓库根目录运行下列命令构建并离线测试上位机。生成的 Gongxun.exe 在 gongxun_v3.0 下，不随 Git 分发。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\gongxun_v3.0\Host\build.ps1 -Test
```
