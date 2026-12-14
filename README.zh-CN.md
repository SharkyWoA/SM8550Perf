# SM8550Perf

[English](README.md) | 中文

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

高通 SM8550（`Kailua`）EPSS CPU 调频调度、L3 互联调频与 TSENS v2 温控驱动（`SM8550Perf.sys`）。

## 主要功能

- EPSS CPU / L3 动态调频，支持省电 / 均衡 / 性能档位切换
- 14 温区 TSENS v2 阶梯温控与 Modern Standby 待机降频
- PCIe0 GIC-600 MSI 卡死中断恢复

作为子模块集成于 [SharkyWoA-sheng](https://github.com/SharkyWoA/SharkyWoA-sheng)。

## 许可证

本项目采用 **GNU Affero General Public License v3.0 或更高版本（`AGPL-3.0-or-later`）** 开源，详见 [LICENSE](LICENSE)。
