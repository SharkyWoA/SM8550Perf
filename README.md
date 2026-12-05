# SM8550Perf

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

Qualcomm SM8550 (Kailua) EPSS CPU DVFS scheduler, L3 interconnect scaling, and TSENS v2 thermal governor driver (`SM8550Perf.inf`, `src/SM8550Perf.c`, v2.2.0.0) for Windows 11 ARM64 on Xiaomi Pad 6S Pro (`sheng`).

## Highlights

- **Mainline-Aligned CPU DVFS**: 25 ms sliding-window frequency-invariant `schedutil` per-cluster EPSS scaling (Silver / Gold / Prime) + L3 interconnect scaling
- **14-Zone Thermal Governor**: Mainline Linux `step_wise` TSENS v2 thermal mitigation with smooth step release
- **Modern Standby Power Saving**: Subscribes to `GUID_CONSOLE_DISPLAY_STATE` to park EPSS floors and stretch monitor tick (`25 ms -> 2000 ms`) during display-off / S0ix DRIPS
- **Safe Watchdog Telemetry**: Read-only Gunyah WDT query

Part of [`SharkyWoA/SharkyWoA-sheng`](https://github.com/SharkyWoA/SharkyWoA-sheng).

## License

This project is free software: you can redistribute it and/or modify it under the terms of the **GNU Affero General Public License** as published by the Free Software Foundation, either **version 3** of the License, or (at your option) any later version (`AGPL-3.0-or-later`).

This program is distributed in the hope that it will be useful, but **WITHOUT ANY WARRANTY**; without even the implied warranty of **MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE**. See the [LICENSE](LICENSE) file for the full GNU Affero General Public License v3.0 text.
