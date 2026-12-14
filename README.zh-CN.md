# QcomAudio

[English](README.md) | 中文

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

高通 SM8550 ADSP AudioReach、WCD9380、6 扬声器 Cirrus Logic CS35L43、立体声麦克风、DisplayPort 音频及 ADSP `battmgr`/QSH 桥接驱动（`QcomAudio.sys`）。

## 主要功能

- 6 扬声器 CS35L43 官方分频/调音播放与实时参量均衡器
- WCD9380 SoundWire 立体声双麦录音与 DP0 外接音频输出
- ADSP FastRPC/GLINK 桥接，提供电池/PD/MiPPS、环境光与加速度计数据

作为子模块集成于 [SharkyWoA-sheng](https://github.com/SharkyWoA/SharkyWoA-sheng)。

## 许可证

本项目采用 **GNU Affero General Public License v3.0 或更高版本（`AGPL-3.0-or-later`）** 开源，详见 [LICENSE](LICENSE)。
