# 技术文档索引

本目录存放工程实现的技术解析，内容均对应实际代码并在真实硬件上验证过。

| 文档 | 主题 |
| --- | --- |
| [bootloader_jump.md](bootloader_jump.md) | CH32X035 双分区跳转：mtvec/特权级/ecall 蹦床问题与解决方案 |
| [serial_upgrade_protocol.md](serial_upgrade_protocol.md) | 串口升级协议：帧格式、stop-and-wait、CRC 双层校验与防变砖设计 |
| [pd_sink_protocol.md](pd_sink_protocol.md) | USB PD Sink：USBPD 外设、消息层、PDO/RDO 编码、PPS 保活与踩坑记录 |
| [mipps_protocol.md](mipps_protocol.md) | 小米 MIPPS 私有协议：DR_SWAP → VDM 挑战序列 → 私有 PPS 档位 |

入门请先读仓库根目录的 [README.md](../README.md)；四篇按 bootloader_jump → serial_upgrade_protocol → pd_sink_protocol → mipps_protocol 的顺序阅读衔接最好。
