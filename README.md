# Modbus RTU / TCP 调试工具

两个单文件 Python + tkinter 写的工业现场 Modbus 调试上位机，自带绿色包（内置 Python 运行时，拷贝到任意 Windows 电脑双击 `run.bat` 即用，无需安装任何东西）：

| 工具 | 协议 | 说明 |
| --- | --- | --- |
| **Modbus RTU 调试工具** | 串口 RS485/RS232 | 主机读写 / 从机模拟 / 总线监控（只听不发）三合一 |
| **Modbus TCP 调试 / 轮询工具** | 以太网 TCP | 多设备轮询（每行独立 IP/地址）+ 从机模拟 + 多设备对比 |

两个工具相互独立、互不影响，按现场设备走串口还是网口选用其一。

## 目录结构

```
modbus 通讯软件/
├── modbus_rtu_tool.py      Modbus RTU 工具源码（单文件，协议 + 界面）
├── ModbusRTU工具/          RTU 绿色包（自带 Python 3.12.14 + pyserial 3.5）
│   ├── run.bat             双击启动
│   ├── modbus_rtu_tool.py  与根目录源码一致
│   └── README.md           详细使用说明
├── modbus_tcp_tool.py      Modbus TCP 工具源码（单文件，仅用标准库）
├── ModbusTCP工具/          TCP 绿色包（自带 Python 3.12.14）
│   ├── run.bat             双击启动
│   ├── modbus_tcp_tool.py  与根目录源码一致
│   └── README.md           详细使用说明
├── modbus_tcp_config.json  TCP 工具配置示例
├── _shot_*.png             界面截图
└── LICENSE                 木兰宽松许可证，第 2 版
```

## 界面截图

### Modbus RTU 调试工具

**主机：20 行地址表**

![RTU 主机](_shot_final.png)

**总线监控：只听不发，按 CRC 切帧**

![RTU 总线监控](_shot_monitor.png)

### Modbus TCP 调试 / 轮询工具

**主机 / 轮询：每行可指向不同设备**

![TCP 主机/轮询](_shot_tcp_master.png)

**多设备对比：同一地址 × 各设备并排，不一致标红**

![TCP 多设备对比](_shot_tcp_compare.png)

**从机模拟**

![TCP 从机模拟](_shot_tcp_slave.png)

**写记录**

![TCP 写记录](_shot_tcp_wrec.png)

## 快速开始

**绿色包（推荐）**：进入 `ModbusRTU工具\` 或 `ModbusTCP工具\`，双击 `run.bat` 即可，无需装 Python。

**直接跑源码**：

```bash
python modbus_rtu_tool.py     # RTU 工具，需要 Python 3.9+ 和 pyserial
python modbus_tcp_tool.py     # TCP 工具，仅用标准库，无需第三方依赖
```

**协议层自测（不开界面）**：

```bash
python modbus_rtu_tool.py --selftest    # 133 项断言，全部通过退出码 0
python modbus_tcp_tool.py --selftest    # 133 项断言，全部通过退出码 0
```

## Modbus RTU 调试工具

- **主机模式**：20 行地址表，每行独立配置功能区（4x 保持寄存器 / 3x 输入寄存器 / 0x 线圈 / 1x 离散输入）、功能码、地址、数据类型（16/32 位有符号无符号、32 位浮点）、字节序（ABCD / CDAB）；支持「读全部 / 写全部 / 读选中 / 写选中」、自动轮询。
- **从机模式**：本软件当一台从站设备应答外部主机，4 类数据表各 65536 个地址（0–65535）；实时显示「主机写入记录」，可双击改值。
- **总线监控**：只听不发，不影响总线上原有主从站；按 CRC 自动切帧（主站连发也不粘帧），识别请求 / 应答 / 异常应答，统计各站号请求、应答、超时；支持屏蔽站号与方向、导出 txt。
- **其他**：自定义十六进制报文发送（可自动加 CRC）、扫描站号 1–247、报文日志十六进制显示、配置自动保存到 `modbus_config.json`。

> 详细说明见 [`ModbusRTU工具/README.md`](ModbusRTU工具/README.md)

## Modbus TCP 调试 / 轮询工具

- **主机 / 轮询**：与 RTU 版一样是表格式，但**每行自带目标**——IP、端口、Unit、功能区、功能码、地址、类型、每行独立轮询间隔都可以不同；同一张表里能同时轮询不同 IP 的同一地址，也能轮询同一台设备的不同地址。
- **连接模型**：每个 IP:端口 只保留一条 TCP 长连接，多行共享，闲置自动断开，出错自动重连；支持「统一间隔」和「每行间隔」两种轮询节奏。
- **从机模拟**：在指定地址端口起 Modbus TCP 从站，可按 Unit 过滤应答（`1`、`1,2`、`1-8`），用于无真实设备时自测。
- **多设备对比**：一行一个地址、一列一台设备，同一地址在不同设备上的读数并排显示，同列值不一致自动标红；可跟随轮询刷新。
- **写记录**：每次写操作记录时间、IP、Unit、地址、功能码、值、结果，可导出文本。
- **其他**：扫描 Unit（1–255）、十六进制报文日志、配置自动保存到 `modbus_tcp_config.json`。

> 详细说明见 [`ModbusTCP工具/README.md`](ModbusTCP工具/README.md)

## 共同约定

- **地址直接填协议地址 0–65535**，不做 4xxxx / 3xxxx 基准换算（手册上的 40001 写成 0）。超出范围直接报错不发帧。
- **32 位类型占两个连续寄存器**：读一帧取 2 个寄存器；写入自动用 FC16 一次写两个字。
- **字节序**：`ABCD` = 高字在前（默认），`CDAB` = 两个字交换。读出的 32 位值离谱时换另一个字节序再读。
- 支持功能码：01 / 02 / 03 / 04 / 05 / 06 / 15(0F) / 16(10)。

## 许可证

[木兰宽松许可证，第 2 版（Mulan PSL v2）](LICENSE)
