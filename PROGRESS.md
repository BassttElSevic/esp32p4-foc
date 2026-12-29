# ESP32-P4 双轮自平衡车｜项目进展与下一步任务

本文记录 [balance-stand](firmware/balance-stand/README.md) 和 [balance-offline](firmware/balance-offline/README.md) 的实车进展。原有 [balance 工程](firmware/balance/README.md) 独立维护。

更新于 2026-12-29（北京时间） · [台架操作](firmware/balance-stand/README.md) · [离线运行流程](firmware/balance-offline/README.md)

**双轮车已完成首次松手直立。** [12 月 29 日试验记录](bench-results/balance/stand-20261229-COM3/README.md)使用旧控制器。串口试验在接管 23.86 秒后因持续饱和停机，保留了末段 1700 帧数据。离线试验现场观察到独立直立约一分钟，手推后亮红灯，未记录该次停机原因。

## PID 串级控制进展

| 控制路径 | 当前状态 | 信号如何传递 |
|---|---|---|
| 单电机 FOC 速度环与电流环 | **已实现串级 PI**，[配置](firmware/foc/main/foc_parameters.h#L66-L82) 中 `USE_CURRENT_LOOP=1` | [速度 PI](firmware/foc/main/main.c#L798-L819) 输出 `iq_ref`，内环以 `id_ref=0`、`iq_ref` 为目标，经过 d、q 电流 PI 输出调制指令。 |
| 双轮直立旧版 | **实车历史基线** | 轮速与姿态项直接相加，没有速度积分器或独立的目标倾角。 |
| 双轮串级控制 | **离线版已实车直立，待量化对照** | [台架版](firmware/balance-stand/main/main.c)和[离线版](firmware/balance-offline/main/main.c)共用 `balance_step()`。速度 PI 外环输出目标倾角，直立 PD 内环计算 q 轴电压调制比，相电流用于监测和保护。 |

## 已经验证了什么

| 项目 | 当前结论 | 依据 |
|---|---|---|
| 双轮和 IMU 静态自检 | 通过。200 次禁能采样，最大间隔 5.007 ms，M1、M2 峰值相电流分别为 6.4、9.2 mA，结束时两路 EN 均为低。 | [自检条件与结果](bench-results/balance/20261225-015316-COM3/README.md) · [串口记录](bench-results/balance/20261225-015316-COM3/check-20261225-015316.log) |
| 车身安装方向 | 俯仰轴接近 IMU 的 −Y。台架每次按扶车姿态执行 `TRIM`。原车离线版将 `VEHICLE_MOUNT.up` 固定在原始 Axis 标定下的 +1.302°，不叠加此前的站稳均值偏移。 | [Axis 记录](bench-results/balance/stand-20261229-COM3/axis-20261229-144151.log) · [离线零点与接管流程](firmware/balance-offline/README.md) |
| 双轮电角标定 | 12 月 25 日旧记录未通过。12 月 29 日连续两次复测通过，最后一组 M1、M2 正反扫差为 25.41°、22.14°。 | [电角记录](bench-results/balance/stand-20261229-COM3/align-20261229-143943.log) · [判定代码](tools/balance_stand.py#L134-L153) |
| 离线启动 | 原车 COM8 烧录后逐字节回读一致，重启打印 `OFFLINE READY EN=0,0` 和 `CASCADE PI-PD ASSIST`。 | [离线主循环](firmware/balance-offline/main/main.c) |
| 离线串级直立 | 原车使用 Axis +1.302° 零点和零速给定，能够立起，站稳后未观察到持续前走。 | 2026-12-29 现场反馈，固件源码 `8690578`。本次未记录直立时长和位移，轻推恢复能力待验证。 |
| 主机测试 | `test_control.py` 覆盖控制边界与 24 个简化模型扰动恢复工况，另有标定算法和设备接口测试。模型结果不能代替实车验证。 | [控制器与闭环仿真](tests/balance_stand/test_control.py) · [标定](tests/balance_stand/test_calibration.py) · [设备](tests/p4_devices/test_devices.py) |
| 持续试立验证 | ESP-IDF 5.5.6 已编译台架 RAM 镜像。模拟闭环运行 16 秒后按键停机，另测失联、过流和标定计时。16 秒是模拟测试输入，固件无试立时限。 | [模拟反馈与故障](tests/balance_stand/test_session.c) · [串口回放测试](tests/balance_stand/test_session.py) |

公开仓库保留源码和脱敏实验记录。[离线参数模板](firmware/balance-offline/main/calibration.h) 默认禁能，实车配置保存在本地的 `calibration.local.h`。原车启动记录来自此前已配置的固件。

## 当前控制算法

[双轮控制器](firmware/balance-stand/main/control.c)每 5 ms 更新姿态估计和直立环，每 4 拍更新一次速度环。离线版允许轻微手晃，起始俯仰角在固定零点 ±6° 内、三轴陀螺模长 <1.2 rad/s 等条件连续满足约 40 ms 后接管。前 150 ms 由直立 PD、反电动势补偿和差速修正控制，随后启用速度 PI。串口台架的接管流程不变。

| 控制量 | 当前设置 | 试立时要看什么 |
|---|---|---|
| 速度外环（50 Hz） | `speed_loop()` 按零速给定与实测车速之差计算受限的 `target_pitch`。若积分会加剧目标倾角或任一轮输出饱和，则阻止该次积分。 | 对照地面速度、目标倾角和积分项，观察受推后是否减速。 |
| 直立内环（200 Hz） | 比例项用实际倾角减目标倾角，微分项用陀螺测得的俯仰角速度，另按平均相对轮速补偿反电动势。 | 比较实际倾角与目标倾角、轮速和输出。 |
| 双轮输出 | 先限幅共同指令，再叠加左右轮速差修正，每轮 `q` 限幅 ±0.075。 | 观察饱和期间的倾角与车速是否回落，以及较快一轮能否减小输出。 |

轻推后继续纠偏。接管后，加速度方向与本次直立方向夹角 ≥60°、加速度模长在 9.81 ± 1.4 m/s² 内、三轴陀螺模长 <0.5 rad/s，三项连续满足 150 ms 才返回 `fall`。这一判据用 IMU 估计倒地状态。累计轮角、轮间差和持续饱和不再单独触发停机。按键、使能回读、过流、超速、传感器和时序检查仍有效。

## 下一步任务与验收条件

下一轮按[实车验证与调参预案](docs/实车闭环验证与调参预案.md)复测无外力表现，再评估受推后的恢复。

| 优先级 | 待办任务 | 完成标志 |
|---|---|---|
| P0 | 复测无外力直立，记录松手、重新扶车和停机时刻。 | 对比倾角、轮位移趋势和停机原因，分清接管时长与独立直立时长。 |
| P1 | 核对[离线记录](firmware/balance-offline/main/main.c)和 `OFF` 停机原因。 | 核实双轮禁能后 `TRACE` 数据完整，区分最后成功输出和故障当拍。 |
| P2 | 同一标定下对照内外环响应，每轮只改变一个参数。 | 对比正反向响应，记录目标倾角、实际倾角、车速、积分状态和限幅。确认外环能减小漂移且没有引入持续振荡。 |
| P3 | 复核脱离主机后的表现。 | 对比离线按键接管和台架试立的漂移、振荡和停机情况。 |
| P4 | 若数据表明电机低速响应受限，再推进[单电机建模与前馈实验](下一任务.md#L29)。 | 先对照 2 Hz 电流和 1 Hz 速度响应，比较幅值、相位、峰值电流和限幅次数，再决定整车是否需要电流内环。 |

## 原实验仓库的单电机台架测试记录

[首次 GitHub Actions 运行](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445) 中，单电机 `foc` 和 `sine-bench` [构建通过](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445/job/161877127954)，[状态机测试失败](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445/job/161877127259)。Windows 本地也复现了失败。该工作流没有编译双轮离线工程。

- [ ] **校正过流测试输入。** [测试用例](tests/sine_bench/state_machine.c#L153-L155)将 U、V 采样各偏移 100 mV。按[电流换算参数](firmware/foc/main/foc_parameters.h#L92-L94)计算，W 相约为 267 mA，低于[台架过流阈值 800 mA](firmware/sine-bench/main/bench.c#L19)。实际先报 `current_stuck`。临时副本仅将模拟偏移改为 375 mV 后，测试越过此项。正式修复应保留固件保护阈值，补测阈值两侧。
- [ ] **明确电流采样无响应时的标定行为。** 临时复测随后停在 [`FLAT_SHUNTS` 用例](tests/sine_bench/state_machine.c#L234-L237)。测试要求以 `current_polarity` 停机，[固件](firmware/sine-bench/main/bench.c#L214-L232)仅打印 `CALDIAG` 后继续。需分别明确采样无响应和极性异常的处理规则，再同步实现与断言。
- [ ] **复验。** 在 Windows 与 GitHub Actions 上重跑 `python tests/sine_bench/test_state_machine.py`，确认故障原因、禁能状态和 2000 行数据导出检查全部通过，附上结果链接。

## 下次实车记录模板

`stand` 每 0.5 秒输出一次摘要，停机后导出最近 1700 帧（约 8.5 秒）。`hold` 只输出摘要。离线版通过串口导出最近 400 次成功更新（约 2 秒）。逐帧统计需标注覆盖区间，缺失字段填“未记录”。

| 日期与代码版本 | 模式与标定日志 | 起始姿态与零点 | 松手后直立时长 | 最大绝对倾角 | 最大轮位移差 | 双轮峰值相电流 | 最长连续饱和 | 停机原因与日志 |
|---|---|---|---|---|---|---|---|---|
| 待测 | `stand` | ° | s | ° | rad | mA | ms | `OFF … EN=0,0` |
