# ESP32-P4 双轮自平衡车｜项目进展与下一步任务

本文记录 [balance-stand](firmware/balance-stand/README.md) 和 [balance-offline](firmware/balance-offline/README.md) 的实车进展。原有 [balance 工程](firmware/balance/README.md) 独立维护。

更新于 2026-12-29（北京时间） · [台架操作](firmware/balance-stand/README.md) · [离线运行流程](firmware/balance-offline/README.md)

**双轮车已完成首次松手直立。** [12 月 29 日试验记录](bench-results/balance/stand-20261229-COM3/README.md)包含两轮标定、姿态复测和停机前 1700 帧数据。串口试验在接管 23.86 秒后因持续饱和停机。离线试验现场观察到独立直立约一分钟，手推后亮红灯，未记录该次停机原因。

## PID 串级控制进展

| 控制路径 | 当前状态 | 信号如何传递 |
|---|---|---|
| 单电机 FOC 速度环与电流环 | **已实现串级 PI**，[配置](firmware/foc/main/foc_parameters.h#L66-L82) 中 `USE_CURRENT_LOOP=1` | [速度 PI](firmware/foc/main/main.c#L798-L819) 输出 `iq_ref`，内环以 `id_ref=0`、`iq_ref` 为目标，经过 d、q 电流 PI 输出调制指令。 |
| 双轮直立基线 | **已实现姿态 PD 加轮速反馈** | [台架版](firmware/balance-stand/main/main.c#L218-L245)和[离线版](firmware/balance-offline/main/main.c#L167-L177)都调用 `balance_step()`。轮速与姿态项直接相加，没有速度积分器或独立的目标倾角，未调用单电机电流 PI。 |
| 双轮 PID 串级方案 | **待实现、待对照验证** | 首轮建议采用速度 PI 外环与直立 PD 内环。目标车速为零，外环根据车速误差给出受限目标倾角，内环根据倾角误差和陀螺角速度生成两轮共同输出，再做差速修正和限幅。 |

串级验证时先固定目标倾角，验证直立内环的纠偏方向和收敛情况。再接入较慢的速度外环，限制目标倾角，在输出饱和时抑制积分累积，停机时清空积分。比较同一标定下的倾角峰值、轮位移、饱和时长和停机原因。保留原控制器作为对照，避免将已有轮速反馈和新增外环重复叠加。

## 已经验证了什么

| 项目 | 当前结论 | 依据 |
|---|---|---|
| 双轮和 IMU 静态自检 | 通过。200 次禁能采样，最大间隔 5.007 ms，M1、M2 峰值相电流分别为 6.4、9.2 mA，结束时两路 EN 均为低。 | [自检条件与结果](bench-results/balance/20261225-015316-COM3/README.md) · [串口记录](bench-results/balance/20261225-015316-COM3/check-20261225-015316.log) |
| 车身安装方向 | 已从姿态记录复算俯仰轴和直立方向，俯仰轴接近 IMU 的 −Y。每次接管还会根据扶车姿态修正局部零点。 | [姿态记录](bench-results/balance/stand-20261229-COM3/axis-20261229-144151.log) · [零点修正](firmware/balance-offline/main/main.c#L95-L139) |
| 双轮电角标定 | 12 月 25 日旧记录未通过。12 月 29 日连续两次复测通过，最后一组 M1、M2 正反扫差为 25.41°、22.14°。 | [电角记录](bench-results/balance/stand-20261229-COM3/align-20261229-143943.log) · [判定代码](tools/balance_stand.py#L134-L153) |
| 离线启动 | 原车日志止于 `OFFLINE READY EN=0,0`。代码已实现长按确认、直立检测、接管和保护停机。尚无接管后的离线实测曲线。 | [上电日志](bench-results/balance/offline-20261229-COM3/boot.log) · [离线主循环](firmware/balance-offline/main/main.c#L142-L198) |
| 主机测试 | 本次复跑双轮控制、标定算法和设备测试均通过。标定单元测试使用模拟数据，实车扫场需单独判定。 | [控制器测试](tests/balance_stand/test_control.py) · [标定测试](tests/balance_stand/test_calibration.py) · [设备测试](tests/p4_devices/test_devices.py) |
| 持续试立验证 | ESP-IDF 5.5.6 已编译台架 RAM 镜像。模拟闭环运行 16 秒后按键停机，另测失联、过流和标定计时。16 秒是模拟测试输入，固件无试立时限。 | [模拟反馈与故障](tests/balance_stand/test_session.c) · [串口回放测试](tests/balance_stand/test_session.py) |

公开仓库保留源码和脱敏实验记录。[离线参数模板](firmware/balance-offline/main/calibration.h) 默认禁能，实车配置保存在本地的 `calibration.local.h`。原车启动记录来自此前已配置的固件。

## 当前控制算法

[双轮控制器](firmware/balance-stand/main/control.c#L38-L71) 以 5 ms 为目标周期（200 Hz），通过互补滤波估计俯仰角。直立环采用 **PD 加轮速反馈**，没有倾角误差积分项。两轮直接接收 q 轴电压调制比，相电流用于监测和保护。

| 控制量 | 当前设置 | 试立时要看什么 |
|---|---|---|
| 共同输出 | `3.6 × pitch + 0.115 × rate + 0.005 × speed + 0.002 × (speed + rate)` | 倾角与角速度用 rad 和 rad/s。观察车身开始倾斜时，车轮是否及时向支撑方向运动。 |
| 左右轮修正 | `trim = 0.002 × (速度1 − 速度2)`，限幅 ±0.008 | 对照两轮速度、位移差及输出，判断是否持续跑偏。 |
| 输出与停机 | 每轮调制比限幅 ±0.075，持续饱和时继续调节。倾角绝对值达到 30° 或俯仰角速度绝对值达到 2.5 rad/s 时返回 `fall` | 记录饱和期间的倾角和角速度变化，区分姿态超限、过流和采样超时。 |

假设俯仰角速度和两轮速度都为零，倾角约 **1.19°** 就会使倾角项达到输出上限。这个数值来自 `0.075 ÷ 3.6` 弧度。实际触发时刻还受速度反馈和差速修正影响，需要结合逐帧数据判断。

## 下一步任务与验收条件

12 月 29 日的实车记录来自修改前的版本。新判据尚待实车验证。下一轮保持控制增益不变，先根据[实车验证与调参预案](docs/实车闭环验证与调参预案.md)复测无外力表现。

| 优先级 | 待办任务 | 完成标志 |
|---|---|---|
| P0 | 复测无外力直立，记录松手、重新扶车和停机时刻。 | 对比倾角、轮位移趋势和停机原因，分清接管时长与独立直立时长。 |
| P1 | 补齐离线停机证据。 | 核实停机原因，区分倾角和角速度超限，记录停机前的饱和时长。 |
| P2 | 依据基线结果验证双轮 PID 串级方案，先内环、后外环。每轮只改变一个参数。 | 对比正反向响应，记录目标倾角、实际倾角、车速、积分状态和限幅。确认外环能减小漂移且没有引入持续振荡。 |
| P3 | 扩展[离线记录](firmware/balance-offline/main/main.c#L67-L91)，复核脱离主机后的表现。 | 补齐 `dt`、原始与滤波轮速、`common`、`trim` 和饱和时长，标记故障当拍有效字段，撤使能后导出。 |
| P4 | 若数据表明电机低速响应受限，再推进[单电机建模与前馈实验](下一任务.md#L29)。 | 先对照 2 Hz 电流和 1 Hz 速度响应，比较幅值、相位、峰值电流和限幅次数，再决定整车是否需要电流内环。 |

## 原实验仓库的单电机台架测试记录

[首次 GitHub Actions 运行](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445) 中，单电机 `foc` 和 `sine-bench` [构建通过](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445/job/161877127954)，[状态机测试失败](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445/job/161877127259)。Windows 本地也复现了失败。该工作流没有编译双轮离线工程。

- [ ] **校正过流测试输入。** [测试用例](tests/sine_bench/state_machine.c#L153-L155)将 U、V 采样各偏移 100 mV。按[电流换算参数](firmware/foc/main/foc_parameters.h#L92-L94)计算，W 相约为 267 mA，低于[台架过流阈值 800 mA](firmware/sine-bench/main/bench.c#L19)。实际先报 `current_stuck`。临时副本仅将模拟偏移改为 375 mV 后，测试越过此项。正式修复应保留固件保护阈值，补测阈值两侧。
- [ ] **明确电流采样无响应时的标定行为。** 临时复测随后停在 [`FLAT_SHUNTS` 用例](tests/sine_bench/state_machine.c#L234-L237)。测试要求以 `current_polarity` 停机，[固件](firmware/sine-bench/main/bench.c#L214-L232)仅打印 `CALDIAG` 后继续。需分别明确采样无响应和极性异常的处理规则，再同步实现与断言。
- [ ] **复验。** 在 Windows 与 GitHub Actions 上重跑 `python tests/sine_bench/test_state_machine.py`，确认故障原因、禁能状态和 2000 行数据导出检查全部通过，附上结果链接。

## 下次实车记录模板

`stand` 每 0.5 秒输出一次摘要，停机后按时间顺序导出最近 1700 帧（标称约 8.5 秒）。这是记录窗口，运行可持续更久。逐帧统计需标注覆盖区间，缺失字段填“未记录”。`hold` 只输出摘要。

| 日期与代码版本 | 模式与标定日志 | 起始零点修正 | 松手后直立时长 | 最大绝对倾角 | 最大轮位移差 | 双轮峰值相电流 | 最长连续饱和 | 停机原因与日志 |
|---|---|---|---|---|---|---|---|---|
| 待测 | `stand` | ° | s | ° | rad | mA | ms | `OFF … EN=0,0` |
