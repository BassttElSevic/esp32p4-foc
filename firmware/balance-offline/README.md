# 双轮离线平衡控制｜从上电到停机

**看启动顺序**请从 [main.c 第 181 行](main/main.c#L181) 读起。**看车身倾斜后两轮怎么响应**请直接看 [control.c 第 38–71 行](../balance-stand/main/control.c#L38)，其中第 61–70 行计算双轮输出。

[工程配置](main/CMakeLists.txt#L1) 编译本目录的 `main.c` 和 [controller.c](main/controller.c#L2)。后者只有一条包含指令，实际算法与 [串口台架版](../balance-stand/main/main.c#L272) 共用。修改共享算法会同时影响两个工程。离线版使用 [calibration.h](main/calibration.h#L4) 的车辆参数，不需要主机发送 `STAND`、`HOLD` 或心跳。

**公开版说明**　下文记录原车实验。公开版使用禁能占位配置，见[移植指南第 6 节](../../代码移植与小车调试指南.md#6-生成本车离线版并部署)。

**最新实测**　2026-12-29 [离线镜像回读](../../bench-results/balance/offline-20261229-COM3/program-20261229-144925.log)通过，[启动日志](../../bench-results/balance/offline-20261229-COM3/boot.log)确认禁能待机。实车反馈为松手直立约一分钟后受推亮红灯，未采集离线停机日志。详见[同日台架对照](../../bench-results/balance/stand-20261229-COM3/README.md)。

## 运行顺序与源码对照

下表按执行顺序排列。第 8–12 步是接管后反复执行的闭环。灯色对应代码写入的 RGB 值。

| 步骤 | 运行逻辑与可观察现象 | 对应代码 |
|---|---|---|
| 1　上电自启 | ROM 从 SPI Flash 启动，二级引导程序从 `0x10000` 加载应用，进入 `app_main()`。 | [boot.log 3–29](../../bench-results/balance/offline-20261225-COM3/boot.log#L3) · [main.c 181–193](main/main.c#L181) |
| 2　硬件自检 | 先拉低两路 EN，设置 PWM、ADC、编码器和 IMU，禁能下测电流零点。检查 EN 回读、面板、IMU ID 和板卡 MAC。失败时禁能并打印 `INIT failed`。 | [devices.c 12–28](../components/p4_devices/devices.c#L12) · [wheel.c 122–158](../components/p4_devices/wheel.c#L122) · [main.c 185–192](main/main.c#L185) |
| 3　青灯待机 | `run()` 载入电角偏置、俯仰轴、直立方向和陀螺零偏，输出 `OFFLINE READY EN=0,0`。此时双轮禁能。 | [calibration.h 2–11](main/calibration.h#L2) · [main.c 142–149](main/main.c#L142) |
| 4　按键确认 | `arm()` 先要求按键连续释放约 200 ms。随后长按满 2 s 亮橙灯，松开才继续。短按会重新等待，持续按住超过 5 s 会退出。 | [main.c 33–59](main/main.c#L33) · [panel.c 81–89](../components/p4_devices/panel.c#L81) |
| 5　紫灯等待直立 | 禁能采样最多 1600 拍，约 8 s。与标定直立方向夹角小于 5°，加速度、角速度和轮速均满足稳定条件至少 50 拍，约 250 ms，且末拍角速度达标。将这段平均重力方向设为本次零点，打印 `TRIM`。超时返回 `upright`。 | [main.c 95–139](main/main.c#L95) · [调用处 150–153](main/main.c#L150) |
| 6　复核起姿 | `balance_init()` 检查安装参数、重力和相对本次零点的初始角度（小于 1.5°）。再读一帧，要求两次倾角差不超过 0.014 rad，陀螺模长不超过 0.12 rad/s。 | [main.c 154–161](main/main.c#L154) · [control.c 28–36](../balance-stand/main/control.c#L28) |
| 7　绿灯接管 | 依次给 M1、M2 写入中性 PWM 并使能，确认按键释放、双 EN 均为高，亮绿灯。 | [main.c 162–166](main/main.c#L162) · [wheel.c 301–322](../components/p4_devices/wheel.c#L301) |
| 8　定时采样 | 目标周期 5 ms（200 Hz）。读两轮相电流、角码和速度，再取新 IMU 帧。首拍按 5 ms 处理，后续按 IMU 时间戳差计算 `dt`。检查按键、EN、速度有效性、电流和时序。 | [main.c 67–91](main/main.c#L67) · [wheel.c 222–244](../components/p4_devices/wheel.c#L222) · [wheel_math.c 4–15](../components/p4_devices/wheel_math.c#L4) |
| 9　估计车身姿态 | 将陀螺投影到俯仰轴得到 `rate`，积分得到 `pitch`。加速度模长接近重力时，用限幅后的重力倾角误差校正，降低积分漂移。 | [main.c 167–172](main/main.c#L167) · [control.c 38–51](../balance-stand/main/control.c#L38) |
| 10　统一轮速方向 | 用 `{-w1,w2}` 统一两轮正方向，按 25 ms 时间常数滤波，积分原始相对轮速得到轮位移。检查各轮速度、位移及左右差异。 | [control.c 52–61](../balance-stand/main/control.c#L52) |
| 11　算两轮指令 | 用倾角、俯仰角速度和平均轮速算共同输出 `common`，用轮速差算修正量 `trim`。M1 取减，M2 取加，各自限幅到 ±0.075。 | [control.c 61–71](../balance-stand/main/control.c#L61) |
| 12　更新 PWM | M1 电角为 −7 倍机械角加偏置，M2 为 +7 倍加偏置。写入 `d=0`、`q=b.q[i]`，逆变换为三相占空比，更新 20 kHz、10 bit PWM，回到第 8 步。 | [main.c 173–178](main/main.c#L173) · [control.c 15–19](../balance-stand/main/control.c#L15) · [wheel_math.c 17–29](../components/p4_devices/wheel_math.c#L17) · [wheel.c 277–329](../components/p4_devices/wheel.c#L277) |
| 13　停机 | 按键、超限或故障使 `run()` 返回。主程序先撤双轮使能，再亮红灯，打印 `OFF`、原因、EN、峰值电流和最大采样间隔。没有自动重试，下一次需复位。 | [main.c 193–198](main/main.c#L193) · [wheel.c 45–68](../components/p4_devices/wheel.c#L45) |

### 读懂第 11 步

以下摘自 [control.c 61–70](../balance-stand/main/control.c#L61)。角度用 rad，角速度用 rad/s，`q` 是无量纲的电压调制比。

```c
float speed = (b->speed[0]+b->speed[1])*0.5f;
// Relative speed for back-EMF. Ground speed includes the frame's own rotation.
float common = 3.6f*b->pitch + 0.115f*b->rate + 0.005f*speed +
               0.002f*(speed+b->rate);
float trim = clamp(0.002f*(b->speed[0]-b->speed[1]),0.008f);
const float limit = 0.075f;
b->saturated_s = fabsf(common)+fabsf(trim) >= limit ? b->saturated_s+dt : 0;
if (b->saturated_s >= 0.095f) return "saturation";
b->q[0] = clamp(common-trim,limit);
b->q[1] = clamp(common+trim,limit);
```

例如，若车身倾角为 +1°，俯仰角速度和两轮速度均为零，两轮都得到约 +0.0628。仅靠倾角项，约 1.19° 就会达到 0.075 的输出上限。实际运行还会叠加角速度和轮速项。因此需要区分 **输出饱和** 与 **车身倾倒**，即使倾角远小于 10° 也可能因持续饱和停机。

| 停机信息 | 主要判据 | 代码 |
|---|---|---|
| `current`、`timeout` | 禁能时任一相绝对值达到 100 mA，使能时达到 600 mA。采样间隔非正、超过 12 ms，或 IMU 时间戳比 M1 样本晚超过 6 ms。 | [main.c 67–90](main/main.c#L67) |
| `fall`、`saturation` | 倾角绝对值达到 0.175 rad（约 10°）或俯仰角速度绝对值达到 2.5 rad/s。输出连续触及限幅累计达到 95 ms 也会停机。 | [control.c 51–68](../balance-stand/main/control.c#L51) |
| `encoder`、`travel`、`mismatch` | 原始轮速绝对值达到 15 rad/s，滤波轮速超过 7 rad/s，单轮位移超过 3.5 rad，轮速差超过 4 rad/s 或位移差超过 0.7 rad。 | [control.c 52–60](../balance-stand/main/control.c#L52) |
| `abort`、`stop`、`gate`、`pwm` | 按键、使能回读或输出异常。底层另按各轮角度采样时间设置 50 ms 截止时间，由周期定时器检查并撤使能。 | [main.c 67–90](main/main.c#L67) · [main.c 162–177](main/main.c#L162) · [wheel.c 59–68](../components/p4_devices/wheel.c#L59) · [wheel.c 283–310](../components/p4_devices/wheel.c#L283) |

## 与《下一任务》的区别

| 对照项 | 当前双轮离线平衡 | [《下一任务》](../../下一任务.md#L29) 的单电机台架 |
|---|---|---|
| 目标 | 扶正车身，限制两轮跑偏、位移和电流 | 改善低速换向时的电流与速度跟踪 |
| 输入和反馈 | 本次直立零点、IMU 姿态、两轮编码器 | 已知正弦给定、单电机编码器和 dq 电流 |
| 输出如何产生 | 直接算两轮 q 轴电压调制比。相电流参与保护和统计，控制器没有电流给定 | [速度模式用速度 PI 产生电流给定，电流 PI 再算调制比](../sine-bench/main/bench.c#L282)。电流模式直接给定目标电流 |
| 评价依据 | 能否接管、倾角峰值、持续时间、两轮位移差、饱和时长、停机原因 | 电流幅值比和相位、速度幅值比、机械摆幅、峰值电流 |
| 证据边界 | 串口台架已有逐帧直立记录，离线试验仅有启动日志和现场反馈 | [电压前馈对照](../../下一任务.md#L45) 中电流幅值比 25.1% → 62.1%、速度幅值比 20.1% → 37.1% 均为仿真，不能当作整车实测收益 |

### 建议的推进顺序

1. **电角标定已复核。** 12 月 25 日的 M2 记录未通过。12 月 29 日双轮连续两次通过[标定检查](../../tools/balance_stand.py#L134-L153)，[本轮记录](../../bench-results/balance/stand-20261229-COM3/README.md)列出了标定输入和实测偏置。
2. **借用故障当拍记录方法。** 当前离线版只打印停机汇总。建议用有限长度的循环缓冲区保存 `dt`、两轮角码差、原始与滤波轮速、`pitch`、`rate`、`common`、`trim`、两轮 `q`、相电流和饱和时长。触发保护时保留当拍有效数据，标明失败阶段，撤使能后再导出。这样能区分起姿偏差、估速跳变和输出饱和。现有控制器没有 `iq_ref`，不能把 `q` 当成目标电流。
3. **借用单变量对照。** 标定确认后，在有独立防摔支撑、保护阈值不变的条件下建立基线，记录每次 `TRIM`、接管时的姿态、峰值倾角、双轮位移差、饱和时长和 `OFF`。正反两个方向分别比较，每轮只变一个参数。先判断限制来自传感器、输出限幅还是电机响应。
4. **把前馈留在台架验证。** [电压前馈](../../下一任务.md#L33) 依赖目标电流与母线电压，当前平衡程序没有对应的电流内环。若实测指向电流跟踪问题，再用单电机台架分开验证 2 Hz 电流、1 Hz 速度响应。[局部轨迹前馈](../../下一任务.md#L35) 依赖有界的已知参考位移，不能把整车累计轮位移代入恢复项，否则持续滚动时指令会越积越大。
