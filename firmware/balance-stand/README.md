# ESP32-P4 双轮自平衡台架

适用 12 月 15 日插板、12 V 供电、7 极对电机及 [p4_devices 的端子顺序](../components/p4_devices/README.md)。该程序从 RAM 启动。复位、断电后不保留运行状态，Flash 内原固件不变。上电与等待命令时两路 EN 均为低，每次只接受一个命令。

本工程配套 [balance_stand.py](../../tools/balance_stand.py)，与 [balance-offline](../balance-offline/README.md) 共用控制器。首次使用请先按[移植指南](../../代码移植与小车调试指南.md)核对接线、断电措施和标定流程。

## 操作

先让车有独立防摔支撑，手避开车轮。**紫灯**等待姿态稳定，**绿灯**表示双轮已使能，**红灯**表示程序已执行停机。按下板上旋钮、在前台运行脚本的终端按 Ctrl+C、或在后台会话创建启动时打印的同名 `.stop` 文件，都可以结束平衡。查看串口日志中的 `OFF ... EN=0,0` 确认禁能。保持供电、USB 和主机程序运行。停止后须重新启动，程序不会自动重试。

使用 ESP-IDF 5.5.6 配套的 Python 和 esptool 4.x。在仓库根目录执行，构建目录放在纯英文路径。请将示例中的 COM8 和全零 MAC 占位值替换为实际串口和板卡 MAC。

```powershell
# 在 ESP-IDF 5.5.6 PowerShell 中执行
$dir = 'D:/esp32p4-open/tmp/balance-stand'
Push-Location firmware/balance-stand
python "$env:IDF_PATH/tools/idf.py" --no-ccache -B "$dir/build" build
Pop-Location
$board = @('COM8', "$dir/build/p4_balance_stand.bin", '--mac', '00:00:00:00:00:00')
python tools/balance_stand.py @board --mode check
```

每一条命令都会复位 P4 并装载 RAM 镜像。运行期间不要另开串口或再次执行命令。

| 模式 | 条件和动作 |
| --- | --- |
| `check` | 静置，检查 IMU、编码器、相电流和采样间隔。电机禁能。 |
| `align` | 固定车身并架空两轮。约 4 秒内往返扫描一个电周期，分别估计电角偏置。 |
| `axis` | 两轮着地、挡住轮胎，先扶直静置。蓝灯后向方便的一侧缓慢倾斜并停一下，角度由加速度计测算。电机禁能。 |
| `stand` | 撤掉轮挡，车轮可滚动，保留防摔支撑，轻扶直立。绿灯后松手，持续运行至手动停止、失联或保护触发。禁能后导出最近 1700 帧。 |
| `hold` | 与 `stand` 使用相同的接管条件、控制器与停机保护，仅输出实时摘要和停机汇总。 |

分别用 `--mode align` 和 `--mode axis` 生成标定日志。若轮子、编码器、接线或 IMU 的安装改变，应重新标定。请用通过校验的本车标定日志替换示例路径。持续试立需同时更新 RAM 镜像和主机脚本，每次只选择一种模式。

```powershell
$cal = @('--alignment', "$dir/align-20261223-193901.log", '--mounting', "$dir/axis-20261223-194155.log")
python tools/balance_stand.py @board @cal --mode stand
```

## 控制和记录

采样周期 5 ms。M1、M2 的电角分别取 −7 和 +7 倍机械角加各自偏置。本车[12 月 29 日复测](../../bench-results/balance/stand-20261229-COM3/README.md)的偏置分别为 4.49°、61.75°，俯仰轴接近 IMU 的 −Y。主机用两轮相对角增量和陀螺仪积分的相关性确定轴向。启动后在已标定直立姿态附近 5° 内寻找至少 250 ms 的稳定区间，取当次平均加速度方向作局部零点。这个零点会受扶车姿态影响。

控制器用陀螺仪积分和重力方向互补滤波，按倾角、角速度和轮速计算 q 轴电压调制比。每轮指令限幅到 ±0.075，持续饱和时仍逐拍调节。相对本次直立零点的倾角绝对值达到 30°，或俯仰角速度绝对值达到 2.5 rad/s 时，触发 `fall` 停机。

使能后，相电流采样达到 600 mA、单轮相对起点的转角绝对值超过 3.5 rad、两轮转角差绝对值超过 0.7 rad、传感器故障或主机心跳间隔超过 200 ms 时也会停机，另有轮速和采样超时检查。

`stand` 和 `hold` 均无固定运行时长，每 0.5 秒输出 `LIVE`。倾角单位为毫度，轮位移单位为毫弧度，峰值电流单位为毫安。`stand` 循环记录最近 1700 帧，标称约 8.5 秒，满后覆盖最早一帧。按键、Ctrl+C 或 .stop 停止后请等到 `DONE`，主机显示的峰值倾角仅覆盖保留的窗口。校准扫场 `align` 仍为 4 秒。

主机脚本收到 `LIVE` 后持续刷新通信超时，失去遥测时请求停机。直立等待超时和板端 200 ms 心跳保护保留。主机验证可运行 `python tests/balance_stand/test_session.py`、 `python tests/p4_devices/test_devices.py`、`python tests/balance_stand/test_control.py` 和 `python tests/balance_stand/test_calibration.py`。
