# ESP32-P4 双轮自平衡台架

适用 12 月 15 日插板、12 V 供电、7 极对电机及 [p4_devices 的端子顺序](../components/p4_devices/README.md)。该程序从 RAM 启动。复位、断电后不保留运行状态，Flash 内原固件不变。上电与等待命令时两路 EN 均为低，每次只接受一个命令。

## 操作

先让车有独立防摔支撑，手避开车轮。**紫灯**等待姿态稳定，**绿灯**表示双轮已使能，**红灯**表示程序已执行停机。按下板上旋钮、在前台运行脚本的终端按 Ctrl+C、或在后台会话创建启动时打印的同名 `.stop` 文件，都可以结束平衡。查看串口日志中的 `OFF ... EN=0,0` 确认禁能。保持供电、USB 和主机程序运行。停止后须重新启动，程序不会自动重试。

使用 ESP-IDF 5.5.6 配套的 Python 和 esptool 4.x。在仓库根目录执行，构建目录放在纯英文路径。以下示例使用本机的 COM8 和板卡 MAC。

```powershell
. D:/Espressif/export.ps1
$dir = 'D:/esp32p4-open/tmp/balance'
Push-Location firmware/balance
idf.py --no-ccache -B "$dir/build" build
Pop-Location
$board = @('COM8', "$dir/build/p4_balance.bin", '--mac', 'e8:f6:0a:e8:1c:31')
python tools/balance.py @board --mode check
```

每一条命令都会复位 P4 并装载 RAM 镜像。运行期间不要另开串口或再次执行命令。

| 模式 | 条件和动作 |
| --- | --- |
| `check` | 静置，检查 IMU、编码器、相电流和采样间隔。电机禁能。 |
| `align` | 固定车身并架空两轮。约 4 秒内往返扫描一个电周期，分别估计电角偏置。 |
| `axis` | 两轮着地、挡住轮胎，先扶直静置。蓝灯后向方便的一侧缓慢倾斜并停一下，角度由加速度计测算。电机禁能。 |
| `stand` | 撤掉轮挡，车轮可滚动，保留防摔支撑，轻扶直立。绿灯后松手，最多运行 3 秒。 |
| `hold` | 与 `stand` 相同的接管条件和控制器，持续运行，直至手动停止、失联或保护触发。 |

分别用 `--mode align` 和 `--mode axis` 生成标定日志。若轮子、编码器、接线或 IMU 的安装改变，应重新标定。以下为本次实测日志的使用方式，每次只选择一种模式。

```powershell
$cal = @('--alignment', "$dir/align-20261223-193901.log", '--mounting', "$dir/axis-20261223-194155.log")
python tools/balance.py @board @cal --mode hold
```

## 控制和记录

采样周期 5 ms。M1、M2 的电角分别取 −7 和 +7 倍机械角加各自偏置。本车本次往返标定的偏置分别为 4.55°、62.63°，俯仰轴接近 IMU 的 −Y。主机用两轮相对角增量和陀螺仪积分的相关性确定轴向。启动后在已标定直立姿态附近 5° 内寻找至少 250 ms 的稳定区间，取当次平均加速度方向作局部零点。这个零点会受扶车姿态影响。

控制器用陀螺仪积分和重力方向互补滤波，按倾角、角速度和轮速计算 q 轴电压调制比。幅值上限 0.075，相电流用于保护。倾角约 10°、持续饱和约 95 ms、相电流采样达到 600 mA、单轮相对起点超过 3.5 rad、两轮位移差超过 0.7 rad、传感器故障或主机心跳间隔超过 200 ms 时停机，另有速度和采样超时检查。

持续模式每 0.5 秒输出 `LIVE`。倾角单位为毫度，轮位移单位为毫弧度，峰值电流单位为毫安。3 秒试立和标定模式在禁能后输出逐帧数据。主机验证可运行 `python tests/p4_devices/test_devices.py`、`python tests/balance/test_control.py` 和 `python tests/balance/test_calibration.py`。
