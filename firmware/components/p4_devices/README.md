# ESP32-P4 双轮与 IMU 设备接口

适用 2026-12-15 平衡车紧急插板。组件负责读写硬件，控制器负责电角度标定、姿态估计和闭环控制。示例 [device-check](../../device-check/main/main.c) 始终保持两路 EN 为低，手转轮子即可观察角码和角速度。这里没有更改 `firmware/foc` 或 `firmware/sine-bench` 的行为。

## 总线和端子

| 设备 | 硬件连接 | 软件约定 |
|---|---|---|
| M1 / U22 | PWM 31、30、29，EN 28，ADC1 CH4、CH5 | 端子 1、2、3 对应 OUT1、OUT2、OUT3 |
| M2 / U23 | PWM 27、32、26，EN 33，ADC1 CH6、CH7 | 端子 1、2、3 对应 OUT2、OUT3、OUT1 |
| M1 / CN2 | I²C0，SCL 49，SDA 5 | AS5600，地址 0x36 |
| M2 / CN1 | I²C1，SCL 8，SDA 7 | AS5600，地址 0x36 |
| MPU-6050 或 MPU-6500 / U6 | 与 CN1 共用 I²C1，AD0 接地，INT 悬空 | 地址 0x68，轮询 |
| EC11 / SW3 | A 2、B 3、按键 4，公共端接地 | 按键低有效，消抖 20 ms |
| LED2、LED6 | GPIO52 串联两颗 WS2812B-V6 | 参数按灯珠顺序分别传 RGB |

两条总线都用 100 kHz。U6 和 CN1 复用同一个主机句柄。不要同时启动旧示例的 I²C、ADC、LEDC 或 GPIO 初始化逻辑。GPIO20、21 已用作 M1 采样输入，不能同时用于 UART。

## 使用

在 ESP-IDF 工程的顶层 CMakeLists.txt 中将此目录加入 `EXTRA_COMPONENT_DIRS`，调用方组件声明 `REQUIRES p4_devices`。见 [工程配置](../../device-check/CMakeLists.txt) 与 [主组件配置](../../device-check/main/CMakeLists.txt)。

```c
#include "p4_devices.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void)
{
    if (p4_devices_init() != ESP_OK) return;
    p4_sample_t frame;
    for (;;) {
        if (p4_devices_read(&frame) != ESP_OK) break;
        // frame.wheel[P4_M1]、frame.wheel[P4_M2]、frame.imu
        // 先检查 speed_valid，再用 speed_rad_s。
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    p4_devices_deinit();
}
```

从一个任务串行调用 [设备接口](include/p4_devices.h)。初始化先禁能，分别标定四路 ADC 零点，再检查 IMU 的 WHO_AM_I 和配置读回值。`p4_devices_imu_id()` 返回初始化时读到的识别码，MPU-6050 为 `0x68`、MPU-6500 为 `0x70`，未就绪时返回 0。两者共用同一 I²C 地址。AS5600 在首次读取时确认磁铁状态。初始化成功不代表两个编码器已应答。

- `p4_devices_read` 顺序读取 M1、M2 和 IMU。失败时不覆盖输出，调用方应丢弃这一拍。各设备的 `timestamp_us` 是读数完成时刻。需要不同频率时分别调用 `p4_wheel_read`、`p4_devices_read_imu`。
- 轮子输出 AS5600 原始角码、机械弧度、机械角速度、磁铁状态、两路毫伏数及三相毫安数。角速度采用相邻读数的最短有符号角差，实际转动必须小于半圈。首帧、丢失轮读数后、间隔超过 50 ms 或恰好半圈时，`speed_valid` 为假。STATUS 的 MD 缺失会报错，ML/MH 仅作告警。
- U、V 电流分别按 `(ADC_mV - zero_mV) / 0.75` 换算，W 为两者之和取负。正方向按图纸定义为驱动器流向电机。启用电流反馈前应独立验证极性。M2 需要按新相序重新标定电角度。
- [IMU](include/p4_imu.h) 使用 ±4 g、±500 °/s 量程，内部以 1 kHz 采样，低通滤波档位为 3。每次从 `0x3a` 连续读取状态和 14 字节数据。100 kHz 总线上一次读取至少需要 1.62 ms，控制周期还需计入编码器和运算耗时。
- `p4_devices_read_imu` 返回最新帧，允许重复。控制器若需要新帧，请只用 `p4_devices_read_imu_fresh`。所有 IMU 读取均清除 DATA_RDY 标志。自上次读取后没有更新时，后者返回 `ESP_ERR_NOT_FOUND`，输出保持原值，双轮保持原状态。调用方应跳过该帧，连续未更新超过控制器时限时调用 `p4_devices_stop()`。总线错误会直接禁能双轮。
- 读数包含传感器 XYZ 轴的加速度（m/s²，静止时包含重力分量）、角速度（rad/s）和温度（°C）。零偏默认为零，静置采样取均值后用 `p4_devices_set_gyro_bias` 设置绝对零偏。重复校准前先清零。插座方向不能确定车体前向，先分别手转两轮和前后倾斜车身，核对左右、正负和俯仰轴。
- [面板](include/p4_panel.h) 独立初始化。用 `p4_panel_poll` 约每 1 ms 读取累计正交边沿和按键状态。用 `p4_panel_show` 发送两个 RGB 值，释放前如需熄灯先传两个全黑值。灯珠刷新会等待传输结束，放在控制环之外。

## 电机输出边界

只有显式调用 `p4_wheel_enable` 才会使能指定通道。先取得该轮新鲜读数，再使能。使能前输出一帧中性 PWM。`p4_wheel_set_dq` 接收电角度（rad）和归一化 d、q 调制比，向量长度上限 0.4。它不执行速度 PI 或电流 PI。单轮禁能用 `p4_wheel_disable`，双轮停机用 `p4_devices_stop`。

每次有效命令的到期时间为该轮最近一次采样时刻加 50 ms，定时器任务每 5 ms 检查一次。只读不发命令或只发命令不采样都不能持续驱动。轮子或 IMU 读失败、任一相电流采样绝对值超过 1500 mA、调制命令无效时，两轮禁能。软件检查受调度和采样频率限制，不承担硬件短路保护。复位期间 EN 由外部电路保持低电平。

## 验证

在仓库根目录执行 `python tests/p4_devices/test_devices.py`。测试用 C11 编译器运行真实驱动和模拟外设，覆盖引脚、状态转换、跨零测速、单位换算、错误输出、超时关断和面板。它不检验实际布线、轴向、时序或闭环性能。

已在 Windows 的 ESP-IDF 5.5.6 环境构建。源码路径含中文时关闭 ccache，并把构建目录放在纯英文路径下。在已激活的 ESP-IDF 终端中执行

```powershell
Set-Location firmware/device-check
idf.py --no-ccache -B D:/esp32p4-open/tmp/device-check/build build
```

串口使用 UART0、115200 波特率。示例每 20 ms 轮询，约每 200 ms 打印，旋钮按变化输出。静置时可检查加速度模长是否接近 9.81 m/s²、陀螺仪读数是否接近零，以及两轮对应的角码是否各自随手转变化。

参考 [MPU-6050 寄存器表](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)、[MPU-6500 寄存器表](https://www.ic-components.jp/files/5b/MPU-6500.pdf)、[MPU-6500 数据手册](https://ja-bots.com/wp-content/uploads/2025/08/PS-MPU-6500A-01-v1.3.pdf#page=10)、[ESP-IDF 5.5.6 I²C 主机接口](https://docs.espressif.com/projects/esp-idf/en/v5.5.6/esp32p4/api-reference/peripherals/i2c.html) 和 [板级引脚表](../../../docs/pinout.md)。
