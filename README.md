# rak-espwar

ESP32-C6 原生 ESP-IDF（v5.5.6 + C++26）高精度两轮差速小车控制器，直接驱动两路 **DMS3003 360° 连续旋转舵机**，并通过 **NimBLE** 接收上位机远程控制。

## 硬件接线

| 功能 | ESP32-C6 引脚 | 说明 |
|---|---|---|
| 左电机（DMS3003 信号） | **GPIO 17** | MCPWM 50 Hz（20 ms 周期，1500 µs 中位，怠速 150 ms 后自动断 PWM 零蠕动） |
| 右电机（DMS3003 信号） | **GPIO 16** | MCPWM 50 Hz（默认反向，可在线校准） |
| 舵机电源 | 外部 5V–6V | **务必与 ESP32-C6 共地（GND 相连）**，切勿直接用开发板 3.3V/USB 供电驱动大电流舵机 |

> 串口控制台已配置为原生 `USB-Serial/JTAG`（`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`），不会占用 GPIO 16/17。

## BLE 通信协议

- 默认广播名：`ESP32C6_Controller`（+9 dBm 发射功率，6.0s 连接监督超时，20–40 ms 快速重连广播；可在 `idf.py menuconfig` → `SelfWar ESP32-C6 Controller` 修改）
- 默认服务：**Nordic UART Service (NUS)**（可在 `menuconfig` 切换为 `FFE0/FFE1`）：
  - Service: `6e400001-b5a3-f393-e0a9-e50e24dcca9e`
  - RX (Write / WriteNoRsp): `6e400002-b5a3-f393-e0a9-e50e24dcca9e`
  - TX (Read / Notify): `6e400003-b5a3-f393-e0a9-e50e24dcca9e`

### 1. 极简遥控指令（默认 100% 满速 + 双轴矢量混控）
- `F`：前进（S 曲线平滑加速）
- `B`：后退
- `L`：左转（**静止时原地自转；前进/后退中按 `L` 或交替发送 `F`/`L` 自动矢量合成为边前进边左转**）
- `R`：右转（同理，静止原地自转，行进中自动弧线右转）
- `S`：平滑减速停车（停车 150 ms 后自动关闭 PWM 输出）
- `E`：立即急停（直接归中位 1500 µs）
- `?`：通过 Notify 返回当前状态（`OK v=... w=... l=... r=... to=... rx=...`）

### 2. 高级扩展指令（可选，ASCII 文本 ≤ 64 字节）
- `V <vx> <wz>`：归一化差速控制，`vx, wz ∈ [-1.0, 1.0]`
- `W <left> <right>`：直接控制左右轮归一化速度 `[-1.0, 1.0]`
- `P <left_us> <right_us>`：直接输出原始脉宽 `[500, 2500]` µs
- `C <key> [value]`：在线校准并支持 `C save` 存入 NVS、`C reset` 恢复默认（`trim_l/r`、`inv_l/r`、`db_l/r`、`gain_l/r`、`gamma`、`vmax`、`wmax`、`accel`、`decel`、`jerk`、`timeout`、`turn_mode`、`idle_cut`）

## 编译与测试

### 电脑端 C++26 单元测试
```bash
g++ -std=gnu++26 -Wall -Wextra -Werror -O2 -Imain tests/test_selfwar.cpp -o /tmp/test_selfwar && /tmp/test_selfwar
```

### ESP32-C6 固件编译与烧录
```bash
export IDF_TOOLS_PATH="$HOME/esp/.espressif"
source ~/esp/esp-idf/export.sh
idf.py set-target esp32c6
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```
