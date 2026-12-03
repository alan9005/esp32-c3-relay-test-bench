# 升降柱控制板（Column）说明

基于 [ESPHome](https://esphome.io/) 的升降柱控制板固件，主控 **ESP32-S3**，配置文件为 [`column.yaml`](column.yaml)。

## 一、主要功能

- **升降控制**：`move_up` / `move_down` 脚本，以“通电 / 断电”脉冲方式驱动升降柱电机；
  - 可分别设置上升 / 下降的“通电时长、断电时长、超时时间”；
  - 配合 BMI160 加速度计做**运动检测**，长时间检测不到运动时自动停止（防堵转 / 防过载）。
- **RTTTL 音乐播放**：内置 10 首铃声（`my_global_song1` ~ `my_global_song10`），
  支持通过串口命令更新前 5 首。
- **循环播放**：网页按钮 `play all songs` 从第 1 首顺序播放到第 10 首，
  重复次数由 `play repeat count` 设置（1~100，掉电保存），`stop playing` 可随时停止。
- **LED 灯效**：SK6812 RGBW 灯带（48 颗），内置多种 effect（彩虹、闪烁、火焰等，见 `effects/`）。
- **传感器采集**：
  - HX711 称重（GPIO41 / GPIO42）
  - DHT 温湿度（GPIO13）
  - NTC 温度（ADC GPIO2，5.6kΩ 分压）
  - BMI160 加速度（I2C 0x68）
  - 漏水检测（GPIO7）
- **参数掉电保存**：升降参数、循环播放次数等通过 `preferences` 保存。

## 二、硬件接线

| 功能 | GPIO / 引脚 | 说明 |
|------|-------------|------|
| 运行指示灯 1 | GPIO35 | `gpio_run_led` |
| 运行指示灯 2 | GPIO48 | `gpio_run_led2`（800ms 闪烁） |
| ES1642 复位 | GPIO14 | `gpio_ES1642_RST` |
| 上升控制 | GPIO15 | `gpio_ctrl_up`（上拉） |
| 下降控制 | GPIO16 | `gpio_ctrl_down`（上拉） |
| 音乐输出 | GPIO6 | `rtttl_out`（LEDC） |
| LED 灯带 | GPIO38 | SK6812 RGBW，48 颗 |
| Setup 模式拨码 | GPIO1 | `my_setup_sw`（上拉） |
| 漏水检测 | GPIO7 | `water_leak_check`（上拉反相） |
| HX711 DOUT / SCK | GPIO41 / GPIO42 | 称重 |
| DHT | GPIO13 | 温湿度 |
| NTC ADC | GPIO2 | 5.6kΩ 分压 |
| I2C SDA / SCL | GPIO21 / GPIO47 | BMI160 |
| 调试串口 | TX43 / RX44 | 115200 |
| 协议串口 UART1 | TX20 / RX19 | 9600 |

## 三、网页按钮说明

设备连上 WiFi 后，访问 `http://<设备IP>/`（ESPHome 默认网页）：

| 按钮 / 输入框 | 说明 |
|---------------|------|
| `column up` / `column down` | 手动上升 / 下降 |
| `show state` | 在日志中打印 10 首铃声与 MAC 地址 |
| `play all songs` | 从第 1 首循环播放到第 10 首 |
| `stop playing` | 停止循环播放 |
| `play repeat count` | 循环播放重复次数（1~100，掉电保存） |
| `UP/DOWN on/off/timeout duration` | 升降脉冲的时长参数（单位 1ms） |

## 四、版本记录

- `v1.0.0.3 2026-12-02`：版本号递增；新增循环播放功能（`play all songs` / `stop playing` / `play repeat count`）。

更早的修改见 [`CHANGELOG.md`](CHANGELOG.md)。
