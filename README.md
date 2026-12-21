# ESP8266 智能差速小车全功能固件（五路循迹 · 超声波避障 · 四档调速 · 双控配网）

![Platform](https://img.shields.io/badge/Platform-ESP8266%20NodeMCU-0F294A?style=flat-square)
![Framework](https://img.shields.io/badge/Framework-Arduino%20ESP8266%203.1.2-1D63ED?style=flat-square)
![Control](https://img.shields.io/badge/Control-Web%20UI%20%2B%20Blinker-0891B2?style=flat-square)
![License](https://img.shields.io/badge/license-MIT--NC-059669?style=flat-square)

一套基于 **ESP8266 NodeMCU (ESP-12E)** + **L298N 四驱差速底盘** + **五路红外循迹板** + **HC-SR04P 超声波模块** 的完整开源固件，融合了**五路加权平滑循迹、超声波防抖有限状态机避障、四档独立解耦 PWM 调速与偏航微调、响应式手机网页控制台、点灯科技 (Blinker) 兼容与高可靠一键重配网**，所有关键参数通过 **LittleFS + CRC32** 断电永久保存。

---

## 核心特性一览

| 模块 | 核心亮点 |
| :--- | :--- |
| **四大运行模式** | 🕹️ **手动遥控** · 〰️ **五路循迹** · 🛡️ **纯超声波避障** · 🤖 **循迹+避障自动融合**（手动方向键/急停一键互锁制动） |
| **五路加权循迹** | `D5/D6/D7/A0/D9` 33Hz 采集，`-20/-10/0/+10/+20` 加权坐标 + **四级分层差速**（直行/微弧/定轴/原地急转）+ 1.5s 丢线记忆寻线 |
| **超声波防抖避障** | `TRIG=D3` / `ECHO=D8`，空闲严格保持 `D3 = OUTPUT LOW`；连续 2 次防抖确认 → 倒车退距 → 差速转向 → 冷却窗口 → 死角换向脱困 |
| **四档调速与偏航微调** | 手动前进 (`r1`)、手动转向 (`r2`)、自动巡航 (`r4`) **三路解耦**；内置 `±40%` 直线偏航差速补偿，手动与自动模式共享 |
| **零 App 网页 + 点灯双控** | 内置深色响应式 Web 控制台（热点直连 `192.168.4.1` 毫秒级响应），同时兼容点灯科技 Blinker App 远程控制 |
| **高可靠重新配网** | 新固件首启自动清旧网进 AP · 手动模式长按板载 `FLASH` 键 3 秒 · 网页一键切热点 · 断网 30 秒自动回落热点 |
| **免烧录在线校准** | 网页内实时查看 5 路红外圆点与超声波厘米数，支持一键翻转电机方向/左右互换、翻转黑线电平 (`LOW/HIGH`)、反转纠偏方向与忽略 `R5` |

---

## 界面与系统原理展示

### 手机网页控制台（热点直连 `http://192.168.4.1`）

<p align="center">
  <img src="docs/images/web_console_ui.png" alt="Web Console UI" width="88%" />
</p>

### 系统总体硬件与软件分层架构

<p align="center">
  <img src="docs/images/architecture.png" alt="System Architecture" width="82%" />
</p>

### 五路加权循迹阵列与四级差速响应曲线

<p align="center">
  <img src="docs/images/tracking_curve.png" alt="5-IR Tracking Curve" width="94%" />
</p>

### 超声波防抖避障有限状态机（FSM）与调速特性

<p align="center">
  <img src="docs/images/obstacle_fsm.png" alt="Obstacle Avoidance FSM" width="52%" />
  <img src="docs/images/speed_trim.png" alt="Speed Gear and Yaw Trim" width="46%" />
</p>

---

## 硬件引脚对照表（NodeMCU 1.0 / ESP-12E）

| 模块 | 模块引脚 | NodeMCU 引脚 | GPIO | 说明 |
| :--- | :--- | :---: | :---: | :--- |
| **L298N 左电机** | IN2 / IN1 | `D2` / `D1` | `GPIO4` / `GPIO5` | 左轮正转 / 左轮反转（PWM 差速） |
| **L298N 右电机** | IN3 / IN4 | `D4` / `D0` | `GPIO2` / `GPIO16` | 右轮正转 / 右轮反转（软件 PWM） |
| **L298N 使能** | ENA / ENB | 跳线帽接 `+5V` | — | 常使能（通过 IN 脚 PWM 调速） |
| **五路循迹板** | OUT1 (`L1` 最左) | `D5` | `GPIO14` | 数字输入，默认压黑线 `LOW (0)` |
| **五路循迹板** | OUT2 (`L2` 左中) | `D6` | `GPIO12` | 数字输入，默认压黑线 `LOW (0)` |
| **五路循迹板** | OUT3 (`M3` 正中) | `D7` | `GPIO13` | 数字输入，默认压黑线 `LOW (0)` |
| **五路循迹板** | OUT4 (`R4` 右中) | `A0` | `ADC0` | 模拟输入，默认阈值 `512`（网页可调） |
| **五路循迹板** | OUT5 (`R5` 最右) | `D9` | `GPIO3` | 复用 RX0 做数字输入（不影响 TX 日志打印） |
| **超声波模块** | `TRIG` | `D3` | `GPIO0` | 超声波触发（空闲 `OUTPUT LOW`，安全复用 `FLASH` 键） |
| **超声波模块** | `ECHO` | `D8` | `GPIO15` | 回波脉宽输入（板载 10k 下拉） |
| **电源供电** | `VCC` / `GND` | `3V3` / `VIN` / `GND` | — | 12V 锂电池 → L298N；L298N +5V → NodeMCU VIN（全系统共地）；5路红外与 HC-SR04P 接 `3V3` |

> **烧录防冲突提醒**：因 `OUT5` 复用串口接收脚 `D9 (RX0)`、`TRIG/ECHO` 接启动脚 `D3/D8`，**USB 烧录前请先关闭 12V 电池电源并拔掉 `D9`（以及必要时的 `D3/D8`）信号线**，烧录校验完成后再插回即可 100% 稳定下载。

---

## 目录结构

```text
esp8266-smartcar-5ir-avoidance/
├── firmware/
│   ├── SmartCar_Reconfig/
│   │   └── SmartCar_Reconfig.ino              # 完整 Arduino ESP8266 固件源码
│   └── prebuilt/
│       └── SmartCar_Reconfig_Blinker_Web.nodemcu.bin  # 预编译可直接烧录固件 (4MB Flash)
├── docs/
│   ├── WIRING_AND_FLASHING.md                 # 详细接线、烧录、网页校准与排错指南
│   └── images/                                # 架构图、控制曲线、状态机与脱敏 UI 展示图
├── LICENSE                                    # MIT 开源协议
└── README.md
```

---

## 快速上手

### 方式一：直接烧录预编译固件（推荐新手）

1. 下载 [`firmware/prebuilt/SmartCar_Reconfig_Blinker_Web.nodemcu.bin`](firmware/prebuilt/SmartCar_Reconfig_Blinker_Web.nodemcu.bin)（或在 [Releases](../../releases) 中获取）。
2. 关闭小车 12V 电池开关，拔下 `D9` 信号线后插上 USB 数据线。
3. 使用 `esptool` 或 `NodeMCU-PyFlasher` 以 `115200` 波特率烧录到 `0x00000` 地址（Flash 模式 `DIO` / `4MB`）：
   ```bash
   esptool.py --chip esp8266 --port COMx --baud 115200 write_flash 0x0 SmartCar_Reconfig_Blinker_Web.nodemcu.bin
   ```

### 方式二：使用 Arduino IDE / arduino-cli 自行编译

- **开发板核心**：`esp8266` by ESP8266 Community `3.1.2`
- **开发板型号**：`NodeMCU 1.0 (ESP-12E Module)`（`Flash Size: 4MB (FS:2MB OTA:~1019KB)`, `CPU: 80MHz`）
- **依赖库**：`Blinker` (`0.3.12` 或兼容版本，内置 `ESP8266WiFi` / `ESP8266WebServer` / `LittleFS`)
- 使用 `arduino-cli` 编译示例：
  ```bash
  arduino-cli compile \
    --fqbn esp8266:esp8266:nodemcuv2:eesz=4M2M,xtal=80,ip=lm2f \
    firmware/SmartCar_Reconfig
  ```

### 上电连接与 10 秒校准

1. 烧录后首次上电会自动清空旧 Wi-Fi 凭证并发射热点：
   - **热点名称**：`SmartCar-Setup`
   - **热点密码**：`12345678`
   - **控制台地址**：`http://192.168.4.1`
2. 进入网页「**📡 5路循迹/超声**」页：
   - 将车放到白地与黑线上观察顶部 `L1~R5` 圆点（正常为**白地全灰、压黑线变绿**，若相反勾选「压黑线输出高电平 HIGH」保存即可）；
   - 用手挡在超声波探头前约 15 cm，确认测距数值实时响应。
3. 如需接入家庭/实验室 2.4GHz Wi-Fi 或点灯科技 App，在「**📶 配网/点灯**」页填写 Wi-Fi 信息与 12 位 Blinker 秘钥保存即可。

更多详细排错与点灯 App 控件键名说明，请查阅 [docs/WIRING_AND_FLASHING.md](docs/WIRING_AND_FLASHING.md)。

---

## 点灯科技 (Blinker) 兼容控件键名

| 控件类型 | 键名 (Key) | 功能说明 |
| :--- | :--- | :--- |
| 按键 | `b1` / `b2` / `b3` / `b4` | 前进 / 后退 / 左转 / 右转（按住运行、松开停止） |
| 按键 | `b5` | 急停并立即切回手动模式 |
| 滑块 | `r1` / `r2` / `r4` | 手动前进速度 / 转向速度 / 自动巡航速度（`0~100`） |
| 滑块 | `r3` | 直线偏航微调（`0~100`，`50` 为居中归零） |
| 按键（可选） | `m_man` / `m_trk` / `m_obs` / `m_auto` | 切换手动 / 五路循迹 / 纯避障 / 循迹+避障模式 |
| 按键（可选） | `reconfig` | 强制重启并进入热点配网模式 |
| 文本指令 | `手动` / `循迹` / `避障` / `自动` / `配网` / `ip` | 通过聊天框发送文本指令切换模式或查询局域网 IP |

---

## 开源协议

本项目基于 [MIT-NC License](LICENSE) 开源，欢迎学习、二次开发与 PR 改进。
