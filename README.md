# AEAI 具身智能部终轮考核：STM32 地面小车与图形化地面站

- **姓名**：陈晟民
- **学号**：26061709
- **项目地址**：`https://github.com/chenweimin9527/AEAI_Final_Assessment_Car`（提交前替换为真实地址）

本项目完成终轮考核任务书的全部功能：基于 STM32F103RCT6 标准外设库的差速小车（直行航向闭环、调速、转向、启停、编码器里程计与 JY61P 姿态采集、HC-05 蓝牙遥测），以及 Python 图形化地面站（实时位姿/速度显示、轨迹绘制、点击地图即发送目标点导航）。

## 一、目录结构

```text
AEAI_Final_Assessment_Car/
├─ README.md                        本说明
├─ keil工程/                        STM32F103RCT6 固件（Keil uVision 5 工程）
│  ├─ Project.uvprojx               Keil 工程文件（打开这个）
│  ├─ User/                         main.c、stm32f10x_conf.h、stm32f10x_it.c/h
│  ├─ System/                       Delay.c/h 延时封装
│  ├─ Hardware/                     外设与运动控制模块（每个 .c 配 .h）
│  │  ├─ Timer.c/h                  TIM1 1ms 时基
│  │  ├─ Servo.c/h                  L298N 电机驱动（TIM2 PWM）、反接制动状态机
│  │  ├─ Encoder.c/h                TIM3/TIM4 正交编码器测速与累计里程
│  │  ├─ Serial.c/h                 USART2 中断收发（HC-05 蓝牙，9600 8N1）
│  │  ├─ JY61P.c/h                  USART1 姿态模块解析（Roll/Pitch/Yaw）
│  │  ├─ Odometry.c/h               编码器 + 航向融合的 X/Y 里程计
│  │  ├─ Motion.c/h                 指令解析、航向 PID、导航 GOTO 状态机
│  │  ├─ OLED.c/h / OLED_Data.c/h   0.96 寸 OLED 驱动与中文字模
│  │  └─ Telemetry.c/h              10Hz 位姿/速度遥测帧发送
│  ├─ Start/                        STM32F10x 启动文件与 CMSIS 头文件
│  └─ Library/                      STM32F10x 标准外设库
├─ GroundStation/                   PC 图形化地面站
│  ├─ ground_station.py             主程序（tkinter 界面、串口线程、地图绘制）
│  ├─ requirements.txt              Python 依赖：pyserial>=3.5
│  ├─ start_ground_station.bat      Windows 一键启动脚本
│  └─ README.md                     地面站详细使用说明
├─ docs/
│  ├─ 验证视频/                     5 段考核验证视频（1080p，H.264/AAC，单文件均 <25MB）
│  └─ 硬件实拍/                     小车实物照片（6 张 JPG）
└─ .gitignore                       忽略 Keil 编译产物、Python 缓存、日志和压缩包
```

说明：`keil工程/Objects/`、`keil工程/Listings/`、`keil工程/DebugConfig/`、`Project.uvguix.*`、`Project.uvoptx` 为本地编译或界面配置产物，不提交仓库；首次打开工程重新编译即可生成。

## 二、硬件接线

| 模块 | 引脚 / 接线 |
|---|---|
| L298N 电机驱动 | `ENA -> PA0`（TIM2_CH1 PWM，左轮）、`ENB -> PA1`（TIM2_CH2 PWM，右轮）；`IN1 -> PB12`、`IN2 -> PB13`（左电机）；`IN3 -> PB14`、`IN4 -> PB15`（右电机）；`5V` 端子悬空，ENA/ENB 跳线帽拔掉 |
| 左编码器 | `A -> PA6`、`B -> PA7`（TIM3 编码器模式），VCC 接 3.3V |
| 右编码器 | `A -> PB6`、`B -> PB7`（TIM4 编码器模式），VCC 接 3.3V |
| JY61P 姿态模块 | `TX -> PA10`（USART1_RX）、`RX -> PA9`（USART1_TX），3.3V 供电，9600bps 输出；X 箭头朝车头 |
| HC-05 蓝牙 | `TXD -> PA3`（USART2_RX）、`RXD -> PA2`（USART2_TX），VCC 接 5V，串口 9600 8N1 |
| 0.96 寸 OLED | `SCL -> PB10`、`SDA -> PB11`，3.3V 供电（软件 I2C） |
| 供电 | 电池经 UBEC 输出 5V 给 STM32 5V 引脚与 HC-05；STM32 3.3V 输出给面包板 3.3V 轨（JY61P、OLED、编码器）；所有模块共地 |

## 三、编译与烧录

1. 安装 **Keil uVision 5（MDK-ARM，本工程使用 ARMCC V5.06）**；用 Keil 打开 `keil工程/Project.uvprojx`，目标器件为 `STM32F103RCT6`（Target 1）。
2. 按 `F7` 编译（或 Project -> Build Target）。
   - 当前工程编译结果：**0 Error(s), 0 Warning(s)**。
   - 编译生成 `keil工程/Objects/Project.axf` 与 `.hex` 文件。
3. 用 **ST-Link（SWD）** 连接 STM32 的 SWDIO/SWCLK/GND/3V3，在 Keil 的 Debug 设置中选择 ST-Link Debugger。
4. 按 `F8` 下载（Download / Load）；下载后复位运行。
5. 上电时保持小车静止，使 JY61P 初始化和里程计以当前位置/朝向为零点；OLED 会显示当前指令、速度、Yaw 与 X/Y。

## 四、地面站运行

环境：Windows + Python 3.9 及以上（自带 tkinter）。

```powershell
cd D:\STM32project\AEAI_Final_Assessment_Car
python -m pip install -r GroundStation\requirements.txt
```

启动方式（任选）：

```powershell
GroundStation\start_ground_station.bat
# 或
python GroundStation\ground_station.py
```

使用步骤：

1. 电脑先与 HC-05 蓝牙配对（PIN 通常为 `1234` 或 `0000`），并确认手机串口助手已断开 HC-05（同一时间只能连接一台设备）。
2. 运行地面站，串口下拉框选择标注为 `HC-05（蓝牙 xxxx）` 的 COM 口（不要选“本机蓝牙传入口”或耳机口），点击“连接”。
3. 状态显示“已连接 · 遥测正常”后，左侧实时显示 X/Y、Yaw、Roll/Pitch、左右轮速度、轨迹与航向箭头。
4. 用鼠标点击地图任意位置：地面站发送 `G,<x_cm>,<y_cm>`，小车自动对准并导航到目标点（地图标注目标与 9cm 到达容差圈）。
5. 手动控制：`F 前进 / B 后退 / L 左转 / R 右转 / S 停`；速度按钮 `V30 / V50 / V70 / V100` 同时作用于手动与导航；可开启 CSV 遥测记录（写入 `GroundStation/logs/`）。

无界面自检：

```powershell
python GroundStation\ground_station.py --selftest
```

## 五、串口指令协议

串口参数：**9600bps，8 数据位，1 停止位，无校验（9600 8N1）**，每条指令以回车或换行（`\r` / `\n`）结束，不区分大小写。

| 指令 | 功能 |
|---|---|
| `F` | 前进：带 JY61P 航向 PID 闭环，自动纠偏保持直线 |
| `B` | 后退：带航向闭环保持直线 |
| `L` | 原地左转（左轮后退、右轮前进） |
| `R` | 原地右转（左轮前进、右轮后退） |
| `S` | 停止：先短时反接制动（最长 80ms），再高边短接保持，避免滑行 |
| `V<nn>` | 设置速度百分比 `0~100`，例如 `V50`（也支持 `V,50`、`V 50`）；手动 `F/B/L/R` 直接使用该值，导航按比例缩放；`V0` 立即制动保持；上电默认 50 |
| `G,<x_cm>,<y_cm>` | 导航到坐标（单位 cm，原点为上电位置，X 向前为正、Y 向左为正），例如 `G,100,-50`；也支持 `G 100 -50` |

补充说明：

- 导航 `G` 内部先原地对准目标方向，再巡航接近，距目标小于 250mm 时降速并锁定航向，最后按轮速提前触发反接制动；停止移动判定半径 50mm、到达判定半径 90mm（滞环避免终点附近反复移动）。
- 导航速度随当前 `V` 设定按比例变化：巡航 = `V × 25/50`，末段慢速 = `V × 12/50`。即 `V50` 时巡航 25%、慢速 12%；`V100` 时巡航 50%、慢速 24%；`V30` 时巡航 15%、慢速 7%。
- OLED 实时显示中文指令名称（前进/后退/左转/右转/导航/停止）、设定速度、左右轮输出、Yaw 与 X/Y。

### 遥测协议（小车 -> 电脑，10Hz）

```text
$T,<tick_ms>,<x_mm>,<y_mm>,<yaw_cdeg>,<vL_mm_s>,<vR_mm_s>,<mode>,<roll_cdeg>,<pitch_cdeg>\n
```

| 字段 | 含义 |
|---|---|
| `tick_ms` | STM32 上电毫秒计数 |
| `x_mm`, `y_mm` | 里程计位置，mm（X 向前为正，Y 向左为正） |
| `yaw_cdeg` | 航向角 ×100，单位度，逆时针为正 |
| `vL_mm_s`, `vR_mm_s` | 左/右轮线速度，mm/s |
| `mode` | `0` 停止、`1` 前进、`2` 后退、`3` 左转、`4` 右转、`5` 导航 |
| `roll_cdeg`, `pitch_cdeg` | 横滚/俯仰角 ×100，来自 JY61P，单位度 |

## 六、验证视频

视频位于 `docs/验证视频/`，均为 1080p、30fps、H.264 + AAC 的 MP4 文件：

1. [docs/验证视频/小车的前进、后退、原地左转和右转.mp4](docs/验证视频/小车的前进、后退、原地左转和右转.mp4)
   - 对应串口运动控制：前进、后退、原地左转、原地右转、停止。
2. [docs/验证视频/控制速度功能.mp4](docs/验证视频/控制速度功能.mp4)
   - 对应速度调节：`V30 / V50 / V70 / V100` 下小车实际行驶速度快慢变化。
3. [docs/验证视频/导航功能.mp4](docs/验证视频/导航功能.mp4)
   - 对应图形化地面站：实时位姿/速度回传、轨迹显示、点击地图发送目标点并自动导航到点。
4. [docs/验证视频/导航+控制速度功能.mp4](docs/验证视频/导航+控制速度功能.mp4)
   - 对应导航过程中切换 `V` 速度设定，导航巡航/慢速随设定同步变化。
5. [docs/验证视频/地面站坐标系和实际物理距离的对应.mp4](docs/验证视频/地面站坐标系和实际物理距离的对应.mp4)
   - 对应坐标标定：地面站显示的 150cm 与实际场地卷尺 150cm 一致，验证里程计坐标与物理距离对应。

硬件实物照片位于 `docs/硬件实拍/`（6 张 JPG）。

### 直行实测数据

- 测试工况：速度 `V50`，直线行驶；距离约 10m（视频中以正常步幅约 18 步估算，正式测量建议用卷尺复核）。
- 终点横向偏移：`e ≈ 5cm`。
- 直线偏离角：`δ = arctan(e / L) = arctan(5cm / 1000cm) ≈ 0.29° < 1.0°`，满足“5m 直行 δ < 1.0°”的考核要求。
- 折算到 5m：按相同斜率横向偏移约 2.5cm，偏离角仍约 `0.29°`。

## 七、常见问题

| 现象 | 处理 |
|---|---|
| 地面站连不上 / 没有遥测 | 确认选择 `HC-05（蓝牙 xxxx）` 的 COM 口；手机串口助手先断开；检查 HC-05 供电 5V、TXD→PA3、RXD→PA2、共地；串口 9600 8N1 |
| 点击地图小车不动 | 确认地面站“最后指令”出现 `G,x,y`；检查小车已上电且不在 `S` 状态；目标距当前位置小于停止判定范围时不会起步 |
| 小车速度明显变慢或电机不动 | 检查电池电压（建议 12V 附近，电量低会进入电机死区）；确认 L298N 供电与共地、ENA/ENB 跳线帽已拔掉 |
| 直行略微偏向一侧 | 微调 `keil工程/Hardware/Motion.h` 中 `MOTION_STRAIGHT_TRIM_PERCENT`（正数让左轮多、右轮少，用于向右修正；车辆总向左偏时调正，总向右偏时调负） |
| 导航终点附近反复移动 | 已通过“停止移动判定半径 50mm < 到达判定半径 90mm”、停稳连续周期判定与最大重试次数限制处理；必要时微调 `Motion.h` 中的 `MOTION_GOTO_BRAKE_LEAD_S` |
| 里程与卷尺有固定比例差 | 调整 `keil工程/Hardware/Encoder.h` 的 `ENCODER_DISTANCE_SCALE`；当前已按实测标定为 `0.8533f` |
