# AEAI 终轮考核 · PC 地面站

小车遥测显示与“点击地图即导航”图形化上位机，对应考核任务书第二部分（二）“地面站搭建”。

## 功能

- 通过 HC-05 蓝牙 SPP 虚拟串口（**9600 8N1**）连接小车；
- 实时显示：X/Y 位置（cm）、航向 Yaw（°）、姿态 Roll/Pitch（°）、左右轮速度（cm/s）、运动模式；
- 俯视图实时绘制小车位置、航向箭头与运动轨迹（X 向上为前，Y 向左为正，每格 50cm）；
- **鼠标点击地图任意位置**：转换为 `(X_cm, Y_cm)` 并立即发送 `G,<X_cm>,<Y_cm>\n`，小车自动转向并行驶到该点；
- 地图上标出目标点、9cm 到达容差圈、当前位置到目标的连线与剩余距离；
- 急停 `S`、清除轨迹、手动 `F/B/L/R/S`、**速度预设按钮 `V30 / V50 / V70 / V100`**（点击即向小车发送 `V<百分比>`，作用于手动前进/后退/转向，并同步按比例缩放导航 `G` 的巡航/慢速；地面站绿色文字回显当前设定）、CSV 遥测记录（保存在 `logs/`）。

## 运行环境

- Python 3.9+（本机：`D:\Python\Python_3.14.10\python.exe`，自带 tkinter）；
- `pyserial`：已安装；换电脑时执行 `python -m pip install -r requirements.txt`。

启动方式（任选）：

1. 双击 `start_ground_station.bat`；
2. 命令行：

```powershell
cd D:\STM32project\三轮考核\GroundStation
D:\Python\Python_3.14.10\python.exe ground_station.py
```

无界面自检（协议解析与坐标换算）：

```powershell
D:\Python\Python_3.14.10\python.exe ground_station.py --selftest
```

## 使用步骤

1. 小车烧录本工程最新固件（`Telemetry.c` 已在帧尾追加 Roll/Pitch；旧固件也兼容，姿态显示为 `--`）。
2. 电脑配对 HC-05（PIN 通常 `1234` 或 `0000`）。配好后 Windows 会出现多个蓝牙 COM 口，地面站会自动读取已配对设备名并标注：**直接选显示 `HC-05（蓝牙 xxxx）` 的那个**（下拉框默认已选好）；标着“本机蓝牙传入口·勿选”的是接收端，耳机等其他设备的口也别选。若下拉框没显示设备名，右键“此电脑→管理→设备管理器→端口(COM 和 LPT)”逐个看属性：选“传出/Outgoing”对应的 COM 号。
3. 确认手机 Serial Bluetooth Terminal 已断开 HC-05（同一时间只能连一台设备）。
4. 打开地面站，串口下拉框选中 `COMx  HC-05（蓝牙 xxxx）`，点击“连接”。
5. 确认状态变为“已连接 COMx · 遥测正常”，左侧出现小车位置与航向箭头。
6. 用鼠标点击地图任意位置：状态栏“最后指令”显示 `G,x,y`，小车开始导航，轨迹实时绘出；距目标 ≤9cm 时显示“已到点附近”。
7. 可选：点击“开始记录 CSV”记录本次测试，文件保存在 `GroundStation/logs/telemetry_YYYYMMDD_HHMMSS.csv`。

## 坐标约定

- 原点：小车本次上电位置；
- X：小车初始正前方为正（地图向上）；Y：小车初始左侧为正（地图向左）；
- 航向 Yaw：逆时针为正，单位度；
- 地图显示范围 ±200cm，点击处坐标四舍五入到 1cm。

## 遥测协议（与 STM32 `Telemetry.c` 一致，10Hz）

```
$T,<tick_ms>,<x_mm>,<y_mm>,<yaw_cdeg>,<vL_mm_s>,<vR_mm_s>,<mode>,<roll_cdeg>,<pitch_cdeg>\n
```

示例：

```
$T,66595,1500,-250,4530,320,318,5,-85,42
```

| 字段 | 含义 |
|---|---|
| tick_ms | STM32 上电毫秒计数 |
| x_mm, y_mm | 位置，mm（X 前为正，Y 左为正） |
| yaw_cdeg | 航向 ×100（度，逆时针为正） |
| vL_mm_s, vR_mm_s | 左/右轮线速度，mm/s |
| mode | 0 停止、1 前进、2 后退、3 左转、4 右转、5 导航 |
| roll_cdeg, pitch_cdeg | 横滚/俯仰 ×100（度，来自 JY61P，可缺省） |

发送指令（ASCII，每条以 `\n` 结尾）：`F`、`B`、`L`、`R`、`S`、`V<0~100>`、`G,<x_cm>,<y_cm>`。

## 常见问题

| 现象 | 处理 |
|---|---|
| 打开 COM 口失败 | 关掉占用该串口的串口助手/手机连接；下拉框改选 `HC-05（蓝牙 xxxx）` 那个口；重新配对 HC-05 |
| 显示“已连接”但没有遥测 | 选错口（笑声/耳机或“本机传入口”）：断开改选 HC-05 口；确认小车已上电、HC-05 的 VCC=5V、TXD→PA3/RXD→PA2、9600；HC-05 同时只能连一台设备，先断开手机 |
| 已连接但无遥测 | 检查 HC-05 VCC 是否 5V、GND 共地、TXD→PA3、RXD→PA2，STM32 是否在上电运行 |
| 点击后小车不动 | 查看“最后指令”是否出现 `G,x,y`；检查小车当前模式是否被手机/串口占用，或目标距当前位置小于容差 |
| 坐标方向与预期相反 | 确认 X/Y 定义；小车初始朝向即 +X；若硬件接线对应关系变化，重新上电静置后再测 |
| 轨迹乱跳/漂移 | 检查编码器计数标定 `ENCODER_COUNTS_PER_WHEEL_REV` 与轮径宏；电池电压保持在 12V 以上 |
| 遥测显示 `--` 姿态 | 固件还是旧版未包含 Roll/Pitch 字段，重新烧录最新 `Objects/Project.axf` |

## 目录

```
GroundStation/
├─ ground_station.py       主程序（协议解析 / 串口线程 / 地图绘制 / 界面）
├─ requirements.txt        Python 依赖
├─ start_ground_station.bat Windows 一键启动
├─ README.md
└─ logs/                   运行后自动生成，存放 CSV 遥测记录
```
