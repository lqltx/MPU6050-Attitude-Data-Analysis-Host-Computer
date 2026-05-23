# MPU6050 姿态数据分析上位机

基于 Python 3、Tkinter 与 Matplotlib 的桌面程序，用于接收下位机（如 STM32）通过串口发送的姿态角（Roll / Pitch / Yaw），提供实时数值、波形与 3D 立方体可视化，并支持校准与数据导出。

## 软件架构

```
MPU6050/
├── main.py                 # 程序入口：创建 Tk 根窗口并启动主界面
├── requirements.txt        # 依赖
├── calibration.json        # 校准参数（运行后自动生成/更新）
├── logo_MPU6050.png        # 窗口图标（可选）
└── mpu6050_app/            # 应用包
    ├── __init__.py         # 对外导出 MPU6050UpperComputer
    ├── config.py           # 常量、路径、matplotlib 中文字体、串口队列等配置
    ├── main_window.py      # 主窗口：UI、波形/3D、业务编排
    ├── serial_service.py   # 串口打开与读线程（仅将文本行入队）
    ├── line_parser.py      # 将串口文本行解析为姿态分量
    ├── attitude_engine.py  # 滤波、Yaw 漂移补偿、目标姿态状态
    ├── filters.py          # 低通与角度相关纯函数
    ├── calibration.py      # 校准数据读写（JSON）
    ├── export_service.py   # 导出文本格式
    └── simulation.py       # 模拟姿态数据（仅演示）
```

**数据流（简要）**

1. **真实串口**：读线程只把完整行写入队列 → 主线程定时取出 → `line_parser` → `AttitudeEngine` → 界面与波形；避免工作线程直接改 UI 与共享缓冲区。
2. **模拟模式**：主线程定时生成 CSV 行，走同一套解析与引擎，用于无硬件时的界面演示。

## 环境要求

- Python 3.8+（建议 3.10+）
- 依赖见 `requirements.txt`：`pyserial`、`matplotlib`、`numpy`

## 安装与运行

```bash
cd MPU6050
pip install -r requirements.txt
python main.py
```

## 使用说明

1. **连接设备**  
   点击「扫描串口」选择端口，设置波特率等参数后「连接设备」。下位机需按约定发送姿态数据（支持逗号/空格分隔的三轴数字，或 `Roll:` / `Pitch:` / `Yaw:` 键值格式）。

2. **实时显示**  
   主界面显示三轴角度；左侧为波形，右侧为 3D 姿态；可用底部控件调节波形偏移、点数、缩放等。

3. **校准**  
   「全轴校准」「Yaw 归零」「Yaw 漂移校准」等会写入项目根目录下的 `calibration.json`，下次启动自动加载。

4. **导出**  
   连接状态下可「导出数据」，停止时选择保存路径，生成带时间戳的文本文件（模拟模式下不提供导出）。

5. **模拟数据**  
   勾选「模拟数据」可脱离串口查看波形与 3D（仅供展示，非真实传感器数据）。

---

若图标 `logo_MPU6050.png` 与 `main.py` 同目录，启动时会尝试设为窗口图标。
