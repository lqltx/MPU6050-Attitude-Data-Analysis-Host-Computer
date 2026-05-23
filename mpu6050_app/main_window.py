#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MPU6050姿态测量系统上位机
基于Python和Tkinter开发
用于接收和显示STM32发送的姿态数据
集成波形显示和3D姿态可视化的单界面应用
"""

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import queue
import serial
import serial.tools.list_ports
import time
import datetime
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.animation import FuncAnimation
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from mpu6050_app.config import (
    APP_TITLE,
    WINDOW_GEOMETRY,
    SERIAL_LINES_PER_FRAME,
    SERIAL_POLL_MS,
    SERIAL_QUEUE_MAX,
    SIMULATION_TICK_MS,
    calibration_path,
    icon_path,
    setup_matplotlib_chinese,
)
from mpu6050_app.simulation import DemoAttitudeGenerator
from mpu6050_app.calibration import CalibrationData, load_calibration, save_calibration
from mpu6050_app.attitude_engine import AttitudeEngine
from mpu6050_app import serial_service
from mpu6050_app.export_service import save_attitude_export
from mpu6050_app.filters import normalize_angle_deg, smooth_transition

setup_matplotlib_chinese()

class MPU6050UpperComputer:
    """MPU6050姿态测量系统上位机类"""
    
    def __init__(self, root):
        """初始化上位机"""
        self.root = root
        self.root.title(APP_TITLE)
        self.root.geometry(WINDOW_GEOMETRY)
        self.root.resizable(True, True)

        self.engine = AttitudeEngine()

        # 设置窗口图标（资源位于项目根目录）
        try:
            ip = icon_path()
            if ip.exists():
                self.icon_img = tk.PhotoImage(file=str(ip))
                self.root.iconphoto(True, self.icon_img)
        except Exception as e:
            print(f"设置图标失败: {e}")

        # 串口相关变量
        self.ser = None
        self.is_connected = False
        self.serial_thread = None

        # 模拟数据
        self.simulation_active = False
        self.sim_var = tk.BooleanVar(value=False)
        self.demo_gen = DemoAttitudeGenerator()
        self._sim_after_id = None

        # 串口行仅入队，由主线程轮询调用 process_data（避免工作线程直接改共享状态）
        self._serial_line_queue = queue.Queue(maxsize=SERIAL_QUEUE_MAX)
        self._serial_poll_after_id = None

        # 偏移量变量
        self.roll_offset_var = tk.DoubleVar(value=0.0)
        self.pitch_offset_var = tk.DoubleVar(value=0.0)
        self.yaw_offset_var = tk.DoubleVar(value=0.0)

        # 波形数据存储
        self.wave_data = {
            'time': [],
            'roll': [],
            'pitch': [],
            'yaw': []
        }
        self.max_wave_points = 1000  # 最大波形点数
        self.wave_ylims = [180.0, 180.0, 180.0]  # 三个波形的纵轴范围
        self.start_time = time.perf_counter()  # 开始时间
        
        # 导出数据存储
        self.export_data = []  # 存储所有要导出的数据
        self.export_start_time = None  # 导出开始时间
        
        # 姿态数据更新计数
        self.attitude_update_count = 0
        
        # 图形显示相关变量
        self.fig_wave = None
        self.ax_wave = None
        self.canvas_wave = None
        self.ani_wave = None
        self.lines_wave = None
        
        self.fig_3d = None
        self.ax_3d = None
        self.canvas_3d = None
        self.ani_3d = None
        self.cube_lines_3d = None
        
        # 预定义立方体顶点和边
        self.cube_vertices = np.array([
            [-0.5, -0.5, -0.5], [0.5, -0.5, -0.5], [0.5, 0.5, -0.5], [-0.5, 0.5, -0.5],
            [-0.5, -0.5, 0.5], [0.5, -0.5, 0.5], [0.5, 0.5, 0.5], [-0.5, 0.5, 0.5]
        ])
        self.cube_edges = [
            [0, 1], [1, 2], [2, 3], [3, 0],
            [4, 5], [5, 6], [6, 7], [7, 4],
            [0, 4], [1, 5], [2, 6], [3, 7]
        ]
        
        # 定义立方体六个面（顶点索引）
        self.cube_faces = [
            [0, 1, 2, 3],  # 底面
            [4, 5, 6, 7],  # 顶面
            [0, 1, 5, 4],  # 前面
            [2, 3, 7, 6],  # 后面
            [0, 3, 7, 4],  # 左面
            [1, 2, 6, 5]   # 右面
        ]
        # 定义六个面的颜色
        self.face_colors = ['#FF5252', '#4CAF50', '#2196F3', '#FFEB3B', '#FF9800', '#9C27B0']
        
        # 加载校准数据
        self.load_calibration()

        # 3D 缩放比例
        self.zoom_3d = 2.0
        
        # 当前姿态值
        self.current_roll = 0.0
        self.current_pitch = 0.0
        self.current_yaw = 0.0
        
        # 创建界面
        self.create_widgets()
        
        # 定期更新界面
        self.update_ui()
        
        # 扫描可用串口
        self.scan_serial_ports()

        # 导出数据相关变量
        self.is_exporting = False
        self.export_start_time = None

    def create_widgets(self):
        """创建界面组件"""
        # 设置全局样式
        style = ttk.Style()
        style.theme_use('clam') # 使用 clam 主题以便更好地自定义颜色
        
        # 定义蓝色调配色
        primary_blue = "#1976D2"   # 主蓝色
        dark_blue = "#0D47A1"      # 深蓝色
        bg_color = "#F5F7FA"       # 浅灰蓝背景
        
        style.configure("TFrame", background=bg_color)
        style.configure("TLabelframe", background=bg_color)
        style.configure("TLabelframe.Label", background=bg_color, foreground=primary_blue, font=('SimHei', 16, 'bold'))
        
        style.configure("TLabel", background=bg_color, font=('SimHei', 16))
        style.configure("Small.TLabel", background=bg_color, font=('SimHei', 12))
        style.configure("Large.TLabel", background=bg_color, font=('SimHei', 16))
        style.configure("Header.TLabel", background=bg_color, font=('SimHei', 18, 'bold'), foreground=dark_blue)
        
        # 按钮样式
        style.configure("TButton", font=('SimHei', 16), padding=10)
        style.map("TButton",
                  background=[('active', dark_blue), ('!disabled', primary_blue)],
                  foreground=[('!disabled', 'white')])
        
        # 视角切换按钮样式 - 颜色更暗
        style.configure("Dark.TButton", font=('SimHei', 12), padding=4)
        style.map("Dark.TButton",
                  background=[('active', "#002171"), ('!disabled', "#0D47A1")],
                  foreground=[('!disabled', 'white')])
        
        # 小按钮样式
        style.configure("Small.TButton", font=('SimHei', 13), padding=5)
        style.map("Small.TButton",
                  background=[('active', dark_blue), ('!disabled', primary_blue)],
                  foreground=[('!disabled', 'white')])

        # 连接按钮样式 (绿色)
        style.configure("Connect.TButton", font=('SimHei', 13), padding=5)
        style.map("Connect.TButton",
                  background=[('active', "#2E7D32"), ('!disabled', "#43A047")],
                  foreground=[('!disabled', 'white')])

        # 断开按钮样式 (红色)
        style.configure("Disconnect.TButton", font=('SimHei', 13), padding=5)
        style.map("Disconnect.TButton",
                  background=[('active', "#C62828"), ('!disabled', "#E53935")],
                  foreground=[('!disabled', 'white')])

        # 导出按钮样式 (橙色)
        style.configure("Export.TButton", font=('SimHei', 13), padding=5)
        style.map("Export.TButton",
                  background=[('active', "#E65100"), ('!disabled', "#EF6C00")],
                  foreground=[('!disabled', 'white')])
        
        style.configure("TCombobox", font=('SimHei', 16))
        style.configure("TEntry", font=('SimHei', 16))
        
        # 设置下拉列表弹出框的字体
        self.root.option_add('*TCombobox*Listbox.font', ('SimHei', 16))
        
        # 状态栏
        self.status_var = tk.StringVar(value="就绪")
        status_bar = ttk.Label(self.root, textvariable=self.status_var, relief=tk.SUNKEN, anchor=tk.W, font=('SimHei', 16))
        status_bar.pack(fill=tk.X, side=tk.BOTTOM)

        # 创建主框架
        main_frame = ttk.Frame(self.root, padding=(15, 15, 15, 0))
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        # 1. 串口配置区域 - 修改宽敞一点
        serial_frame = ttk.LabelFrame(main_frame, text="串口配置", padding=(15, 5))
        serial_frame.pack(fill=tk.X, pady=5)
        
        # 第一行：功能按钮（扫描串口、串口选择、连接设备、导出数据）
        row1 = ttk.Frame(serial_frame)
        row1.pack(fill=tk.X, pady=10)
        
        self.scan_btn = ttk.Button(row1, text="扫描串口", command=self.scan_serial_ports, style="Small.TButton")
        self.scan_btn.pack(side=tk.LEFT, padx=(10, 40))
        
        ttk.Label(row1, text="串口：", style="Large.TLabel").pack(side=tk.LEFT, padx=5)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(row1, textvariable=self.port_var, state="readonly", width=30)
        self.port_combo.pack(side=tk.LEFT, padx=(5, 40), ipady=5)
        
        self.connect_btn = ttk.Button(row1, text="连接设备", command=self.toggle_connection, style="Connect.TButton")
        self.connect_btn.pack(side=tk.LEFT, padx=20)
        
        self.export_btn = ttk.Button(row1, text="导出数据", command=self.toggle_export_data, style="Export.TButton")
        self.export_btn.pack(side=tk.LEFT, padx=20)

        self.sim_chk = ttk.Checkbutton(
            row1,
            text="模拟数据",
            variable=self.sim_var,
            command=self.on_simulation_toggle,
        )
        self.sim_chk.pack(side=tk.LEFT, padx=(10, 0))

        # 第二行：串口参数配置（波特率、数据位、停止位、校验位）
        row2 = ttk.Frame(serial_frame)
        row2.pack(fill=tk.X, pady=10)
        
        ttk.Label(row2, text="波特率：", style="Large.TLabel").pack(side=tk.LEFT, padx=(10, 2))
        self.baud_var = tk.StringVar(value="115200")
        self.baud_combo = ttk.Combobox(row2, textvariable=self.baud_var, state="readonly", width=10)
        self.baud_combo['values'] = ["9600", "19200", "38400", "57600", "115200", "230400"]
        self.baud_combo.pack(side=tk.LEFT, padx=(0, 30), ipady=5)

        ttk.Label(row2, text="数据位：", style="Large.TLabel").pack(side=tk.LEFT, padx=(10, 2))
        self.databits_var = tk.StringVar(value="8")
        self.databits_combo = ttk.Combobox(row2, textvariable=self.databits_var, state="readonly", width=5)
        self.databits_combo['values'] = ["5", "6", "7", "8"]
        self.databits_combo.pack(side=tk.LEFT, padx=(0, 30), ipady=5)

        ttk.Label(row2, text="停止位：", style="Large.TLabel").pack(side=tk.LEFT, padx=(10, 2))
        self.stopbits_var = tk.StringVar(value="1")
        self.stopbits_combo = ttk.Combobox(row2, textvariable=self.stopbits_var, state="readonly", width=5)
        self.stopbits_combo['values'] = ["1", "1.5", "2"]
        self.stopbits_combo.pack(side=tk.LEFT, padx=(0, 30), ipady=5)

        ttk.Label(row2, text="校验位：", style="Large.TLabel").pack(side=tk.LEFT, padx=(10, 2))
        self.parity_var = tk.StringVar(value="None")
        self.parity_combo = ttk.Combobox(row2, textvariable=self.parity_var, state="readonly", width=8)
        self.parity_combo['values'] = ["None", "Even", "Odd", "Mark", "Space"]
        self.parity_combo.pack(side=tk.LEFT, padx=(0, 30), ipady=5)
        
        # 2. 姿态数据显示区域 - 字体改大
        data_frame = ttk.LabelFrame(main_frame, text="实时姿态", padding=(15, 5))
        data_frame.pack(fill=tk.X, pady=5)
        
        self.roll_var = tk.StringVar(value="0.00")
        self.pitch_var = tk.StringVar(value="0.00")
        self.yaw_var = tk.StringVar(value="0.00")
        
        # 使用子框架组织按钮和数据，避免拥挤
        ctrl_sub_frame = ttk.Frame(data_frame)
        ctrl_sub_frame.pack(side=tk.LEFT, padx=5)
        
        self.calib_btn = ttk.Button(ctrl_sub_frame, text="全轴校准", command=self.calibrate_zero, style="Small.TButton")
        self.calib_btn.pack(side=tk.LEFT, padx=5, pady=5)

        self.yaw_reset_btn = ttk.Button(ctrl_sub_frame, text="Yaw归零", command=self.reset_yaw_only, style="Small.TButton")
        self.yaw_reset_btn.pack(side=tk.LEFT, padx=5, pady=5)
        
        self.yaw_calib_btn = ttk.Button(ctrl_sub_frame, text="开始Yaw漂移校准", command=self.toggle_yaw_calibration, style="Small.TButton")
        self.yaw_calib_btn.pack(side=tk.LEFT, padx=5, pady=5)
        
        ttk.Button(ctrl_sub_frame, text="清除漂移率", command=self.reset_yaw_drift_rate, style="Small.TButton").pack(side=tk.LEFT, padx=5, pady=5)
        
        self.drift_label_var = tk.StringVar(value=f"漂移率: {self.engine.yaw_drift_rate:.4f}°/s")
        ttk.Label(ctrl_sub_frame, textvariable=self.drift_label_var, font=('SimHei', 13)).pack(side=tk.LEFT, padx=10)
        
        # 数据显示区容器 - 使用 expand=True 让数据块均匀分布
        data_display_frame = ttk.Frame(data_frame)
        data_display_frame.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=20)
        
        # Roll
        roll_frame = ttk.Frame(data_display_frame)
        roll_frame.pack(side=tk.LEFT, expand=True)
        ttk.Label(roll_frame, text="Roll横滚", font=('SimHei', 16)).pack(side=tk.LEFT, padx=(10, 5))
        ttk.Label(roll_frame, textvariable=self.roll_var, font=('SimHei', 16), foreground="#333333").pack(side=tk.LEFT)
        ttk.Label(roll_frame, text="°", font=('SimHei', 16)).pack(side=tk.LEFT, padx=(2, 10))
        
        # Pitch
        pitch_frame = ttk.Frame(data_display_frame)
        pitch_frame.pack(side=tk.LEFT, expand=True)
        ttk.Label(pitch_frame, text="Pitch俯仰", font=('SimHei', 16), foreground="#2E7D32").pack(side=tk.LEFT, padx=(10, 5))
        ttk.Label(pitch_frame, textvariable=self.pitch_var, font=('SimHei', 16), foreground="#2E7D32").pack(side=tk.LEFT)
        ttk.Label(pitch_frame, text="°", font=('SimHei', 16), foreground="#2E7D32").pack(side=tk.LEFT, padx=(2, 10))
        
        # Yaw
        yaw_frame = ttk.Frame(data_display_frame)
        yaw_frame.pack(side=tk.LEFT, expand=True)
        ttk.Label(yaw_frame, text="Yaw偏航", font=('SimHei', 16), foreground="#1565C0").pack(side=tk.LEFT, padx=(10, 5))
        ttk.Label(yaw_frame, textvariable=self.yaw_var, font=('SimHei', 16), foreground="#1565C0").pack(side=tk.LEFT)
        ttk.Label(yaw_frame, text="°", font=('SimHei', 16), foreground="#1565C0").pack(side=tk.LEFT, padx=(2, 10))

        # 3. 中间主体区域（波形和3D）
        content_frame = ttk.Frame(main_frame)
        content_frame.pack(fill=tk.BOTH, expand=True, pady=(5, 0))
        
        # 创建底部控制栏，使其横跨波形和3D显示区域，解决显示不全的问题
        self.bottom_ctrl_frame = ttk.Frame(content_frame, padding="5")
        self.bottom_ctrl_frame.pack(fill=tk.X, side=tk.BOTTOM)
        
        paned = ttk.PanedWindow(content_frame, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)
        
        self.wave_container = ttk.LabelFrame(paned, text="波形显示", padding="5")
        paned.add(self.wave_container, weight=3)
        
        self.attitude_3d_container = ttk.LabelFrame(paned, text="3D姿态可视化", padding="5")
        paned.add(self.attitude_3d_container, weight=2)
        
        self.init_wave_display()
        self.init_3d_display()
        
        # 隐藏日志文本框
        self.log_text = tk.Text(self.root, height=1)
        
    def init_wave_display(self):
        """初始化波形显示界面"""
        self.fig_wave = Figure(figsize=(8, 6))
        self.ax_wave = self.fig_wave.subplots(3, 1, sharex=True)
        self.fig_wave.subplots_adjust(hspace=0.2, top=0.95, bottom=0.1, left=0.1, right=0.95)
        
        titles = ["Roll角 (°)", "Pitch角 (°)", "Yaw角 (°)"]
        for i in range(3):
            self.ax_wave[i].set_ylabel(titles[i], fontsize=12)
            self.ax_wave[i].set_ylim(-self.wave_ylims[i], self.wave_ylims[i])
            self.ax_wave[i].grid(True, linestyle='--', alpha=0.7)
            self.ax_wave[i].tick_params(labelsize=10)
        
        self.ax_wave[2].set_xlabel("时间 (s)", fontsize=12)
        
        # 使用全局底部控制栏
        control_frame = self.bottom_ctrl_frame

        self.canvas_wave = FigureCanvasTkAgg(self.fig_wave, master=self.wave_container)
        self.canvas_wave.draw()
        self.canvas_wave.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # 绑定鼠标滚轮事件，用于分别缩放波形
        self.fig_wave.canvas.mpl_connect('scroll_event', self.on_wave_scroll)
        
        ttk.Button(control_frame, text="清除波形", command=self.clear_waveform, width=10, style="Small.TButton").pack(side=tk.LEFT, padx=5)
        ttk.Button(control_frame, text="放大", command=lambda: self.zoom_wave(0.8), width=8, style="Small.TButton").pack(side=tk.LEFT, padx=5)
        ttk.Button(control_frame, text="缩小", command=lambda: self.zoom_wave(1.2), width=8, style="Small.TButton").pack(side=tk.LEFT, padx=5)
        ttk.Button(control_frame, text="复位", command=self.reset_wave, width=8, style="Small.TButton").pack(side=tk.LEFT, padx=5)
        
        ttk.Label(control_frame, text="Roll偏移:", style="Small.TLabel").pack(side=tk.LEFT, padx=(15, 2))
        ttk.Entry(control_frame, textvariable=self.roll_offset_var, width=6, font=('SimHei', 12)).pack(side=tk.LEFT)
        
        ttk.Label(control_frame, text="Pitch偏移:", style="Small.TLabel").pack(side=tk.LEFT, padx=(10, 2))
        ttk.Entry(control_frame, textvariable=self.pitch_offset_var, width=6, font=('SimHei', 12)).pack(side=tk.LEFT)
        
        ttk.Label(control_frame, text="Yaw偏移:", style="Small.TLabel").pack(side=tk.LEFT, padx=(10, 2))
        ttk.Entry(control_frame, textvariable=self.yaw_offset_var, width=6, font=('SimHei', 12)).pack(side=tk.LEFT)
        
        ttk.Label(control_frame, text="数据点数:", style="Small.TLabel").pack(side=tk.LEFT, padx=(15, 2))
        self.points_var = tk.IntVar(value=self.max_wave_points)
        points_slider = ttk.Scale(control_frame, from_=100, to=2000, orient=tk.HORIZONTAL,
                                 variable=self.points_var, command=self.update_points)
        points_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=10)
        self.points_label = ttk.Label(control_frame, text=str(self.max_wave_points), style="Small.TLabel")
        self.points_label.pack(side=tk.LEFT, padx=5)
        
        self.lines_wave = []
        self.lines_wave.append(self.ax_wave[0].plot([], [], color='#E53935', label='Roll', linewidth=1.5)[0])
        self.lines_wave.append(self.ax_wave[1].plot([], [], color='#43A047', label='Pitch', linewidth=1.5)[0])
        self.lines_wave.append(self.ax_wave[2].plot([], [], color='#1E88E5', label='Yaw', linewidth=1.5)[0])
        
        for i in range(3):
            self.ax_wave[i].legend(loc='upper right', fontsize=14)
        
        # 降低波形更新频率以提高性能
        self.ani_wave = FuncAnimation(self.fig_wave, self.update_waveform, interval=150, blit=False, cache_frame_data=False)
    
    def init_3d_display(self):
        """初始化3D姿态显示界面"""
        top_ctrl = ttk.Frame(self.attitude_3d_container)
        top_ctrl.pack(fill=tk.X, side=tk.TOP, pady=2) # 减小间距以缩小高度
        
        self.attitude_text_var = tk.StringVar(value="MPU6050姿态可视化 - Roll: 0.0, Pitch: 0.0, Yaw: 0.0")
        ttk.Label(top_ctrl, textvariable=self.attitude_text_var, font=('SimHei', 13, 'bold'), foreground="#0D47A1").pack(side=tk.LEFT, padx=20)
        
        view_ctrl = ttk.Frame(self.attitude_3d_container, padding="10")
        view_ctrl.pack(side=tk.RIGHT, fill=tk.Y, padx=10)
        
        ttk.Label(view_ctrl, text="视角切换", font=('SimHei', 16, 'bold'), foreground="#1976D2").pack(pady=(0, 15))
        
        views = [("正面", "front"), ("背面", "back"), ("左面", "left"), 
                 ("右面", "right"), ("上面", "top"), ("下面", "bottom"), ("第三视角", "third_person")]
        for text, view in views:
            ttk.Button(view_ctrl, text=text, style="Dark.TButton",
                       command=lambda v=view: self.set_3d_view(v)).pack(pady=2, fill=tk.X)
        
        self.fig_3d = Figure(figsize=(6, 6))
        self.ax_3d = self.fig_3d.add_subplot(111, projection='3d')
        self.ax_3d.set_xlim(-self.zoom_3d, self.zoom_3d)
        self.ax_3d.set_ylim(-self.zoom_3d, self.zoom_3d)
        self.ax_3d.set_zlim(-self.zoom_3d, self.zoom_3d)
        self.ax_3d.set_xlabel('X 轴')
        self.ax_3d.set_ylabel('Y 轴')
        self.ax_3d.set_zlabel('Z 轴')
        
        self.ax_3d.view_init(elev=30, azim=45)
        
        self.canvas_3d = FigureCanvasTkAgg(self.fig_3d, master=self.attitude_3d_container)
        self.canvas_3d.draw()
        self.canvas_3d.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # 绑定鼠标滚轮事件，用于缩放3D模型
        self.fig_3d.canvas.mpl_connect('scroll_event', self.on_3d_scroll)
        
        self.ax_3d.quiver(0, 0, 0, 1, 0, 0, color='r', linewidth=2)
        self.ax_3d.quiver(0, 0, 0, 0, 1, 0, color='g', linewidth=2)
        self.ax_3d.quiver(0, 0, 0, 0, 0, 1, color='b', linewidth=2)
        
        self.draw_cube()
        # 降低3D更新频率以提高性能
        self.ani_3d = FuncAnimation(self.fig_3d, self.update_attitude_3d, interval=100, blit=False, cache_frame_data=False)

    def scan_serial_ports(self):
        """扫描可用串口"""
        if self.simulation_active:
            return
        ports = serial.tools.list_ports.comports()
        port_list = []
        for port in ports:
            # 过滤掉蓝牙串口，因为它们在 Windows 上即使未连接设备也会显示
            hwid = port.hwid.upper()
            desc = port.description.lower()
            if 'BTHENUM' in hwid or '蓝牙' in port.description or 'bluetooth' in desc:
                continue
            port_list.append(f"{port.device} - {port.description}")
            
        self.port_combo['values'] = port_list
        if port_list:
            self.port_var.set(port_list[0])
        else:
            self.port_var.set("")
        self.log_message(f"扫描到 {len(port_list)} 个可用串口")

    def on_simulation_toggle(self):
        """开启/关闭模拟数据；开启时禁用串口与导出。"""
        self.simulation_active = bool(self.sim_var.get())
        if self.simulation_active:
            if self.is_exporting:
                self.is_exporting = False
                self.export_btn.config(text="导出数据", style="Export.TButton")
                self.log_message("已停止导出（进入模拟模式）")
            if self.is_connected:
                self.disconnect_serial()
            self.demo_gen.reset()
            self.engine.reset_connection_timebase()
            self._set_serial_widgets_for_simulation(True)
            self.status_var.set("模拟模式")
            self.log_message("模拟数据模式已开启")
            self._cancel_simulation_tick()
            self._simulation_tick()
        else:
            self._cancel_simulation_tick()
            self._set_serial_widgets_for_simulation(False)
            self.status_var.set("就绪")
            self.log_message("模拟数据模式已关闭")

    def _set_serial_widgets_for_simulation(self, sim_on: bool):
        if sim_on:
            self.scan_btn.config(state="disabled")
            self.port_combo.config(state="disabled")
            self.connect_btn.config(state="disabled")
            self.baud_combo.config(state="disabled")
            self.databits_combo.config(state="disabled")
            self.stopbits_combo.config(state="disabled")
            self.parity_combo.config(state="disabled")
            self.export_btn.config(state="disabled")
        else:
            self.scan_btn.config(state="normal")
            self.port_combo.config(state="readonly")
            self.connect_btn.config(state="normal")
            self.baud_combo.config(state="readonly")
            self.databits_combo.config(state="readonly")
            self.stopbits_combo.config(state="readonly")
            self.parity_combo.config(state="readonly")
            self.export_btn.config(state="normal")

    def _cancel_simulation_tick(self):
        if self._sim_after_id is not None:
            try:
                self.root.after_cancel(self._sim_after_id)
            except Exception:
                pass
            self._sim_after_id = None

    def _simulation_tick(self):
        if not self.simulation_active:
            return
        line = self.demo_gen.next_csv_line()
        self.process_data(line)
        self.engine.last_raw_line = f"[模拟演示] {line}"
        self._sim_after_id = self.root.after(SIMULATION_TICK_MS, self._simulation_tick)

    def toggle_connection(self):
        """连接或断开串口"""
        if self.simulation_active:
            messagebox.showinfo("提示", "模拟模式下无法连接串口。")
            return
        if not self.is_connected:
            self.connect_serial()
        else:
            self.disconnect_serial()
        
    def connect_serial(self):
        """连接串口"""
        if self.simulation_active:
            messagebox.showinfo("提示", "请先关闭「模拟数据」后再连接串口。")
            return
        self.engine.reset_connection_timebase()

        port_info = self.port_var.get()
        # 从 "COM3 - USB Serial Port" 中提取 "COM3"
        port = port_info.split(' - ')[0] if port_info else ""
        
        baudrate = int(self.baud_var.get())
        
        # 数据位映射
        bytesize_map = {
            "5": serial.FIVEBITS,
            "6": serial.SIXBITS,
            "7": serial.SEVENBITS,
            "8": serial.EIGHTBITS
        }
        bytesize = bytesize_map.get(self.databits_var.get(), serial.EIGHTBITS)
        
        # 停止位映射
        stopbits_map = {
            "1": serial.STOPBITS_ONE,
            "1.5": serial.STOPBITS_ONE_POINT_FIVE,
            "2": serial.STOPBITS_TWO
        }
        stopbits = stopbits_map.get(self.stopbits_var.get(), serial.STOPBITS_ONE)
        
        # 校验位映射
        parity_map = {
            "None": serial.PARITY_NONE,
            "Even": serial.PARITY_EVEN,
            "Odd": serial.PARITY_ODD,
            "Mark": serial.PARITY_MARK,
            "Space": serial.PARITY_SPACE
        }
        parity = parity_map.get(self.parity_var.get(), serial.PARITY_NONE)

        if not port:
            messagebox.showerror("错误", "请选择串口")
            return
        try:
            self._clear_serial_queue()
            self.ser = serial_service.open_serial(
                port=port,
                baudrate=baudrate,
                bytesize=bytesize,
                parity=parity,
                stopbits=stopbits,
                timeout=0.5,
            )
            self.is_connected = True
            self.serial_thread = serial_service.start_reader_thread(
                self.ser,
                is_running=lambda: self.is_connected,
                on_line=self._enqueue_serial_line,
                on_error=lambda msg: self.log_message(f"串口读取异常: {msg}"),
            )
            self._schedule_serial_queue_poll()
            self.log_message("开始读取串口线程...")
            self.connect_btn.config(text="断开设备", style="Disconnect.TButton")
            
            # 获取校验位简写
            p_char = self.parity_var.get()[0] if self.parity_var.get() != "None" else "N"
            self.status_var.set(f"已连接 {port} | {baudrate} {self.databits_var.get()}{p_char}{self.stopbits_var.get()} | 等待数据...")
            self.log_message(f"串口 {port} 已打开，配置: {baudrate} {self.databits_var.get()}{p_char}{self.stopbits_var.get()}")
        except Exception as e:
            messagebox.showerror("错误", f"连接失败：{str(e)}")
        
    def disconnect_serial(self):
        """断开串口"""
        self.is_connected = False
        self._cancel_serial_queue_poll()
        self._clear_serial_queue()
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.connect_btn.config(text="连接设备", style="Connect.TButton")
        self.status_var.set("已断开")

    def _enqueue_serial_line(self, line: str) -> None:
        """串口线程回调：只入队，不触碰 Tk / 波形 / 引擎。"""
        try:
            self._serial_line_queue.put_nowait(line)
        except queue.Full:
            try:
                self._serial_line_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._serial_line_queue.put_nowait(line)
            except queue.Full:
                pass

    def _schedule_serial_queue_poll(self) -> None:
        self._cancel_serial_queue_poll()
        self._serial_poll_after_id = self.root.after(SERIAL_POLL_MS, self._serial_queue_poll)

    def _cancel_serial_queue_poll(self) -> None:
        if self._serial_poll_after_id is not None:
            try:
                self.root.after_cancel(self._serial_poll_after_id)
            except Exception:
                pass
            self._serial_poll_after_id = None

    def _clear_serial_queue(self) -> None:
        while True:
            try:
                self._serial_line_queue.get_nowait()
            except queue.Empty:
                break

    def _serial_queue_poll(self) -> None:
        """主线程：批量取出串口行并处理。"""
        self._serial_poll_after_id = None
        if not self.is_connected:
            return
        n = 0
        while n < SERIAL_LINES_PER_FRAME:
            try:
                line = self._serial_line_queue.get_nowait()
            except queue.Empty:
                break
            self.process_data(line)
            n += 1
        if self.is_connected:
            self._serial_poll_after_id = self.root.after(SERIAL_POLL_MS, self._serial_queue_poll)

    def process_data(self, line):
        """处理接收到的数据（委托 AttitudeEngine）。"""
        offsets = (
            self.roll_offset_var.get(),
            self.pitch_offset_var.get(),
            self.yaw_offset_var.get(),
        )
        if not self.engine.process_line(line, offsets):
            return

        t = time.perf_counter() - self.start_time
        self.wave_data["time"].append(t)
        self.wave_data["roll"].append(self.engine.roll)
        self.wave_data["pitch"].append(self.engine.pitch)
        self.wave_data["yaw"].append(self.engine.yaw)
        self.add_export_data(self.engine.roll, self.engine.pitch, self.engine.yaw)
        if len(self.wave_data["time"]) > self.max_wave_points:
            for key in self.wave_data:
                self.wave_data[key].pop(0)

    def update_ui(self):
        """更新界面"""
        display_yaw = normalize_angle_deg(self.engine.yaw)
        self.roll_var.set(f"{self.engine.roll:.2f}")
        self.pitch_var.set(f"{self.engine.pitch:.2f}")
        self.yaw_var.set(f"{display_yaw:.2f}")

        if self.simulation_active:
            if self.engine.last_raw_line:
                raw = self.engine.last_raw_line[:56]
                self.status_var.set(f"模拟模式| {raw}")
        elif self.is_connected and self.engine.last_raw_line:
            port_info = self.port_var.get().split(" - ")[0]
            raw = self.engine.last_raw_line[:40]
            drift = self.engine.accumulated_yaw_drift
            self.status_var.set(f"已连接 {port_info} | 原始: {raw} | 累积漂移: {drift:.1f}°")

        # 降低 UI 刷新频率
        self.root.after(100, self.update_ui)

    def draw_cube(self):
        # 创建面集合
        self.cube_poly_3d = Poly3DCollection([], alpha=0.8, edgecolors='#263238', linewidths=1)
        self.cube_poly_3d.set_facecolor(self.face_colors)
        self.ax_3d.add_collection3d(self.cube_poly_3d)
        
        # 保留边框线以增强立体感
        self.cube_lines_3d = []
        for edge in self.cube_edges:
            line, = self.ax_3d.plot3D([], [], [], color='#263238', linewidth=1.5)
            self.cube_lines_3d.append(line)
    
    def update_waveform(self, frame):
        if not self.wave_data['time']: return self.lines_wave
        self.lines_wave[0].set_data(self.wave_data['time'], self.wave_data['roll'])
        self.lines_wave[1].set_data(self.wave_data['time'], self.wave_data['pitch'])
        self.lines_wave[2].set_data(self.wave_data['time'], self.wave_data['yaw'])
        
        # 优化：仅在必要时更新坐标轴范围
        current_time = self.wave_data['time'][-1]
        x_min, x_max = self.ax_wave[2].get_xlim()
        if current_time > x_max - 0.5 or current_time < x_min:
            new_x_min = max(0, current_time - 10)
            new_x_max = current_time + 2
            for i in range(3):
                self.ax_wave[i].set_xlim(new_x_min, new_x_max)
        
        return self.lines_wave
    
    def update_attitude_3d(self, frame):
        self.current_roll = smooth_transition(self.current_roll, self.engine.target_roll)
        self.current_pitch = smooth_transition(self.current_pitch, self.engine.target_pitch)
        self.current_yaw = smooth_transition(self.current_yaw, self.engine.target_yaw)
        r, p, y = np.radians(self.current_roll), np.radians(self.current_pitch), np.radians(self.current_yaw)
        cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
        R = np.array([[cp*cy, cp*sy, sp], [sr*sp*cy - cr*sy, sr*sp*sy + cr*cy, -sr*cp], [-cr*sp*cy - sr*sy, -cr*sp*sy + sr*cy, cr*cp]])
        rotated = np.dot(self.cube_vertices, R.T)
        
        # 更新面的位置
        faces_verts = []
        for face in self.cube_faces:
            faces_verts.append([rotated[i] for i in face])
        self.cube_poly_3d.set_verts(faces_verts)
        
        # 更新边框线的位置
        for i, edge in enumerate(self.cube_edges):
            v0, v1 = rotated[edge[0]], rotated[edge[1]]
            self.cube_lines_3d[i].set_data([v0[0], v1[0]], [v0[1], v1[1]])
            self.cube_lines_3d[i].set_3d_properties([v0[2], v1[2]])
            
        # 优化：减少文本更新频率
        self.attitude_update_count += 1
        if self.attitude_update_count % 2 == 0:
            self.attitude_text_var.set(f"MPU6050姿态可视化 - Roll: {self.current_roll:.1f}°, Pitch: {self.current_pitch:.1f}°, Yaw: {self.current_yaw:.1f}°")
            
        return self.cube_lines_3d + [self.cube_poly_3d]

    def clear_waveform(self):
        for key in self.wave_data: self.wave_data[key].clear()
        self.start_time = time.perf_counter()
        self.canvas_wave.draw()
    
    def update_points(self, value):
        self.max_wave_points = int(self.points_var.get())
        if hasattr(self, 'points_label'): self.points_label.config(text=str(self.max_wave_points))

    def calibrate_zero(self):
        """校准零点：将当前姿态设为参考零点"""
        self.roll_offset_var.set(self.roll_offset_var.get() - self.engine.roll)
        self.pitch_offset_var.set(self.pitch_offset_var.get() - self.engine.pitch)
        self.yaw_offset_var.set(
            self.yaw_offset_var.get() - self.engine.yaw - self.engine.accumulated_yaw_drift
        )
        self.engine.accumulated_yaw_drift = 0.0
        self.save_calibration()
        self.log_message(
            f"零点校准完成: R_off={self.roll_offset_var.get():.2f}, "
            f"P_off={self.pitch_offset_var.get():.2f}, Y_off={self.yaw_offset_var.get():.2f}"
        )

    def reset_yaw_only(self):
        """仅重置 Yaw 轴到 0 度，不影响 Roll 和 Pitch"""
        self.yaw_offset_var.set(
            self.yaw_offset_var.get() - self.engine.yaw - self.engine.accumulated_yaw_drift
        )
        self.engine.accumulated_yaw_drift = 0.0
        self.save_calibration()
        self.log_message("Yaw 轴已归零")

    def reset_yaw_drift_rate(self):
        """重置 Yaw 漂移率为 0"""
        self.engine.yaw_drift_rate = 0.0
        self.engine.accumulated_yaw_drift = 0.0
        self.drift_label_var.set(f"漂移率: {self.engine.yaw_drift_rate:.4f}°/s")
        self.save_calibration()
        self.log_message("Yaw 漂移率已清零")

    def load_calibration(self):
        """从文件加载校准数据"""
        path = calibration_path()
        if not path.exists():
            return
        try:
            cal = load_calibration(path)
            self.roll_offset_var.set(cal.roll)
            self.pitch_offset_var.set(cal.pitch)
            self.yaw_offset_var.set(cal.yaw)
            self.engine.yaw_drift_rate = cal.yaw_drift_rate
            self.log_message(f"加载校准数据: 漂移率 {self.engine.yaw_drift_rate:.6f}")
        except Exception as e:
            self.log_message(f"加载校准失败: {e}")

    def save_calibration(self):
        """保存校准数据到文件"""
        cal = CalibrationData(
            roll=self.roll_offset_var.get(),
            pitch=self.pitch_offset_var.get(),
            yaw=self.yaw_offset_var.get(),
            yaw_drift_rate=self.engine.yaw_drift_rate,
        )
        try:
            save_calibration(calibration_path(), cal)
        except Exception as e:
            self.log_message(f"保存校准失败: {e}")

    def toggle_yaw_calibration(self):
        """切换Yaw漂移校准状态"""
        if not self.engine.is_calibrating_yaw:
            self.engine.begin_yaw_drift_calibration()
            self.yaw_calib_btn.config(text="停止Yaw漂移校准 (校准中...)")
            self.log_message("开始Yaw漂移校准，请保持设备静止...")
        else:
            ok, remaining, duration = self.engine.finish_yaw_drift_calibration()
            if ok:
                self.engine.add_yaw_drift_rate(remaining)
                self.drift_label_var.set(f"漂移率: {self.engine.yaw_drift_rate:.4f}°/s")
                self.save_calibration()
                messagebox.showinfo(
                    "校准完成",
                    f"Yaw漂移校准完成！\n时长: {duration:.1f}s\n总漂移率: {self.engine.yaw_drift_rate:.6f}°/s",
                )
            else:
                messagebox.showwarning(
                    "校准取消",
                    "校准时间太短，建议至少保持5秒静止以获得准确的漂移率。",
                )
            self.yaw_calib_btn.config(text="开始Yaw漂移校准")

    def zoom_wave(self, factor):
        """同时缩放所有波形"""
        for i in range(3):
            self.wave_ylims[i] *= factor
            self.ax_wave[i].set_ylim(-self.wave_ylims[i], self.wave_ylims[i])
        self.canvas_wave.draw_idle()

    def reset_wave(self):
        """重置所有波形缩放"""
        self.wave_ylims = [180.0, 180.0, 180.0]
        for i in range(3):
            self.ax_wave[i].set_ylim(-180, 180)
        self.canvas_wave.draw_idle()

    def on_wave_scroll(self, event):
        """处理波形图鼠标滚轮缩放事件，支持分别缩放"""
        if event.inaxes is None:
            return
            
        # 确定是哪一个坐标轴触发了滚动
        ax_idx = -1
        for i in range(3):
            if event.inaxes == self.ax_wave[i]:
                ax_idx = i
                break
        
        if ax_idx == -1:
            return
            
        # 缩放因子
        base_scale = 1.2
        if event.button == 'up':
            # 向上滚动，放大（减小显示范围）
            scale_factor = 1 / base_scale
        elif event.button == 'down':
            # 向下滚动，缩小（增大显示范围）
            scale_factor = base_scale
        else:
            scale_factor = 1.0
            
        # 更新对应波形的纵轴范围
        self.wave_ylims[ax_idx] *= scale_factor
        
        # 限制范围，防止过度缩放（最小1度，最大1000度）
        if self.wave_ylims[ax_idx] < 1.0:
            self.wave_ylims[ax_idx] = 1.0
        elif self.wave_ylims[ax_idx] > 1000.0:
            self.wave_ylims[ax_idx] = 1000.0
            
        # 立即更新该坐标轴的显示
        event.inaxes.set_ylim(-self.wave_ylims[ax_idx], self.wave_ylims[ax_idx])
        self.canvas_wave.draw_idle()

    def set_3d_view(self, view):
        if view == "front": self.ax_3d.view_init(elev=0, azim=-90)
        elif view == "back": self.ax_3d.view_init(elev=0, azim=90)
        elif view == "left": self.ax_3d.view_init(elev=0, azim=180)
        elif view == "right": self.ax_3d.view_init(elev=0, azim=0)
        elif view == "top": self.ax_3d.view_init(elev=90, azim=-90)
        elif view == "bottom": self.ax_3d.view_init(elev=-90, azim=-90)
        elif view == "third_person": self.ax_3d.view_init(elev=30, azim=45)
        self.canvas_3d.draw_idle()

    def on_3d_scroll(self, event):
        """处理3D视图鼠标滚轮缩放事件"""
        if event.inaxes != self.ax_3d:
            return
            
        # 缩放因子
        base_scale = 1.1
        if event.button == 'up':
            # 向上滚动，放大（减小显示范围）
            self.zoom_3d /= base_scale
        elif event.button == 'down':
            # 向下滚动，缩小（增大显示范围）
            self.zoom_3d *= base_scale
        else:
            return
            
        # 限制缩放范围
        self.zoom_3d = max(0.2, min(10.0, self.zoom_3d))
        
        # 更新坐标轴范围
        self.ax_3d.set_xlim(-self.zoom_3d, self.zoom_3d)
        self.ax_3d.set_ylim(-self.zoom_3d, self.zoom_3d)
        self.ax_3d.set_zlim(-self.zoom_3d, self.zoom_3d)
        self.canvas_3d.draw_idle()

    def toggle_export_data(self):
        """切换数据导出状态"""
        if not self.is_exporting:
            # 开始导出
            self.start_export()
        else:
            # 停止导出并保存文件
            self.stop_export()
    
    def start_export(self):
        """开始导出数据"""
        if self.simulation_active:
            messagebox.showinfo("提示", "模拟数据仅供界面展示，不提供导出。")
            return
        if not self.is_connected:
            messagebox.showwarning("警告", "请先连接设备再导出数据")
            return
            
        self.is_exporting = True
        self.export_data = []  # 清空之前的数据
        self.export_start_time = datetime.datetime.now()
        self.export_btn.config(text="停止导出", style="Disconnect.TButton")
        self.log_message("开始导出姿态数据...")
        self.status_var.set("正在导出数据...")
        
        # 在状态栏显示导出状态
        self.update_export_status()
    
    def stop_export(self):
        """停止导出并保存数据到文件"""
        self.is_exporting = False
        self.export_btn.config(text="导出数据", style="Export.TButton")
        
        if not self.export_data:
            messagebox.showwarning("警告", "没有数据可导出")
            self.status_var.set("没有数据可导出")
            return
        
        # 弹出文件保存对话框
        filename = filedialog.asksaveasfilename(
            defaultextension=".txt",
            filetypes=[("文本文件", "*.txt"), ("所有文件", "*.*")],
            title="保存姿态数据"
        )
        
        if filename:
            try:
                save_attitude_export(filename, self.export_data, self.export_start_time)
                self.log_message(f"数据已导出到: {filename}")
                messagebox.showinfo("成功", f"数据已成功导出到:\n{filename}")
                self.status_var.set("数据导出完成")
            except Exception as e:
                self.log_message(f"导出失败: {str(e)}")
                messagebox.showerror("错误", f"导出失败:\n{str(e)}")
                self.status_var.set("导出失败")

    def add_export_data(self, roll, pitch, yaw):
        """添加数据到导出列表"""
        if self.simulation_active:
            return
        if self.is_exporting:
            timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            self.export_data.append((timestamp, roll, pitch, yaw))
    
    def update_export_status(self):
        """更新导出状态显示"""
        if self.is_exporting:
            data_count = len(self.export_data)
            self.status_var.set(f"正在导出数据... 已记录 {data_count} 个数据点")
            # 每秒更新一次状态
            self.root.after(1000, self.update_export_status)

    def log_message(self, message):
        print(f"[{time.strftime('%H:%M:%S')}] {message}")

    def close_event(self):
        """关闭窗口时的处理"""
        self.simulation_active = False
        self.sim_var.set(False)
        self._cancel_simulation_tick()
        self.is_connected = False
        self._cancel_serial_queue_poll()

        # 停止动画以释放资源
        try:
            if hasattr(self, 'ani_wave') and self.ani_wave:
                self.ani_wave.event_source.stop()
            if hasattr(self, 'ani_3d') and self.ani_3d:
                self.ani_3d.event_source.stop()
        except Exception:
            pass

        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass

        try:
            self.root.destroy()
        except Exception:
            pass
