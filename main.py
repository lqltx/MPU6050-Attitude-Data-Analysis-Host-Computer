# -*- coding: utf-8 -*-
"""MPU6050 姿态上位机入口。"""

import tkinter as tk

from mpu6050_app import MPU6050UpperComputer

if __name__ == "__main__":
    print("Starting MPU6050 3D Visualization App...")
    root = tk.Tk()
    app = MPU6050UpperComputer(root)
    root.protocol("WM_DELETE_WINDOW", app.close_event)
    root.mainloop()
