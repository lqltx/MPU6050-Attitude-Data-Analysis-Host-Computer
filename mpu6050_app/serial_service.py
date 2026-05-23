# -*- coding: utf-8 -*-
"""串口读线程：字节缓冲与按行回调。"""

import threading
import time
from typing import Callable, Optional

import serial


def open_serial(
    port: str,
    baudrate: int,
    bytesize: int,
    parity: int,
    stopbits: int,
    timeout: float = 0.5,
) -> serial.Serial:
    ser = serial.Serial(
        port=port,
        baudrate=baudrate,
        bytesize=bytesize,
        parity=parity,
        stopbits=stopbits,
        timeout=timeout,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )
    ser.dtr = True
    ser.rts = True
    return ser


def read_lines_loop(
    ser: serial.Serial,
    is_running: Callable[[], bool],
    on_line: Callable[[str], None],
    on_error: Optional[Callable[[str], None]] = None,
) -> None:
    buffer = b""
    while is_running():
        try:
            if ser and ser.is_open:
                waiting = ser.in_waiting
                if waiting > 0:
                    buffer += ser.read(waiting)
                    if len(buffer) > 10000:
                        buffer = buffer[-5000:]
                    if b"\r" in buffer or b"\n" in buffer:
                        temp_buffer = buffer.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
                        if b"\n" in temp_buffer:
                            lines = temp_buffer.split(b"\n")
                            buffer = lines[-1]
                            for line in lines[:-1]:
                                try:
                                    decoded = line.decode("utf-8", errors="ignore").strip()
                                    if decoded:
                                        on_line(decoded)
                                except Exception:
                                    pass
                else:
                    time.sleep(0.01)
            else:
                break
        except Exception as e:
            if on_error:
                on_error(str(e))
            break


def start_reader_thread(
    ser: serial.Serial,
    is_running: Callable[[], bool],
    on_line: Callable[[str], None],
    on_error: Optional[Callable[[str], None]] = None,
) -> threading.Thread:
    t = threading.Thread(
        target=lambda: read_lines_loop(ser, is_running, on_line, on_error),
        daemon=True,
    )
    t.start()
    return t
