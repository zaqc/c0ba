#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Программа визуализации акустических сигналов и управления системой C0BA.
Принимает телеметрию (0xAA55) и сырые данные АЦП (0xAA56) по UDP порт 5000.
Отображает:
  - Осциллограммы всех 4 каналов (R0..R3) для фаз излучения T1 и T2;
  - 2D карту положения датчика (Xc, Yc), угол рыскания Yaw и невязку базы;
  - Панель управления геометрией рамки, базой, температурой и потоком сырых данных.
"""

import socket
import struct
import threading
import time
import math
import tkinter as tk
from tkinter import ttk, messagebox

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np

# Сетевые настройки по умолчанию
MCU_IP = "192.168.1.50"
UDP_PORT = 5000
LOCAL_PORT = 5000

# Сигнатуры протокола
MAGIC_TELEM  = 0xAA55
MAGIC_RAW    = 0xAA56
MAGIC_CMD    = 0x55AA

CMD_ID_SET_CONFIG     = 0x01
CMD_ID_GET_CONFIG     = 0x02
CMD_ID_RESET_FILTER   = 0x03
CMD_ID_SET_RAW_STREAM = 0x04
CMD_ID_CONFIG_RESP    = 0x82
CMD_ID_STREAM_RESP    = 0x84

TOTAL_SAMPLES = 5000

def calc_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

class CobaClient:
    def __init__(self, target_ip=MCU_IP, target_port=UDP_PORT, local_port=LOCAL_PORT):
        self.target_ip = target_ip
        self.target_port = target_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("", local_port))
        self.running = False
        self.thread = None

        # Хранилище сырых данных: [emitter 0..1][channel 0..3] -> np.array(5000)
        self.raw_signals = np.zeros((2, 4, TOTAL_SAMPLES), dtype=np.int16)
        self.raw_updated = [False, False]

        # Последняя телеметрия
        self.latest_telemetry = {
            "timestamp": 0, "x": 0.0, "y": 0.0, "yaw": 0.0,
            "base_err": 0.0, "valid": False, "updated": False
        }

        # Текущая конфигурация
        self.config_data = {}
        self.config_received = False

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        try:
            self.sock.close()
        except:
            pass

    def _rx_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(2048)
                if len(data) < 4:
                    continue

                header = struct.unpack("<H", data[:2])[0]

                # 1. Пакет телеметрии (26 байт)
                if header == MAGIC_TELEM and len(data) == 26:
                    hdr, ts, x, y, yaw, base_err, flags, crc = struct.unpack("<HIffffBH", data)
                    if calc_crc16(data[:24]) == crc:
                        self.latest_telemetry["timestamp"] = ts
                        self.latest_telemetry["x"] = x
                        self.latest_telemetry["y"] = y
                        self.latest_telemetry["yaw"] = yaw
                        self.latest_telemetry["base_err"] = base_err
                        self.latest_telemetry["valid"] = (flags & 0x01) != 0
                        self.latest_telemetry["updated"] = True

                # 2. Пакет фрагмента сырых данных АЦП
                elif header == MAGIC_RAW and len(data) >= 16:
                    hdr, fid, emitter, channel, chunk_idx, total_chunks, offset, count = struct.unpack("<HHBBHHHH", data[:14])
                    samples_bytes = count * 2
                    if len(data) >= 14 + samples_bytes + 2:
                        crc = struct.unpack("<H", data[14 + samples_bytes:16 + samples_bytes])[0]
                        if calc_crc16(data[:14 + samples_bytes]) == crc:
                            samples = struct.unpack(f"<{count}h", data[14:14 + samples_bytes])
                            if emitter < 2 and channel < 4:
                                end_idx = min(offset + count, TOTAL_SAMPLES)
                                actual_len = end_idx - offset
                                self.raw_signals[emitter, channel, offset:end_idx] = samples[:actual_len]
                                if chunk_idx == total_chunks - 1:
                                    self.raw_updated[emitter] = True

                # 3. Ответ на команды конфигурации
                elif header == MAGIC_CMD and len(data) >= 4:
                    cmd_id = data[2]
                    if cmd_id == CMD_ID_CONFIG_RESP and len(data) == 34:
                        hdr, cid, status, fw, fh, base, tol, temp, hwd, sound, crc = struct.unpack("<HBBffffffH", data)
                        if calc_crc16(data[:32]) == crc:
                            self.config_data = {
                                "frame_w": fw, "frame_h": fh, "base": base,
                                "tolerance": tol, "temp": temp, "hw_delay": hwd,
                                "sound_speed": sound
                            }
                            self.config_received = True

            except Exception:
                break

    def send_get_config(self):
        pkt = struct.pack("<HBBffffffH", MAGIC_CMD, CMD_ID_GET_CONFIG, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        crc = calc_crc16(pkt[:32])
        pkt = pkt[:32] + struct.pack("<H", crc)
        self.sock.sendto(pkt, (self.target_ip, self.target_port))

    def send_set_config(self, fw, fh, base, tol, temp, hwd):
        pkt = struct.pack("<HBBffffffH", MAGIC_CMD, CMD_ID_SET_CONFIG, 0, fw, fh, base, tol, temp, hwd, 0, 0)
        crc = calc_crc16(pkt[:32])
        pkt = pkt[:32] + struct.pack("<H", crc)
        self.sock.sendto(pkt, (self.target_ip, self.target_port))

    def send_reset_filter(self):
        pkt = struct.pack("<HBBffffffH", MAGIC_CMD, CMD_ID_RESET_FILTER, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        crc = calc_crc16(pkt[:32])
        pkt = pkt[:32] + struct.pack("<H", crc)
        self.sock.sendto(pkt, (self.target_ip, self.target_port))

    def send_stream_control(self, enable: bool, mask=0xFF, decimation=1):
        pkt = struct.pack("<HBBBBHH", MAGIC_CMD, CMD_ID_SET_RAW_STREAM, 1 if enable else 0, mask, decimation, 0, 0)
        crc = calc_crc16(pkt[:8])
        pkt = pkt[:8] + struct.pack("<H", crc)
        self.sock.sendto(pkt, (self.target_ip, self.target_port))


class CobaApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("C0BA - Акустическое позиционирование ПЭП 2.5 МГц")
        self.geometry("1400x880")
        self.client = CobaClient()
        self.client.start()

        self._build_ui()
        self.after(50, self._periodic_update)

    def _build_ui(self):
        top_frame = ttk.Frame(self)
        top_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)

        ttk.Label(top_frame, text="IP контроллера:").pack(side=tk.LEFT, padx=5)
        self.ip_entry = ttk.Entry(top_frame, width=15)
        self.ip_entry.insert(0, MCU_IP)
        self.ip_entry.pack(side=tk.LEFT, padx=5)

        self.btn_connect = ttk.Button(top_frame, text="Применить IP", command=self._on_apply_ip)
        self.btn_connect.pack(side=tk.LEFT, padx=5)

        self.stream_var = tk.BooleanVar(value=False)
        self.chk_stream = ttk.Checkbutton(top_frame, text="Поток сырых данных АЦП (1 МГц)",
                                            variable=self.stream_var, command=self._on_toggle_stream)
        self.chk_stream.pack(side=tk.LEFT, padx=15)

        self.lbl_fps = ttk.Label(top_frame, text="Статус: Ожидание связи...", font=("Arial", 10, "bold"))
        self.lbl_fps.pack(side=tk.RIGHT, padx=10)

        # Главный сплиттер: слева графики сигналов, справа 2D карта и управление
        main_paned = ttk.PanedWindow(self, orient=tk.HORIZONTAL)
        main_paned.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)

        # Левая часть: Осциллограммы (4 канала)
        left_frame = ttk.LabelFrame(main_paned, text="Осциллограммы ультразвуковых каналов R0..R3 (40 кГц, 5 мс)")
        main_paned.add(left_frame, weight=3)

        self.fig_scope = Figure(figsize=(7, 7), dpi=100)
        self.ax_scope = [self.fig_scope.add_subplot(4, 1, i + 1) for i in range(4)]
        self.fig_scope.subplots_adjust(hspace=0.35, left=0.08, right=0.96, top=0.95, bottom=0.06)

        t_axis = np.linspace(0, 5.0, TOTAL_SAMPLES)
        self.lines_t1 = []
        self.lines_t2 = []

        channel_names = ["R0 (PA0)", "R1 (PC0)", "R2 (PC2)", "R3 (PC3)"]
        for i in range(4):
            ax = self.ax_scope[i]
            l1, = ax.plot(t_axis, np.zeros(TOTAL_SAMPLES), 'b-', lw=1.0, label="T1" if i == 0 else "")
            l2, = ax.plot(t_axis, np.zeros(TOTAL_SAMPLES), 'r--', lw=1.0, label="T2" if i == 0 else "")
            self.lines_t1.append(l1)
            self.lines_t2.append(l2)
            ax.set_ylabel(channel_names[i], fontsize=8)
            ax.set_ylim(-2100, 2100)
            ax.set_xlim(0, 5.0)
            ax.grid(True, linestyle=":", alpha=0.6)
            if i == 0:
                ax.legend(loc="upper right", fontsize=8)
            if i == 3:
                ax.set_xlabel("Время, мс", fontsize=8)

        self.canvas_scope = FigureCanvasTkAgg(self.fig_scope, master=left_frame)
        self.canvas_scope.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Правая часть: Карта положения датчика и панель управления
        right_frame = ttk.Frame(main_paned)
        main_paned.add(right_frame, weight=2)

        # 2D карта
        map_frame = ttk.LabelFrame(right_frame, text="2D Позиция датчика на рамке рельса (X, Y)")
        map_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.fig_map = Figure(figsize=(4.5, 4.5), dpi=100)
        self.ax_map = self.fig_map.add_subplot(1, 1, 1)
        self.ax_map.set_xlim(-20, 140)
        self.ax_map.set_ylim(-20, 220)
        self.ax_map.set_xlabel("X (поперек рельса), мм")
        self.ax_map.set_ylabel("Y (вдоль рельса), мм")
        self.ax_map.grid(True, linestyle="--", alpha=0.5)

        # Отрисовка рамки
        self.ax_map.plot([0, 120, 120, 0, 0], [0, 0, 200, 200, 0], 'k-', lw=2, label="Рамка")
        self.ax_map.plot([0, 120, 120, 0], [0, 0, 200, 200], 'ko', markersize=6)
        self.probe_point, = self.ax_map.plot([], [], 'ro', markersize=8, label="ПЭП центр")
        self.probe_vector, = self.ax_map.plot([], [], 'r-', lw=2.5, label="База T1-T2")
        self.ax_map.legend(loc="upper right", fontsize=8)

        self.canvas_map = FigureCanvasTkAgg(self.fig_map, master=map_frame)
        self.canvas_map.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Блок телеметрии
        telem_box = ttk.LabelFrame(right_frame, text="Текущие координаты и статус")
        telem_box.pack(fill=tk.X, padx=5, pady=5)

        self.lbl_x = ttk.Label(telem_box, text="X: 0.00 мм", font=("Arial", 11, "bold"))
        self.lbl_x.grid(row=0, column=0, padx=10, pady=2, sticky=tk.W)
        self.lbl_y = ttk.Label(telem_box, text="Y: 0.00 мм", font=("Arial", 11, "bold"))
        self.lbl_y.grid(row=0, column=1, padx=10, pady=2, sticky=tk.W)
        self.lbl_yaw = ttk.Label(telem_box, text="Yaw: 0.0°", font=("Arial", 11, "bold"))
        self.lbl_yaw.grid(row=1, column=0, padx=10, pady=2, sticky=tk.W)
        self.lbl_base_err = ttk.Label(telem_box, text="Невязка базы: 0.00 мм", font=("Arial", 11))
        self.lbl_base_err.grid(row=1, column=1, padx=10, pady=2, sticky=tk.W)

        # Панель параметров
        cfg_frame = ttk.LabelFrame(right_frame, text="Параметры и управление")
        cfg_frame.pack(fill=tk.X, padx=5, pady=5)

        labels = ["Ширина рамки, мм:", "Высота рамки, мм:", "База T1-T2, мм:",
                  "Допуск базы, мм:", "Температура, °C:", "Задержка тракта, мкс:"]
        defaults = ["120.0", "200.0", "35.0", "2.5", "20.0", "24.5"]
        self.entries = {}

        for i, (lbl, def_val) in enumerate(zip(labels, defaults)):
            row = i // 2
            col = (i % 2) * 2
            ttk.Label(cfg_frame, text=lbl).grid(row=row, column=col, padx=5, pady=3, sticky=tk.W)
            ent = ttk.Entry(cfg_frame, width=8)
            ent.insert(0, def_val)
            ent.grid(row=row, column=col + 1, padx=5, pady=3)
            self.entries[lbl] = ent

        btn_box = ttk.Frame(cfg_frame)
        btn_box.grid(row=3, column=0, columnspan=4, pady=8)

        ttk.Button(btn_box, text="Запросить настройки", command=self._on_get_config).pack(side=tk.LEFT, padx=4)
        ttk.Button(btn_box, text="Записать настройки", command=self._on_set_config).pack(side=tk.LEFT, padx=4)
        ttk.Button(btn_box, text="Сброс фильтра", command=self._on_reset_filter).pack(side=tk.LEFT, padx=4)

    def _on_apply_ip(self):
        new_ip = self.ip_entry.get().strip()
        self.client.target_ip = new_ip
        messagebox.showinfo("Настройки сети", f"Целевой IP установлен: {new_ip}")

    def _on_toggle_stream(self):
        enable = self.stream_var.get()
        self.client.send_stream_control(enable, mask=0xFF, decimation=1)

    def _on_get_config(self):
        self.client.send_get_config()

    def _on_set_config(self):
        try:
            fw = float(self.entries["Ширина рамки, мм:"].get())
            fh = float(self.entries["Высота рамки, мм:"].get())
            base = float(self.entries["База T1-T2, мм:"].get())
            tol = float(self.entries["Допуск базы, мм:"].get())
            temp = float(self.entries["Температура, °C:"].get())
            hwd = float(self.entries["Задержка тракта, мкс:"].get())
            self.client.send_set_config(fw, fh, base, tol, temp, hwd)
            messagebox.showinfo("Успех", "Команда обновления настроек отправлена!")
        except ValueError:
            messagebox.showerror("Ошибка", "Проверьте корректность числовых значений!")

    def _on_reset_filter(self):
        self.client.send_reset_filter()

    def _periodic_update(self):
        # 1. Обновление полей телеметрии
        telem = self.client.latest_telemetry
        if telem["updated"]:
            telem["updated"] = False
            valid_str = "OK" if telem["valid"] else "INVALID"
            color = "green" if telem["valid"] else "red"
            self.lbl_fps.config(text=f"Связь активна | Кадр: {valid_str} | Время: {telem['timestamp']} мс", foreground=color)
            self.lbl_x.config(text=f"X: {telem['x']:.2f} мм")
            self.lbl_y.config(text=f"Y: {telem['y']:.2f} мм")
            yaw_deg = math.degrees(telem["yaw"])
            self.lbl_yaw.config(text=f"Yaw: {yaw_deg:.1f}°")
            self.lbl_base_err.config(text=f"Невязка базы: {telem['base_err']:.2f} мм")

            # Отрисовка на 2D карте
            xc, yc = telem["x"], telem["y"]
            half_base = 17.5
            x1 = xc - half_base * math.cos(telem["yaw"])
            y1 = yc - half_base * math.sin(telem["yaw"])
            x2 = xc + half_base * math.cos(telem["yaw"])
            y2 = yc + half_base * math.sin(telem["yaw"])

            self.probe_point.set_data([xc], [yc])
            self.probe_vector.set_data([x1, x2], [y1, y2])
            self.canvas_map.draw_idle()

        # 2. Обновление осциллограмм сигналов
        if self.stream_var.get():
            redraw = False
            if self.client.raw_updated[0]:
                self.client.raw_updated[0] = False
                for ch in range(4):
                    self.lines_t1[ch].set_ydata(self.client.raw_signals[0, ch, :])
                redraw = True

            if self.client.raw_updated[1]:
                self.client.raw_updated[1] = False
                for ch in range(4):
                    self.lines_t2[ch].set_ydata(self.client.raw_signals[1, ch, :])
                redraw = True

            if redraw:
                self.canvas_scope.draw_idle()

        # 3. Обновление значений настроек из ответа МК
        if self.client.config_received:
            self.client.config_received = False
            cfg = self.client.config_data
            self.entries["Ширина рамки, мм:"].delete(0, tk.END)
            self.entries["Ширина рамки, мм:"].insert(0, f"{cfg['frame_w']:.1f}")
            self.entries["Высота рамки, мм:"].delete(0, tk.END)
            self.entries["Высота рамки, мм:"].insert(0, f"{cfg['frame_h']:.1f}")
            self.entries["База T1-T2, мм:"].delete(0, tk.END)
            self.entries["База T1-T2, мм:"].insert(0, f"{cfg['base']:.2f}")
            self.entries["Допуск базы, мм:"].delete(0, tk.END)
            self.entries["Допуск базы, мм:"].insert(0, f"{cfg['tolerance']:.2f}")
            self.entries["Температура, °C:"].delete(0, tk.END)
            self.entries["Температура, °C:"].insert(0, f"{cfg['temp']:.1f}")
            self.entries["Задержка тракта, мкс:"].delete(0, tk.END)
            self.entries["Задержка тракта, мкс:"].insert(0, f"{cfg['hw_delay']:.2f}")

        self.after(40, self._periodic_update)

    def destroy(self):
        self.client.stop()
        super().destroy()

if __name__ == "__main__":
    app = CobaApp()
    app.mainloop()