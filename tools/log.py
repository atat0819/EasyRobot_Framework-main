import sys
import time
import math
import struct
import socket
from collections import deque
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QTextEdit, QPushButton, QSplitter, QLabel,
                             QGroupBox, QDoubleSpinBox, QComboBox, QSpinBox)
from PyQt5.QtCore import QTimer, Qt, QThread, pyqtSignal

# ==========================================
# 配置区
# ==========================================
TCP_HOST = 'localhost'
TCP_PORT = 60001       # 接收波形数据的 OpenOCD RTT 端口
PID_PORT = 60002       # 发送 PID 参数的 OpenOCD RTT 端口
MAX_POINTS = 3000      # 图表缓存点数
NUM_CHANNELS = 6

CHANNEL_NAMES = ['Yaw Target', 'Yaw Current', 'Pitch Target', 'Pitch Current', 'Yaw Output', 'Pitch Output']
CHANNEL_UNITS = ['°', '°', '°', '°', '', '']

# 接收帧格式: 头(2) + 时间戳(4) + 6个float(24) + 校验和(1)
FRAME_FMT = "<H I 6f B"
FRAME_SIZE = struct.calcsize(FRAME_FMT)

# 发送帧格式: 头(2) + 电机ID(1) + 5个float(20) + 校验和(1)
PID_FMT = "<H B 5f B"
PID_SIZE = struct.calcsize(PID_FMT)

# ==========================================
# 1. 后台数据接收线程
# ==========================================
class RTTReceiverThread(QThread):
    log_signal = pyqtSignal(str)
    freq_signal = pyqtSignal(float)

    def __init__(self, data_queue):
        super().__init__()
        self.data_queue = data_queue
        self.running = True
        self.frame_count = 0
        self.last_time = time.time()

    def run(self):
        self.log_signal.emit(f"[*] 后台线程启动，准备连接 RTT 波形端口 {TCP_PORT}...")
        
        while self.running:
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.settimeout(2.0)
                    s.connect((TCP_HOST, TCP_PORT))
                    self.log_signal.emit("[+] 成功连接到调试器波形数据流！")
                    s.settimeout(None)

                    buffer = bytearray()
                    
                    while self.running:
                        chunk = s.recv(65536)
                        if not chunk:
                            self.log_signal.emit("[-] 数据流断开，准备重连...")
                            break
                        
                        buffer.extend(chunk)

                        while len(buffer) >= FRAME_SIZE:
                            if buffer[0] == 0xA5 and buffer[1] == 0x5A:
                                frame_bytes = buffer[:FRAME_SIZE]
                                buffer = buffer[FRAME_SIZE:]
                                
                                try:
                                    unpacked = struct.unpack(FRAME_FMT, frame_bytes)
                                    tick = unpacked[1]
                                    values = unpacked[2:8]
                                    
                                    valid = True
                                    for v in values:
                                        if math.isnan(v) or math.isinf(v):
                                            valid = False
                                            break
                                    
                                    if valid:
                                        self.data_queue.append((tick / 1000.0, values))
                                    
                                    self.frame_count += 1
                                    current_time = time.time()
                                    elapsed = current_time - self.last_time
                                    if elapsed >= 1.0:
                                        freq = self.frame_count / elapsed
                                        self.freq_signal.emit(freq)
                                        self.frame_count = 0
                                        self.last_time = current_time
                                    
                                except Exception as e:
                                    pass
                            else:
                                buffer = buffer[1:]
            except ConnectionRefusedError:
                time.sleep(2)
            except Exception as e:
                time.sleep(1)

    def stop(self):
        self.running = False
        self.wait()

# ==========================================
# 2. 主界面 UI 类 (融合了 PID 面板与高性能绘图)
# ==========================================
class EasyRobotDashboard(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("EasyRobot RTT Dashboard - Pro Tuning")
        self.resize(1400, 900)

        self.data_queue = deque()
        
        # [高性能渲染] 使用大容量 Numpy 数组作为环形缓冲区
        self.capacity = MAX_POINTS 
        self.time_data = np.zeros(self.capacity)
        self.var_data = np.zeros((NUM_CHANNELS, self.capacity))
        self.write_ptr = 0        
        self.total_points = 0     

        self.init_ui()
        
        self.recv_thread = RTTReceiverThread(self.data_queue)
        self.recv_thread.log_signal.connect(self.append_log)
        self.recv_thread.freq_signal.connect(self.update_freq)
        self.recv_thread.start()

        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self.update_plot)
        self.ui_timer.start(30) # 30ms 刷新率，保证界面极其流畅

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        # 状态栏
        status_layout = QHBoxLayout()
        self.freq_label = QLabel("刷新率: -- Hz")
        self.freq_label.setStyleSheet("color: #4EC9B0; font-size: 14px; font-weight: bold; padding: 5px;")
        status_layout.addWidget(self.freq_label)
        status_layout.addStretch()
        main_layout.addLayout(status_layout)

        # =====================================
        # 你的杰作：PID 调参面板
        # =====================================
        pid_group = QGroupBox("PID 参数调整")
        pid_group.setStyleSheet("QGroupBox { color: #4EC9B0; font-weight: bold; font-size: 13px; }")
        pid_layout = QHBoxLayout(pid_group)
        
        motor_label = QLabel("电机:")
        self.motor_combo = QComboBox()
        self.motor_combo.addItems(["Yaw (0)", "Pitch (1)"])
        self.motor_combo.setStyleSheet("background-color: #2D2D2D; color: #D4D4D4;")
        pid_layout.addWidget(motor_label)
        pid_layout.addWidget(self.motor_combo)
        
        kp_label = QLabel("Kp:")
        self.kp_spin = QDoubleSpinBox()
        self.kp_spin.setRange(0.0, 100.0)
        self.kp_spin.setSingleStep(0.1)
        self.kp_spin.setValue(1.0)
        self.kp_spin.setStyleSheet("background-color: #2D2D2D; color: #D4D4D4;")
        pid_layout.addWidget(kp_label)
        pid_layout.addWidget(self.kp_spin)
        
        ki_label = QLabel("Ki:")
        self.ki_spin = QDoubleSpinBox()
        self.ki_spin.setRange(0.0, 100.0)
        self.ki_spin.setSingleStep(0.1)
        self.ki_spin.setValue(0.0)
        self.ki_spin.setStyleSheet("background-color: #2D2D2D; color: #D4D4D4;")
        pid_layout.addWidget(ki_label)
        pid_layout.addWidget(self.ki_spin)
        
        kd_label = QLabel("Kd:")
        self.kd_spin = QDoubleSpinBox()
        self.kd_spin.setRange(0.0, 100.0)
        self.kd_spin.setSingleStep(0.1)
        self.kd_spin.setValue(0.0)
        self.kd_spin.setStyleSheet("background-color: #2D2D2D; color: #D4D4D4;")
        pid_layout.addWidget(kd_label)
        pid_layout.addWidget(self.kd_spin)
        
        outmax_label = QLabel("OutMax:")
        self.outmax_spin = QSpinBox()
        self.outmax_spin.setRange(0, 30000)
        self.outmax_spin.setSingleStep(100)
        self.outmax_spin.setValue(10000)
        self.outmax_spin.setStyleSheet("background-color: #2D2D2D; color: #D4D4D4;")
        pid_layout.addWidget(outmax_label)
        pid_layout.addWidget(self.outmax_spin)
        
        intmax_label = QLabel("IntMax:")
        self.intmax_spin = QDoubleSpinBox()
        self.intmax_spin.setRange(0.0, 10000.0)
        self.intmax_spin.setSingleStep(100.0)
        self.intmax_spin.setValue(1000.0)
        self.intmax_spin.setStyleSheet("background-color: #2D2D2D; color: #D4D4D4;")
        pid_layout.addWidget(intmax_label)
        pid_layout.addWidget(self.intmax_spin)
        
        self.btn_send_pid = QPushButton("发送 PID 参数")
        self.btn_send_pid.clicked.connect(self.send_pid_params)
        self.btn_send_pid.setStyleSheet("background-color: #0E639C; color: white; font-weight: bold; padding: 5px;")
        pid_layout.addWidget(self.btn_send_pid)
        
        main_layout.addWidget(pid_group)

        # =====================================
        # 图表与日志区域
        # =====================================
        splitter = QSplitter(Qt.Vertical)
        main_layout.addWidget(splitter)

        pg.setConfigOption('background', '#1E1E1E')
        pg.setConfigOption('foreground', '#D4D4D4')
        pg.setConfigOptions(antialias=True)

        self.plot_widget = pg.PlotWidget(title="电机实时波形 (附带误差曲线)")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.setLabel('left', 'Value')
        self.plot_widget.setLabel('bottom', 'Time (MCU)', units='s')
        self.plot_widget.addLegend()

        colors = ['#569CD6', '#4EC9B0', '#CE9178', '#DCDCAA', '#C586C0', '#F44747']
        self.curves = []
        for i in range(NUM_CHANNELS):
            curve = self.plot_widget.plot(pen=pg.mkPen(colors[i], width=2), 
                                          name=f'{CHANNEL_NAMES[i]} ({CHANNEL_UNITS[i]})' if CHANNEL_UNITS[i] else CHANNEL_NAMES[i])
            self.curves.append(curve)

        # 误差曲线
        self.yaw_error_curve = self.plot_widget.plot(pen=pg.mkPen('#FF5555', width=1.5, style=Qt.DashLine), name='Yaw Error (x10)')
        self.pitch_error_curve = self.plot_widget.plot(pen=pg.mkPen('#FFFF55', width=1.5, style=Qt.DashLine), name='Pitch Error (x10)')

        # 十字光标
        self.vLine = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen('y', style=Qt.DashLine, alpha=0.8))
        self.hLine = pg.InfiniteLine(angle=0, movable=False, pen=pg.mkPen('y', style=Qt.DashLine, alpha=0.8))
        self.plot_widget.addItem(self.vLine, ignoreBounds=True)
        self.plot_widget.addItem(self.hLine, ignoreBounds=True)
        
        self.cursor_label = pg.TextItem(text="", color="y", anchor=(0, 1), fill=pg.mkBrush(0, 0, 0, 150))
        self.plot_widget.addItem(self.cursor_label)
        self.proxy = pg.SignalProxy(self.plot_widget.scene().sigMouseMoved, rateLimit=60, slot=self.mouse_moved)
        splitter.addWidget(self.plot_widget)

        # 日志区域
        log_container = QWidget()
        log_layout = QVBoxLayout(log_container)
        log_layout.setContentsMargins(0, 0, 0, 0)

        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setStyleSheet("background-color: #1E1E1E; color: #D4D4D4; font-family: Consolas;")
        
        btn_layout = QHBoxLayout()
        self.btn_pause = QPushButton("暂停绘图并测量")
        self.btn_pause.setCheckable(True)
        self.btn_pause.setStyleSheet("QPushButton:checked { background-color: #CE9178; color: white; }")
        btn_layout.addWidget(self.btn_pause)
        btn_layout.addStretch()

        log_layout.addLayout(btn_layout)
        log_layout.addWidget(self.log_text)
        splitter.addWidget(log_container)
        splitter.setSizes([700, 200])

    # =====================================
    # 功能函数区
    # =====================================
    def send_pid_params(self):
        motor_id = self.motor_combo.currentIndex()
        kp = self.kp_spin.value()
        ki = self.ki_spin.value()
        kd = self.kd_spin.value()
        output_max = float(self.outmax_spin.value())
        integral_max = self.intmax_spin.value()
        
        try:
            # 你的打包逻辑
            packet_without_checksum = struct.pack("<H B 5f", 0x5BB5, motor_id, kp, ki, kd, output_max, integral_max)
            checksum = 0
            for i in range(2, len(packet_without_checksum)):
                checksum = (checksum + packet_without_checksum[i]) & 0xFF
            packet = packet_without_checksum + struct.pack("<B", checksum)
            
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(1.0)
                s.connect((TCP_HOST, PID_PORT))
                s.send(packet)
                self.log_text.append(f"[PID] 成功发送到电机 {motor_id} 端口 {PID_PORT}: Kp={kp:.2f}, Ki={ki:.2f}, Kd={kd:.2f}")
        except Exception as e:
            self.log_text.append(f"[PID] 发送失败: {e} (请检查 RTT 通道 2 是否激活)")

    def mouse_moved(self, evt):
        pos = evt[0]
        if self.plot_widget.sceneBoundingRect().contains(pos):
            mousePoint = self.plot_widget.plotItem.vb.mapSceneToView(pos)
            
            if self.btn_pause.isChecked() and self.total_points > 0:
                self.vLine.setPos(mousePoint.x())
                self.hLine.setPos(mousePoint.y())
                
                valid_len = min(self.total_points, self.capacity)
                if self.total_points < self.capacity:
                    search_t = self.time_data[:self.write_ptr]
                else:
                    search_t = np.concatenate((self.time_data[self.write_ptr:], self.time_data[:self.write_ptr]))
                
                idx = (np.abs(search_t - mousePoint.x())).argmin()
                real_idx = (self.write_ptr - valid_len + idx) % self.capacity
                
                t_val = self.time_data[real_idx]
                yaw_t, yaw_c = self.var_data[0][real_idx], self.var_data[1][real_idx]
                pitch_t, pitch_c = self.var_data[2][real_idx], self.var_data[3][real_idx]
                
                # 假设角度单位为度，计算带过零处理的真实物理误差 (-180 到 180)
                # 假设编码器一圈是 8192
                y_err = (yaw_t - yaw_c + 4096) % 8192 - 4096
                p_err = (pitch_t - pitch_c + 4096) % 8192 - 4096
                
                info_text = (f"时间: {t_val:.3f}s\n"
                             f"当前光标Y: {mousePoint.y():.1f}\n"
                             f"--- Yaw ---\n"
                             f"目标: {yaw_t:.1f} | 实际: {yaw_c:.1f}\n"
                             f"物理误差: {y_err:.2f}°\n"
                             f"--- Pitch ---\n"
                             f"目标: {pitch_t:.1f} | 实际: {pitch_c:.1f}\n"
                             f"物理误差: {p_err:.2f}°")
                self.cursor_label.setText(info_text)
                self.cursor_label.setPos(mousePoint.x(), mousePoint.y())
                self.vLine.show()
                self.hLine.show()
                self.cursor_label.show()
            else:
                self.vLine.hide()
                self.hLine.hide()
                self.cursor_label.hide()

    def update_plot(self):
        if self.btn_pause.isChecked() or not self.data_queue:
            return

        new_data_count = len(self.data_queue)
        if new_data_count == 0: return

        if new_data_count > self.capacity:
            for _ in range(new_data_count - self.capacity):
                self.data_queue.popleft()
            new_data_count = self.capacity

        for _ in range(new_data_count):
            t, values = self.data_queue.popleft()
            self.time_data[self.write_ptr] = t
            for ch in range(NUM_CHANNELS):
                self.var_data[ch, self.write_ptr] = values[ch]
            self.write_ptr = (self.write_ptr + 1) % self.capacity
            self.total_points += 1

        if self.total_points < self.capacity:
            plot_t = self.time_data[:self.write_ptr]
            plot_v = self.var_data[:, :self.write_ptr]
        else:
            plot_t = np.concatenate((self.time_data[self.write_ptr:], self.time_data[:self.write_ptr]))
            plot_v = np.concatenate((self.var_data[:, self.write_ptr:], self.var_data[:, :self.write_ptr]), axis=1)

        for ch in range(NUM_CHANNELS):
            self.curves[ch].setData(plot_t, plot_v[ch])

        # 误差曲线: 放大 10 倍并在前端显示，带角度过零处理
        yaw_err = ((plot_v[0] - plot_v[1] + 4096) % 8192 - 4096) * 10
        pitch_err = ((plot_v[2] - plot_v[3] + 4096) % 8192 - 4096) * 10
        self.yaw_error_curve.setData(plot_t, yaw_err)
        self.pitch_error_curve.setData(plot_t, pitch_err)

    def update_freq(self, freq):
        self.freq_label.setText(f"刷新率: {freq:.1f} Hz")

    def append_log(self, text):
        self.log_text.append(f"> {text}")
        self.log_text.verticalScrollBar().setValue(self.log_text.verticalScrollBar().maximum())

    def closeEvent(self, event):
        self.recv_thread.stop()
        event.accept()

if __name__ == '__main__':
    import os
    os.environ["PYQTGRAPH_QT_LIB"] = "PyQt5"
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    
    main_win = EasyRobotDashboard()
    main_win.show()
    sys.exit(app.exec_())