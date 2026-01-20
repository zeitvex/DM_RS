import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial.tools.list_ports
import threading
import time
import struct
import math
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib import rcParams

# 设置 matplotlib 字体以支持中文
rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'Arial']
rcParams['axes.unicode_minus'] = False

from gui_backend import GuiBackend
from gui_utils import PARAMETER_TABLE, ParamType, Access

class RobStrideGui:
    def __init__(self, root):
        self.root = root
        self.root.title("RobStride 电机控制上位机")
        self.root.geometry("1200x800")
        
        self.backend = None
        self.connected = False
        self.monitoring = False
        self.plotting = False
        
        self.selected_motor_id = 127
        
        # 示波器数据
        self.plot_data = {
            'time': deque(maxlen=1000),
            'pos': deque(maxlen=1000),
            'vel': deque(maxlen=1000),
            'torque': deque(maxlen=1000),
            'temp': deque(maxlen=1000),
            'iq': deque(maxlen=1000)
        }
        self.start_time = 0
        
        self._init_ui()
        self.update_loop()
        
    def _init_ui(self):
        # 顶部区域: 连接设置
        conn_frame = ttk.LabelFrame(self.root, text="连接设置")
        conn_frame.pack(fill="x", padx=5, pady=5)
        
        ttk.Label(conn_frame, text="端口:").pack(side="left", padx=5)
        self.port_combo = ttk.Combobox(conn_frame, width=10)
        self.port_combo.pack(side="left", padx=5)
        self.refresh_ports()
        
        ttk.Button(conn_frame, text="刷新", command=self.refresh_ports).pack(side="left", padx=5)
        
        self.conn_btn = ttk.Button(conn_frame, text="连接", command=self.toggle_connection)
        self.conn_btn.pack(side="left", padx=5)
        
        ttk.Label(conn_frame, text="电机 ID:").pack(side="left", padx=15)
        self.motor_id_entry = ttk.Entry(conn_frame, width=5)
        self.motor_id_entry.insert(0, "127")
        self.motor_id_entry.pack(side="left", padx=5)
        
        ttk.Button(conn_frame, text="添加/选择电机", command=self.add_motor).pack(side="left", padx=5)
        ttk.Button(conn_frame, text="扫描电机", command=self.scan_motors_ui).pack(side="left", padx=5)
        
        # 状态栏
        self.status_var = tk.StringVar(value="未连接")
        self.status_bar = ttk.Label(self.root, textvariable=self.status_var, relief="sunken")
        self.status_bar.pack(side="bottom", fill="x")
        
        # 主选项卡
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill="both", expand=True, padx=5, pady=5)
        
        self._init_device_tab()
        self._init_param_tab()
        self._init_control_tab()
        self._init_analysis_tab()
        self._init_help_tab()
        
    def _init_device_tab(self):
        frame = ttk.Frame(self.notebook)
        self.notebook.add(frame, text="设备配置")
        
        # 基本设置
        lf = ttk.LabelFrame(frame, text="基本设置")
        lf.pack(fill="x", padx=10, pady=10)
        
        ttk.Button(lf, text="设置零位", command=self.set_zero).pack(side="left", padx=10, pady=10)
        # ttk.Button(lf, text="编码器标定", command=self.calibrate_encoder).pack(side="left", padx=10, pady=10) # 移除，文档未提及专用标定指令
        ttk.Button(lf, text="修改 ID", command=self.change_id).pack(side="left", padx=10, pady=10)
        
        # 固件
        lf2 = ttk.LabelFrame(frame, text="固件管理")
        lf2.pack(fill="x", padx=10, pady=10)
        
        ttk.Button(lf2, text="清除警告", command=self.clear_warnings).pack(side="left", padx=10, pady=10)
        
    def _init_param_tab(self):
        frame = ttk.Frame(self.notebook)
        self.notebook.add(frame, text="参数表")
        
        toolbar = ttk.Frame(frame)
        toolbar.pack(fill="x", padx=5, pady=5)
        
        ttk.Button(toolbar, text="读取所有", command=self.read_all_params).pack(side="left", padx=5)
        ttk.Button(toolbar, text="保存至 EEPROM", command=self.save_params).pack(side="left", padx=5)
        
        # 参数列表
        columns = ("ID", "名称", "当前值", "类型", "权限", "描述")
        self.param_tree = ttk.Treeview(frame, columns=columns, show="headings")
        for col in columns:
            self.param_tree.heading(col, text=col)
            self.param_tree.column(col, width=100)
        self.param_tree.column("描述", width=300)
        
        self.param_tree.pack(fill="both", expand=True, padx=5, pady=5)
        self.param_tree.bind("<Double-1>", self.on_param_double_click)
        
        # 滚动条
        sb = ttk.Scrollbar(frame, orient="vertical", command=self.param_tree.yview)
        sb.place(relx=1.0, rely=0.0, relheight=1.0, anchor="ne")
        self.param_tree.configure(yscrollcommand=sb.set)
        
        # 填充表格
        for idx, info in sorted(PARAMETER_TABLE.items()):
            name, p_type, access, min_v, max_v, desc = info
            self.param_tree.insert("", "end", iid=str(idx), values=(f"0x{idx:04X}", name, "", p_type, access, desc))
            
    def _init_control_tab(self):
        frame = ttk.Frame(self.notebook)
        self.notebook.add(frame, text="运动控制")
        
        # 左侧: 控制面板
        ctrl_panel = ttk.Frame(frame, width=400)
        ctrl_panel.pack(side="left", fill="y", padx=10, pady=10)
        
        # 使能开关
        self.enable_var = tk.BooleanVar(value=False)
        self.enable_chk = ttk.Checkbutton(ctrl_panel, text="使能电机", variable=self.enable_var, command=self.toggle_enable)
        self.enable_chk.pack(pady=10)
        
        # 模式选择
        ttk.Label(ctrl_panel, text="控制模式:").pack(pady=5)
        self.mode_var = tk.StringVar(value="MIT")
        modes = ["MIT", "位置模式 (CSP)", "速度模式", "电流模式", "回零模式"]
        self.mode_combo = ttk.Combobox(ctrl_panel, textvariable=self.mode_var, values=modes)
        self.mode_combo.pack(pady=5)
        self.mode_combo.bind("<<ComboboxSelected>>", self.update_control_ui)
        
        # 滑块区域
        self.sliders_frame = ttk.LabelFrame(ctrl_panel, text="控制参数")
        self.sliders_frame.pack(fill="x", pady=10)
        
        self.ctrl_entries = {}
        
        # 右侧: 状态显示
        status_panel = ttk.LabelFrame(frame, text="实时状态")
        status_panel.pack(side="right", fill="both", expand=True, padx=10, pady=10)
        
        self.status_labels = {}
        fields = ["位置 (rad)", "速度 (rad/s)", "转矩 (Nm)", "温度 (C)"]
        for f in fields:
            row = ttk.Frame(status_panel)
            row.pack(fill="x", pady=5)
            ttk.Label(row, text=f).pack(side="left")
            lbl = ttk.Label(row, text="0.00")
            lbl.pack(side="right")
            self.status_labels[f] = lbl
            
        self.create_mit_controls() # 默认显示 MIT 模式
            
    def create_mit_controls(self):
        for widget in self.sliders_frame.winfo_children():
            widget.destroy()
        self.ctrl_entries.clear()
        
        params = [
            ("位置 (Pos)", -12.5, 12.5, 0.0),
            ("速度 (Vel)", -50.0, 50.0, 0.0),
            ("位置增益 (Kp)", 0.0, 500.0, 0.0),
            ("速度增益 (Kd)", 0.0, 5.0, 0.0),
            ("前馈力矩 (Torque)", -10.0, 10.0, 0.0)
        ]
        
        for name, min_v, max_v, def_v in params:
            f = ttk.Frame(self.sliders_frame)
            f.pack(fill="x", pady=2)
            ttk.Label(f, text=name).pack(side="left")
            val_var = tk.DoubleVar(value=def_v)
            entry = ttk.Entry(f, textvariable=val_var, width=8)
            entry.pack(side="right")
            scale = ttk.Scale(f, from_=min_v, to=max_v, variable=val_var, orient="horizontal")
            scale.pack(side="right", fill="x", expand=True, padx=5)
            # 存储原始键名以便逻辑调用
            key_map = {
                "位置 (Pos)": "Position",
                "速度 (Vel)": "Velocity",
                "位置增益 (Kp)": "Kp",
                "速度增益 (Kd)": "Kd",
                "前馈力矩 (Torque)": "Torque"
            }
            self.ctrl_entries[key_map[name]] = val_var
            
    def update_control_ui(self, event=None):
        mode = self.mode_var.get()
        for widget in self.sliders_frame.winfo_children():
            widget.destroy()
        self.ctrl_entries.clear()
        
        if mode == "MIT":
            self.create_mit_controls()
        elif mode == "位置模式 (CSP)":
            self._add_ctrl("目标位置", "Target Pos", -12.5, 12.5, 0.0)
            self._add_ctrl("位置增益 (Kp)", "Kp", 0, 500, 50.0)
            self._add_ctrl("速度增益 (Kd)", "Kd", 0, 10, 1.0)
        elif mode == "速度模式":
            self._add_ctrl("目标速度", "Target Vel", -50, 50, 0.0)
            self._add_ctrl("速度增益 (Kd)", "Kd", 0, 10, 1.0)
        elif mode == "电流模式":
            self._add_ctrl("目标转矩", "Target Torque", -10, 10, 0.0)
            
    def _add_ctrl(self, label_name, key_name, min_v, max_v, def_v):
        f = ttk.Frame(self.sliders_frame)
        f.pack(fill="x", pady=2)
        ttk.Label(f, text=label_name).pack(side="left")
        val_var = tk.DoubleVar(value=def_v)
        entry = ttk.Entry(f, textvariable=val_var, width=8)
        entry.pack(side="right")
        scale = ttk.Scale(f, from_=min_v, to=max_v, variable=val_var, orient="horizontal")
        scale.pack(side="right", fill="x", expand=True, padx=5)
        self.ctrl_entries[key_name] = val_var

    def _init_analysis_tab(self):
        frame = ttk.Frame(self.notebook)
        self.notebook.add(frame, text="数据分析")
        
        ctrl = ttk.Frame(frame)
        ctrl.pack(fill="x", padx=5, pady=5)
        
        self.plot_chk_vars = {}
        # 中文标签映射
        labels = {'pos': '位置', 'vel': '速度', 'torque': '转矩', 'temp': '温度'}
        for key, label in labels.items():
            var = tk.BooleanVar(value=True)
            ttk.Checkbutton(ctrl, text=label, variable=var).pack(side="left", padx=5)
            self.plot_chk_vars[key] = var
            
        self.plot_btn = ttk.Button(ctrl, text="开始绘图", command=self.toggle_plotting)
        self.plot_btn.pack(side="left", padx=10)
        
        ttk.Button(ctrl, text="导出数据", command=self.export_data).pack(side="left", padx=5)
        
        # 绘图区域
        self.fig = Figure(figsize=(5, 4), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=frame)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        
    def _init_help_tab(self):
        frame = ttk.Frame(self.notebook)
        self.notebook.add(frame, text="帮助")
        
        txt = tk.Text(frame, wrap="word")
        txt.pack(fill="both", expand=True)
        txt.insert("1.0", "RobStride 电机控制上位机\n\n详细说明请参考《功能要求.md》。")
        txt.config(state="disabled")

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)
            
    def toggle_connection(self):
        if not self.connected:
            port = self.port_combo.get()
            if not port: return
            try:
                self.backend = GuiBackend(port)
                self.backend.connect()
                self.connected = True
                self.conn_btn.config(text="断开连接")
                self.status_var.set(f"已连接到 {port}")
                self.add_motor() # 添加默认电机
            except Exception as e:
                messagebox.showerror("错误", str(e))
        else:
            if self.backend:
                self.backend.disconnect()
            self.connected = False
            self.conn_btn.config(text="连接")
            self.status_var.set("未连接")
            
    def add_motor(self):
        if not self.connected: return
        try:
            mid = int(self.motor_id_entry.get())
            
            # 验证电机是否存在 (简单 Ping)
            # 我们利用 scan_motors 扫描单个 ID 或者发送一个查询
            # 这里为了简单，我们假设用户输入正确，或者可以在添加后检查状态
            # 用户要求: "选定时判断是否有效"
            
            # 尝试读取一次状态或参数来验证
            # 这里我们简单发送一个获取状态的指令，看是否有反馈
            # 但由于 GUI 是异步更新的，我们可能无法立即知道。
            # 我们可以调用 scan_motors 扫描该 ID
            
            print(f"正在验证电机 ID {mid}...")
            found = self.backend.scan_motors(timeout=0.2) # 快速扫描
            if mid not in found:
                if not messagebox.askyesno("警告", f"未检测到电机 ID {mid} 的响应。\n是否仍要添加？"):
                    return
            
            self.selected_motor_id = mid
            self.backend.add_motor(f"motor_{mid}", mid, "rs-06")
            messagebox.showinfo("提示", f"已添加电机 ID {mid}")
        except ValueError:
            messagebox.showerror("错误", "无效的电机 ID")

    def scan_motors_ui(self):
        if not self.connected:
            messagebox.showwarning("提示", "请先连接串口")
            return
            
        self.status_var.set("正在扫描电机...")
        self.root.update()
        
        ids = self.backend.scan_motors(timeout=0.5)
        
        self.status_var.set(f"扫描完成，发现 {len(ids)} 个电机")
        
        if ids:
            msg = "发现以下电机 ID:\n" + ", ".join(map(str, ids))
            msg += "\n\n是否将第一个 ID 填入输入框？"
            if messagebox.askyesno("扫描结果", msg):
                self.motor_id_entry.delete(0, tk.END)
                self.motor_id_entry.insert(0, str(ids[0]))
                self.add_motor() # 自动添加
        else:
            messagebox.showinfo("扫描结果", "未发现电机")
            
    def update_loop(self):
        if self.connected and self.backend:
            # 处理 CAN 消息
            self.backend.process_messages()
            
            # 更新 UI 电机状态
            motor = self.backend.motors_by_id.get(self.selected_motor_id)
            if motor:
                # 更新状态标签
                self.status_labels["位置 (rad)"].config(text=f"{motor.state.position:.3f}")
                self.status_labels["速度 (rad/s)"].config(text=f"{motor.state.velocity:.3f}")
                self.status_labels["转矩 (Nm)"].config(text=f"{motor.state.torque:.3f}")
                self.status_labels["温度 (C)"].config(text=f"{motor.state.temperature:.1f}")
                
                # 更新绘图数据
                if self.plotting:
                    t = time.time() - self.start_time
                    self.plot_data['time'].append(t)
                    self.plot_data['pos'].append(motor.state.position)
                    self.plot_data['vel'].append(motor.state.velocity)
                    self.plot_data['torque'].append(motor.state.torque)
                    self.plot_data['temp'].append(motor.state.temperature)
                    
                    if len(self.plot_data['time']) % 10 == 0: # 每 10 个采样点刷新一次绘图
                        self.update_plot()
                        
            # 更新参数表
            for (mid, idx), val in list(self.backend.parameter_values.items()):
                if mid == self.selected_motor_id:
                    # 更新树形视图
                    if self.param_tree.exists(str(idx)):
                        self.param_tree.set(str(idx), "当前值", str(val))
            
            # 发送控制指令
            if self.enable_var.get():
                self.send_control_command()
                
        self.root.after(20, self.update_loop)
        
    def send_control_command(self):
        if not self.connected: return
        mode = self.mode_var.get()
        vals = {k: v.get() for k, v in self.ctrl_entries.items()}
        motor_name = f"motor_{self.selected_motor_id}"
        
        if mode == "MIT":
            self.backend.control_mit(motor_name, vals["Position"], vals["Velocity"], vals["Kp"], vals["Kd"], vals["Torque"])
        elif mode == "位置模式 (CSP)":
             self.backend.control_mit(motor_name, vals["Target Pos"], 0, vals["Kp"], vals["Kd"], 0)
        elif mode == "速度模式":
             self.backend.control_mit(motor_name, 0, vals["Target Vel"], 0, vals["Kd"], 0)
        elif mode == "电流模式":
             self.backend.control_mit(motor_name, 0, 0, 0, 0, vals["Target Torque"])
        elif mode == "回零模式":
             # "回零" 意味着移动到 0 位置
             self.backend.control_mit(motor_name, 0, 0, 20, 1, 0)

    def toggle_enable(self):
        if not self.connected: return
        motor_name = f"motor_{self.selected_motor_id}"
        if self.enable_var.get():
            self.backend.enable(motor_name)
        else:
            self.backend.disable(motor_name)
            
    def read_all_params(self):
        if not self.connected: return
        for idx in PARAMETER_TABLE.keys():
            self.backend.read_parameter(self.selected_motor_id, idx)
            time.sleep(0.005) # 小延时防止拥塞
            
    def save_params(self):
        if not self.connected: return
        self.backend.save_parameters(self.selected_motor_id)
        messagebox.showinfo("提示", "参数已保存至 EEPROM")
        
    def on_param_double_click(self, event):
        item_id = self.param_tree.selection()[0]
        idx = int(item_id)
        name = self.param_tree.item(item_id, "values")[1]
        
        # 简单输入对话框
        new_val = tk.simpledialog.askfloat("编辑参数", f"请输入 {name} 的新值:")
        if new_val is not None:
            self.backend.write_parameter(self.selected_motor_id, idx, new_val)
            # 读回验证
            self.root.after(100, lambda: self.backend.read_parameter(self.selected_motor_id, idx))

    def set_zero(self):
        if not self.connected: return
        self.backend.set_zero_position(f"motor_{self.selected_motor_id}")
        
    def calibrate_encoder(self):
        # 0x2005 是机械零位偏置
        # 通常标定需要特定指令或流程
        messagebox.showinfo("提示", "标定指令已发送 (模拟)")
        
    def change_id(self):
        new_id = tk.simpledialog.askinteger("修改 ID", "请输入新 ID (0-127):")
        if new_id is not None:
            if new_id < 0 or new_id > 127:
                messagebox.showerror("错误", "ID 必须在 0-127 之间")
                return
                
            # 使用新的专用指令
            self.backend.set_can_id(self.selected_motor_id, new_id)
            messagebox.showinfo("提示", f"ID 修改指令已发送 ({self.selected_motor_id} -> {new_id})。\n请重启电机以生效。")

    def clear_warnings(self):
        if not self.connected: return
        motor_name = f"motor_{self.selected_motor_id}"
        self.backend.clear_warnings(motor_name)
        messagebox.showinfo("提示", "清除警告指令已发送")
        
    def toggle_plotting(self):
        if self.plotting:
            self.plotting = False
            self.plot_btn.config(text="开始绘图")
        else:
            self.plotting = True
            self.start_time = time.time()
            for k in self.plot_data: self.plot_data[k].clear()
            self.plot_btn.config(text="停止绘图")
            
    def update_plot(self):
        self.ax.clear()
        t = list(self.plot_data['time'])
        if self.plot_chk_vars['pos'].get():
            self.ax.plot(t, list(self.plot_data['pos']), label='位置')
        if self.plot_chk_vars['vel'].get():
            self.ax.plot(t, list(self.plot_data['vel']), label='速度')
        if self.plot_chk_vars['torque'].get():
            self.ax.plot(t, list(self.plot_data['torque']), label='转矩')
        if self.plot_chk_vars['temp'].get():
            self.ax.plot(t, list(self.plot_data['temp']), label='温度')
        self.ax.legend(prop={'family': ['SimHei', 'Microsoft YaHei', 'Arial'], 'size': 8})
        self.canvas.draw()

    def export_data(self):
        f = filedialog.asksaveasfilename(defaultextension=".csv")
        if f:
            with open(f, "w") as file:
                file.write("Time,Pos,Vel,Torque,Temp\n")
                for i in range(len(self.plot_data['time'])):
                    file.write(f"{self.plot_data['time'][i]},{self.plot_data['pos'][i]},{self.plot_data['vel'][i]},{self.plot_data['torque'][i]},{self.plot_data['temp'][i]}\n")

import tkinter.simpledialog

if __name__ == "__main__":
    root = tk.Tk()
    app = RobStrideGui(root)
    root.mainloop()
