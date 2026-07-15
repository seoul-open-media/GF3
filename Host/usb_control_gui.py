#!/usr/bin/env python3
import threading
import time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox

import serial
import serial.tools.list_ports

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure


MOTOR_COLORS = {
    1: "#d62828",
    2: "#f77f00",
    3: "#fcbf49",
    4: "#2a9d8f",
    5: "#277da1",
    6: "#6a4c93",
}

TEMP_WARN_C = 60.0
TEMP_CRIT_C = 70.0
TORQUE_WARN_ABS = 4.0
TORQUE_CRIT_ABS = 8.0

POSITION_Y_MIN = -0.35
POSITION_Y_MAX = 0.35
TEMP_Y_MIN = 0.0
TEMP_Y_MAX = 95.0
# Use a tighter fixed torque range so small changes are visible.
TORQUE_Y_MIN = -2.0
TORQUE_Y_MAX = 2.0

FAULT_CODE_MAP = {
    0: "ok",
    1: "dma stream transfer error",
    2: "dma stream fifo error",
    3: "uart overrun",
    4: "uart framing",
    5: "uart noise",
    6: "uart buffer overrun",
    7: "uart parity",
    32: "calibration fault",
    33: "motor driver fault",
    34: "over voltage",
    35: "encoder fault",
    36: "motor not configured",
    37: "pwm cycle overrun",
    38: "over temperature",
    39: "outside configured position limit",
    40: "under voltage",
    41: "config changed while active",
    42: "theta invalid (commutation encoder)",
    43: "position invalid (output encoder)",
    44: "driver enable fault",
    45: "stop position deprecated",
    46: "timing violation",
    47: "bemf feedforward without accel limit",
    48: "invalid limits",
    49: "position control error",
    50: "velocity control error",
    96: "limit: servo.max_velocity",
    97: "limit: servo.max_power_W",
    98: "limit: max system voltage",
    99: "limit: servo.max_current_A",
    100: "limit: servo.fault_temperature",
    101: "limit: servo.motor_fault_temperature",
    102: "limit: commanded max torque",
    103: "limit: servopos bounds",
    104: "limit: flux braking",
    105: "limit: field weakening",
}


def fault_is_limit(code: int) -> bool:
    return 96 <= code <= 105


class GF3UsbControlGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("GF3 USB Wired Control")
        self.root.geometry("1680x920")

        self.serial_port = None
        self.reader_thread = None
        self.reader_running = False

        self.control_enabled = tk.BooleanVar(value=True)
        self.port_var = tk.StringVar(value="")
        self.baud_var = tk.IntVar(value=115200)
        self.status_var = tk.StringVar(value="Disconnected")
        self._updating_engage_ui = False

        self.axis_engage_vars = {
            "m1": tk.BooleanVar(value=True),
            "sh_x": tk.BooleanVar(value=True),
            "sh_y": tk.BooleanVar(value=True),
            "el_x": tk.BooleanVar(value=True),
            "el_y": tk.BooleanVar(value=True),
            "m6": tk.BooleanVar(value=True),
        }
        self.master_engage_var = tk.BooleanVar(value=True)

        self.history_len = 240
        self.time_history = deque(maxlen=self.history_len)
        self.data_history = {
            motor_id: {
                "pos": deque(maxlen=self.history_len),
                "temp": deque(maxlen=self.history_len),
                "fet_temp": deque(maxlen=self.history_len),
                "vel": deque(maxlen=self.history_len),
                "torque": deque(maxlen=self.history_len),
            }
            for motor_id in range(1, 7)
        }
        self.latest = {}
        self.detail_plots = {}
        self.row_graph_hosts = {}
        self.graph_canvases = []
        self._plot_canvas_cursor = 0
        self.last_stat_rx = 0.0
        self.last_tx_error = ""
        self.last_tx_error_time = 0.0
        self.debug_console_enabled = True
        self.tx_ctrl_count = 0
        self.tx_other_count = 0
        self.rx_stat_count = 0
        self.rx_other_count = 0
        self.last_rx_other_line = ""

        self.timeline_keyframes = []
        self.timeline_playing = False
        self.timeline_paused = False
        self.timeline_start_wall = 0.0
        self.timeline_elapsed_at_pause = 0.0
        self.timeline_loop_var = tk.BooleanVar(value=False)
        self.timeline_time_var = tk.DoubleVar(value=0.0)
        self.timeline_status_var = tk.StringVar(value="Timeline: idle")
        self.timeline_scrub_var = tk.DoubleVar(value=0.0)
        self.timeline_window = None
        self.timeline_listbox = None
        self.timeline_scrub_scale = None
        self._timeline_scrub_internal_update = False
        self.timeline_drag_from_idx = None
        self.timeline_drag_target_idx = None

        self._build_ui()
        self._refresh_ports()

        self.last_send = 0.0
        self.last_enable_refresh = 0.0
        self._control_dirty = True
        self.root.after(30, self._control_tick)
        self.root.after(200, self._status_tick)
        self.root.after(1000, self._debug_tick)
        self.root.after(500, self._plot_tick)
        self.root.after(700, self._fault_tick)

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Port").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=4)

        ttk.Label(top, text="Baud").pack(side=tk.LEFT, padx=(12, 0))
        ttk.Entry(top, textvariable=self.baud_var, width=8).pack(side=tk.LEFT, padx=4)

        self.connect_btn = ttk.Button(top, text="Connect", command=self._toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=8)

        ttk.Checkbutton(top, text="Enable Control Stream", variable=self.control_enabled).pack(side=tk.LEFT, padx=8)
        ttk.Label(top, textvariable=self.status_var, foreground="#1d3557").pack(side=tk.LEFT, padx=14)

        content = ttk.Frame(self.root, padding=8)
        content.pack(fill=tk.BOTH, expand=True)

        table = ttk.LabelFrame(content, text="Motor Rows: Control + Graph", padding=8)
        table.pack(fill=tk.X, pady=(0, 6))

        self._build_controls(table)
        self._build_graphs(table)

        status_box = ttk.Frame(content)
        status_box.pack(fill=tk.BOTH, expand=True)

        self.fault_text = tk.Text(status_box, height=16, width=58)
        self.fault_text.pack(fill=tk.BOTH, expand=True, pady=4)
        self.fault_text.tag_configure("title", foreground="#1d3557")
        self.fault_text.tag_configure("ok", foreground="#2a9d8f")
        self.fault_text.tag_configure("warn", foreground="#f4a261")
        self.fault_text.tag_configure("crit", foreground="#d62828")
        self.fault_text.tag_configure("fault", foreground="#7b2cbf")
        self.fault_text.tag_configure("muted", foreground="#6c757d")

        legend = ttk.Label(
            status_box,
            text=(
                "Thresholds: TEMP warn>=60C, crit>=70C | "
                "|TORQUE| warn>=4.0, crit>=8.0"
            ),
        )
        legend.pack(fill=tk.X, pady=(0, 4))

    def _build_controls(self, parent: ttk.Frame) -> None:
        self.slider_vars = {
            "m1_pos_deg": tk.DoubleVar(value=0.0),
            "m1_vel": tk.DoubleVar(value=1.5),
            "sh_x_deg": tk.DoubleVar(value=0.0),
            "sh_y_deg": tk.DoubleVar(value=0.0),
            "sh_vel": tk.DoubleVar(value=2.0),
            "el_x_deg": tk.DoubleVar(value=0.0),
            "el_y_deg": tk.DoubleVar(value=20.0),
            "el_vel": tk.DoubleVar(value=3.0),
            "m6_pos_deg": tk.DoubleVar(value=0.0),
            "m6_vel": tk.DoubleVar(value=1.5),
        }

        controls = ttk.Frame(parent)
        controls.pack(fill=tk.X, pady=2)
        controls.grid_columnconfigure(7, weight=1)

        ttk.Checkbutton(
            controls,
            text="Master Engage (All Axes)",
            variable=self.master_engage_var,
            command=self._on_master_engage_changed,
        ).grid(row=0, column=0, columnspan=8, sticky="w", pady=(0, 6))

        headers = ["Motor", "Axis", "Engage", "Position", "Velocity", "Pos", "Vel", "Graphs (Pos / Temp / Torque)"]
        for col, text in enumerate(headers):
            ttk.Label(controls, text=text).grid(row=1, column=col, sticky="w", padx=3)

        row_defs = [
            ("M1", "Z", "m1", "m1_pos_deg", -90.0, 90.0, "m1_vel", 0.1, 7.5),
            ("M2", "Shoulder X", "sh_x", "sh_x_deg", -60.0, 60.0, "sh_vel", 0.1, 5.0),
            ("M3", "Shoulder Y", "sh_y", "sh_y_deg", -60.0, 60.0, "sh_vel", 0.1, 5.0),
            ("M4", "Elbow X", "el_x", "el_x_deg", -60.0, 60.0, "el_vel", 0.32, 960.0),
            ("M5", "Elbow Y", "el_y", "el_y_deg", 0.0, 100.0, "el_vel", 0.32, 960.0),
            ("M6", "Wrist", "m6", "m6_pos_deg", -90.0, 90.0, "m6_vel", 0.1, 5.0),
        ]

        for r, (motor, axis, engage_key, pos_key, pos_lo, pos_hi, vel_key, vel_lo, vel_hi) in enumerate(row_defs, start=2):
            ttk.Label(controls, text=motor).grid(row=r, column=0, sticky="w", padx=3)
            ttk.Label(controls, text=axis).grid(row=r, column=1, sticky="w", padx=3)
            ttk.Checkbutton(
                controls,
                variable=self.axis_engage_vars[engage_key],
                command=self._on_axis_engage_changed,
            ).grid(row=r, column=2, sticky="w")

            pos_scale = tk.Scale(
                controls,
                variable=self.slider_vars[pos_key],
                from_=pos_lo,
                to=pos_hi,
                orient=tk.HORIZONTAL,
                resolution=0.1,
                length=130,
                command=self._on_control_changed,
            )
            pos_scale.grid(row=r, column=3, padx=3, sticky="w")

            vel_scale = tk.Scale(
                controls,
                variable=self.slider_vars[vel_key],
                from_=vel_lo,
                to=vel_hi,
                orient=tk.HORIZONTAL,
                resolution=0.1,
                length=130,
                command=self._on_control_changed,
            )
            vel_scale.grid(row=r, column=4, padx=3, sticky="w")

            ttk.Label(controls, textvariable=self.slider_vars[pos_key], width=8).grid(row=r, column=5, sticky="w", padx=3)
            ttk.Label(controls, textvariable=self.slider_vars[vel_key], width=8).grid(row=r, column=6, sticky="w", padx=3)

            graph_host = ttk.Frame(controls)
            graph_host.grid(row=r, column=7, sticky="ew", padx=(8, 2), pady=1)
            self.row_graph_hosts[int(motor[1:])] = graph_host

        btns = ttk.Frame(parent)
        btns.pack(fill=tk.X, pady=(6, 2))
        ttk.Button(btns, text="Center Pose", command=self._center_pose).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="USB Stop", command=self._usb_stop).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="USB Ping", command=lambda: self._send_line("USBPING")).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Timeline Editor", command=self._open_timeline_editor).pack(side=tk.LEFT, padx=10)
        ttk.Label(btns, textvariable=self.timeline_status_var, foreground="#1d3557").pack(side=tk.LEFT, padx=8)

    def _build_graphs(self, parent: ttk.Frame) -> None:
        # Per-row mini charts so each motor control row shares the same y-level as its graphs.
        self.detail_plots = {}
        self.graph_canvases = []

        for m in range(1, 7):
            c = MOTOR_COLORS[m]
            host = self.row_graph_hosts.get(m)
            if host is None:
                continue

            fig = Figure(figsize=(6.4, 1.0), dpi=100)

            ax_pos = fig.add_subplot(1, 3, 1)
            ax_temp = fig.add_subplot(1, 3, 2)
            ax_torque = fig.add_subplot(1, 3, 3)

            if m == 1:
                ax_pos.set_title("Pos", fontsize=8)
                ax_temp.set_title("Temp", fontsize=8)
                ax_torque.set_title("Torque", fontsize=8)

            ax_pos.set_xlim(0, self.history_len)
            ax_temp.set_xlim(0, self.history_len)
            ax_torque.set_xlim(0, self.history_len)

            ax_pos.set_ylim(POSITION_Y_MIN, POSITION_Y_MAX)
            ax_temp.set_ylim(TEMP_Y_MIN, TEMP_Y_MAX)
            ax_torque.set_ylim(TORQUE_Y_MIN, TORQUE_Y_MAX)

            ax_pos.set_autoscale_on(False)
            ax_temp.set_autoscale_on(False)
            ax_torque.set_autoscale_on(False)

            ax_pos.tick_params(axis="both", labelsize=7)
            ax_temp.tick_params(axis="both", labelsize=7)
            ax_torque.tick_params(axis="both", labelsize=7)

            ax_pos.set_yticks([])
            ax_temp.set_yticks([])
            ax_torque.set_yticks([])
            ax_pos.set_xticks([])
            ax_temp.set_xticks([])
            ax_torque.set_xticks([])

            ax_temp.axhline(TEMP_WARN_C, color="#f4a261", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_temp.axhline(TEMP_CRIT_C, color="#d62828", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(TORQUE_WARN_ABS, color="#f4a261", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(-TORQUE_WARN_ABS, color="#f4a261", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(TORQUE_CRIT_ABS, color="#d62828", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(-TORQUE_CRIT_ABS, color="#d62828", linestyle="--", linewidth=0.8, alpha=0.8)

            (pos_line,) = ax_pos.plot([], [], color=c, linewidth=1.0)
            (temp_line,) = ax_temp.plot([], [], color=c, linewidth=1.0)
            (fet_temp_line,) = ax_temp.plot([], [], color=c, linestyle="--", alpha=0.85, linewidth=1.0)
            (torque_line,) = ax_torque.plot([], [], color=c, linewidth=1.0)

            self.detail_plots[m] = {
                "ax_pos": ax_pos,
                "ax_temp": ax_temp,
                "ax_torque": ax_torque,
                "pos_line": pos_line,
                "temp_line": temp_line,
                "fet_temp_line": fet_temp_line,
                "torque_line": torque_line,
                "canvas": None,
            }

            fig.tight_layout(pad=0.5, w_pad=0.5)
            canvas = FigureCanvasTkAgg(fig, master=host)
            canvas.get_tk_widget().pack(fill=tk.X, expand=True)
            self.detail_plots[m]["canvas"] = canvas
            self.graph_canvases.append(canvas)

    def _refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        current = self.port_var.get()
        if ports and (not current or current not in ports):
            self.port_var.set(ports[0])

    def _toggle_connection(self) -> None:
        if self.serial_port is None:
            self._connect()
        else:
            self._disconnect()

    def _connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Port Error", "Select a serial port first")
            return

        try:
            self.serial_port = serial.Serial(port, self.baud_var.get(), timeout=0.1)
            self.status_var.set(f"Connected: {port}")
            self.connect_btn.configure(text="Disconnect")
            self.reader_running = True
            self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self.reader_thread.start()
            self._send_line("USBSTREAM 1")
            self._send_line("USBENABLE")
            self._send_engage_mask()
            self.last_send = 0.0
            self.last_enable_refresh = time.time()
            self._control_dirty = True
        except Exception as exc:
            self.serial_port = None
            messagebox.showerror("Connection Error", str(exc))

    def _disconnect(self) -> None:
        self.reader_running = False
        if self.serial_port:
            try:
                self._send_line("USBSTOP")
            except Exception:
                pass
            try:
                self.serial_port.close()
            except Exception:
                pass
        self.serial_port = None
        self.status_var.set("Disconnected")
        self.connect_btn.configure(text="Connect")
        self.last_stat_rx = 0.0

    def _send_line(self, line: str) -> bool:
        if not self.serial_port:
            return False
        try:
            self.serial_port.write((line + "\n").encode("utf-8"))
            if line.startswith("USBCTRL"):
                self.tx_ctrl_count += 1
            else:
                self.tx_other_count += 1
            return True
        except Exception as exc:
            self.last_tx_error = str(exc)
            self.last_tx_error_time = time.time()
            self.status_var.set(f"TX error: {exc}")
            return False

    def _center_pose(self) -> None:
        if self.timeline_playing:
            return
        self.slider_vars["m1_pos_deg"].set(0.0)
        self.slider_vars["sh_x_deg"].set(0.0)
        self.slider_vars["sh_y_deg"].set(0.0)
        self.slider_vars["el_x_deg"].set(0.0)
        self.slider_vars["el_y_deg"].set(20.0)
        self.slider_vars["m6_pos_deg"].set(0.0)
        self._control_dirty = True

    def _on_control_changed(self, _value: str = "") -> None:
        if self.timeline_playing:
            return
        self._control_dirty = True

    def _open_timeline_editor(self) -> None:
        if self.timeline_window is not None and self.timeline_window.winfo_exists():
            self.timeline_window.deiconify()
            self.timeline_window.lift()
            self.timeline_window.focus_force()
            self._refresh_keyframe_list()
            return

        self.timeline_window = tk.Toplevel(self.root)
        self.timeline_window.title("GF3 Timeline Editor")
        self.timeline_window.geometry("900x420")

        container = ttk.Frame(self.timeline_window, padding=8)
        container.pack(fill=tk.BOTH, expand=True)

        row1 = ttk.Frame(container)
        row1.pack(fill=tk.X)
        ttk.Label(row1, text="Time (s)").pack(side=tk.LEFT)
        ttk.Entry(row1, textvariable=self.timeline_time_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Add Current", command=self._add_keyframe_current).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Update Selected", command=self._update_selected_keyframe_current).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Delete Selected", command=self._delete_selected_keyframe).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Clear", command=self._clear_keyframes).pack(side=tk.LEFT, padx=4)

        row2 = ttk.Frame(container)
        row2.pack(fill=tk.X, pady=6)
        ttk.Button(row2, text="Play", command=self._play_timeline).pack(side=tk.LEFT, padx=4)
        ttk.Button(row2, text="Pause", command=self._pause_timeline).pack(side=tk.LEFT, padx=4)
        ttk.Button(row2, text="Stop", command=self._stop_timeline).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(row2, text="Loop", variable=self.timeline_loop_var).pack(side=tk.LEFT, padx=8)
        ttk.Button(row2, text="Apply Selected Pose", command=self._apply_selected_keyframe_pose).pack(side=tk.LEFT, padx=8)
        ttk.Button(row2, text="Set Selected Time <- Scrub", command=self._set_selected_time_from_scrub).pack(side=tk.LEFT, padx=8)
        ttk.Label(row2, textvariable=self.timeline_status_var, foreground="#1d3557").pack(side=tk.LEFT, padx=12)

        row3 = ttk.Frame(container)
        row3.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(row3, text="Scrub (s)").pack(side=tk.LEFT)
        self.timeline_scrub_scale = tk.Scale(
            row3,
            variable=self.timeline_scrub_var,
            from_=0.0,
            to=1.0,
            orient=tk.HORIZONTAL,
            resolution=0.01,
            length=560,
            command=self._on_timeline_scrub_changed,
        )
        self.timeline_scrub_scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        ttk.Label(row3, textvariable=self.timeline_scrub_var, width=8).pack(side=tk.LEFT)

        self.timeline_listbox = tk.Listbox(container, height=14)
        self.timeline_listbox.pack(fill=tk.BOTH, expand=True)
        self.timeline_listbox.bind("<<ListboxSelect>>", self._on_select_keyframe)
        self.timeline_listbox.bind("<ButtonPress-1>", self._on_timeline_drag_start)
        self.timeline_listbox.bind("<B1-Motion>", self._on_timeline_drag_motion)
        self.timeline_listbox.bind("<ButtonRelease-1>", self._on_timeline_drag_release)

        self.timeline_window.protocol("WM_DELETE_WINDOW", self._close_timeline_editor)
        self._refresh_keyframe_list()
        self._update_timeline_scrub_range()

    def _close_timeline_editor(self) -> None:
        if self.timeline_window is not None and self.timeline_window.winfo_exists():
            self.timeline_window.destroy()
        self.timeline_window = None
        self.timeline_listbox = None

    def _on_select_keyframe(self, _event=None) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            t_sel = float(self.timeline_keyframes[idx]["t"])
            self.timeline_time_var.set(t_sel)
            self._set_timeline_scrub_time(t_sel)

    def _on_timeline_drag_start(self, event) -> None:
        if self.timeline_listbox is None:
            return
        idx = self.timeline_listbox.nearest(event.y)
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_drag_from_idx = idx
            self._set_drag_insertion_guide(idx)

    def _on_timeline_drag_motion(self, event) -> None:
        if self.timeline_listbox is None:
            return
        idx = self.timeline_listbox.nearest(event.y)
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_listbox.selection_clear(0, tk.END)
            self.timeline_listbox.selection_set(idx)
            self.timeline_listbox.activate(idx)
            self._set_drag_insertion_guide(idx)

    def _on_timeline_drag_release(self, event) -> None:
        if self.timeline_listbox is None:
            self.timeline_drag_from_idx = None
            self.timeline_drag_target_idx = None
            return

        from_idx = self.timeline_drag_from_idx
        self.timeline_drag_from_idx = None
        self._clear_drag_insertion_guide()
        if from_idx is None:
            return

        to_idx = self.timeline_listbox.nearest(event.y)
        if to_idx < 0:
            to_idx = 0
        if to_idx >= len(self.timeline_keyframes):
            to_idx = len(self.timeline_keyframes) - 1

        self._reorder_keyframe(from_idx, to_idx)

    def _clear_drag_insertion_guide(self) -> None:
        if self.timeline_listbox is None:
            return
        if self.timeline_drag_target_idx is None:
            return
        try:
            self.timeline_listbox.itemconfig(self.timeline_drag_target_idx, background="", foreground="")
        except Exception:
            pass
        self.timeline_drag_target_idx = None

    def _set_drag_insertion_guide(self, idx: int) -> None:
        if self.timeline_listbox is None:
            return
        if idx == self.timeline_drag_target_idx:
            return
        self._clear_drag_insertion_guide()
        try:
            self.timeline_listbox.itemconfig(idx, background="#d9edf7", foreground="#0b3d5b")
            self.timeline_drag_target_idx = idx
        except Exception:
            self.timeline_drag_target_idx = None

    def _reorder_keyframe(self, from_idx: int, to_idx: int) -> None:
        if from_idx == to_idx:
            return
        if not (0 <= from_idx < len(self.timeline_keyframes)):
            return
        if not (0 <= to_idx < len(self.timeline_keyframes)):
            return

        # Keep the existing time grid but move poses/order by drag-and-drop.
        time_grid = [float(kf["t"]) for kf in self.timeline_keyframes]
        moved = self.timeline_keyframes.pop(from_idx)
        self.timeline_keyframes.insert(to_idx, moved)
        for i, kf in enumerate(self.timeline_keyframes):
            kf["t"] = time_grid[i]

        self._refresh_keyframe_list()
        if self.timeline_listbox is not None:
            self.timeline_listbox.selection_clear(0, tk.END)
            self.timeline_listbox.selection_set(to_idx)
            self.timeline_listbox.activate(to_idx)
        self.timeline_status_var.set(f"Timeline: moved keyframe {from_idx} -> {to_idx}")

    def _capture_pose(self) -> dict:
        return {
            "m1_pos_deg": self.slider_vars["m1_pos_deg"].get(),
            "m1_vel": self.slider_vars["m1_vel"].get(),
            "sh_x_deg": self.slider_vars["sh_x_deg"].get(),
            "sh_y_deg": self.slider_vars["sh_y_deg"].get(),
            "sh_vel": self.slider_vars["sh_vel"].get(),
            "el_x_deg": self.slider_vars["el_x_deg"].get(),
            "el_y_deg": self.slider_vars["el_y_deg"].get(),
            "el_vel": self.slider_vars["el_vel"].get(),
            "m6_pos_deg": self.slider_vars["m6_pos_deg"].get(),
            "m6_vel": self.slider_vars["m6_vel"].get(),
        }

    def _apply_pose(self, pose: dict) -> None:
        for key, value in pose.items():
            if key in self.slider_vars:
                self.slider_vars[key].set(value)
        self._control_dirty = True

    def _refresh_keyframe_list(self) -> None:
        if self.timeline_listbox is None:
            return
        self.timeline_listbox.delete(0, tk.END)
        for idx, kf in enumerate(self.timeline_keyframes):
            self.timeline_listbox.insert(
                tk.END,
                f"{idx:02d}  t={kf['t']:.2f}s  m1={kf['pose']['m1_pos_deg']:+.1f} sh=({kf['pose']['sh_x_deg']:+.1f},{kf['pose']['sh_y_deg']:+.1f}) el=({kf['pose']['el_x_deg']:+.1f},{kf['pose']['el_y_deg']:+.1f}) m6={kf['pose']['m6_pos_deg']:+.1f}",
            )
        self._clear_drag_insertion_guide()
        self._update_timeline_scrub_range()

    def _add_keyframe_current(self) -> None:
        t = max(0.0, float(self.timeline_time_var.get()))
        pose = self._capture_pose()
        self.timeline_keyframes.append({"t": t, "pose": pose})
        self.timeline_keyframes.sort(key=lambda x: x["t"])
        self._refresh_keyframe_list()
        self.timeline_status_var.set(f"Timeline: {len(self.timeline_keyframes)} keyframes")
        self._set_timeline_scrub_time(t)

    def _update_selected_keyframe_current(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_keyframes[idx]["t"] = max(0.0, float(self.timeline_time_var.get()))
            self.timeline_keyframes[idx]["pose"] = self._capture_pose()
            self._normalize_keyframe_times(refresh_ui=True)
            self.timeline_status_var.set(f"Timeline: updated keyframe {idx}")

    def _delete_selected_keyframe(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_keyframes.pop(idx)
            self._refresh_keyframe_list()
            self.timeline_status_var.set(f"Timeline: {len(self.timeline_keyframes)} keyframes")

    def _clear_keyframes(self) -> None:
        self._stop_timeline()
        self.timeline_keyframes.clear()
        self._refresh_keyframe_list()
        self._set_timeline_scrub_time(0.0)
        self.timeline_status_var.set("Timeline: cleared")

    def _apply_selected_keyframe_pose(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self._apply_pose(self.timeline_keyframes[idx]["pose"])
            self.timeline_status_var.set(f"Timeline: applied keyframe {idx}")

    def _play_timeline(self) -> None:
        if len(self.timeline_keyframes) < 2:
            self.timeline_status_var.set("Timeline: need >=2 keyframes")
            return
        self._normalize_keyframe_times()
        if self.timeline_paused:
            self.timeline_start_wall = time.time() - self.timeline_elapsed_at_pause
        else:
            self.timeline_start_wall = time.time()
            self.timeline_elapsed_at_pause = 0.0
        self.timeline_playing = True
        self.timeline_paused = False
        self.timeline_status_var.set("Timeline: playing")

    def _pause_timeline(self) -> None:
        if not self.timeline_playing:
            return
        self.timeline_elapsed_at_pause = max(0.0, time.time() - self.timeline_start_wall)
        self.timeline_playing = False
        self.timeline_paused = True
        self.timeline_status_var.set(f"Timeline: paused @ {self.timeline_elapsed_at_pause:.2f}s")

    def _stop_timeline(self) -> None:
        self.timeline_playing = False
        self.timeline_paused = False
        self.timeline_elapsed_at_pause = 0.0
        self._set_timeline_scrub_time(0.0)
        self.timeline_status_var.set("Timeline: stopped")

    def _interpolate_pose(self, a: dict, b: dict, alpha: float) -> dict:
        out = {}
        for key in a:
            out[key] = a[key] + (b[key] - a[key]) * alpha
        return out

    def _normalize_keyframe_times(self, refresh_ui: bool = True) -> None:
        if not self.timeline_keyframes:
            return
        self.timeline_keyframes.sort(key=lambda x: x["t"])
        min_step = 0.01
        prev_t = float(self.timeline_keyframes[0]["t"])
        self.timeline_keyframes[0]["t"] = max(0.0, prev_t)
        for i in range(1, len(self.timeline_keyframes)):
            t = max(0.0, float(self.timeline_keyframes[i]["t"]))
            if t <= prev_t:
                t = prev_t + min_step
            self.timeline_keyframes[i]["t"] = t
            prev_t = t
        if refresh_ui:
            self._refresh_keyframe_list()

    def _pose_at_time(self, t: float):
        if not self.timeline_keyframes:
            return None
        if len(self.timeline_keyframes) == 1:
            return self.timeline_keyframes[0]["pose"]

        if t <= self.timeline_keyframes[0]["t"]:
            return self.timeline_keyframes[0]["pose"]
        if t >= self.timeline_keyframes[-1]["t"]:
            return self.timeline_keyframes[-1]["pose"]

        left = self.timeline_keyframes[0]
        right = self.timeline_keyframes[-1]
        for i in range(len(self.timeline_keyframes) - 1):
            a = self.timeline_keyframes[i]
            b = self.timeline_keyframes[i + 1]
            if t <= b["t"]:
                left, right = a, b
                break

        dt = max(1e-6, right["t"] - left["t"])
        alpha = min(1.0, max(0.0, (t - left["t"]) / dt))
        return self._interpolate_pose(left["pose"], right["pose"], alpha)

    def _update_timeline_scrub_range(self) -> None:
        if self.timeline_scrub_scale is None:
            return
        t_end = max((float(kf["t"]) for kf in self.timeline_keyframes), default=1.0)
        t_end = max(1.0, float(t_end))
        self.timeline_scrub_scale.configure(to=t_end)

    def _set_timeline_scrub_time(self, t: float) -> None:
        self._timeline_scrub_internal_update = True
        try:
            self.timeline_scrub_var.set(max(0.0, t))
        finally:
            self._timeline_scrub_internal_update = False

    def _on_timeline_scrub_changed(self, value: str) -> None:
        if self._timeline_scrub_internal_update:
            return
        if not self.timeline_keyframes:
            return
        try:
            t = max(0.0, float(value))
        except ValueError:
            return

        t_end = self.timeline_keyframes[-1]["t"]
        if t_end > 0.0:
            t = min(t, t_end)

        self.timeline_time_var.set(t)
        pose = self._pose_at_time(t)
        if pose is not None:
            self._apply_pose(pose)

        if self.timeline_playing:
            self.timeline_start_wall = time.time() - t
        elif self.timeline_paused:
            self.timeline_elapsed_at_pause = t

        self.timeline_status_var.set(f"Timeline: scrub t={t:.2f}s")

    def _set_selected_time_from_scrub(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_keyframes[idx]["t"] = max(0.0, float(self.timeline_scrub_var.get()))
            self._normalize_keyframe_times(refresh_ui=True)
            self.timeline_status_var.set(f"Timeline: moved keyframe {idx} to t={self.timeline_scrub_var.get():.2f}s")

    def _update_timeline_playback(self) -> None:
        if not self.timeline_playing or len(self.timeline_keyframes) < 2:
            return

        elapsed = max(0.0, time.time() - self.timeline_start_wall)
        t_end = self.timeline_keyframes[-1]["t"]
        if t_end <= 0.0:
            self._apply_pose(self.timeline_keyframes[-1]["pose"])
            self._stop_timeline()
            return

        t = elapsed
        if elapsed > t_end:
            if self.timeline_loop_var.get():
                t = elapsed % t_end
            else:
                self._apply_pose(self.timeline_keyframes[-1]["pose"])
                self._stop_timeline()
                return

        left = self.timeline_keyframes[0]
        right = self.timeline_keyframes[-1]
        for i in range(len(self.timeline_keyframes) - 1):
            a = self.timeline_keyframes[i]
            b = self.timeline_keyframes[i + 1]
            if a["t"] <= t <= b["t"]:
                left, right = a, b
                break

        dt = max(1e-6, right["t"] - left["t"])
        alpha = (t - left["t"]) / dt
        alpha = min(1.0, max(0.0, alpha))
        pose = self._interpolate_pose(left["pose"], right["pose"], alpha)
        self._apply_pose(pose)
        self._set_timeline_scrub_time(t)
        self.timeline_status_var.set(f"Timeline: playing t={t:.2f}/{t_end:.2f}s")

    def _usb_stop(self) -> None:
        self._send_line("USBSTOP")

    def _engage_mask_from_ui(self) -> int:
        mask = 0
        if self.axis_engage_vars["m1"].get():
            mask |= 1 << 0
        if self.axis_engage_vars["sh_x"].get():
            mask |= 1 << 1
        if self.axis_engage_vars["sh_y"].get():
            mask |= 1 << 2
        if self.axis_engage_vars["el_x"].get():
            mask |= 1 << 3
        if self.axis_engage_vars["el_y"].get():
            mask |= 1 << 4
        if self.axis_engage_vars["m6"].get():
            mask |= 1 << 5
        return mask

    def _send_engage_mask(self) -> None:
        mask = self._engage_mask_from_ui()
        self._send_line(f"USBENGAGE {mask}")

    def _on_master_engage_changed(self) -> None:
        if self._updating_engage_ui:
            return
        self._updating_engage_ui = True
        all_on = self.master_engage_var.get()
        for var in self.axis_engage_vars.values():
            var.set(all_on)
        self._updating_engage_ui = False
        self._send_engage_mask()
        self._control_dirty = True

    def _on_axis_engage_changed(self) -> None:
        if self._updating_engage_ui:
            return
        all_on = all(var.get() for var in self.axis_engage_vars.values())
        self._updating_engage_ui = True
        self.master_engage_var.set(all_on)
        self._updating_engage_ui = False
        self._send_engage_mask()
        self._control_dirty = True

    def _control_tick(self) -> None:
        now = time.time()
        try:
            self._update_timeline_playback()

            send_periodic_due = (now - self.last_send) >= 0.05
            if self.serial_port and self.control_enabled.get() and (self._control_dirty or send_periodic_due):
                # Keep controller active even if firmware side drops out intermittently.
                if (now - self.last_enable_refresh) >= 1.0 or int(self.latest.get("active", 1)) == 0:
                    if self._send_line("USBENABLE"):
                        self.last_enable_refresh = now

                m1_pos_rev = self.slider_vars["m1_pos_deg"].get() / 360.0
                sh_x_rev = self.slider_vars["sh_x_deg"].get() / 360.0
                sh_y_rev = self.slider_vars["sh_y_deg"].get() / 360.0
                el_x_rev = self.slider_vars["el_x_deg"].get() / 360.0
                el_y_rev = self.slider_vars["el_y_deg"].get() / 360.0
                m6_pos_rev = self.slider_vars["m6_pos_deg"].get() / 360.0

                cmd = (
                    f"USBCTRL {m1_pos_rev:.5f} {self.slider_vars['m1_vel'].get():.3f} "
                    f"{sh_x_rev:.5f} {sh_y_rev:.5f} {self.slider_vars['sh_vel'].get():.3f} "
                    f"{el_x_rev:.5f} {el_y_rev:.5f} {self.slider_vars['el_vel'].get():.3f} "
                    f"{m6_pos_rev:.5f} {self.slider_vars['m6_vel'].get():.3f}"
                )
                if self._send_line(cmd):
                    self.last_send = now
                    self._control_dirty = False
        finally:
            self.root.after(30, self._control_tick)

    def _reader_loop(self) -> None:
        while self.reader_running and self.serial_port:
            try:
                line = self.serial_port.readline().decode("utf-8", errors="replace").strip()
            except Exception:
                break

            if not line:
                continue

            if line.startswith("USBSTAT"):
                self._handle_usbstat_line(line)
            else:
                self.rx_other_count += 1
                self.last_rx_other_line = line

    def _handle_usbstat_line(self, line: str) -> None:
        tokens = line.split()
        parsed = {}
        for token in tokens[1:]:
            if "=" not in token:
                continue
            k, v = token.split("=", 1)
            try:
                parsed[k] = float(v)
            except ValueError:
                continue

        if not parsed:
            return

        self.latest = parsed
        self.last_stat_rx = time.time()
        self.rx_stat_count += 1
        t = parsed.get("ms", 0.0) / 1000.0
        self.time_history.append(t)

        for m in range(1, 7):
            self.data_history[m]["pos"].append(parsed.get(f"m{m}_pos", 0.0))
            self.data_history[m]["temp"].append(parsed.get(f"m{m}_temp", 0.0))
            self.data_history[m]["fet_temp"].append(parsed.get(f"m{m}_fet_temp", 0.0))
            self.data_history[m]["vel"].append(parsed.get(f"m{m}_vel", 0.0))
            self.data_history[m]["torque"].append(parsed.get(f"m{m}_torque", 0.0))

    def _debug_tick(self) -> None:
        if not self.debug_console_enabled:
            self.root.after(1000, self._debug_tick)
            return

        now = time.time()
        active = int(self.latest.get("active", 0))
        engage_mask = int(self.latest.get("engage_mask", 0))
        rx_age_ms = int((now - self.last_stat_rx) * 1000) if self.last_stat_rx > 0 else -1
        tx_age_ms = int((now - self.last_send) * 1000) if self.last_send > 0 else -1
        tx_err = self.last_tx_error if (now - self.last_tx_error_time) < 3.0 else ""

        print(
            (
                f"[GUI DBG] active={active} engage={engage_mask} "
                f"tx_ctrl/s={self.tx_ctrl_count} tx_other/s={self.tx_other_count} "
                f"rx_stat/s={self.rx_stat_count} rx_other/s={self.rx_other_count} "
                f"dirty={int(self._control_dirty)} rx_age={rx_age_ms}ms tx_age={tx_age_ms}ms"
            ),
            flush=True,
        )
        if tx_err:
            print(f"[GUI DBG] tx_error={tx_err}", flush=True)
        if self.last_rx_other_line:
            print(f"[GUI DBG] last_rx_other={self.last_rx_other_line}", flush=True)

        self.tx_ctrl_count = 0
        self.tx_other_count = 0
        self.rx_stat_count = 0
        self.rx_other_count = 0
        self.root.after(1000, self._debug_tick)

    def _status_tick(self) -> None:
        now = time.time()
        try:
            if self.serial_port is None:
                self.status_var.set("Disconnected")
                return

            if self.last_tx_error and (now - self.last_tx_error_time) < 2.0:
                self.status_var.set(f"TX error: {self.last_tx_error}")
                return

            active = int(self.latest.get("active", 0))
            engage_mask = int(self.latest.get("engage_mask", 0))
            fault_count = sum(1 for m in range(1, 7) if int(self.latest.get(f"m{m}_fault", 0)) != 0)
            rx_age_s = (now - self.last_stat_rx) if self.last_stat_rx > 0 else 999.0
            tx_age_ms = int((now - self.last_send) * 1000) if self.last_send > 0 else -1

            port = getattr(self.serial_port, "port", self.port_var.get())
            if rx_age_s > 1.5:
                self.status_var.set(
                    f"Connected: {port} | STALE {rx_age_s:.1f}s | active={active} | faults={fault_count}"
                )
            else:
                self.status_var.set(
                    f"Connected: {port} | active={active} | engage={engage_mask} | faults={fault_count} | rx={int(rx_age_s * 1000)}ms | tx={tx_age_ms}ms"
                )
        finally:
            self.root.after(200, self._status_tick)

    def _plot_tick(self) -> None:
        if self.time_history:
            x = list(range(len(self.time_history)))
            for m in range(1, 7):
                pos_data = list(self.data_history[m]["pos"])
                temp_data = list(self.data_history[m]["temp"])
                fet_temp_data = list(self.data_history[m]["fet_temp"])
                torque_data = list(self.data_history[m]["torque"])

                detail = self.detail_plots.get(m)
                if detail is not None:
                    detail["pos_line"].set_data(x, pos_data)
                    detail["temp_line"].set_data(x, temp_data)
                    detail["fet_temp_line"].set_data(x, fet_temp_data)
                    detail["torque_line"].set_data(x, torque_data)

            if self.graph_canvases:
                canvas = self.graph_canvases[self._plot_canvas_cursor % len(self.graph_canvases)]
                canvas.draw_idle()
                self._plot_canvas_cursor += 1

        self.root.after(500, self._plot_tick)

    def _fault_tick(self) -> None:
        self.fault_text.delete("1.0", tk.END)

        active = int(self.latest.get("active", 0))
        self.fault_text.insert(tk.END, f"Control Active: {active}\n", "title")
        self.fault_text.insert(
            tk.END,
            f"Shoulder XY: {self.latest.get('sh_x', 0.0):.3f}, {self.latest.get('sh_y', 0.0):.3f}\n",
            "muted",
        )
        self.fault_text.insert(
            tk.END,
            f"Elbow XY:    {self.latest.get('el_x', 0.0):.3f}, {self.latest.get('el_y', 0.0):.3f}\n",
            "muted",
        )
        self.fault_text.insert(
            tk.END,
            f"Engage Mask: {int(self.latest.get('engage_mask', 0))}\n",
            "muted",
        )
        self.fault_text.insert(tk.END, "-" * 70 + "\n", "muted")

        fault_codes_seen = set()

        for m in range(1, 7):
            fault = int(self.latest.get(f"m{m}_fault", 0))
            mode = int(self.latest.get(f"m{m}_mode", 0))
            pos = self.latest.get(f"m{m}_pos", 0.0)
            temp = self.latest.get(f"m{m}_temp", 0.0)
            fet_temp = self.latest.get(f"m{m}_fet_temp", 0.0)
            torque = self.latest.get(f"m{m}_torque", 0.0)
            vel = self.latest.get(f"m{m}_vel", 0.0)
            engaged = int(self.latest.get(f"m{m}_engaged", 1))

            fault_codes_seen.add(fault)

            temp_state = "ok"
            temp_max = max(temp, fet_temp)
            if temp_max >= TEMP_CRIT_C:
                temp_state = "crit"
            elif temp_max >= TEMP_WARN_C:
                temp_state = "warn"

            tq_abs = abs(torque)
            torque_state = "ok"
            if tq_abs >= TORQUE_CRIT_ABS:
                torque_state = "crit"
            elif tq_abs >= TORQUE_WARN_ABS:
                torque_state = "warn"

            level = "FAULT" if fault != 0 else "OK"
            fault_desc = FAULT_CODE_MAP.get(fault, "unknown")
            if fault == 0:
                fault_detail = "ok"
            elif fault_is_limit(fault):
                fault_detail = f"limit state: {fault_desc}"
            else:
                fault_detail = f"hard fault: {fault_desc}"
            line = (
                f"M{m} [{level}] engaged={engaged} mode={mode} fault={fault} "
                f"pos={pos:+.4f} rev vel={vel:+.4f} motor_temp={temp:.1f}C fet_temp={fet_temp:.1f}C torque={torque:+.4f}\n"
                f"   - fault detail: {fault_detail}\n"
            )
            base_tag = "fault" if fault != 0 else "ok"
            self.fault_text.insert(tk.END, line, base_tag)
            if temp_state != "ok":
                self.fault_text.insert(tk.END, f"   - TEMP {temp_state.upper()}\n", temp_state)
            if torque_state != "ok":
                self.fault_text.insert(tk.END, f"   - TORQUE {torque_state.upper()}\n", torque_state)

        self.fault_text.insert(tk.END, "-" * 70 + "\n", "muted")
        self.fault_text.insert(tk.END, "Fault Code Reference\n", "title")
        for code in sorted(fault_codes_seen):
            desc = FAULT_CODE_MAP.get(code, "Unknown (see moteus docs)")
            line = f"  {code}: {desc}\n"
            tag = "fault" if code != 0 else "ok"
            self.fault_text.insert(tk.END, line, tag)

        self.root.after(700, self._fault_tick)


def main() -> None:
    root = tk.Tk()
    app = GF3UsbControlGui(root)

    def on_close() -> None:
        app._disconnect()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
