# -*- coding: utf-8 -*-
"""顶部状态条：左边是小车地址与控制按钮，右边是实时状态灯。"""

import threading
import tkinter as tk
from tkinter import messagebox, ttk, simpledialog

from carapp.ui import theme
from carapp.core.connection_profiles import TRANSPORT_LABELS, endpoint_for
from carapp.core.credentials import local_password
from carapp.core.vehicle_policy import vehicle_specs
from carapp.core.vehicle_power import VehiclePower

# 会话状态 -> (圆点, 颜色, 短标签)。原因太长，车辆条上只放短标签。
STATUS_LOOK = {
    "online": ("●", theme.OK, "在线"),
    "connecting": ("◐", theme.WARN, "连接中"),
    "degraded": ("⚠", theme.WARN, "受限"),
    "stopped": ("○", theme.TEXT_DIM, "未连接"),
}


def short_reason(reason):
    """把状态机的长原因压成几个字，供车辆条显示。"""
    reason = str(reason or "")
    if "身份" in reason:
        return "身份不符"
    if "画面" in reason:
        return "画面未就绪"
    if "ROS" in reason:
        return "等待 ROS"
    return "受限"


def _chip(parent, title):
    box = tk.Frame(parent, bg=theme.PANEL)
    box.pack(side="left", padx=(0, 14))
    tk.Label(box, text=title, bg=theme.PANEL, fg=theme.TEXT_DIM,
             font=theme.FONT_SMALL).pack(anchor="w")
    val = tk.Label(box, text="--", bg=theme.PANEL, fg=theme.TEXT, font=theme.FONT_MONO)
    val.pack(anchor="w")
    return val


class TopBar(tk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, bg=theme.PANEL, height=64)
        self.app = app

        # ---- 车辆条：配置里的每台车一格，点一下把界面切到那台车 ----
        # 这里只显示"配置中的车 + 已连接的会话"，两者按 id 合并，所以手动
        # 地址连上的车也会出现。状态来自 registry 的快照，100ms 刷新一次。
        self.fleet = tk.Frame(self, bg=theme.PANEL)
        self.fleet.pack(fill="x", padx=10, pady=(6, 0))
        tk.Label(self.fleet, text="车辆", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(0, 8))
        self._pill_box = tk.Frame(self.fleet, bg=theme.PANEL)
        self._pill_box.pack(side="left")
        self._pills = {}            # id -> 控件组
        self._pill_signature = None  # 车辆集合变化时才重建
        self._fleet_error = None     # 同一错误只记一次，避免刷屏

        left = tk.Frame(self, bg=theme.PANEL)
        left.pack(fill="x", padx=10, pady=(6, 2))

        self.lbl_connection_help = tk.Label(left, bg=theme.PANEL, fg=theme.TEXT_DIM,
                                            font=theme.FONT_SMALL, anchor="w")
        self.lbl_connection_help.pack(anchor="w")
        row = tk.Frame(left, bg=theme.PANEL)
        row.pack(anchor="w")

        # ---- 多车下拉：配置里 cars 有几项就列几项 ----
        self.cars = list(app.cfg.get("cars") or [])
        self.var_car = tk.StringVar()
        names = [self._car_label(c) for c in self.cars]
        if self.cars:
            cur = app.cfg["car"].get("profile_id")
            for c in self.cars:
                if c.get("id") == cur:
                    self.var_car.set(self._car_label(c))
                    break
            else:
                self.var_car.set("请选择车辆" if app.cfg["car"].get("transport") == "wifi" else "手动地址")
            self.om_car = tk.OptionMenu(row, self.var_car, *names, command=self._pick_car)
            self.om_car.config(bg=theme.PANEL_2, fg=theme.ACCENT, relief="flat", bd=0,
                               highlightthickness=1, highlightbackground=theme.BORDER,
                               font=theme.FONT_SMALL, width=24, anchor="w",
                               activebackground=theme.BORDER, activeforeground=theme.TEXT)
            self.om_car["menu"].config(bg=theme.PANEL_2, fg=theme.TEXT,
                                       activebackground=theme.BORDER,
                                       font=theme.FONT_SMALL)
            self.om_car.pack(side="left", padx=(0, 6))

        self.var_transport = tk.StringVar(value=TRANSPORT_LABELS.get(app.cfg["car"].get("transport"), "有线网口"))
        ttk.Style(self).map("Connection.TCombobox",
                            fieldbackground=[("readonly", theme.PANEL_2)],
                            foreground=[("readonly", theme.TEXT)],
                            selectbackground=[("readonly", theme.PANEL_2)],
                            selectforeground=[("readonly", theme.TEXT)])
        self.cb_transport = ttk.Combobox(row, textvariable=self.var_transport,
                                        values=list(TRANSPORT_LABELS.values()), width=12, state="readonly",
                                        style="Connection.TCombobox")
        self.cb_transport.pack(side="left", padx=(0, 6))
        self.cb_transport.bind("<<ComboboxSelected>>", lambda _: self._pick_car(self.var_car.get()))

        self.var_host = tk.StringVar(value=app.cfg["car"]["host"])
        entry = tk.Entry(row, textvariable=self.var_host, width=16,
                         bg=theme.PANEL_2, fg=theme.TEXT, insertbackground=theme.TEXT,
                         relief="flat", font=theme.FONT_MONO)
        entry.pack(side="left", ipady=3, padx=(0, 6))

        self.sta_options = tk.Frame(row, bg=theme.PANEL)
        tk.Label(self.sta_options, text="Wi-Fi", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(0, 3))
        self.var_sta_ssid = tk.StringVar()
        tk.Entry(self.sta_options, textvariable=self.var_sta_ssid, width=18,
                 bg=theme.PANEL_2, fg=theme.TEXT, insertbackground=theme.TEXT,
                 relief="flat", font=theme.FONT_SMALL).pack(side="left", ipady=3, padx=(0, 6))

        self.btn_apply = tk.Button(row, text="应用", command=self._apply,
                                   bg=theme.PANEL_2, fg=theme.TEXT, relief="flat",
                                   activebackground=theme.BORDER, font=theme.FONT_SMALL,
                                   padx=10)
        self.btn_apply.pack(side="left", padx=2)

        self.btn_scan = tk.Button(row, text="自动搜索", command=self._scan,
                                  bg=theme.PANEL_2, fg=theme.ACCENT, relief="flat",
                                  activebackground=theme.BORDER, font=theme.FONT_SMALL,
                                  padx=10)
        self.btn_scan.pack(side="left", padx=2)

        self.btn_diagnose = tk.Button(row, text="连接诊断", command=self._diagnose,
                                     bg=theme.PANEL_2, fg=theme.ACCENT, relief="flat",
                                     activebackground=theme.BORDER, font=theme.FONT_SMALL, padx=10)
        self.btn_diagnose.pack(side="left", padx=2)

        self._wifi_dialog = None
        self.btn_wifi_setup = tk.Button(row, text="配置小车 Wi-Fi", command=self._configure_wifi,
                                       bg=theme.PANEL_2, fg=theme.ACCENT, relief="flat",
                                       activebackground=theme.BORDER, font=theme.FONT_SMALL, padx=10)
        self.btn_wifi_setup.pack(side="left", padx=2)

        right = tk.Frame(self, bg=theme.PANEL)
        right.pack(fill="x", padx=10, pady=(3, 7))

        # 关机按钮：电脑电源符号（圆环 + 顶部竖线）。只关当前车，先弹确认框。
        # 先于「停止全部」pack，才会排在最右上角。
        self._log = getattr(app, "log", None) or (lambda text: None)
        self.power = VehiclePower(log=self._log)
        self.btn_power = tk.Canvas(right, width=26, height=26, bg=theme.PANEL,
                                   highlightthickness=0, bd=0, cursor="hand2")
        self._power_ring = self.btn_power.create_arc(
            5, 5, 21, 21, start=110, extent=320, style="arc",
            outline=theme.TEXT, width=2)
        self._power_bar = self.btn_power.create_line(
            13, 3, 13, 13, fill=theme.TEXT, width=2, capstyle="round")
        self.btn_power.pack(side="right", padx=(8, 2))
        self.btn_power.bind("<Button-1>", lambda _event: self._power_off())
        self.btn_power.bind("<Enter>", lambda _event: self._paint_power(theme.ERR))
        self.btn_power.bind("<Leave>", lambda _event: self._paint_power(theme.TEXT))

        # Reserve the stop button before status chips, including narrow windows.
        self.btn_stop_all = tk.Button(right, text="■ 停止全部", command=app.stop_all_motion,
                                     bg=theme.PANEL_2, fg=theme.ERR, relief="flat",
                                     activebackground=theme.BORDER, font=theme.FONT_SMALL, padx=10)
        self.btn_stop_all.pack(side="right", padx=(10, 2))

        # 画面显示模式：当前车 / 全部车。全局变量 App.video_mode，所有页面共用。
        self.btn_video = tk.Button(right, text="",
                                   command=getattr(app, "toggle_video_mode", lambda: None),
                                   bg=theme.PANEL_2, relief="flat",
                                   activebackground=theme.BORDER,
                                   font=theme.FONT_SMALL, padx=8)
        self.btn_video.pack(side="right", padx=2)
        self.update_video_button()

        # 拉流分辨率：一个按钮同时调所有车（值存在 camera.width，新连的车也生效）。
        self.btn_cam_size = tk.Button(right, text="", command=self._choose_camera_width,
                                      bg=theme.PANEL_2, fg=theme.TEXT_DIM, relief="flat",
                                      activebackground=theme.BORDER,
                                      font=theme.FONT_SMALL, padx=8)
        self.btn_cam_size.pack(side="right", padx=2)
        self.update_camera_width_button()

        self.btn_traffic_light = tk.Button(right, text="红绿灯功能：关闭",
            command=lambda: app.traffic_light.toggle(), bg=theme.PANEL_2, fg=theme.TEXT_DIM,
            relief="flat", activebackground=theme.BORDER, font=theme.FONT_SMALL, padx=8)
        self.btn_traffic_light.pack(side="right", padx=2)

        self.btn_native_vision = tk.Button(
            right, text="小车原生态识别+跟踪功能：读取中",
            command=getattr(app, "toggle_native_vision", lambda: None),
            bg=theme.PANEL_2, fg=theme.TEXT_DIM, relief="flat",
            activebackground=theme.BORDER, font=theme.FONT_SMALL, padx=8)
        self.btn_native_vision.pack(side="right", padx=2)

        self.lbl_conn = _chip(right, "ROS 连接")
        self.lbl_node = _chip(right, "节点数")
        self.lbl_batt = _chip(right, "电池")
        self.lbl_pose = _chip(right, "位姿 x,y")
        self.lbl_cam = _chip(right, "摄像头")
        self.lbl_grip = _chip(right, "夹爪目标")
        self.lbl_base = _chip(right, "底盘")
        self.lbl_cruise = _chip(right, "自动巡航")
        self.lbl_navigation = _chip(right, "沙盘导航")
        self.sync_selection()

    # ---------- 交互 ----------
    def _paint_power(self, color):
        try:
            self.btn_power.itemconfig(self._power_ring, outline=color)
            self.btn_power.itemconfig(self._power_bar, fill=color)
        except tk.TclError:
            pass

    def _power_off(self):
        """确认后只关闭当前界面对应的那台车，不动其他已连接的车。"""
        session = None
        registry = getattr(self.app, "registry", None)
        if registry is not None:
            session = getattr(registry, "active", None)
        host = str(getattr(session, "host", "") or self.var_host.get() or "").strip()
        name = (getattr(session, "name", "") or self.var_car.get()
                or self.app.cfg.get("car", {}).get("profile_id") or "当前车辆")
        if not host:
            messagebox.showwarning("无法关机", "没有可用的车辆地址。", parent=self)
            return
        if not messagebox.askyesno(
                "确认关机",
                "是否确认关机？\n\n车辆：%s\n地址：%s\n\n"
                "会先停止车端程序，再执行系统关机；\n"
                "关机后请等待指示灯熄灭，再断开电源。" % (name, host),
                parent=self, default=messagebox.NO):
            return
        terminal = self.app.cfg.get("terminal") or {}
        self._log("正在关闭 %s（%s）…" % (name, host))
        threading.Thread(
            target=self._shutdown_worker,
            args=(host, terminal.get("username") or "pi", local_password(),
                  int(terminal.get("port") or 22), name),
            name="vehicle-power", daemon=True).start()

    def _shutdown_worker(self, host, username, password, port, name):
        ok, detail = self.power.shutdown(host, username, password, port)
        if ok:
            self._log("%s：%s。请等待指示灯熄灭后再断开电源。" % (name, detail))
        else:
            self._log("%s 关机失败：%s" % (name, detail))

    @staticmethod
    def _car_label(car):
        return "%s · %s" % (car.get("name", ""), car.get("id", ""))

    def update_video_button(self):
        """按全局显示模式刷新按钮文案（App.set_video_mode 调用）。"""
        mode = getattr(self.app, "video_mode", "active")
        showing_all = mode == "all"
        self.btn_video.config(text="画面：全部车" if showing_all else "画面：当前车",
                              fg=theme.ACCENT if showing_all else theme.TEXT_DIM)

    # 可选宽度（像素）；0 表示不缩放，用相机原始分辨率。
    CAMERA_WIDTHS = ((0, "原始分辨率"), (1280, "1280 宽"), (960, "960 宽"),
                     (640, "640 宽"), (480, "480 宽"), (320, "320 宽"))

    def update_camera_width_button(self):
        """按当前设置刷新分辨率按钮文案（App.set_camera_width 调用）。"""
        width = max(0, int(getattr(self.app, "camera_width", 0) or 0))
        self.btn_cam_size.config(text="分辨率：%s" % (width or "原始"),
                                 fg=theme.ACCENT if width else theme.TEXT_DIM)

    def update_native_vision_button(self):
        """Reflect the verified car-side process state, never a guessed toggle."""
        getter = getattr(self.app, "native_vision_state", None)
        state = getter() if callable(getter) else {
            "known": False, "running": False, "busy": False, "error": "不可用"}
        busy = bool(state.get("busy"))
        known = bool(state.get("known"))
        running = bool(state.get("running"))
        error = str(state.get("error") or "")
        if busy:
            text, color = "小车原生态识别+跟踪功能：切换中…", theme.WARN
        elif running:
            text, color = "小车原生态识别+跟踪功能：开启", theme.OK
        elif known:
            text, color = "小车原生态识别+跟踪功能：关闭", theme.TEXT_DIM
        else:
            text, color = "小车原生态识别+跟踪功能：状态未知", theme.WARN
        self.btn_native_vision.config(
            text=text, fg=color,
            relief="sunken" if running and known else "flat",
            state="disabled" if busy else "normal")
        if error and not busy:
            self.btn_native_vision.config(text="小车原生态识别+跟踪功能：异常")

    def _choose_camera_width(self):
        """弹出分辨率菜单；选择后对所有车同时生效。"""
        menu = tk.Menu(self, tearoff=False, bg=theme.PANEL_2, fg=theme.TEXT,
                       activebackground=theme.BORDER, activeforeground=theme.TEXT,
                       font=theme.FONT_SMALL)
        current = max(0, int(getattr(self.app, "camera_width", 0) or 0))
        pick = tk.IntVar(value=current)
        for width, label in self.CAMERA_WIDTHS:
            menu.add_radiobutton(label=label, variable=pick, value=width,
                                 command=lambda w=width: self.app.set_camera_width(w))
        x = self.btn_cam_size.winfo_rootx()
        y = self.btn_cam_size.winfo_rooty() + self.btn_cam_size.winfo_height()
        try:
            menu.tk_popup(x, y)
        finally:
            menu.grab_release()

    def sync_selection(self):
        car = self.app.cfg["car"]
        self.var_host.set(car["host"])
        self.var_transport.set(TRANSPORT_LABELS.get(car.get("transport"), "有线网口"))
        profile = next((p for p in self.cars if p["id"] == car.get("profile_id")), None)
        self.var_car.set(self._car_label(profile) if profile else "手动地址")
        self.var_sta_ssid.set((profile or {}).get("sta_ssid", ""))
        self._refresh_transport_help()

    def _selected_transport(self):
        return next((key for key, label in TRANSPORT_LABELS.items() if label == self.var_transport.get()), "wired")

    def _refresh_transport_help(self):
        mode = self._selected_transport()
        self.sta_options.pack_forget()
        if mode == "sta":
            self.sta_options.pack(side="left", before=self.btn_apply)
            text = "STA 局域网：填写小车无线 IP，Wi-Fi 名称仅作提示；更换或保存开机 Wi-Fi 请点「配置小车 Wi-Fi」"
        elif mode == "wifi":
            text = "AP 热点：先在系统连接所选车辆的 HW-* 热点，再连接 192.168.149.1"
        else:
            text = "有线网口：连接网线，并确保电脑有线网卡与小车处于同一网段"
        self.lbl_connection_help.config(text=text)

    # ---------- 车辆条 ----------
    def fleet_rows(self, st):
        """配置里的车 + 已连接的会话，按 id 合并成车辆条的行。

        配置里有、但当前没连的车也要显示（灰点"未连接"）：否则用户看不到
        第二台车的存在，还以为程序只支持一台。
        """
        sessions = {v.get("id"): v for v in (st.get("vehicles") or [])}
        rows = []
        for spec in vehicle_specs(self.app.cfg):
            rows.append({"id": spec["id"], "name": spec["name"], "spec": spec,
                         "snapshot": sessions.pop(spec["id"], None)})
        for vehicle_id, snap in sessions.items():
            rows.append({"id": vehicle_id, "name": snap.get("name") or vehicle_id,
                         "spec": None, "snapshot": snap})
        return rows

    def _sync_pills(self, st):
        rows = self.fleet_rows(st)
        signature = tuple((row["id"], row["name"]) for row in rows)
        if signature != self._pill_signature:
            # 车辆集合变了才重建控件，避免每 100ms 重建一次界面。
            self._pill_signature = signature
            for pill in self._pills.values():
                pill["box"].destroy()
            self._pills = {row["id"]: self._make_pill(row["id"]) for row in rows}
        active_id = st.get("active_id") or ""
        for row in rows:
            pill = self._pills.get(row["id"])
            if pill is not None:
                self._paint_pill(pill, row, row["id"] == active_id)

    def _make_pill(self, vehicle_id):
        box = tk.Frame(self._pill_box, bg=theme.PANEL, cursor="hand2",
                       highlightthickness=1, highlightbackground=theme.BORDER)
        box.pack(side="left", padx=(0, 6))
        name = tk.Label(box, bg=theme.PANEL, fg=theme.TEXT, font=theme.FONT_SMALL,
                        cursor="hand2", anchor="w")
        name.pack(fill="x", padx=8, pady=(2, 0))
        state = tk.Label(box, bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                         cursor="hand2", anchor="w")
        state.pack(fill="x", padx=8, pady=(0, 2))
        for widget in (box, name, state):
            widget.bind("<Button-1>",
                        lambda _event, vid=vehicle_id: self._activate_vehicle(vid))
        return {"box": box, "name": name, "state": state}

    def _paint_pill(self, pill, row, active):
        snap = row["snapshot"]
        background = theme.PANEL_2 if active else theme.PANEL
        pill["box"].config(bg=background,
                           highlightbackground=theme.ACCENT if active else theme.BORDER)
        pill["name"].config(text=row["name"], bg=background,
                            fg=theme.TEXT if snap else theme.TEXT_DIM)
        if snap is None:
            text, color = "○ 未连接", theme.TEXT_DIM
        else:
            status = snap.get("status") or "stopped"
            dot, color, label = STATUS_LOOK.get(status, STATUS_LOOK["stopped"])
            if status == "degraded":
                label = short_reason(snap.get("reason"))
            mv = snap.get("battery_mv")
            volt = ""
            if mv:
                value = float(mv) / 1000.0 if float(mv) > 100 else float(mv)
                volt = " · %.2fV" % value
            text = "%s %s%s" % (dot, label, volt)
        pill["state"].config(text=text, fg=color, bg=background)

    def _activate_vehicle(self, vehicle_id):
        """点车辆条：把界面切到这台车。已连接只切换，未连接按配置去连。"""
        app = self.app
        if vehicle_id == getattr(app.registry, "active_id", ""):
            return
        spec = next((s for s in vehicle_specs(app.cfg) if s["id"] == vehicle_id), None)
        session = app.registry.get(vehicle_id) if hasattr(app, "registry") else None
        if spec is not None:
            transport, host, ssid = spec["transport"], spec["endpoint"], spec["sta_ssid"]
        elif session is not None:
            # 不在配置里的会话（手动地址）：按它自己的接入方式切
            transport, host, ssid = session.transport, session.host, session.sta_ssid
        else:
            return
        if not host:
            host = simpledialog.askstring(
                "车辆地址", "%s\n请输入该车的%s地址：" % (
                    (spec or {}).get("name") or vehicle_id,
                    TRANSPORT_LABELS.get(transport, "连接")),
                parent=self.winfo_toplevel())
            if not host:
                return
        # 用车辆档案里的接入方式，不用顶部下拉框——那里停在哪一档不该决定
        # 点这台车时连到哪个地址（这是之前"选 1 号车连到 2 号车"的根源）。
        if not app.change_host(host, vehicle_id, transport,
                               sta_ssid=ssid if transport == "sta" else None):
            self.sync_selection()

    def _pick_car(self, name):
        """下拉选车：把该车的 host 填进地址框并立刻重连。"""
        for c in self.cars:
            if self._car_label(c) == name:
                transport = self._selected_transport()
                host = endpoint_for(c, transport)
                if transport == "sta" and not host:
                    host = simpledialog.askstring("STA 局域网地址", "%s\n请输入小车在路由器/热点中获得的 IPv4 地址：" % name,
                                                  parent=self.winfo_toplevel())
                    if not host:
                        self.sync_selection()
                        return
                if host:
                    self.app.log("切换小车：%s（%s）" % (name, host))
                    if not self.app.change_host(host, c["id"], transport,
                                                sta_ssid=c.get("sta_ssid", "") if transport == "sta" else None):
                        self.sync_selection()
                return

    def _apply(self):
        host = self.var_host.get().strip()
        if not host:
            return
        profile = next((c for c in self.cars if self._car_label(c) == self.var_car.get()), {})
        transport = self._selected_transport()
        # 所选车辆就是这台车的身份；有线也照样带档案，不再按地址悄悄改判。
        profile_id = profile.get("id") if profile else None
        if not self.app.change_host(host, profile_id, transport,
                                    sta_ssid=self.var_sta_ssid.get().strip() if transport == "sta" else None):
            self.sync_selection()

    def _scan(self):
        self.btn_scan.config(state="disabled", text="搜索中…")
        self.app.discover_car(self._scan_done)

    def _scan_done(self, found):
        self.btn_scan.config(state="normal", text="自动搜索")
        if not found:
            self.app.log("自动搜索未找到小车，请检查所选模式、连接网络和小车当前 IP")
            return
        # 即使只搜到一个端口候选也由用户选择，不能把别台车自动当作当前车。
        self.app.log("搜索到 %d 个服务候选：%s" % (len(found), "、".join(found)))
        self._ask_which(found)

    def _use(self, host):
        profile = next((c for c in self.cars if self._car_label(c) == self.var_car.get()), {})
        transport = self._selected_transport()
        profile_id = profile.get("id") if profile else None
        if self.app.change_host(host, profile_id, transport,
                                sta_ssid=self.var_sta_ssid.get().strip() if transport == "sta" else None):
            self.app.log("使用所选服务地址：%s" % host)

    def _ask_which(self, found):
        win = tk.Toplevel(self)
        win.title("选择要连接的小车")
        win.configure(bg=theme.BG)
        win.transient(self.winfo_toplevel())
        win.resizable(False, False)

        tk.Label(win, text="选择要连接的地址（候选可能只有部分服务就绪）：", bg=theme.BG, fg=theme.TEXT,
                 font=theme.FONT).pack(anchor="w", padx=14, pady=(12, 6))

        var = tk.StringVar(value=found[0])
        for ip in found:
            profile = next((c for c in self.cars if endpoint_for(c, self._selected_transport()) == ip
                            and self._selected_transport() != "wifi"), None)
            label = "%s  %s" % (ip, self._car_label(profile) if profile else
                                  ("共享热点，请先选对车辆与 SSID" if ip == "192.168.149.1" else "未识别设备"))
            tk.Radiobutton(win, text=label, variable=var, value=ip, bg=theme.BG,
                           fg=theme.TEXT, selectcolor=theme.PANEL_2,
                           activebackground=theme.BG, activeforeground=theme.TEXT,
                           font=theme.FONT_MONO, anchor="w").pack(fill="x", padx=18)

        def ok():
            win.destroy()
            self._use(var.get())

        tk.Button(win, text="连接", command=ok, bg=theme.PANEL_2, fg=theme.ACCENT,
                  relief="flat", font=theme.FONT_SMALL, padx=18, pady=3,
                  activebackground=theme.BORDER).pack(pady=10)

    def _diagnose(self):
        self.btn_diagnose.config(state="disabled", text="诊断中…")
        self.app.diagnose_connection(self._diagnose_done)

    def _configure_wifi(self):
        if self._wifi_dialog is not None and self._wifi_dialog.winfo_exists():
            self._wifi_dialog.lift()
            return
        if self.app.ctx.motion_in_use():
            self.app.log("请先停止运动和动作序列，再配置小车 Wi-Fi")
            return
        from carapp.core.connection_profiles import get_profile
        if get_profile(self.app.cfg) is None:
            self.app.log("请先选择具体车辆，再配置 Wi-Fi")
            return
        from carapp.features.wifi_setup import WifiSetupDialog
        self._wifi_dialog = WifiSetupDialog(self,self.app,self.var_sta_ssid.get())

    def _diagnose_done(self, report):
        self.btn_diagnose.config(state="normal", text="连接诊断")
        win = tk.Toplevel(self)
        win.title("连接诊断（只读）")
        win.transient(self.winfo_toplevel())
        text = tk.Text(win, width=85, height=23, wrap="word", font=theme.FONT_SMALL,
                       bg=theme.PANEL, fg=theme.TEXT, padx=12, pady=12)
        text.pack(fill="both", expand=True)
        text.insert("1.0", report)
        text.config(state="disabled")

    # ---------- 刷新 ----------
    def update_state(self, st):
        traffic = st.get("traffic_light") or {}
        enabled, blocked = traffic.get("enabled", False), traffic.get("blocked", False)
        self.btn_traffic_light.config(
            text="红绿灯功能：" + (traffic.get("reason", "等待画面") if enabled else "关闭"),
            fg=theme.WARN if enabled and (blocked or traffic.get("speed_limit") is not None) else theme.OK if enabled else theme.TEXT_DIM,
            relief="sunken" if enabled else "flat")
        self.update_native_vision_button()
        navigation = st.get("navigation_running", False)
        self.lbl_navigation.config(text="红绿灯暂停" if navigation and enabled and blocked else "前往目标中" if navigation else "未行驶",
                                   fg=theme.WARN if navigation and enabled and blocked else theme.OK if navigation else theme.TEXT_DIM)
        running, waiting = st.get("cruise_running"), st.get("cruise_waiting")
        self.lbl_cruise.config(text="红绿灯暂停，自动恢复" if running and enabled and blocked else "等待雷达，自动恢复" if running and waiting else "运行中（支持后台）" if running else "已停止",
                               fg=theme.WARN if running and (waiting or enabled and blocked) else theme.OK if running else theme.TEXT_DIM)
        if st.get("shared_graph"):
            # 两台车挂在同一个 ROS 域：指令会同时到达两台车，必须显眼。
            self.lbl_conn.config(text="⚠ ROS 域共享", fg=theme.ERR)
        elif st["ws_connected"]:
            self.lbl_conn.config(text="● 已连接", fg=theme.OK)
        else:
            self.lbl_conn.config(text="● 重连中", fg=theme.WARN)

        nc = st.get("node_count")
        self.lbl_node.config(text=str(nc) if nc is not None else "--",
                             fg=theme.TEXT if nc else theme.TEXT_DIM)

        mv = st.get("battery_mv")
        if mv:
            volt = mv / 1000.0 if mv > 100 else float(mv)
            color = theme.OK if volt >= 7.0 else (theme.WARN if volt >= 6.6 else theme.ERR)
            self.lbl_batt.config(text="%.2f V" % volt, fg=color)
        else:
            self.lbl_batt.config(text="--", fg=theme.TEXT_DIM)

        pose = st.get("pose")
        if pose:
            self.lbl_pose.config(text="%.2f, %.2f" % (pose[0], pose[1]))
        else:
            self.lbl_pose.config(text="--", fg=theme.TEXT_DIM)

        size = st.get("cam_size")
        if size:
            self.lbl_cam.config(text="%dx%d %.1ffps" % (size[0], size[1], st.get("cam_fps", 0)))
        else:
            self.lbl_cam.config(text="--", fg=theme.TEXT_DIM)

        g = st.get("gripper_target")
        self.lbl_grip.config(text=str(g) if g is not None else "--")

        cmd = st.get("base_cmd") or (0.0, 0.0)
        vx, wz = float(cmd[0]), float(cmd[1])
        vy = float(st.get("base_vy", 0.0))
        if vx or vy or wz:
            axis, value = max((("vx", vx), ("vy", vy), ("wz", wz)), key=lambda p: abs(p[1]))
            self.lbl_base.config(text="%s %.2f" % (axis, value), fg=theme.WARN)
        else:
            self.lbl_base.config(text="停", fg=theme.TEXT_DIM)

        # 车辆条最后刷：它只是显示层，出错不能拖垮上面这些状态灯。
        try:
            self._sync_pills(st)
            self._fleet_error = None
        except Exception as exc:
            if str(exc) != self._fleet_error:
                self._fleet_error = str(exc)
                self.app.log("车辆条刷新失败：%s" % exc)
