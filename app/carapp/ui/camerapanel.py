# -*- coding: utf-8 -*-
"""可嵌入的实时画面面板。

两种用法：

1. **跟随当前车**（旧行为，默认）：不传 ``vehicle_id``，画面来自顶栏选中的车，
   帧由主循环的公共广播送进来。
2. **绑定某台车**：传 ``vehicle_id``，画面固定显示那台车（多车同屏时每格一个），
   帧从该会话自己的队列分发，切车不会串画面。

图像解码放在 UI 主线程：Tk 的 PhotoImage 不能跨线程创建。
后台线程只负责拆帧，主线程每 100ms 取最新一帧渲染。
"""

import base64
import io
import time
import tkinter as tk

try:
    from PIL import Image, ImageTk, ImageDraw
    HAS_PIL = True
except Exception:
    HAS_PIL = False

from carapp.ui import theme


def _camera_hint(error):
    """把连接层的原因翻译成画面上的一句话，避免"已连接但黑屏"的误解。"""
    text = str(error or "")
    if "没有图像" in text:
        return "视频服务在线，但该话题没有图像数据\n请检查车端相机节点是否启动"
    if "中断" in text:
        return "画面连接中断，正在自动重试…"
    return ""


def draw_vision_boxes(img, vision):
    """Draw read-only detections onto ``img`` (source pixels -> image pixels).

    Kept as a plain function so the overlay can be tested without a Tk window.
    ``vision`` is ``{"objects": [VisionObject], "image_size": (w, h)}``.
    """
    draw = ImageDraw.Draw(img)
    width, height = img.size
    source_w, source_h = vision.get("image_size") or (width, height)
    scale_x = width / float(source_w) if source_w else 1.
    scale_y = height / float(source_h) if source_h else 1.
    for item in vision.get("objects") or ():
        x, y, box_w, box_h = item.box
        x, y = x * scale_x, y * scale_y
        box_w, box_h = box_w * scale_x, box_h * scale_y
        draw.rectangle((x, y, x + box_w, y + box_h), outline="#ffb000", width=2)
        draw.text((x + 3, max(0., y - 12)),
                  "%s %.2f" % (item.label, item.score), fill="#ffb000")
    return img


class CameraPanel(tk.Frame):
    def __init__(self, parent, ctx, compact=True, *, vehicle_id=None,
                 topic_width=30, title="实时画面"):
        super().__init__(parent, bg=theme.BG)
        self.ctx = ctx
        self.compact = compact
        self.vehicle_id = vehicle_id
        self.title = title
        self._topic_width = int(topic_width)
        self._pending = None
        self._last_frame = None
        self._imgtk = None
        self._recording = False
        self._last_size = None
        self._camera_session = None
        self._frame_camera = None
        self._build()
        self._subscribe()
        self.bind("<Destroy>", self._on_destroy, add="+")

    # ---------- 数据来源 ----------
    def session(self):
        """绑定的会话；跟随当前车时返回当前车会话（可能为 None）。"""
        registry = getattr(self.ctx.app, "registry", None)
        if registry is None:
            return None
        if self.vehicle_id:
            return registry.get(self.vehicle_id)
        return registry.active

    def _camera(self):
        if self.vehicle_id:
            session = self.session()
            return session.camera if session is not None else None
        return self.ctx.app.camera

    def _subscribe(self):
        if self.vehicle_id:
            # 每台车一条独立的帧通道，切车/换页都不会混进别人的画面。
            self.ctx.app.add_session_frame_listener(self.vehicle_id, self._on_frame)
        else:
            self.ctx.add_frame_listener(self._on_frame)

    def _on_destroy(self, event=None):
        # 面板重建（切换显示模式）时必须退订，否则旧面板会一直收帧。
        if event is not None and getattr(event, "widget", None) is not self:
            return
        try:
            if self.vehicle_id:
                self.ctx.app.remove_session_frame_listener(self.vehicle_id, self._on_frame)
            else:
                self.ctx.remove_frame_listener(self._on_frame)
        except Exception:
            pass

    # ---------- 界面 ----------
    def build_bar(self, parent):
        """工具条：话题下拉 + 重连 + 抓帧 + 录制 + 右上角帧率。"""
        cfg = self.ctx.cfg["camera"]
        bar = tk.Frame(parent, bg=theme.PANEL)
        bar.pack(fill="x", padx=0, pady=(0, 4))

        tk.Label(bar, text=self.title, bg=theme.PANEL, fg=theme.ACCENT,
                 font=theme.FONT_BOLD).pack(side="left", padx=(10, 10), pady=5)

        session = self.session()
        current = (session.camera_topic if session is not None
                   else getattr(self.ctx.app, "cam_topic", None)) \
            or cfg.get("default_topic", "/image_raw")
        self.var_topic = tk.StringVar(value=current)
        topics = cfg.get("topics", ["/image_raw"])
        self.cb = tk.OptionMenu(bar, self.var_topic, *topics,
                                command=lambda *_: self.reconnect())
        self.cb.config(bg=theme.PANEL_2, fg=theme.TEXT, relief="flat", bd=0,
                       highlightthickness=1, highlightbackground=theme.BORDER,
                       font=theme.FONT_SMALL, width=self._topic_width, anchor="w",
                       activebackground=theme.BORDER, activeforeground=theme.TEXT)
        self.cb["menu"].config(bg=theme.PANEL_2, fg=theme.TEXT,
                               activebackground=theme.BORDER, font=theme.FONT_SMALL)
        self.cb.pack(side="left", padx=(0, 8), pady=4)

        self.btn_conn = self._btn(bar, "重连" if self._narrow() else "重新连接", self.reconnect)
        self.btn_snap = self._btn(bar, "抓帧", self.snapshot)
        self.btn_rec = self._btn(bar, "录制" if self._narrow() else "开始录制", self.toggle_record)

        self.lbl_info = tk.Label(bar, text="", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                 font=theme.FONT_MONO)
        self.lbl_info.pack(side="right", padx=10)
        return bar

    def _build(self):
        self.build_bar(self)
        self.lbl_img = tk.Label(self, bg="#0b0b0b", fg=theme.TEXT_DIM,
                                text="等待摄像头数据…", font=theme.FONT)
        self.lbl_img.pack(fill="both", expand=True)

    def _narrow(self):
        """半宽面板（多车同屏）里放不下长文案，统一收短。"""
        return self._topic_width < 24

    def _rec_text(self, recording):
        if self._narrow():
            return "停止" if recording else "录制"
        return "停止录制" if recording else "开始录制"

    def _btn(self, parent, text, cmd, fg=None):
        b = tk.Button(parent, text=text, command=cmd, bg=theme.PANEL_2,
                      fg=fg or theme.TEXT, relief="flat", font=theme.FONT_SMALL,
                      activebackground=theme.BORDER, padx=10, pady=1)
        b.pack(side="left", padx=3, pady=4)
        return b

    # ---------- 动作 ----------
    def reconnect(self):
        topic = self.var_topic.get()
        if self.vehicle_id:
            session = self.session()
            if session is None:
                self.ctx.log("切换话题失败：这台车已不在连接列表中")
                return
            session.restart_camera(topic)
            self.ctx.log("切换 %s 的画面话题：%s" % (session.name, topic))
        else:
            self.ctx.app.start_camera(topic)
            self.ctx.log("切换图像话题：%s" % topic)
        self._recording = False
        self._pending = None
        self._last_frame = None
        self.btn_rec.config(text=self._rec_text(False), fg=theme.TEXT)

    def _save_vehicle(self):
        """抓帧/录像按车分开；跟随焦点的面板用当前车。"""
        return getattr(self, "vehicle_id", None) or getattr(self.ctx, "active_vehicle_id", "") or None

    def _save_dir(self, sub=""):
        """本机保存目录；旧测试的假 ctx.save_dir 只接受无参调用。"""
        vehicle = self._save_vehicle()
        try:
            return self.ctx.save_dir(sub, vehicle)
        except TypeError:
            return self.ctx.save_dir() if not sub else self.ctx.save_dir(sub)

    def snapshot(self):
        camera = self._camera()
        if not self._last_frame or camera is None or self._frame_camera is not camera:
            self.ctx.log("抓帧失败：还没有画面")
            return
        ts, payload, mode = self._last_frame
        ext = "jpg" if mode == "jpeg" else "png"
        # 按车分目录：两车同秒抓帧不会重名，也看得出是哪台车的画面。
        path = "%s/抓帧_%s.%s" % (self._save_dir(),
                                  time.strftime("%Y%m%d_%H%M%S"), ext)
        with open(path, "wb") as f:
            f.write(payload)
        self.ctx.log("抓帧已保存：%s（%.1f KB）" % (path, len(payload) / 1024))

    def toggle_record(self):
        cam = self._camera()
        if not cam:
            self.ctx.log("录制失败：摄像头未连接")
            return
        if not cam.recording:
            path = cam.start_record(self._save_dir("预览录像"))
            self._recording = True
            self.btn_rec.config(text=self._rec_text(True), fg=theme.WARN)
            self.ctx.log("开始录制（保存在本机）：%s" % path)
        else:
            path = cam.stop_record()
            self._recording = False
            self.btn_rec.config(text=self._rec_text(False), fg=theme.TEXT)
            self.ctx.log("录制结束：%s" % path)

    # ---------- 渲染 ----------
    def _on_frame(self, ts, payload, mode):
        self._pending = (ts, payload, mode)
        self._last_frame = self._pending
        self._frame_camera = self._camera()

    def _fit_box(self):
        """画面区的可用像素（按面板本身算，不看图像标签，避免缩放反馈循环）。"""
        try:
            w = self.winfo_width()
            h = self.winfo_height()
        except Exception:
            return None
        if w < 80 or h < 80:
            return None
        return w - 4, max(80, h - 40)   # 40 ≈ 工具条高度

    def on_tick(self, st):
        # Hidden notebook pages keep only the newest payload. Creating a Tk
        # image or decoding JPEGs here would duplicate the visible page's work.
        if not self.winfo_ismapped():
            return
        cam = self._camera()
        if self._frame_camera is not cam:
            self._pending = None
            self._last_frame = None
        recording = bool(cam and cam.recording)
        if self._recording != recording:
            self._recording = recording
            self.btn_rec.config(text=self._rec_text(recording),
                                fg=theme.WARN if recording else theme.TEXT)
        connected = bool(st.get("cam_connected"))
        switched = cam is not self._camera_session
        if switched or not connected:
            if switched:
                session = self.session()
                topic = (session.camera_topic if session is not None
                         else getattr(self.ctx.app, "cam_topic", None))
                if topic:
                    self.var_topic.set(topic)
                self._camera_session = cam
                # _pending 若还在，说明它属于新相机（旧相机的已在顶部被清掉）；
                # 没有新帧时才真正清屏，避免把上一台车的画面留在界面上。
                self._last_frame = self._pending
                if self._pending is None:
                    self._imgtk = None
                    self._last_size = None
                    self.lbl_img.config(image="", text="等待当前车辆的新画面…")
            hint = _camera_hint(st.get("cam_error"))
            self.lbl_info.config(text=hint or "等待画面，连接会自动重试")
            if not connected:
                # 同一台车暂时没帧时保留最后一帧：车端偶发丢帧不应该闪成黑屏，
                # 原因写在工具条上即可。换车时上面已经清空，不会串画面。
                self._pending = None
                return
        if not self._pending:
            return
        ts, payload, mode = self._pending
        self._pending = None

        try:
            if mode == "jpeg" and HAS_PIL:
                img = Image.open(io.BytesIO(payload))
                target, cal = st.get("tracking_target"), st.get("tracking_calibration")
                if self.var_topic.get() == "/image_raw" and (target or cal):
                    img = img.convert("RGB")
                    draw = ImageDraw.Draw(img)
                    w,h = img.size
                    if target:
                        a,b,c,d = target["bbox"]
                        draw.rectangle((a*w,b*h,c*w,d*h),outline="#00e5ff",width=3)
                        draw.ellipse((target["x"]*w-4,target["y"]*h-4,target["x"]*w+4,target["y"]*h+4),fill="#00e5ff")
                    if cal:
                        draw.line((0,cal["y"]*h,w,cal["y"]*h),fill="#00ff66",width=2)
                        draw.line((cal["x"]*w,0,cal["x"]*w,h),fill="#00ff66",width=2)
                # Read-only detection preview. Boxes come from the page's
                # background worker, never from this draw path.
                vision = st.get("vision_boxes")
                if self.var_topic.get() == "/image_raw" and vision:
                    if img.mode != "RGB":
                        img = img.convert("RGB")
                    img = draw_vision_boxes(img, vision)
                box = self._fit_box()
                if box:
                    aw, ah = box
                    scale = min(aw / float(img.width), ah / float(img.height), 1.0)
                    if scale < 0.999:
                        img = img.resize((max(1, int(img.width * scale)),
                                          max(1, int(img.height * scale))), Image.BILINEAR)
                photo = ImageTk.PhotoImage(img)
                self._last_size = img.size
            else:
                photo = tk.PhotoImage(data=base64.b64encode(payload).decode("ascii"))
                self._last_size = (photo.width(), photo.height())
            self._imgtk = photo  # 必须持有引用，否则被 GC 后图片消失
            self.lbl_img.config(image=photo, text="")
        except Exception as exc:
            self.lbl_img.config(text="图像解码失败：%s" % exc)

        if cam:
            size = st.get("cam_size") or self._last_size
            if self._narrow():
                text = "%.1f fps" % cam.fps()
            else:
                text = "%s | %.1f fps | %.1f Mbps" % (
                    ("%dx%d" % size) if size else "--", cam.fps(), cam.mbps())
            self.lbl_info.config(text=text)

    def on_close(self):
        cam = self._camera()
        if self._recording and cam:
            cam.stop_record()
