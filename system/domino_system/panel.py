"""Windows control panel. Tk stays on the main thread, camera and RTDE off it."""
from contextlib import redirect_stdout, redirect_stderr
from datetime import datetime
from importlib.util import find_spec
import json
import math
from pathlib import Path
from queue import Queue, Empty
from threading import Thread
import os
import tempfile
import time
import traceback
import tkinter as tk
from tkinter import filedialog, messagebox

import cv2

from .__main__ import main
from .scene import Calibration, load_settings, match, near, axis_period, axis_delta
from .robot import validate_run


def review_issue(reviewed, current, period, age):
    if age >= .45:
        return f"畫面延遲 {age:.2f} 秒"
    for color, name in (("red", "紅牌"), ("yellow", "黃牌"), ("blue", "藍牌")):
        if color not in current:
            return f"{name}未能辨識為唯一一張直立牌"
        a, b = reviewed[color], current[color]
        if not near(a, b, period):
            mm = 1000 * math.hypot(a.x - b.x, a.y - b.y)
            deg = abs(math.degrees(axis_delta(a.angle, b.angle, period)))
            return f"{name}辨識差異 {mm:.2f} mm、{deg:.1f}°"
    return None


class Session:
    def __init__(self, events, log):
        self.events, self.log = events, log
        self.reply = Queue()

    def write(self, text):
        self.events.put(("text", text))
        self.log.write(text)
        self.flush()
        return len(text)

    def flush(self):
        self.log.flush()

    def present(self, image, collector, moving, scene):
        # Only one frame in flight. An Enter response belongs to this frame.
        pair = (len(collector.pairs), collector.pixel, collector.retained) if collector else None
        self.events.put(("frame", (image, pair, moving, scene, time.monotonic())))
        try:
            return self.reply.get(timeout=4)
        except Empty:
            raise RuntimeError("控制台未回應，停止後續操作。")

    def work(self, args):
        result = 1
        try:
            with self.log, redirect_stdout(self), redirect_stderr(self):
                try:
                    result = main(args, ui=self)
                except BaseException:
                    traceback.print_exc()
        finally:
            self.events.put(("done", result))


class Panel:
    def __init__(self, root, base):
        self.root, self.base = root, Path(base)
        self.events = Queue()
        self.mode = self.pending = self.output = None
        self.cancel = self.moving = self.ready = self.armed = False
        self.config = self.base / "config.json"
        self.logs = self.base / "logs"
        self.buttons = {}
        root.title("骨牌控制台   /   UR3   •   Domino Row")
        root.geometry(f"{min(1280,root.winfo_screenwidth()-30)}x{min(820,root.winfo_screenheight()-85)}")
        root.minsize(920, 590)
        root.configure(bg="#edf1f5")
        root.option_add("*Font", "{Microsoft JhengHei UI} -15")
        head = tk.Frame(root, bg="#142334", padx=16, pady=10)
        head.pack(fill="x")
        tk.Label(head, text="骨牌控制台    /    UR3", font=("Microsoft JhengHei UI",-20,"bold"),
                 fg="white", bg="#142334").pack(side="left")
        self.state = tk.Label(head, bg="#142334", fg="#8ce2cf")
        self.state.pack(side="right")
        side = tk.Frame(root, bg="#edf1f5", width=246, padx=12, pady=6)
        side.pack(side="right", fill="y")
        side.pack_propagate(False)

        def button(key, text, action, parent=side, color="#ffffff"):
            b = tk.Button(parent, text=text, command=action, relief="flat", bg=color,
                          fg="#122639", activebackground="#b7eade", disabledforeground="#8894a1",
                          cursor="hand2", pady=4, bd=0, takefocus=False)
            self.buttons[key] = b
            if parent == side:
                b.pack(fill="x", pady=2)
            else:
                b.pack(side="left", expand=True, fill="x", padx=2)

        self.file = tk.Label(side, bg="#edf1f5", fg="#25485a", anchor="w", wraplength=215)
        self.file.pack(fill="x", pady=4)
        files = tk.Frame(side, bg="#edf1f5")
        files.pack(fill="x", pady=2)
        button("config", "選取設定檔", self.choose, files)
        button("index", "相機索引", self.pick_camera, files)
        for key, title in (("preview","01   即時預覽"), ("tcp","02   讀取手臂位置"),
                           ("calibrate","03   五點校正"), ("plan","04   試排 · 不移動"),
                           ("run","05   開啟執行前檢查"), ("push","06   推倒紅牌")):
            button(key, title, lambda k=key: self.start(k),
                   color="#f6cfab" if key in ("run","push") else "white")
        tools = tk.Frame(side, bg="#edf1f5")
        tools.pack(fill="x", pady=5)
        button("demo", "離線示範", lambda: self.start("demo"), tools)
        button("cameras", "掃描相機", lambda: self.start("cameras"), tools)
        button("logs", "開啟紀錄與照片", self.open_logs)
        self.help = tk.Label(side, justify="left", anchor="nw", wraplength=216,
                             fg="#33485d", bg="#edf1f5")
        self.help.pack(fill="both", expand=True, pady=8)
        tk.Label(side, text="結束操作不等於急停", fg="#992e1d", bg="#edf1f5").pack()

        self.log = tk.Text(root, height=5, font=("Consolas",-14), wrap="word", bg="#132333",
                           fg="#dee7ef", bd=0, padx=10, pady=6, state="disabled")
        self.log.pack(side="bottom", fill="x")
        bar = tk.Frame(root, bg="#edf1f5", pady=6)
        bar.pack(side="bottom", fill="x")
        for key, title in (("p","存圖"), ("t","記錄點"), ("u","撤回"), ("s","儲存校正")):
            button(key, title, lambda k=key: self.send(k), bar)
        button("arm", "核對完成", self.arm, bar, "#f6cfab")
        button("q", "結束目前操作", self.stop, bar, "#b6e4df")
        self.screen = tk.Canvas(root, bg="#0a1420", highlightthickness=0)
        self.screen.pack(fill="both", expand=True)
        self.screen.bind("<Button-1>", self.click)
        self.screen.bind("<Return>", self.confirm)
        root.bind("<Escape>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.idle("待命")
        if any(find_spec(m) is None for m in ("rtde_control","rtde_receive","rtde_io")):
            self.append("此 Python 缺少 ur-rtde。可離線示範與預覽，實機前需安裝 requirements-robot.txt。\n")
        root.after(20, self.tick)

    def append(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", text)
        if int(self.log.index("end").split(".")[0]) > 600:
            self.log.delete("1.0", "101.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def enable(self, *keys):
        for k, b in self.buttons.items():
            b.configure(state="normal" if k in keys or k=="logs" else "disabled")

    def idle(self, status):
        self.anchor = None
        self.streak = 0
        self.mode = self.pending = self.queued = None
        self.armed = self.cancel = self.ready = self.moving = False
        self.screen.delete("all")
        self.screen.create_text(32, 38, anchor="nw", fill="#a2ddd0", font=("Microsoft JhengHei UI",-20),
                                text="選擇「即時預覽」開啟相機\n\n沒有設備？先按「離線示範」")
        self.file.configure(text=self.config.name)
        keys = ["config","demo","preview","tcp","calibrate","plan","cameras"]
        try:
            cfg = load_settings(self.config)
            if cfg["camera"]["source"] == "opencv":
                keys.append("index")
                self.buttons["index"].configure(text=f'相機 {cfg["camera"]["index"]} ▾')
            self.period = axis_period(cfg)
            validate_run(cfg, Calibration(cfg))
        except Exception as exc:
            notice = "執行已鎖定，請校正或選取有效校正檔。"
            if "needs measured XY calibration" not in str(exc):
                self.append(f"\n{notice}\n{exc}\n")
        else:
            keys += ["run", "push"]
            notice ="設定已通過檢查。請確認相機、TCP、夾爪和現場與校正時相同。"
        self.state.configure(text=status)
        self.help.configure(text=notice+"\n\n每次完成預覽，先按下方「結束目前操作」再進下一步。")
        self.enable(*keys)

    def choose(self):
        path = filedialog.askopenfilename(initialdir=self.base, filetypes=[("設定檔","*.json")])
        if path:
            self.config = Path(path)
            self.idle("已選取設定")

    def pick_camera(self):
        menu = tk.Menu(self.root, tearoff=False)
        for i in range(5):
            menu.add_command(label=f"相機 {i}", command=lambda n=i: self.change_camera(n))
        b = self.buttons["index"]
        menu.tk_popup(b.winfo_rootx(), b.winfo_rooty()+b.winfo_height())

    def change_camera(self, index):
        try:
            cfg = load_settings(self.config)
            if cfg["camera"]["index"] == index:
                return
            cfg["camera"]["index"] = index
            spec = cfg["calibration"]
            spec.update(image_px=[], robot_xy_m=[], require_paired_points=True)
            for key in ("check_px", "check_xy_m", "camera_settings"):
                spec.pop(key, None)
            path = self.base / f"camera-{index}-{datetime.now():%m%d-%H%M%S-%f}.json"
            with path.open("x", encoding="utf-8") as out:
                json.dump(cfg, out, indent=2)
        except Exception as exc:
            self.append(f"切換相機失敗：{exc}\n")
            return
        self.config = path
        self.idle("相機已切換，請預覽並重新校正")

    def open_logs(self):
        self.logs.mkdir(parents=True, exist_ok=True)
        os.startfile(self.logs)

    def start(self, mode):
        if self.mode or self.buttons[mode]["state"] == "disabled":
            return
        extend = False
        if mode == "calibrate" and self.buttons["run"]["state"] == "normal":
            extend = messagebox.askyesnocancel(
                "擴大校正範圍", "是否保留原有量測點？\n\n相機、工作台、工具及 TCP 均未改變時，"
                "選「是」補量外圍和獨立驗證點。\n選「否」從頭校正。", parent=self.root)
            if extend is None:
                return
        stamp = datetime.now().strftime("%m%d-%H%M%S-%f")
        try:
            self.logs.mkdir(parents=True, exist_ok=True)
            log = (self.logs / f"panel-{stamp}.log").open("x", encoding="utf-8")
        except OSError:
            self.logs = Path(tempfile.gettempdir()) / "DominoRow"
            self.logs.mkdir(parents=True, exist_ok=True)
            log = (self.logs / f"panel-{stamp}.log").open("x", encoding="utf-8")
        args = ["--config", str(self.config), mode]
        if mode == "demo":
            args = ["demo", "--view"]
        if mode == "calibrate":
            self.output = self.base / f"calibrated-{stamp}.json"
            args += ["--output", str(self.output)]
            if extend:
                args.append("--extend")
        self.mode = mode
        self.enable()
        self.state.configure(text=self.buttons[mode]["text"]+"   ·   準備中")
        self.help.configure(text="請稍候，訊息與錯誤會顯示在下方。")
        self.screen.delete("all")
        self.append(f"\n紀錄檔 {log.name}\n")
        self.session = Session(self.events, log)
        Thread(target=self.session.work, args=(args,), daemon=False).start()

    def click(self, e):
        if self.mode not in ("preview","calibrate","demo") or self.buttons["p"]["state"] != "normal":
            return
        left, top, scale_x, scale_y, w, h = self.mapping
        if left <= e.x < left+w and top <= e.y < top+h:
            self.queue_action((-1, (int((e.x-left)*scale_x), int((e.y-top)*scale_y))))

    def queue_action(self, action):
        if self.pending is not None:
            self.pending = action
        else:
            self.queued = action
        self.enable("q")

    def send(self, key):
        if self.buttons[key]["state"] == "normal":
            self.queue_action((ord(key), None))

    def arm(self):
        if (self.mode in ("run","push") and self.ready and not self.moving and not self.cancel
                and not self.armed and time.monotonic() - self.shown < .45):
            self.armed = True
            self.reviewed = self.scene
            self.anchor = self.reviewed
            self.screen.focus_set()

    def confirm(self, event):
        if (self.mode in ("run","push") and self.armed and self.ready and not self.moving
                and not self.cancel and time.monotonic()-self.shown < .45):
            self.queue_action((13, None))
            self.armed = False

    def stop(self):
        if self.mode in ("preview","demo","run","push","calibrate"):
            self.cancel = True
            self.armed = False
            self.state.configure(text="等待結束 · 已送出的動作可能繼續")
            self.enable()

    def close(self):
        if self.mode:
            self.stop()
            self.append("請等目前操作結束後再關閉控制台。\n")
        else:
            self.root.destroy()

    def render(self, data):
        image, pair, self.moving, self.scene, self.shown = data
        self.ready = len(self.scene) == 3
        if self.mode in ("run","push") and not self.moving:
            age =time.monotonic() - self.shown
            if self.armed or self.queued == (13, None):
                issue = review_issue(self.reviewed, self.scene, self.period, age)
                if issue:
                    self.armed = False
                    self.queued = None
                    self.session.write(f"核對取消，{issue}。請再次核對。\n")
            if not self.ready or age >= .45:
                self.anchor, self.streak = None, 0
            elif self.anchor is None or not match(self.anchor, self.scene, self.period):
                self.anchor, self.streak = self.scene, 1
            else:
                self.streak = min(4, self.streak + 1)
            self.ready = self.streak == 4
        h, w = image.shape[:2]
        cw, ch = self.screen.winfo_width(), self.screen.winfo_height()
        scale = min(cw/w, ch/h)
        dw, dh = max(1, round(w*scale)), max(1, round(h*scale))
        left, top = (cw-dw)//2, (ch-dh)//2
        self.mapping = (left, top, w/dw, h/dh, dw, dh)
        pixels = cv2.cvtColor(cv2.resize(image, (dw,dh)), cv2.COLOR_BGR2RGB)
        self.photo = tk.PhotoImage(data=f"P6\n{dw} {dh}\n255\n".encode()+pixels.tobytes(), format="PPM")
        self.screen.delete("all")
        self.screen.create_image(left, top, image=self.photo, anchor="nw")
        self.pending, self.queued = self.queued or (-1, None), None
        if self.pending != (-1, None):
            return
        keys = ["q"]
        if not self.moving:
            keys.append("p")
        hint = "彩色十字應落在頂面中心。灰線表示輪廓未通過檢查。\n\n點畫面讀取像素，按存圖保存原圖與疊圖。"
        if pair:
            n, pixel, retained = pair
            hint = f"已記錄 {n} 點。先量外圍四點，最後量區內獨立點。\n\n"
            if retained:
                hint = (f"保留 {retained} 點，新增 {n-retained} 點。先量框外標記，"
                        "最後在新增區域量一個獨立點。\n\n")
            if pixel is not None:
                keys.append("t")
                hint += f"已選 {pixel}。空夾爪對準同一標記正上方、留間隙，停穩後按「記錄點」。"
            else:
                hint += "請點選與頂面等高的標記中心。"
                if n >= max(5, retained+2):
                    keys.append("s")
                    hint += " 若最後一點為獨立點，可儲存校正。"
            if n > retained or pixel is not None:
                keys.append("u")
        if self.mode in ("run","push"):
            push = self.mode == "push"
            if self.moving or not self.ready:
                self.armed = False
                hint = ("執行中，請看畫面與下方紀錄。人員保持淨空。" if self.moving else
                        f"等待三色各一塊站立牌，連續穩定 {self.streak}/4 幀。")
            elif push:
                if not self.armed:
                    keys.append("arm")
                hint = ("三塊須已排在紅、黃、藍目標位置。夾爪會張開，從紅牌後方以夾取高度"
                        "朝黃牌推，再回到目前位置。確認推牌路徑、牌倒下的範圍及人員淨空。\n\n")
                hint += "按 Enter 推倒紅牌。" if self.armed else "全部確認後按「核對完成」。"
            else:
                if not self.armed:
                    keys.append("arm")
                hint = "確認 TCP、夾放高度、夾爪、路徑及人員淨空，核對畫面和試排。\n\n"
                hint += "按 Enter 開始實機搬運。" if self.armed else "全部確認後按「核對完成」。"
        if not self.cancel:
            self.state.configure(text=self.buttons[self.mode]["text"] + ("   ·   執行中" if self.moving else ""))
            self.help.configure(text=hint)
            self.enable(*keys)

    def tick(self):
        try:
            if self.pending:
                reply = (27, None) if self.cancel else self.pending
                self.pending = None
                self.session.reply.put(reply)
            while True:
                kind, data = self.events.get_nowait()
                if kind == "text":
                    self.append(data)
                elif kind == "frame":
                    if self.cancel:
                        self.session.reply.put((27, None))
                    else:
                        self.render(data)
                elif kind == "done":
                    status = "操作完成" if not data else "未完成 · 請查看下方紀錄"
                    if self.mode == "calibrate" and not data and self.output.is_file():
                        self.config = self.output
                        status = "校正成功 · 已套用新設定"
                    self.idle(status)
        except Empty:
            pass
        except Exception:
            self.stop()
            self.append(traceback.format_exc())
        finally:
            self.root.after(20, self.tick)


def launch(base):
    root = tk.Tk()
    Panel(root, base)
    root.mainloop()
