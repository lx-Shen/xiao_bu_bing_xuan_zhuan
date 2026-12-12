#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""陀螺仪上位机 —— 自动识别 21 / 23 字节帧

配套 STM32 小车项目的 use/gyro.c

功能:
    - 串口自动枚举、连接/断开
    - 同时用 21B / 23B 两种规则解析，谁对得上就显示谁
    - 实时显示 yaw / yaw_total / pitch / roll
    - 显示帧率、好帧、坏帧、字节率
    - 滚动显示原始十六进制，方便肉眼核对

运行:
    python tools/gyro_monitor.py
    或双击 tools/run_monitor.bat
"""

import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    messagebox_error = None
    import sys
    print("缺少 pyserial，请运行:  python -m pip install pyserial")
    sys.exit(1)

HDR = b"\x5a\xa5"
TAIL = b"\x0d\x0a"

# 两种候选帧格式
FMTS = {
    "21B": {
        "flen": 21, "ck": 18, "tail": 19,
        "yaw": 2, "total": 6, "pitch": 10, "roll": 14,
        "desc": "21B  yaw | total | pitch | roll",
    },
    "23B": {
        "flen": 23, "ck": 20, "tail": 21,
        "roll": 3, "pitch": 7, "yaw": 11, "total": 15,
        "desc": "23B  ch | roll | pitch | yaw | total | status",
    },
}

BAUDS = ["9600", "19200", "38400", "57600", "115200",
         "230400", "460800", "921600"]


def feed(buf, chunk, fmt):
    """把新字节喂进缓冲，返回 (好帧数, 坏帧数, 最后一个合法帧)"""
    flen = fmt["flen"]
    buf.extend(chunk)
    good = bad = 0
    last = None
    pos = 0
    n = len(buf)
    while True:
        i = buf.find(HDR, pos)
        if i < 0 or i + flen > n:
            break
        f = buf[i:i + flen]
        if f[fmt["tail"]:fmt["tail"] + 2] == TAIL and (sum(f[:fmt["ck"]]) & 0xFF) == f[fmt["ck"]]:
            good += 1
            last = bytes(f)
            pos = i + flen
        else:
            bad += 1
            pos = i + 1
    if pos > 0:
        del buf[:pos]
    if len(buf) > 8192:
        del buf[:len(buf) - 1024]
    return good, bad, last


def parse_vals(f, fmt):
    y = struct.unpack_from("<f", f, fmt["yaw"])[0]
    t = struct.unpack_from("<f", f, fmt["total"])[0]
    p = struct.unpack_from("<f", f, fmt["pitch"])[0]
    r = struct.unpack_from("<f", f, fmt["roll"])[0]
    return y, t, p, r


def hexs(b):
    return " ".join("{:02X}".format(x) for x in b)


class App:
    def __init__(self, root):
        self.root = root
        root.title("陀螺仪上位机  ·  自动识别 21/23 字节帧")
        root.geometry("900x660")
        root.minsize(820, 600)

        self.sp = None
        self.running = False
        self.thread = None

        self.buf21 = bytearray()
        self.buf23 = bytearray()
        self.cn21 = 0
        self.cn23 = 0
        self.bad21 = 0
        self.bad23 = 0
        self.bytes_acc = 0
        self.raw_acc = bytearray()
        self.last21 = None
        self.last23 = None
        self.t_last = time.time()

        self._build_ui()
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(200, self.tick)

    # ---------------- UI ----------------
    def _build_ui(self):
        top = ttk.Frame(self.root, padding=(10, 8))
        top.pack(fill="x")

        ttk.Label(top, text="串口").pack(side="left")
        self.cb_port = ttk.Combobox(top, width=34, state="readonly")
        self.cb_port.pack(side="left", padx=4)
        ttk.Button(top, text="刷新", width=6, command=self.refresh_ports).pack(side="left")

        ttk.Label(top, text="波特率").pack(side="left", padx=(14, 0))
        self.cb_baud = ttk.Combobox(top, width=9, values=BAUDS, state="readonly")
        self.cb_baud.set("115200")
        self.cb_baud.pack(side="left", padx=4)

        self.btn_conn = ttk.Button(top, text="连接", width=8, command=self.toggle)
        self.btn_conn.pack(side="left", padx=(10, 4))

        self.lbl_state = ttk.Label(top, text="未连接", foreground="#888")
        self.lbl_state.pack(side="left", padx=6)

        # ---- 统计 ----
        sf = ttk.LabelFrame(self.root, text="统计", padding=8)
        sf.pack(fill="x", padx=10, pady=(0, 6))

        self.stat_labels = {}
        items = [
            ("bytes", "字节率"), ("fmt", "识别格式"),
            ("f21", "21B 好/坏"), ("f23", "23B 好/坏"),
        ]
        for k, title in items:
            ttk.Label(sf, text=title, foreground="#666").grid(row=0, column=len(self.stat_labels), padx=14, sticky="w")
        self.stat_labels = {}
        for col, (k, _) in enumerate(items):
            lb = tk.Label(sf, text="--", font=("Consolas", 13), foreground="#1a4d8f")
            lb.grid(row=1, column=col, padx=14, sticky="w")
            self.stat_labels[k] = lb

        # ---- 姿态 ----
        vf = ttk.LabelFrame(self.root, text="姿态（度）", padding=8)
        vf.pack(fill="x", padx=10, pady=(0, 6))

        self.val_labels = {}
        titles = [("yaw", "yaw", "#b03a2e"), ("total", "yaw_total", "#1e8449"),
                  ("pitch", "pitch", "#1a5276"), ("roll", "roll", "#7d3c98")]
        for col, (k, title, color) in enumerate(titles):
            ttk.Label(vf, text=title, foreground="#666").grid(row=0, column=col, padx=16, sticky="w")
            lb = tk.Label(vf, text="--", font=("Consolas", 22, "bold"), foreground=color)
            lb.grid(row=1, column=col, padx=16, sticky="w")
            self.val_labels[k] = lb

        # ---- 原始 ----
        rf = ttk.LabelFrame(self.root, text="原始字节（最近 480 字节，滚动）", padding=4)
        rf.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        self.txt = tk.Text(rf, height=9, font=("Consolas", 9), wrap="char",
                           bg="#fbfbfb", fg="#333", relief="flat")
        sb = ttk.Scrollbar(rf, orient="vertical", command=self.txt.yview)
        self.txt.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt.pack(side="left", fill="both", expand=True)
        self.txt.insert("end", "点“连接”开始接收…\n")
        self.txt.configure(state="disabled")

    # ---------------- 串口 ----------------
    def refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        items = ["{}  ({})".format(p.device, p.description) for p in ports]
        self.cb_port["values"] = items
        if items:
            if self.cb_port.current() < 0:
                self.cb_port.current(0)
        else:
            self.cb_port.set("没有可用串口")

    def selected_port(self):
        s = self.cb_port.get()
        return s.split(" ")[0] if s else ""

    def toggle(self):
        if self.running:
            self.stop()
        else:
            self.start()

    def start(self):
        port = self.selected_port()
        if not port:
            messagebox.showwarning("提示", "先选一个串口")
            return
        baud = int(self.cb_baud.get())
        try:
            self.sp = serial.Serial(port, baud, timeout=0.1)
        except Exception as e:
            messagebox.showerror("打开失败", "{}\n\n可能原因：串口被别的程序占用（串口助手要关掉）".format(e))
            return

        self.running = True
        self.t_last = time.time()
        self.bytes_acc = 0
        self.cn21 = self.cn23 = self.bad21 = self.bad23 = 0
        self.buf21.clear()
        self.buf23.clear()
        self.raw_acc.clear()
        self.last21 = self.last23 = None

        self.btn_conn.configure(text="断开")
        self.lbl_state.configure(text="已连接 {} @ {}".format(port, baud), foreground="#1e8449")
        self.thread = threading.Thread(target=self.reader, daemon=True)
        self.thread.start()

    def stop(self, reason=None):
        self.running = False
        try:
            if self.sp:
                self.sp.close()
        except Exception:
            pass
        self.sp = None
        self.btn_conn.configure(text="连接")
        if reason:
            self.lbl_state.configure(text="已断开：" + reason, foreground="#b03a2e")
        else:
            self.lbl_state.configure(text="未连接", foreground="#888")

    def reader(self):
        while self.running and self.sp:
            try:
                chunk = self.sp.read(4096)
            except Exception as e:
                self.root.after(0, lambda err=str(e): self.stop(err))
                return
            if not chunk:
                continue

            self.bytes_acc += len(chunk)
            self.raw_acc.extend(chunk)
            if len(self.raw_acc) > 480:
                del self.raw_acc[:len(self.raw_acc) - 480]

            g, b, f = feed(self.buf21, chunk, FMTS["21B"])
            self.cn21 += g
            self.bad21 += b
            if f is not None:
                self.last21 = f

            g, b, f = feed(self.buf23, chunk, FMTS["23B"])
            self.cn23 += g
            self.bad23 += b
            if f is not None:
                self.last23 = f

    # ---------------- 刷新 ----------------
    def tick(self):
        now = time.time()
        dt = now - self.t_last
        if self.running and dt >= 0.5:
            bps = self.bytes_acc / dt
            r21 = self.cn21 / dt
            r23 = self.cn23 / dt
            self.stat_labels["bytes"].configure(text="{:.0f} B/s".format(bps))
            self.stat_labels["f21"].configure(text="{:d} / {:d}".format(self.cn21, self.bad21))
            self.stat_labels["f23"].configure(text="{:d} / {:d}".format(self.cn23, self.bad23))

            if max(r21, r23) < 1:
                self.stat_labels["fmt"].configure(text="未识别")
                fmt = None
            else:
                key = "21B" if r21 >= r23 else "23B"
                self.stat_labels["fmt"].configure(
                    text="{}  {:.0f}Hz".format(key, max(r21, r23)))
                fmt = FMTS[key]
                frame = self.last21 if key == "21B" else self.last23
                if frame:
                    y, t, p, r = parse_vals(frame, fmt)
                    self.val_labels["yaw"].configure(text="{:.2f}".format(y))
                    self.val_labels["total"].configure(text="{:.1f}".format(t))
                    self.val_labels["pitch"].configure(text="{:.2f}".format(p))
                    self.val_labels["roll"].configure(text="{:.2f}".format(r))

            self.bytes_acc = 0
            self.cn21 = self.cn23 = self.bad21 = self.bad23 = 0
            self.t_last = now

            if self.raw_acc:
                data = bytes(self.raw_acc)
                lines = []
                for k in range(0, len(data), 24):
                    lines.append(hexs(data[k:k + 24]))
                self.txt.configure(state="normal")
                self.txt.delete("1.0", "end")
                self.txt.insert("end", "\n".join(lines))
                self.txt.see("end")
                self.txt.configure(state="disabled")

        self.root.after(200, self.tick)

    def on_close(self):
        self.running = False
        try:
            if self.sp:
                self.sp.close()
        except Exception:
            pass
        self.root.destroy()


def main():
    root = tk.Tk()
    try:
        root.call("tk", "scaling", 1.25)
    except Exception:
        pass
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
