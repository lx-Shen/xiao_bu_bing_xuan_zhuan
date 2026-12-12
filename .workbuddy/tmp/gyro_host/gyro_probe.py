#!/usr/bin/env python3
"""陀螺仪原始字节探测 v2
- 同时按 21 / 23 两种帧长验证
- 抓到第一个合法帧就打印原始字节 + 解析出的四个角
- 每秒打印统计 + 一段原始样本

用法:  python gyro_probe.py COM5
"""
import struct
import sys
import time

try:
    import serial
except ImportError:
    print("需要 pyserial:  python -m pip install pyserial")
    sys.exit(1)

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

HDR = b"\x5a\xa5"
TAIL = b"\x0d\x0a"


def scan_frames(data, flen, ck_idx, tail_idx, first_out):
    """返回 (好帧数, 坏帧数, channel分布)，同时把首个合法帧存入 first_out"""
    good = bad = 0
    chans = {}
    i = 0
    while True:
        i = data.find(HDR, i)
        if i < 0 or i + flen > len(data):
            break
        f = data[i:i + flen]
        if f[tail_idx:tail_idx + 2] == TAIL and (sum(f[:ck_idx]) & 0xFF) == f[ck_idx]:
            good += 1
            chans[f[2]] = chans.get(f[2], 0) + 1
            if first_out[0] is None:
                first_out[0] = bytes(f)
            i += flen
        else:
            bad += 1
            i += 1
    return good, bad, chans


def show_frame(f, flen):
    print("   原始: " + " ".join("{:02X}".format(x) for x in f))
    try:
        if flen == 23:
            r, p, y, t = struct.unpack_from("<ffff", f, 3)
            print("   解析(ch=%d, status=0x%02X): roll=%9.3f pitch=%9.3f yaw=%9.3f total=%10.3f"
                  % (f[2], f[19], r, p, y, t))
        else:
            y, t, p, r = struct.unpack_from("<ffff", f, 2)
            print("   解析: yaw=%9.3f total=%10.3f pitch=%9.3f roll=%9.3f"
                  % (y, t, p, r))
    except Exception as e:
        print("   解析失败: %s" % e)


print("打开 {} @ {} 8N1，Ctrl-C 停止".format(PORT, BAUD))
print("=" * 78)

try:
    sp = serial.Serial(PORT, BAUD, timeout=0.2)
except Exception as e:
    print("打不开串口: {}".format(e))
    sys.exit(1)

tail = b""
t0 = time.time()
last = t0
sec_bytes = 0
tot_bytes = 0
g23 = b23 = g21 = b21 = 0
f23 = [None]
f21 = [None]
shown23 = shown21 = False

try:
    while True:
        chunk = sp.read(4096)
        if not chunk:
            if time.time() - last >= 1.0:
                print("[{:6.1f}s] 没有数据".format(time.time() - t0))
                last = time.time()
            continue

        tot_bytes += len(chunk)
        sec_bytes += len(chunk)
        sample = bytes(chunk[:12])

        data = tail + chunk

        a, c, ch = scan_frames(data, 23, 20, 21, f23)
        g23 += a
        b23 += c

        a21, c21, _ = scan_frames(data, 21, 18, 19, f21)
        g21 += a21
        b21 += c21

        if not shown23 and f23[0] is not None:
            print("\n>>> 第一个合法的 23 字节帧:")
            show_frame(f23[0], 23)
            print()
            shown23 = True

        if not shown21 and f21[0] is not None:
            print("\n>>> 第一个合法的 21 字节帧:")
            show_frame(f21[0], 21)
            print()
            shown21 = True

        tail = data[-22:] if len(data) >= 22 else data

        now = time.time()
        if now - last >= 1.0:
            print("[{:6.1f}s] {:6d} B/s | 23B 好{:5d} 坏{:5d} | 21B 好{:5d} 坏{:5d} | 样本 {}".format(
                now - t0, sec_bytes, g23, b23, g21, b21,
                " ".join("{:02X}".format(x) for x in sample)))
            last = now
            sec_bytes = 0
            g23 = b23 = g21 = b21 = 0

except KeyboardInterrupt:
    print("\n停止。共收到 {} 字节".format(tot_bytes))
finally:
    try:
        sp.close()
    except Exception:
        pass
