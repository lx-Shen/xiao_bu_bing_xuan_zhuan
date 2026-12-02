import struct

def f32(b, o):
    return struct.unpack_from('<f', b, o)[0]

pid = open('pid_dump.bin', 'rb').read()
enc = open('enc_dump.bin', 'rb').read()

names = ['M1', 'M2', 'M3', 'M4']
print("================ PID 通道 ================")
for i, n in enumerate(names):
    o = i * 72
    kp, ki, kd = f32(pid, o), f32(pid, o + 4), f32(pid, o + 8)
    tgt, act, out = f32(pid, o + 12), f32(pid, o + 16), f32(pid, o + 20)
    err0, err1, integ = f32(pid, o + 24), f32(pid, o + 28), f32(pid, o + 32)
    en, st, cnt = pid[o + 36], pid[o + 37], pid[o + 38]
    win = struct.unpack_from('<3h', pid, o + 40)
    last_total, win_sum = struct.unpack_from('<ii', pid, o + 48)
    last_tick = struct.unpack_from('<I', pid, o + 56)[0]
    encp, rp, sp = struct.unpack_from('<III', pid, o + 60)
    print("--- %s ---" % n)
    print("  kp=%.3f ki=%.3f kd=%.3f" % (kp, ki, kd))
    print("  target=%.1f  actual=%.1f  out=%.1f" % (tgt, act, out))
    print("  err0=%.1f  integ=%.1f" % (err0, integ))
    print("  enable=%d stalled=%d stall_cnt=%d" % (en, st, cnt))
    print("  win=%s  win_sum=%d  last_total=%d" % (str(win), win_sum, last_total))
    print("  last_tick=%d  enc_ptr=%s read=%s set=%s" % (last_tick, hex(encp), hex(rp), hex(sp)))

print("================ 编码器 ================")
for i, n in enumerate(names):
    o = i * 24
    htim, ecnt, lecnt = struct.unpack_from('<Iii', enc, o)
    rpm = f32(enc, o + 12)
    hw = struct.unpack_from('<H', enc, o + 20)[0]
    d = struct.unpack_from('<b', enc, o + 22)[0]
    print("enc%s: htim=%s count=%d last_cnt=%d rpm=%.2f hw_cnt=%d dir=%d"
          % (n, hex(htim), ecnt, lecnt, rpm, hw, d))
