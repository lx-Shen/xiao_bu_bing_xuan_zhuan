import subprocess, json, os, time, threading, queue, sys

CMD = [r"D:\software\Microsoft VS Code\Code.exe",
       r"c:\Users\Lenovo\AppData\Roaming\Code\User\globalStorage\bakesheep.emberprobe\mcp\emberprobe-mcp.js"]
ENV = dict(os.environ); ENV["ELECTRON_RUN_AS_NODE"] = "1"
p = subprocess.Popen(CMD, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                     stderr=subprocess.PIPE, env=ENV, text=True,
                     encoding="utf-8", errors="replace", bufsize=1)
q = queue.Queue()
threading.Thread(target=lambda: [q.put(l) for l in p.stdout], daemon=True).start()
_id = [0]
def rpc(method, params=None, timeout=60):
    _id[0] += 1; mid = _id[0]
    m = {"jsonrpc": "2.0", "id": mid, "method": method}
    if params is not None: m["params"] = params
    p.stdin.write(json.dumps(m, ensure_ascii=False) + "\n"); p.stdin.flush()
    end = time.time() + timeout
    while time.time() < end:
        try: line = q.get(timeout=max(0.1, end - time.time()))
        except queue.Empty: break
        line = line.strip()
        if not line: continue
        try: o = json.loads(line)
        except Exception: continue
        if o.get("id") == mid: return o
    return None
def call(n, a=None, t=60): return rpc("tools/call", {"name": n, "arguments": a or {}}, t)
def num(tag, r):
    if not r or "error" in r:
        print(tag, "-> ERR", json.dumps(r, ensure_ascii=False)[:200] if r else None); return None
    sc = r.get("result", {}).get("structuredContent") or r.get("result", {})
    v = sc.get("result")
    print(tag, "->", v)
    try: return int(str(v).split()[0])
    except Exception: return None

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

call("sampling_control", {"action": "stop"}, 60)
time.sleep(0.8)
call("debug_start", {"attach": True}, 90)
time.sleep(1.5)
st = call("debug_status", {}, 30)
paused = (st or {}).get("result", {}).get("structuredContent", {}).get("paused")
print("paused:", paused)

def ev(expr):
    r = call("debug_evaluate", {"expression": expr}, 40)
    sc = (r or {}).get("result", {}).get("structuredContent") or {}
    return sc.get("result")

def bits(v, lo, hi):
    return format((v >> lo) & ((1 << (hi - lo + 1)) - 1), "0%db" % (hi - lo + 1))

pupdr = num("GPIOA_PUPDR", {"result": {"structuredContent": {"result": ev("*(unsigned int*)0x4002000C")}}})
moder = num("GPIOA_MODER", {"result": {"structuredContent": {"result": ev("*(unsigned int*)0x40020000")}}})
otyper = num("GPIOA_OTYPER", {"result": {"structuredContent": {"result": ev("*(unsigned int*)0x40020004")}}})
if moder is not None:
    print("  PA2 MODER =", bits(moder,4,5), " PA3 MODER =", bits(moder,6,7))
if pupdr is not None:
    print("  PA2 PUPDR =", bits(pupdr,4,5), " PA3 PUPDR =", bits(pupdr,6,7), "(01=上拉 10=下拉 00=浮空)")

print("\n-- 采样 PA3 / PA2 电平与 USART2.SR，连续 6 次 --")
for i in range(6):
    idr = ev("*(unsigned int*)0x40020010")
    sr  = ev("*(unsigned int*)0x40004400")
    try:
        i_, s_ = int(str(idr).split()[0]), int(str(sr).split()[0])
        print("  #%d IDR=0x%04X PA2=%d PA3=%d | SR=0x%02X RXNE=%d ORE=%d FE=%d NE=%d IDLE=%d"
              % (i+1, i_, (i_>>2)&1, (i_>>3)&1, s_, (s_>>5)&1, (s_>>3)&1, (s_>>1)&1, (s_>>2)&1, (s_>>4)&1))
    except Exception:
        print("  #%d raw idr=%s sr=%s" % (i+1, idr, sr))
    time.sleep(0.6)

call("debug_control", {"action": "continue"}, 40)
time.sleep(0.5)
call("sampling_control", {"action": "start"}, 60)
p.terminate()
