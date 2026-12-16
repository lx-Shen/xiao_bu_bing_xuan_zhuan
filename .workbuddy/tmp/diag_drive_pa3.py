import subprocess, json, os, time, threading, queue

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
def dump(tag, r, limit=700):
    if not r: print(tag, "-> NO RESPONSE"); return None
    if "error" in r: print(tag, "-> MCP-ERR", json.dumps(r["error"], ensure_ascii=False)[:400]); return None
    sc = r.get("result", {}).get("structuredContent") or r.get("result", {})
    print(tag, "->", json.dumps(sc, ensure_ascii=False)[:limit])
    return sc
def ev(expr):
    r = call("debug_evaluate", {"expression": expr}, 40)
    sc = (r or {}).get("result", {}).get("structuredContent") or {}
    return sc.get("result")

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

call("sampling_control", {"action": "stop"}, 60); time.sleep(0.8)
call("debug_start", {"attach": True}, 90); time.sleep(1.2)
st = (call("debug_status", {}, 30) or {}).get("result", {}).get("structuredContent") or {}
if not st.get("paused"):
    call("debug_control", {"action": "pause"}, 40); time.sleep(1.0)
print("paused:", ((call("debug_status", {}, 30) or {}).get("result", {}).get("structuredContent") or {}).get("paused"))

MODER = int(str(ev("*(unsigned int*)0x40020000")).split()[0])
PUPDR = int(str(ev("*(unsigned int*)0x4002000C")).split()[0])
ODR   = int(str(ev("*(unsigned int*)0x40020014")).split()[0])
IDR0  = int(str(ev("*(unsigned int*)0x40020010")).split()[0])
print("before: MODER=0x%08X PUPDR=0x%08X ODR=0x%08X IDR=0x%08X PA3=%d" % (MODER, PUPDR, ODR, IDR0, (IDR0 >> 3) & 1))

new_odr   = ODR | (1 << 3)
new_moder = (MODER & ~(0xC0)) | 0x40          # PA3 -> 通用推挽输出
print("写 ODR=0x%08X MODER=0x%08X" % (new_odr, new_moder))
dump("write", call("peripherals_write", {"writes": [
    {"target": "GPIOA.ODR", "value": new_odr},
    {"target": "GPIOA.MODER", "value": new_moder},
]}, 60), 900)
time.sleep(0.25)
IDR1 = int(str(ev("*(unsigned int*)0x40020010")).split()[0])
print("驱动高电平后: IDR=0x%08X  PA3=%d  -> %s" % (
    IDR1, (IDR1 >> 3) & 1,
    "能拉高，是软拉低/中等阻抗" if ((IDR1 >> 3) & 1) else "拉不起来，硬短路到地"))

dump("restore", call("peripherals_write", {"writes": [
    {"target": "GPIOA.MODER", "value": MODER},
    {"target": "GPIOA.ODR", "value": ODR},
]}, 60), 900)
time.sleep(0.2)
MODER2 = int(str(ev("*(unsigned int*)0x40020000")).split()[0])
PUPDR2 = int(str(ev("*(unsigned int*)0x4002000C")).split()[0])
IDR2 = int(str(ev("*(unsigned int*)0x40020010")).split()[0])
print("恢复后: MODER=0x%08X(原 0x%08X) PUPDR=0x%08X(原 0x%08X) IDR=0x%08X PA3=%d" % (
    MODER2, MODER, PUPDR2, PUPDR, IDR2, (IDR2 >> 3) & 1))

call("debug_control", {"action": "continue"}, 40); time.sleep(0.4)
call("sampling_control", {"action": "start"}, 60)
p.terminate()
