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
    p.stdin.write(json.dumps(m) + "\n"); p.stdin.flush()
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

def call(n, a=None, t=60):
    return rpc("tools/call", {"name": n, "arguments": a or {}}, t)

def sc(r):
    if not r: return None
    if "error" in r: return {"__err__": r["error"]}
    return r.get("result", {}).get("structuredContent")

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                   "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

print("TOOLS:", [t["name"] for t in rpc("tools/list")["result"]["tools"]])

print("\n== status before ==")
print(json.dumps(sc(call("debug_status")), ensure_ascii=False)[:400])

print("\n== debug_start (flash+run) ==")
print(json.dumps(sc(call("debug_start", {"attach": False}, 120)), ensure_ascii=False)[:600])

time.sleep(1.0)
print("\n== status after ==")
print(json.dumps(sc(call("debug_status")), ensure_ascii=False)[:400])

VARS = ["chM1.target", "chM1.actual", "chM1.out",
        "chM2.target", "chM2.actual", "chM2.out",
        "chM3.target", "chM3.actual", "chM3.out",
        "chM4.target", "chM4.actual", "chM4.out",
        "g_spin_deg", "g_spin_w"]

def dump(tag, count, interval):
    r = call("variables_sample", {"variables": VARS, "count": count, "intervalMs": interval}, 180)
    s = sc(r)
    print("\n=== %s ===" % tag)
    if not s:
        print(json.dumps(r, ensure_ascii=False)[:800]); return None
    smps = s.get("samples") or []
    keys = ["chM1.target","chM1.actual","chM1.out",
            "chM2.target","chM2.actual","chM2.out",
            "chM3.target","chM3.actual","chM3.out",
            "chM4.target","chM4.actual","chM4.out",
            "g_spin_deg","g_spin_w"]
    print("idx | M1_t M1_a M1_o | M2_t M2_a M2_o | M3_t M3_a M3_o | M4_t M4_a M4_o | th°   w°/s")
    for i, smp in enumerate(smps):
        vals = smp.get("values", smp) if isinstance(smp, dict) else smp
        row = []
        for k in keys:
            v = vals.get(k)
            if isinstance(v, dict): v = v.get("value")
            try: row.append(float(v))
            except Exception: row.append(float('nan'))
        print("%3d | %6.1f %6.1f %6.0f | %6.1f %6.1f %6.0f | %6.1f %6.1f %6.0f | %6.1f %6.1f %6.0f | %7.2f %6.2f" % tuple(row))
    return smps

dump("上电后 0~3s（斜坡段）", 12, 250)
time.sleep(0.5)
dump("稳态 3~9s", 12, 500)

print("\n[保持运行：车继续原地自旋，供人工掐表]")
p.terminate()
