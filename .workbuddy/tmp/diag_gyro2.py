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
    msg = {"jsonrpc": "2.0", "id": mid, "method": method}
    if params is not None:
        msg["params"] = params
    p.stdin.write(json.dumps(msg, ensure_ascii=False) + "\n"); p.stdin.flush()
    end = time.time() + timeout
    while time.time() < end:
        try:
            line = q.get(timeout=max(0.1, end - time.time()))
        except queue.Empty:
            break
        line = line.strip()
        if not line:
            continue
        try:
            o = json.loads(line)
        except Exception:
            continue
        if o.get("id") == mid:
            return o
    return None

def call(name, args=None, timeout=60):
    return rpc("tools/call", {"name": name, "arguments": args or {}}, timeout)

def show(tag, r, limit=1600):
    print("\n===", tag, "===")
    if not r:
        print("NO RESPONSE"); return None
    if "error" in r:
        print("ERROR:", json.dumps(r["error"], ensure_ascii=False)[:700]); return None
    res = r.get("result", {})
    sc = res.get("structuredContent")
    txt = sc if sc is not None else res
    print(json.dumps(txt, ensure_ascii=False)[:limit])
    return txt

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                   "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

show("probe_list", call("probe_list", {}, 40), 900)
show("chip_read", call("chip_read", {}, 60), 900)
show("debug_status", call("debug_status", {}, 30), 900)

VARS = ["g_gyro_frames", "g_gyro_bad", "g_gyro_yaw_total", "g_gyro_rate",
        "g_spin_deg", "g_spin_w"]
show("variables_read", call("variables_read", {"variables": VARS}, 60), 2000)

# 采样 4 秒，看 frames 是否上涨
r = call("variables_sample", {"variables": VARS, "count": 8, "intervalMs": 500}, 120)
print("\n=== variables_sample(8x500ms) ===")
if r and "result" in r:
    sc = r["result"].get("structuredContent") or r["result"]
    s = json.dumps(sc, ensure_ascii=False)
    print(s[:4000])
elif r:
    print(json.dumps(r, ensure_ascii=False)[:1000])

p.terminate()
