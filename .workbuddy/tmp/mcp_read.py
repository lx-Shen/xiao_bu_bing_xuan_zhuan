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
    _id[0] += 1
    mid = _id[0]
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

def show(tag, r, limit=1800):
    print("\n===", tag, "===")
    if not r:
        print("NO RESPONSE"); return
    if "error" in r:
        print("ERROR:", json.dumps(r["error"], ensure_ascii=False)[:800]); return
    sc = r.get("result", {}).get("structuredContent")
    if sc is not None:
        print(json.dumps(sc, ensure_ascii=False)[:limit])
    else:
        print(json.dumps(r.get("result", {}), ensure_ascii=False)[:limit])

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                   "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

show("debug_start", call("debug_start", {"attach": False}, 90), 1200)
time.sleep(1.5)
show("debug_status", call("debug_status", {}, 30), 800)

VARS = ["chM1.target", "chM1.actual", "chM1.out",
        "chM2.target", "chM2.actual", "chM2.out",
        "chM3.target", "chM3.actual", "chM3.out",
        "chM4.target", "chM4.actual", "chM4.out",
        "g_spin_deg", "g_spin_w",
        "encM1.encoder_count", "encM2.encoder_count",
        "encM3.encoder_count", "encM4.encoder_count"]

r = call("variables_read", {"variables": VARS}, 45)
print("\n=== variables_read ===")
if r and "result" in r:
    sc = r["result"].get("structuredContent")
    if sc:
        print(json.dumps(sc, ensure_ascii=False)[:3000])
    else:
        print(json.dumps(r["result"], ensure_ascii=False)[:3000])
else:
    print(json.dumps(r, ensure_ascii=False)[:1500])

p.terminate()
