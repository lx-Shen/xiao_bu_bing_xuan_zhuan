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
def call(n, a=None, t=60): return rpc("tools/call", {"name": n, "arguments": a or {}}, t)
def sc(r):
    if not r: return None
    if "error" in r: return {"__error__": r["error"]}
    return r.get("result", {}).get("structuredContent")

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                   "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

print("status:", json.dumps(sc(call("debug_status")), ensure_ascii=False)[:200])
print("continue:", json.dumps(sc(call("debug_control", {"action": "continue"})), ensure_ascii=False)[:200])
time.sleep(1.2)

VARS = ["chM1.target", "chM1.actual", "chM2.actual", "chM3.actual", "chM4.actual",
        "g_spin_deg", "g_spin_w"]
r = call("variables_sample", {"variables": VARS, "count": 6, "intervalMs": 300}, 60)
s = sc(r)
print("\n=== sample ===")
if s and "samples" in s:
    for i, smp in enumerate(s["samples"]):
        vals = smp.get("values", smp)
        row = " | ".join(f"{k.replace('chM','M').replace('.actual','').replace('.target','_t')}={vals.get(k,{}).get('value') if isinstance(vals.get(k),dict) else vals.get(k)}" for k in VARS)
        print(f"[{i}] {row}")
else:
    print(json.dumps(s, ensure_ascii=False)[:1500])
