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
def show(tag, r, limit=1800):
    print("\n===", tag, "===")
    if not r: print("NO RESPONSE"); return None
    if "error" in r: print("MCP-ERR:", json.dumps(r["error"], ensure_ascii=False)[:500]); return None
    res = r.get("result", {}); sc = res.get("structuredContent"); txt = sc if sc is not None else res
    print(json.dumps(txt, ensure_ascii=False)[:limit]); return txt

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

for t in rpc("tools/list", None, 30)["result"]["tools"]:
    if t["name"] in ("debug_evaluate", "debug_start", "debug_control"):
        print("\n--- schema:", t["name"], "---")
        print(json.dumps(t["inputSchema"], ensure_ascii=False)[:700])

# 1) 释放探针：停掉实时采样
show("sampling_stop", call("sampling_control", {"action": "stop"}, 60), 500)
time.sleep(1)

# 2) 附着到正在运行的固件（不重烧）
show("debug_start(attach)", call("debug_start", {"attach": True}, 90), 800)
time.sleep(1.5)
show("debug_status", call("debug_status", {}, 30), 500)
p.terminate()
