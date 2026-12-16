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

def show(tag, r, limit=1200):
    print("\n===", tag, "===")
    if not r:
        print("NO RESPONSE"); return None
    if "error" in r:
        print("MCP-ERR:", json.dumps(r["error"], ensure_ascii=False)[:600]); return None
    res = r.get("result", {})
    sc = res.get("structuredContent")
    txt = sc if sc is not None else res
    if isinstance(txt, dict) and txt.get("ok") is False:
        print("TOOL-ERR:", json.dumps(txt, ensure_ascii=False)[:900])
        return txt
    print(json.dumps(txt, ensure_ascii=False)[:limit])
    return txt

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                   "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

for t in rpc("tools/list", None, 30)["result"]["tools"]:
    if t["name"] in ("peripherals_read", "memory_read", "sampling_control"):
        print("\n--- schema:", t["name"], "---")
        print(json.dumps(t["inputSchema"], ensure_ascii=False)[:800])

# 固件是否活着：uwTick 是否上涨
r = call("variables_sample", {"variables": ["uwTick"], "count": 3, "intervalMs": 400}, 60)
print("\n=== uwTick 3x400ms ===")
if r and "result" in r:
    sc = r["result"].get("structuredContent") or {}
    print([s["values"]["uwTick"]["value"] for s in sc.get("samples", [])])
else:
    print(json.dumps(r, ensure_ascii=False)[:500])

show("svd_list", call("svd_list", {}, 40), 800)
show("peripherals_list(USART)", call("peripherals_list", {"query": "USART2"}, 40), 900)
p.terminate()
