import subprocess, json, os, sys, threading, queue, time

CMD = [r"D:\software\Microsoft VS Code\Code.exe",
       r"c:\Users\Lenovo\AppData\Roaming\Code\User\globalStorage\bakesheep.emberprobe\mcp\emberprobe-mcp.js"]
ENV = dict(os.environ)
ENV["ELECTRON_RUN_AS_NODE"] = "1"

p = subprocess.Popen(CMD, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                     stderr=subprocess.PIPE, env=ENV, text=True,
                     encoding="utf-8", errors="replace", bufsize=1)

q = queue.Queue()
def reader():
    for line in p.stdout:
        q.put(line)
threading.Thread(target=reader, daemon=True).start()

def send(obj):
    p.stdin.write(json.dumps(obj, ensure_ascii=False) + "\n")
    p.stdin.flush()

def wait_for(mid, timeout=20):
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

send({"jsonrpc": "2.0", "id": 1, "method": "initialize",
      "params": {"protocolVersion": "2024-11-05", "capabilities": {},
                 "clientInfo": {"name": "wb", "version": "1"}}})
wait_for(1, 20)
send({"jsonrpc": "2.0", "method": "notifications/initialized"})

send({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
r = wait_for(2, 20)
if r:
    names = [t["name"] for t in r["result"]["tools"]]
    print("TOOLS:", ", ".join(names))
    for t in r["result"]["tools"]:
        if t["name"] in ("variables_read", "debug_status", "debug_start"):
            print("\n---", t["name"], "---")
            print(json.dumps(t["inputSchema"], ensure_ascii=False)[:1200])

for mid, name in ((3, "config_get"), (4, "debug_status")):
    send({"jsonrpc": "2.0", "id": mid, "method": "tools/call",
          "params": {"name": name, "arguments": {}}})
    r = wait_for(mid, 20)
    print("\n===", name, "===")
    print(json.dumps(r, ensure_ascii=False)[:2500] if r else "NO RESPONSE")

p.terminate()
