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
def val(tag, r, limit=900):
    if not r: print(tag, "-> NO RESPONSE"); return None
    if "error" in r: print(tag, "-> MCP-ERR", json.dumps(r["error"], ensure_ascii=False)[:300]); return None
    res = r.get("result", {}); sc = res.get("structuredContent"); txt = sc if sc is not None else res
    s = json.dumps(txt, ensure_ascii=False)
    print(tag, "->", s[:limit])
    return txt

rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "wb", "version": "1"}}, 20)
p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n"); p.stdin.flush()

call("sampling_control", {"action": "stop"}, 60)
time.sleep(0.8)
val("debug_start", call("debug_start", {"attach": True}, 90), 400)
time.sleep(1.5)
st = val("status", call("debug_status", {}, 30), 300)
if st and isinstance(st, dict) and not st.get("paused"):
    val("pause", call("debug_control", {"action": "pause"}, 40), 300)
    time.sleep(0.8)

EXPR = {
    "USART2_SR ": "*(unsigned int*)0x40004400",
    "USART2_DR ": "*(unsigned int*)0x40004404",
    "USART2_BRR": "*(unsigned int*)0x40004408",
    "USART2_CR1": "*(unsigned int*)0x4000440C",
    "USART2_CR2": "*(unsigned int*)0x40004410",
    "USART2_CR3": "*(unsigned int*)0x40004414",
    "GPIOA_AFR0": "*(unsigned int*)0x40020020",
    "GPIOA_IDR ": "*(unsigned int*)0x40020010",
    "NVIC_ISER1": "*(unsigned int*)0xE000E104",
    "USART1_SR ": "*(unsigned int*)0x40011000",
    "USART1_CR1": "*(unsigned int*)0x4001100C",
}
for k, e in EXPR.items():
    val(k, call("debug_evaluate", {"expression": e}, 40), 260)

val("r_head", call("debug_evaluate", {"expression": "r_head"}, 30), 200)
val("r_tail", call("debug_evaluate", {"expression": "r_tail"}, 30), 200)
val("f_st  ", call("debug_evaluate", {"expression": "f_st"}, 30), 200)
val("g_frames", call("debug_evaluate", {"expression": "g_gyro_frames"}, 30), 200)

# 恢复运行
val("continue", call("debug_control", {"action": "continue"}, 40), 300)
time.sleep(0.5)
call("sampling_control", {"action": "start"}, 60)
p.terminate()
