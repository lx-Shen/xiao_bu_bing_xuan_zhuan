import subprocess, json, os, threading, queue, time
CMD=[r"D:/software/Microsoft VS Code/Code.exe", r"c:/Users/Lenovo/AppData/Roaming/Code/User/globalStorage/bakesheep.emberprobe/mcp/emberprobe-mcp.js"]
ENV=dict(os.environ); ENV["ELECTRON_RUN_AS_NODE"]="1"
p=subprocess.Popen(CMD,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=ENV,text=True,encoding="utf-8",errors="replace",bufsize=1)
q=queue.Queue(); threading.Thread(target=lambda:[q.put(l) for l in p.stdout],daemon=True).start()
i=[0]
def rpc(m,pa=None,t=120):
    i[0]+=1; mid=i[0]; o={"jsonrpc":"2.0","id":mid,"method":m}
    if pa is not None: o["params"]=pa
    p.stdin.write(json.dumps(o)+"\n"); p.stdin.flush()
    end=time.time()+t
    while time.time()<end:
        try: line=q.get(timeout=max(0.1,end-time.time()))
        except queue.Empty: break
        line=line.strip()
        if not line: continue
        try: j=json.loads(line)
        except: continue
        if j.get("id")==mid: return j
    return None
def call(n,a=None,t=120): return rpc("tools/call",{"name":n,"arguments":a or {}},t)
def sc(r):
    if not r: return None
    if "error" in r: return {"__err__":r["error"]}
    return r.get("result",{}).get("structuredContent")
rpc("initialize",{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"wb","version":"1"}},20)
p.stdin.write(json.dumps({"jsonrpc":"2.0","method":"notifications/initialized"})+"\n"); p.stdin.flush()
print("status:", json.dumps(sc(call("debug_status",{})),ensure_ascii=False)[:200])
print("stop:", json.dumps(sc(call("debug_control",{"action":"stop"})),ensure_ascii=False)[:200])
elf=os.path.abspath("build/Debug/xiao_bu_bing_xuan_zhuan.elf")
r=sc(call("flash_program",{"elf":elf},180))
print("flash:", json.dumps(r,ensure_ascii=False)[:400])
print("start:", json.dumps(sc(call("debug_start",{})),ensure_ascii=False)[:200])
print("cont:", json.dumps(sc(call("debug_control",{"action":"continue"})),ensure_ascii=False)[:200])
p.terminate()
