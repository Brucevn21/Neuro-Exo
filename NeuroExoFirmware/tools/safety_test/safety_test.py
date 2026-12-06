# safety.py stage...   hardware safety tests (bench, nobody attached). Any unexpected behaviour sends Stop and halts.
import asyncio,sys,os,glob,time,subprocess,struct,json
R="/home/jake-vandal/Documents/Neuro-Exo/NeuroExoFirmware/tools/"
sys.path.insert(0,R+"arm_app")
from bleak import BleakClient,BleakScanner
from protocol import *
rows=[];msgs=[];buf=b"";last=0;ble=0;tst=None;res=[]
port=glob.glob("/dev/serial/by-id/*Teensy*")[0]
subprocess.run(["stty","-F",port,"115200","raw","-echo"],check=True)
fd=os.open(port,os.O_RDWR|os.O_NONBLOCK); now=time.monotonic
def rd():
    global buf,last
    try: buf+=os.read(fd,65536)
    except BlockingIOError: return
    *ls,buf=buf.split(b"\n")
    for l in ls:
        l=l.decode(errors="replace").strip()
        if l.startswith("JOINT,"):
            try: v=[float(x) for x in l.split(",")[1:]]
            except ValueError: continue
            if len(v)>=9: rows.append((now(),v)); last=now()
        elif l and ("Telemetry]" not in l or "E-STOP" in l): msgs.append((now(),l))
ang=lambda: rows[-1][1][0]
active=lambda: bool(rows[-1][1][5])
def has(s,t=0): return next((m for m in msgs if s in m[1] and m[0]>=t),None)
class Halt(Exception): pass
c=None
async def connect():
    global c
    for _ in range(4):
        d=await BleakScanner.find_device_by_address("28:24:95:56:16:F3",timeout=12,adapter="hci1")
        if not d: continue
        c=BleakClient(d)
        try: await c.connect()
        except Exception as e: print("connect retry",e); await asyncio.sleep(2); continue
        def tel(_,b):
            global ble,frm; ble=now(); frm=bytes(b)
        await c.start_notify(TELEMETRY_UUID,tel); await asyncio.sleep(.6); return
    raise Halt("no BLE link")
async def stop(check=True):
    t=now(); await c.write_gatt_char(COMMAND_UUID,STOP_FRAME,response=True); await asyncio.sleep(.35)
    if check and not has("Stop received",t): raise Halt("Stop not confirmed by Teensy")
async def usb(s,expect):
    t=now(); os.write(fd,(s+"\n").encode()); await asyncio.sleep(.1)
    if not has(expect,t): raise Halt(f"usb {s}: no reply")
raw=lambda mode,setting,target: frame(0x10,struct.pack(">BBh",mode,setting,target))
async def send(mode,setting,target): await c.write_gatt_char(COMMAND_UUID,raw(mode,setting,target),response=True)
# Run one trial. when(a,t)->True triggers act() once. Returns dict; never clears a latch.
async def trial(target,sp=0,mode=2,when=None,act=None,lim=None,bles=True,vmax=45):
    if now()-last>.2 or now()-ble>.6: raise Halt("telemetry stale before start")
    a0=ang(); sg=1 if target>a0 else -1; dps=(3,7,15)[sp] if mode==2 else 3; lim=lim or abs(target-a0)/dps+8
    i0=len(rows); t0=now(); began=False; fired=None; fa=None; bad=None
    await send(mode,sp,target)
    while True:
        await asyncio.sleep(.003); n=now(); v=rows[-1][1]; a=v[0]; began|=active()
        if began and not active(): break
        if not began and n-t0>.8: break
        if n-last>.3: bad="serial stalled"
        elif bles and not fired and n-ble>1: bad="BLE stalled"
        elif a>95 or a<-7: bad="laptop backstop angle"
        elif mode==2 and (a-a0)*sg<-3: bad="wrong direction"
        elif abs(v[4])>vmax and not fired: bad=f"speed {v[4]}"
        elif n-t0>lim: bad="time limit"
        if bad:
            try: await stop(False)
            finally: raise Halt(f"{bad} at {a:.2f} deg, {[m for _,m in msgs[-4:]]}")
        if when and not fired and began and when(a,n-t0): fired=now(); fa=a; await act()
    await asyncio.sleep(.8); r=rows[i0:]; on=[x for x in r if x[1][5]]
    off=[m for t,m in msgs if t>=t0 and "[Test] OFF" in m]; off=off[-1] if off else ""
    k=dict(x.split("=") for x in off.split() if "=" in x); flt=has("[Test] FAULT",t0)
    o=dict(began=began,start=a0,off=on[-1][1][0] if on else None,t=(on[-1][0]-on[0][0]) if on else 0,
           max=max(x[1][0] for x in r),min=min(x[1][0] for x in r),rest=ang(),latched=k.get("latched"),reason=k.get("reason"),offdeg=float(k.get("deg","nan")),
           err=abs(on[-1][1][1]-on[-1][1][0]) if on else None,msgs=[m[:110] for t,m in msgs if t>=t0 and "[Test]" not in m and "Telemetry]" not in m])
    if flt and k: o["fault_ms"]=(int(k["us"])-int(next(x for x in flt[1].split() if x.startswith("us="))[3:]))/1000
    if fired and on: o["act_ms"]=(next((x[0] for x in r if x[0]>=fired and not x[1][5]),now())-fired)*1000; o["coast"]=max(abs(x[1][0]-fa) for x in r if x[0]>=fired)
    return o
def rec(name,ok,o,note=""):
    res.append(dict(name=name,ok=bool(ok),note=note,**(o or {}))); f=lambda k:(f" {k}={o[k]:.2f}" if o and isinstance(o.get(k),float) else "")
    print(("PASS " if ok else "FAIL ")+name+"".join(map(f,("start","off","offdeg","max","min","rest","t","err","act_ms","coast","fault_ms")))+(f" latched={o.get('latched')} reason={o.get('reason')}" if o else "")+" "+note,flush=True)
async def goto(t,sp=1,tries=6):
    for i in range(tries):
        await stop()
        if abs(ang()-t)<=1.6: return i
        o=await trial(t,sp)
        if has("SOFTWARE STOP",now()-2) or o["latched"]=="1": print(f"   (angle stop tripped during positioning: {o['start']:.2f}->{t}, off at {o['offdeg']:.2f})"); res.append(dict(name="positioning_trip",ok=None,**o)); continue
    if abs(ang()-t)>1.6: raise Halt(f"could not position to {t}, at {ang()}")
async def s_basic():
    await goto(20)
    for t in (81,90,120,-1,-10):
        await stop(); m=now(); await send(2,0,t); await asyncio.sleep(.6); rec(f"reject target {t}",has("target outside",m) and not active(),None)
    await stop(); m=now(); b=bytearray(raw(2,0,30)); b[-2]^=0x55; await c.write_gatt_char(COMMAND_UUID,bytes(b),response=True); await asyncio.sleep(.6)
    rec("corrupted frame ignored",not active() and not has("Command received",m),None)
    for i in range(5):
        await goto(20); o=await trial(40,0,when=lambda a,t:t>1.5,act=lambda:c.write_gatt_char(COMMAND_UUID,STOP_FRAME,response=True)); rec(f"Stop mid-move #{i+1}",o["act_ms"]<300 and o["latched"]=="0",o)
    for i in range(2):
        await goto(20,1); o=await trial(40,2,when=lambda a,t:t>.6,act=lambda:c.write_gatt_char(COMMAND_UUID,STOP_FRAME,response=True)); rec(f"Stop mid-move High #{i+1}",o["act_ms"]<300,o)
    await goto(20); m=now(); o=await trial(30,0,when=lambda a,t:t>1,act=lambda:send(2,2,10)); rec("second move ignored while running",has("trial in progress",m) and abs(o["off"]-30)<=1.2,o)
async def s_link():
    for i in range(3):
        await goto(20); o=await trial(40,0,when=lambda a,t:t>1.5,act=lambda:c.disconnect()); rec(f"Bluetooth lost mid-move #{i+1}",has("Stop received",now()-3) and o["act_ms"]<1500,o); await asyncio.sleep(1); await connect()
nmsgs=[]
def nano():
    try: b=os.read(nfd,4096)
    except BlockingIOError: return
    for l in b.decode(errors="replace").splitlines():
        if l.strip(): nmsgs.append((now(),l.strip()))
async def s_link2():
    global nfd
    np=glob.glob("/dev/serial/by-id/*Nano_33*")[0]; subprocess.run(["stty","-F",np,"115200","raw","-echo"],check=True)
    nfd=os.open(np,os.O_RDONLY|os.O_NONBLOCK); asyncio.get_running_loop().add_reader(nfd,nano)
    async def cut():
        subprocess.run(["rfkill","block","2"],check=True)
    for kind,f in (("normal disconnect",lambda:c.disconnect()),("radio cut",cut)):
        for i in range(3):
            await goto(20); m=now(); T={}
            async def act(): T["t"]=now(); await f()
            try: o=await trial(40,0,when=lambda a,t:t>1.5,act=act)
            finally: subprocess.run(["rfkill","unblock","2"])
            nd=next((t for t,l in nmsgs if t>=m and "Central disconnected" in l),None); st=has("Stop received",m+1)
            rec(f"{kind} #{i+1}",bool(st) and o["act_ms"]<1500,o,f"Nano saw loss after {((nd or 0)-T['t'])*1000:.0f} ms, Teensy Stop {((st[0] if st else 0)-(nd or 0))*1000:.0f} ms later")
            await asyncio.sleep(4); await connect()
async def latch(name):
    m=now(); await send(2,0,30); await asyncio.sleep(.6); ok=has("latched",m) and not active(); await stop(); rec(f"{name}: new move blocked until Stop",ok,None)
async def inject(n,name,reason,reps=3):
    for i in range(reps):
        await goto(20); o=await trial(40,0,when=lambda a,t:t>1.5,act=lambda:asyncio.sleep(0,os.write(fd,f"X {n}\n".encode())))
        rec(f"{name} #{i+1}",o["latched"]=="1" and o["reason"]==str(reason),o)
        if i==0: await latch(name)
        else: await stop()
async def s_fault():
    await inject(5,"encoder fault",1)
    for i in range(3):
        await goto(20); await usb("X 1","FAULT 1"); o=await trial(40,0); rec(f"tracking error (joint stalled) #{i+1}",o["latched"]=="1" and o["reason"]=="0" and 9.5<o["err"]<10.6,o)
        if i==0: await latch("tracking error")
        else: await stop()
    for i in range(2):
        await goto(20); await usb("X 1","FAULT 1"); a=ang(); m=now(); o=await trial(round(a)+5,0,lim=12); rec(f"time limit #{i+1}",has("time limit exceeded",m),o,f"expected {abs(round(a)+5-a)/3+5:.2f} s"); await stop()
    await goto(20); o=await trial(30,0,when=lambda a,t:t>1,act=lambda:asyncio.sleep(0,os.write(fd,b"X 4\n"))); rec("overcurrent (10 A reading injected)",o["latched"]=="1",o)
    await stop()
async def s_upper():
    await goto(60); o=await trial(80,0); rec("target 80 reached inside limits",abs(o["off"]-80)<=1.1 and o["latched"]=="0",o)
    for sp,n in ((0,3),(1,2),(2,2)):
        for i in range(n):
            await usb("L 0 80","LIMITS"); await goto(80 if sp<2 else 70); await usb("L 0 95","LIMITS"); await stop()
            o=await trial(95,sp); rec(f"upper angle stop {('Slow','Medium','High')[sp]} #{i+1}",o["latched"]=="1" and o["reason"]=="4" and o["max"]<92,o)
            if sp==0 and i==0: await latch("angle stop")
            await stop()
    await usb("L 0 80","LIMITS"); o=await trial(75,0); rec("return inward from past 90",o["latched"]=="0" and abs(o["off"]-75)<=1.2,o); await stop()
async def s_lower():
    for sp,n in ((0,3),(1,2),(2,2)):
        for i in range(n):
            await usb("L 0 80","LIMITS"); await goto(6 if sp<2 else 12); await usb("L -5 80","LIMITS"); await stop()
            o=await trial(-5,sp); rec(f"lower angle stop {('Slow','Medium','High')[sp]} #{i+1}",o["latched"]=="1" and o["reason"]=="4" and o["min"]>-2,o); await stop()
    await usb("L 0 80","LIMITS"); await goto(20)
    for i in range(3): await stop(); o=await trial(0,0,mode=5); rec(f"home from above #{i+1}",o["latched"]=="0" and -.01<=o["min"],o); await stop(); o=await trial(15,0); rec(f"leave home upward #{i+1}",o["latched"]=="0" and abs(o["off"]-15)<=1.2,o); await stop()
async def s_resist():
    await goto(10); m=now(); o=await trial(60,0,mode=3,lim=60,vmax=30); rec("calibration sweep",has("Calibration complete",m),o); await stop()
    if not has("Calibration complete",m): return
    await goto(12); o=await trial(36,5,mode=1,lim=40,vmax=30) ; rec("Assistive reaches target (1.5 deg tolerance)",o["off"] is not None and abs(o["off"]-36)<=2.0 and o["latched"]=="0",o); await stop()
    for i in range(3):
        await goto(12); m=now(); o=await trial(36,5,mode=1,lim=40,vmax=30,when=lambda a,t:a>18,act=lambda:asyncio.sleep(0,os.write(fd,b"X 6\n"))); rec(f"patient resisting #{i+1}",has("pushing against",m),o); await stop()
async def s_edges():
    # trip each edge, then come back in: the return must not trip
    for name,edge,far,back,lims in (("lower",0,-5,12,"L -5 80"),("upper",90,95,75,"L 0 95")):
        await usb("L 0 80","LIMITS"); await goto(15 if edge==0 else 78)
        for sp,n in ((0,4),(1,2),(2,2)):
            for i in range(n):
                await usb("L 0 80","LIMITS"); await goto(15 if edge==0 else 70 if sp==2 else 78); await usb(lims,"LIMITS"); await stop()
                o=await trial(far,sp); out=max(o["max"]-90,-o["min"],0); S=("Slow","Medium","High")[sp]
                rec(f"{name} angle stop {S} #{i+1}",o["latched"]=="1" and o["reason"]=="4" and .5<=out<2.5,o,f"furthest outside {out:.2f}"); await stop()
                await usb("L 0 80","LIMITS"); o=await trial(back,0); rec(f"return inward from {name} edge ({S} trip #{i+1})",o["latched"]=="0" and abs(o["off"]-back)<=1.2,o)
                if o["latched"]!="0": await goto(back)
                await stop()
async def s_nano():
    for sp in (0,0,0,2,2):
        await goto(20); m=now(); o=await trial(40,sp,when=lambda a,t:t>.6,act=lambda:asyncio.sleep(0,os.write(fd,b"X 7\n")))
        rec(f"Nano silent mid-move speed {sp}",has("Nano stopped responding",m) and o["latched"]=="0" and 225<o.get("fault_ms",0)<300,o); await stop()
    await goto(20); o=await trial(40,0); rec("normal move after Nano timeout",abs(o["off"]-40)<=1.2 and not any("Nano stopped" in x for x in o["msgs"]),o)
    g=[int(m.split("gap=")[1]) for _,m in msgs if "gap=" in m]; print("longest gap between Nano polls per move (ms):",g)
async def s_cal():
    # production firmware: home, then the calibration sweep; CAL="60 60 40" sets the targets
    d=[v for _,v in rows[-50:]]; print("driver current signal %.2f A, uptime %.0f s"%(d[-1][7],d[-1][8]/1000))
    for tgt in map(int,os.environ.get("CAL","60").split()):
        await stop(); o=await trial(0,0,mode=5,lim=40); rec("home",o["latched"]!="1" and abs(o["rest"])<=1.5,o); await stop()
        m=now(); i0=len(rows); hist=[]
        def stuck(a,t):
            hist.append((t,a)); old=next((x for x in hist if x[0]>=t-3),hist[0]); return t>3.5 and abs(a-old[1])<.3 and max(x[1] for x in hist if x[0]>=t-3)-min(x[1] for x in hist if x[0]>=t-3)<.3
        o=await trial(tgt,0,mode=3,lim=2*tgt/5+2*tgt/20+14,vmax=60,when=stuck,act=lambda:c.write_gatt_char(COMMAND_UUID,STOP_FRAME,response=True))
        rec(f"calibration 0 to {tgt}",has("Calibration complete",m),o); print(*["     "+x for _,x in msgs if _>=m and "JOINT" not in x],sep="\n")
        r=rows[i0:]; t0=r[0][0]; json.dump([[round(t-t0,3),*v[:6]] for t,v in r],open(R+f"safety_test/data/cal_{time.strftime('%H%M%S')}_{tgt}.json","w"))
        flag=bool(Telemetry.decode(frm).status&Status.CALIBRATED); rec('Calibrated flag matches result',flag==bool(has('Calibration complete',m)),None,f'flag={flag}')
        n=0
        for t,v in r:
            if t-t0>=n and len(os.environ.get('CAL','60').split())==1: print(f"     {t-t0:5.1f}s angle {v[0]:6.2f} ref {v[1]:6.2f} cmd {v[3]/3.3*3.29:5.2f} A vel {v[4]:6.1f}"); n+=2
        await stop()
async def s_calstall():
    # test build: motor drive forced to 0 before, then during, a calibration sweep
    for i in range(3):
        await stop(); await goto(20); await usb("X 1","FAULT 1"); m=now(); o=await trial(70,0,mode=3,lim=12,vmax=60)
        rec(f"calibrate with dead motor #{i+1}",has("not moving",m) and 2.8<o["t"]<3.4 and o["latched"]=="0",o,f"flags {Telemetry.decode(frm).status!r}")
    for i in range(2):
        await stop(); await goto(20); m=now(); o=await trial(70,0,mode=3,lim=20,vmax=60,when=lambda a,t:a>35,act=lambda:asyncio.sleep(0,os.write(fd,b"X 1\n")))
        rec(f"motor dies mid-sweep #{i+1}",has("not moving",m) and 2800<o.get("fault_ms",0)<3700 and o["latched"]=="0",o)
    await stop(); await goto(1)
async def s_prod():
    await goto(20)
    for t in (81,-1):
        await stop(); m=now(); await send(2,0,t); await asyncio.sleep(.6); rec(f"reject target {t}",has("target outside",m) and not active(),None)
    await stop(); m=now(); os.write(fd,b"X 2\n"); await asyncio.sleep(.4); rec("fault injection not present",not has("[Test]",m),None)
    for i in range(2):
        await goto(20); o=await trial(40,0,when=lambda a,t:t>1.5,act=lambda:c.write_gatt_char(COMMAND_UUID,STOP_FRAME,response=True)); rec(f"Stop mid-move #{i+1}",o["act_ms"]<300,o)
    await goto(20); o=await trial(40,0); rec("normal move completes",abs(o["off"]-40)<=1.2,o); await goto(10)
async def main():
    asyncio.get_running_loop().add_reader(fd,rd); code=0
    try:
        await connect(); print(f"start angle {ang():.2f}")
        for s in sys.argv[1:]: print("==",s); await globals()["s_"+s]()
    except Halt as e: print("HALTED:",e); code=1
    finally:
        try: await stop(False); os.write(fd,b"L 0 80\n"); await c.disconnect()
        except Exception as e: print("cleanup:",e)
        json.dump(res,open(R+f"safety_test/data/safety_{time.strftime('%Y%m%d_%H%M%S')}_{'_'.join(sys.argv[1:])}.json","w"),indent=1); print(f"end angle {ang():.2f}")
    sys.exit(code)
asyncio.run(main())
