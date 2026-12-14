"""Self-test: fake rtl_tcp with a drifting LNB -> proxy -> check a test tone stays put.

Usage: python tests/simulate.py [seconds] [speed] [scenario]
  scenarios: drift (default) | jump (250 Hz step at t=15 s) | dropout (beacon off 15-20 s)
             | weak (all signals 28 dB weaker, beacon still strongest)
Exit code 0 = PASS (test tone within 15 Hz of nominal after lock), 1 = FAIL."""
import os, socket, struct, threading, time, sys, subprocess
import numpy as np

FS = 1.92e6
CENTER = 739.655e6
TARGET = 10489.750e6 - 9750e6 - CENTER      # +95 kHz
SSB = [30000.0, -42000.0]                   # tones relative to beacon (absolute RF offsets)
def lnb_err(t):                             # Hz
    return 25000.0 + 3.0*t - 0.04*t*t/2 + 4*np.sin(2*np.pi*t/7)   # ramp + wobble

SCEN = 'drift'

def fake_server(port, secs, speed):
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port)); srv.listen(1)
    c, _ = srv.accept()
    c.sendall(b"RTL0" + struct.pack(">II", 5, 29))
    st = {"fs": FS, "center": CENTER}
    def rd():
        b = b""
        while True:
            d = c.recv(4096)
            if not d: return
            b += d
            while len(b) >= 5:
                cmd, v = struct.unpack(">BI", b[:5]); b = b[5:]
                if cmd == 1: st["center"] = v
                if cmd == 2: st["fs"] = v
    threading.Thread(target=rd, daemon=True).start()
    time.sleep(0.5)
    rng = np.random.default_rng(1)
    N = 65536; n0 = 0
    bits = rng.integers(0, 2, 4000)*2-1
    chips = np.repeat(bits, 2) * np.tile([1, -1], bits.size)   # Manchester @800 chips/s
    t_start = time.time()
    ph_b = ph_cw1 = ph_cw2 = ph_s = np.zeros(1)
    phs = {"b":0.0,"c1":0.0,"c2":0.0,"s0":0.0,"s1":0.0}
    while n0/FS < secs:
        t = (n0 + np.arange(N))/FS
        # BPSK envelope with smooth transitions
        u = t*800.0; i = u.astype(int); fr = u - i
        a_i = chips[i % chips.size]; a_n = chips[(i+1) % chips.size]
        sm = np.clip((fr-0.7)/0.3, 0, 1); sm = sm*sm*(3-2*sm)
        env = a_i + (a_n-a_i)*sm
        e = lnb_err(t)
        if SCEN == 'jump': e = e + 250.0*(t > 15)
        amp = 1.0
        if SCEN == 'dropout': amp = amp*((t < 15) | (t > 20))
        def integ(f0, key):
            ph = phs[key] + 2*np.pi*np.cumsum(f0)/FS
            phs[key] = ph[-1]; return ph
        sig = amp*env*np.exp(1j*integ(TARGET+e, "b"))
        sig += 0.8*np.exp(1j*integ(TARGET+e-250e3, "c1"))
        sig += 0.8*np.exp(1j*integ(TARGET+e+250e3, "c2"))
        for k, off in enumerate(SSB):
            sig += 0.3*np.exp(1j*integ(TARGET+e+off, f"s{k}"))*(1+0.5*np.sin(2*np.pi*3*t))
        sig = sig/ (1.0)
        sig = sig*30.0*(0.04 if SCEN == 'weak' else 1.0) + 12.0*(rng.standard_normal(N)+1j*rng.standard_normal(N))
        out = np.empty(2*N, np.uint8)
        out[0::2] = np.clip(np.rint(sig.real+127.5),0,255); out[1::2] = np.clip(np.rint(sig.imag+127.5),0,255)
        n0 += N
        wait = t_start + n0/FS/speed - time.time()
        if wait > 0: time.sleep(wait)
        try: c.sendall(out.tobytes())
        except OSError: return
    c.close()

if __name__ == "__main__":
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    speed = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    SCEN = sys.argv[3] if len(sys.argv) > 3 else 'drift'
    threading.Thread(target=fake_server, args=(2234, secs, speed), daemon=True).start()
    time.sleep(0.3)
    p = subprocess.Popen([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "qo100_lock.py"), "--upstream", "127.0.0.1:2234",
                          "--listen", "127.0.0.1:2235", "--lnb-error-khz", "20"])
    time.sleep(1.0)
    cl = socket.create_connection(("127.0.0.1", 2235))
    cl.sendall(struct.pack(">BI", 2, int(FS)) + struct.pack(">BI", 1, int(CENTER)))
    hdr = cl.recv(12)
    chunks = []; total = 0; need = int(secs*FS*2)
    cl.settimeout(10)
    t_begin = time.time()
    try:
        while total < need*0.98:
            d = cl.recv(1<<18)
            if not d: break
            chunks.append(d); total += len(d)
    except Exception as ex:
        print("client end", ex)
    p.terminate()
    raw = np.frombuffer(b"".join(chunks), np.uint8)
    raw = raw[: raw.size//2*2]
    x = (raw[0::2].astype(np.float32)-127.5) + 1j*(raw[1::2].astype(np.float32)-127.5)
    seg = 1<<19
    print("scenario:", SCEN)
    errs, evt = [], []
    for s in range(0, x.size-seg, seg*2):
        w = np.hanning(seg); X = np.fft.fft(x[s:s+seg]*w); df = FS/seg
        def tone(off):
            f0 = TARGET+off
            ks = np.arange(int((f0-3000)/df), int((f0+3000)/df))
            P = np.abs(X[ks % seg]); j = np.argmax(P)
            a,b,c = np.log(P[j-1]),np.log(P[j]),np.log(P[j+1]); d=0.5*(a-c)/(a-2*b+c)
            return (ks[j]+d)*df
        # tone near expected nominal (output) and near raw location
        tm = (s+seg/2)/FS
        o = tone(SSB[0])
        raw_exp = TARGET + lnb_err(tm) + SSB[0]
        ks = np.arange(int((raw_exp-3000)/df), int((raw_exp+3000)/df)); P=np.abs(X[ks%seg]); rj=(ks[np.argmax(P)])*df
        er = abs(o-(TARGET+SSB[0]))
        ev = {'jump': (15, 30), 'dropout': (15, 26)}.get(SCEN)
        if tm > 8:
            (evt if ev and ev[0] <= tm <= ev[1] else errs).append(er)
        print(f"t={tm:5.1f}s  out {o:11.2f}  nominal {TARGET+SSB[0]:11.2f}  err {o-(TARGET+SSB[0]):8.2f} Hz | unlocked would be off by {lnb_err(tm):9.1f} Hz")

    worst = max(errs) if errs else float("inf")
    ok = worst < 15.0
    if evt:
        print(f"worst error during the event window: {max(evt):.1f} Hz (informational)")
        if SCEN == 'dropout':
            ok = ok and max(evt) < 50.0
    print(f"worst steady-state error after lock: {worst:.1f} Hz  ->  {'PASS' if ok else 'FAIL'}")
    sys.exit(0 if ok else 1)
