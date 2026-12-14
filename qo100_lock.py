#!/usr/bin/env python3
"""
qo100_lock.py  -  QO-100 beacon-lock proxy for SDR++ (any version with the rtl_tcp source)
by KD3CSR - MIT licence - v1.1

   RTL-SDR --USB--> rtl_tcp.exe (port 1234) --> THIS PROXY (port 1235) --> SDR++ (rtl_tcp source)

The proxy measures where the 10489.750 MHz BPSK beacon really is (LNB error + dongle crystal
error + drift), and digitally shifts the IQ stream so the beacon, and therefore every SSB
station on the transponder, stays on its nominal frequency.  SDR++ itself is untouched.

Needs: Python 3.8+ and numpy   (py -m pip install numpy)
"""
import argparse
import socket
import struct
import sys
import threading
import time
import queue
import numpy as np

CMD_SET_FREQ = 0x01
CMD_SET_RATE = 0x02


class Tracker:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        # stream state
        self.fs = None
        self.center = None
        self.t = 0.0                      # stream time (s) at start of next chunk
        self.phi = 0.0                    # NCO phase (rad)
        self.blank_until = 0.0
        # beacon-lock filter state (shift applied to the stream, Hz)
        self.have = False
        self.x = 0.0
        self.v = 0.0
        self.t_state = 0.0
        self.good = 0
        self.miss = 0
        self.locked = False
        self.wide = False
        # info
        self.last_snr = 0.0
        self.last_fb = None
        self.cand = None
        # measurement accumulation
        self.acc = []
        self.acc_n = 0
        self.acc_t0 = None
        self.q = queue.Queue(maxsize=1)
        self.csv = open(a.csv, "a", buffering=1) if a.csv else None
        threading.Thread(target=self.worker, daemon=True).start()

    def close(self):
        self.q.put(None)
        if self.csv:
            self.csv.close()

    # ---------- helpers ----------
    def target_if(self):
        """where the beacon should sit (Hz from dongle centre) if LNB and dongle were perfect"""
        return self.a.beacon - self.a.lnb_lo - self.center

    def set_center(self, f):
        with self.lock:
            self.center = float(f)
            self.reset_acc(0.7)

    def set_rate(self, fs):
        with self.lock:
            self.fs = float(fs)
            self.reset_acc(0.7)

    def reset_acc(self, blank):
        self.acc, self.acc_n, self.acc_t0 = [], 0, None
        self.blank_until = self.t + blank

    def shift_at(self, t):
        """shift (Hz) at stream times t (array)"""
        dt = np.minimum(t - self.t_state, self.a.coast)
        return self.x + self.v * dt

    # ---------- stream path (main thread) ----------
    def process(self, raw):
        """raw: uint8 array (even length). returns uint8 array."""
        with self.lock:                       # state shared with control + worker threads
            fs, center = self.fs, self.center
            if fs is None or center is None:
                return raw
            n = raw.size // 2
            t0 = self.t
            if t0 >= self.blank_until:        # feed the measurement accumulator
                if self.acc_t0 is None:
                    self.acc_t0 = t0
                self.acc.append(raw)
                self.acc_n += n
                M = int(round(self.a.meas * fs))
                if self.acc_n >= M:
                    buf = np.concatenate(self.acc)[: 2 * M]
                    job = (buf, fs, center, self.acc_t0)
                    self.acc, self.acc_n, self.acc_t0 = [], 0, None
                    try:
                        self.q.put_nowait(job)
                    except queue.Full:
                        pass
            self.t = t0 + n / fs
            have = self.have
        if not have:
            return raw
        # NCO
        t = t0 + (np.arange(n) + 0.5) / fs
        with self.lock:
            f = self.shift_at(t)
        ph = self.phi + (2 * np.pi / fs) * np.cumsum(f)
        self.phi = float(ph[-1] % (2 * np.pi))
        ph = (ph % (2 * np.pi)).astype(np.float32)
        c, s = np.cos(ph), np.sin(ph)
        xr = raw[0::2].astype(np.float32) - 127.5
        xi = raw[1::2].astype(np.float32) - 127.5
        yr = xr * c + xi * s            # (xr + j xi) * exp(-j ph)
        yi = xi * c - xr * s
        out = np.empty(2 * n, np.uint8)
        out[0::2] = np.clip(np.rint(yr + 127.5), 0, 255)
        out[1::2] = np.clip(np.rint(yi + 127.5), 0, 255)
        return out

    # ---------- measurement worker ----------
    def worker(self):
        while True:
            job = self.q.get()
            if job is None:
                return
            buf, fs, center, t0 = job
            try:
                res = self.measure(buf, fs, center, t0)
            except Exception as e:           # never kill the worker
                print("measure error:", repr(e), file=sys.stderr)
                res = None
            self.update(res, fs, center, t0, buf.size // 2)

    def measure(self, buf, fs, center, t0):
        a = self.a
        M = buf.size // 2
        x = (buf[0::2].astype(np.float32) - 127.5) + 1j * (buf[1::2].astype(np.float32) - 127.5)
        x = x.astype(np.complex64) * np.hanning(M).astype(np.float32)
        X = np.fft.fft(x)
        df = fs / M
        tgt = a.beacon - a.lnb_lo - center
        with self.lock:
            if self.have and not self.wide:
                t_mid = t0 + 0.5 * M / fs
                centre_f = tgt + float(self.shift_at(np.array([t_mid]))[0])
                half = a.gate
            else:
                centre_f = tgt + a.lnb_error
                half = a.search
        lo, hi = centre_f - half, centre_f + half
        lim = 0.5 * fs - 3000.0
        lo, hi = max(lo, -lim), min(hi, lim)
        if hi <= lo:
            return None
        k = np.arange(int(np.ceil(lo / df)), int(np.floor(hi / df)) + 1)
        P = np.abs(X[k % M]) ** 2
        W = max(3, int(round(a.bw / df)))
        if P.size < W + 2:
            return None
        cs = np.concatenate(([0.0], np.cumsum(P, dtype=np.float64)))
        sm = cs[W:] - cs[:-W]
        j = int(np.argmax(sm))
        f_coarse = (k[j] + W / 2.0) * df
        noise_bin = np.median(np.abs(X[::16]) ** 2) / 0.693
        coarse_snr = 10 * np.log10(sm[j] / (W * noise_bin) + 1e-20)
        with self.lock:
            self.cand = (f_coarse - tgt, coarse_snr)
        if coarse_snr < a.min_snr:
            return None
        # fine: isolate +-2 kHz around f_coarse, square (removes BPSK), find the 2*df line
        L = int(round(M * 8000.0 / fs))
        h = int(2000.0 / df)
        kc = int(round(f_coarse / df))
        idx = np.arange(-h, h + 1)
        Y = np.zeros(L, np.complex64)
        Y[idx % L] = X[(kc + idx) % M]
        y = np.fft.ifft(Y)
        z = y * y
        n_fft = 8 * L
        Z = np.abs(np.fft.fft(z, n_fft)) ** 2
        fz = np.fft.fftfreq(n_fft, 1.0 / 8000.0)
        sel = np.where(np.abs(fz) <= 1500.0)[0]
        p = int(sel[np.argmax(Z[sel])])
        a0, b0, c0 = np.log(Z[p - 1] + 1e-30), np.log(Z[p] + 1e-30), np.log(Z[(p + 1) % n_fft] + 1e-30)
        d = 0.5 * (a0 - c0) / (a0 - 2 * b0 + c0 + 1e-30)
        f_line = (fz[p] + d * (fz[1] - fz[0]))
        ref = np.median(Z[np.where(np.abs(fz) <= 3000.0)[0]])
        line_snr = 10 * np.log10(Z[p] / (ref + 1e-30))
        # y is centred on kc*df, squared line sits at 2*(f_b - kc*df)
        f_b = kc * df + f_line / 2.0
        return f_b, line_snr, tgt

    def update(self, res, fs, center, t0, n):
        a = self.a
        with self.lock:
            bad = res is None or res[1] < a.min_line
            if res is not None:
                self.last_snr = res[1]
            if bad:
                self.miss += 1
                self.good = 0
                self.locked = False if self.miss >= a.reacq else self.locked
                if self.miss >= a.reacq:
                    self.wide = True          # keep the last shift, but search wide again
                return
            if abs(self.center - center) > 1.0:
                return                        # retuned while measuring
            f_b, snr, tgt = res
            tm = t0 + 0.5 * n / fs
            meas = f_b - tgt
            self.last_fb = f_b
            if not self.have or self.wide:
                self.x, self.v, self.t_state = meas, 0.0, tm
                self.have, self.wide, self.good, self.miss = True, False, 1, 0
                return
            dt = max(tm - self.t_state, 1e-3)
            xp = self.x + self.v * min(dt, a.coast)
            r = meas - xp
            if abs(r) > a.outlier:
                self.miss += 1
                self.good = 0
                return
            self.x = xp + a.g * r
            self.v = float(np.clip(self.v + (a.h / dt) * r, -300.0, 300.0))
            self.t_state = tm
            self.good += 1
            self.miss = 0
            if self.good >= 3:
                self.locked = True
            if self.csv:
                self.csv.write(f"{time.time():.1f},{self.x:.2f},{self.v:.3f},{snr:.1f}\n")

    def state(self):
        """caller holds self.lock"""
        if not self.have:
            return "SEARCHING"
        if self.wide:
            return "LOST"
        if self.miss > 0:
            return "HOLDOVER"
        return "LOCKED" if self.locked else "ACQUIRING"

    def status(self):
        with self.lock:
            if self.fs is None:
                return "waiting for SDR++ to connect / set frequency"
            st = self.state()
            cand = (f"  strongest candidate {self.cand[0]/1e3:+7.2f} kHz from expected "
                    f"({self.cand[1]:.1f} dB)") if self.cand else ""
            if st in ("LOCKED", "ACQUIRING", "HOLDOVER", "LOST"):
                extra = {"HOLDOVER": f"  (beacon missed {self.miss}x, coasting on last drift)",
                         "LOST": "  (holding last shift, searching wide)"}.get(st, "")
                return (f"{st:9s} shift {self.x/1e3:+9.4f} kHz  drift {self.v:+7.3f} Hz/s  "
                        f"beacon line SNR {self.last_snr:4.1f} dB  centre {self.center/1e6:.4f} MHz{extra}")
            return f"SEARCHING (miss {self.miss}){cand}   -> use --lnb-error-khz if your LNB is far off"


def control_loop(client, upstream, trk, stop):
    buf = b""
    try:
        while not stop.is_set():
            d = client.recv(4096)
            if not d:
                break
            buf += d
            while len(buf) >= 5:
                cmd, val = struct.unpack(">BI", buf[:5])
                upstream.sendall(buf[:5])
                buf = buf[5:]
                if cmd == CMD_SET_FREQ:
                    trk.set_center(val)
                elif cmd == CMD_SET_RATE:
                    trk.set_rate(val)
    except OSError:
        pass
    stop.set()


def serve(a):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((a.listen_host, a.listen_port))
    srv.listen(1)
    print(f"proxy listening on {a.listen_host}:{a.listen_port}  ->  rtl_tcp at {a.up_host}:{a.up_port}")
    print("in SDR++: Source = RTL-TCP, host/port as above")
    while True:
        client, addr = srv.accept()
        print("SDR++ connected", addr)
        try:
            up = socket.create_connection((a.up_host, a.up_port), timeout=5)
        except OSError as e:
            print(f"cannot reach rtl_tcp at {a.up_host}:{a.up_port}: {e}\nstart rtl_tcp first.")
            client.close()
            continue
        for s in (client, up):
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        hdr = b""
        try:
            up.settimeout(10)                 # rtl_tcp answers at once unless it is busy
            while len(hdr) < 12:
                chunk = up.recv(12 - len(hdr))
                if not chunk:
                    raise ConnectionError("rtl_tcp closed the connection")
                hdr += chunk
            up.settimeout(None)
            client.sendall(hdr)
        except (OSError, ConnectionError) as e:
            print(f"rtl_tcp handshake failed ({e}).\n"
                  "Is another program (or an old lock window) already connected to rtl_tcp? "
                  "It serves one client at a time.")
            client.close()
            up.close()
            continue
        trk = Tracker(a)
        stop = threading.Event()
        threading.Thread(target=control_loop, args=(client, up, trk, stop), daemon=True).start()

        def stat():
            while not stop.is_set():
                time.sleep(2)
                print(time.strftime("%H:%M:%S"), trk.status(), flush=True)
        threading.Thread(target=stat, daemon=True).start()
        left = b""
        try:
            while not stop.is_set():
                d = up.recv(1 << 18)
                if not d:
                    break
                d = left + d
                m = len(d) & ~1
                left = d[m:]
                if m == 0:
                    continue
                out = trk.process(np.frombuffer(d[:m], np.uint8))
                client.sendall(out.tobytes())
        except OSError:
            pass
        stop.set()
        client.close()
        up.close()
        trk.close()
        print("session ended")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--upstream", default="127.0.0.1:1234", help="real rtl_tcp host:port")
    p.add_argument("--listen", default="127.0.0.1:1235", help="where SDR++ connects")
    p.add_argument("--lnb-lo", type=float, default=9750.0, help="nominal LNB LO in MHz (9750)")
    p.add_argument("--beacon", type=float, default=10489.750, help="beacon MHz (10489.750 BPSK)")
    p.add_argument("--lnb-error-khz", type=float, default=0.0, help="rough LNB error to start the search around")
    p.add_argument("--search-khz", type=float, default=40.0, help="initial search half-width")
    p.add_argument("--gate-khz", type=float, default=3.0, help="tracking gate half-width")
    p.add_argument("--meas", type=float, default=0.5, help="measurement window, s")
    p.add_argument("--min-snr", type=float, default=6.0, help="min coarse SNR dB")
    p.add_argument("--min-line", type=float, default=8.0, help="min beacon-line SNR dB")
    p.add_argument("--csv", default="", help="append shift/drift log (time,shift_Hz,drift_Hz/s,snr)")
    p.add_argument("--version", action="version", version="qo100_lock 1.1")
    a = p.parse_args()
    a.up_host, a.up_port = a.upstream.rsplit(":", 1)
    a.up_port = int(a.up_port)
    a.listen_host, a.listen_port = a.listen.rsplit(":", 1)
    a.listen_port = int(a.listen_port)
    a.lnb_lo *= 1e6
    a.beacon *= 1e6
    a.lnb_error = a.lnb_error_khz * 1e3
    a.search = a.search_khz * 1e3
    a.gate = a.gate_khz * 1e3
    a.bw = 1600.0
    a.g, a.h = 0.4, 0.1          # alpha-beta loop gains per measurement
    a.coast = 10.0               # s of extrapolation without measurements
    a.outlier = 400.0            # Hz jump treated as a bad measurement
    a.reacq = 12                 # consecutive misses before searching wide again
    serve(a)


if __name__ == "__main__":
    main()
