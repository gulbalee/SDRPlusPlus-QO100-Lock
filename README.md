# SDR++ QO-100 Beacon Lock

**Keep QO-100 narrowband SSB stations on frequency in SDR++ — no more chasing LNB drift.**

An LNB without a TCXO or GPS reference wanders by tens of kHz and keeps drifting as it warms up.
This small proxy sits between your RTL-SDR and SDR++, locks onto the 10489.750 MHz BPSK beacon,
and digitally shifts the IQ stream so the beacon — and every station that is relayed through the
satellite with it — stays put. SDR++ itself is not modified, and there is nothing to compile.

```
RTL-SDR --USB--> rtl_tcp (port 1234) --> qo100_lock.py (port 1235) --> SDR++ ("RTL-TCP" source)
                                          measures the beacon,
                                          removes offset + drift
```

By **KD3CSR**. MIT licensed.

## Features

- Works with an unmodified SDR++ — it only needs the built-in **RTL-TCP** source.
- Corrects LNB offset, LNB warm-up drift **and** the dongle's own crystal error in one go.
- Absolute lock: the beacons end up at their true IF positions, so the frequency scale is right.
- Pure Python + numpy. No drivers beyond what `rtl_tcp` already needs.
- Optional CSV log of shift and drift, handy for seeing how your LNB warms up.
- Includes a simulator self-test (`tests/simulate.py`) so you can verify the maths without a dish.

## Requirements

- Windows (tested on Windows 10); Linux/macOS should work too but are untested.
- An RTL-SDR dongle with a Ku-band LNB feeding the 739 MHz IF (LNB LO 9750 MHz).
- [Python 3.8+](https://www.python.org/downloads/) and `numpy`.
- `rtl_tcp` — the [RTL-SDR Blog](https://github.com/rtlsdrblog/rtl-sdr-blog/releases) build if you
  need the dongle's bias-T for the LNB (`-T`).
- SDR++ with the RTL-TCP source (tested with **v1.0.4**).

## Quick start (Windows)

1. **Install numpy** (once):
   ```
   py -m pip install numpy
   ```
2. **Get `rtl_tcp.exe`** from the RTL-SDR Blog release zip (`x64\rtl_tcp.exe`) and put it in the
   same folder as `qo100_lock.py`. Install the WinUSB driver for your dongle with
   [Zadig](https://zadig.akeo.ie/) if you have not already.
3. **Run the launcher:** edit `LNB_ERR` in `start_qo100_lock.bat` (rough LNB error in kHz, read it off
   your SDR++ waterfall — `0` is fine if your LNB is close), then double-click it. Or by hand:
   ```
   rtl_tcp.exe -a 127.0.0.1 -p 1234 -T
   py qo100_lock.py --lnb-error-khz 0
   ```
4. **Configure SDR++** (Source panel):

   | Setting     | Value                                                       |
   |-------------|-------------------------------------------------------------|
   | Source      | RTL-TCP                                                     |
   | Host        | `127.0.0.1`                                                 |
   | Port        | **`1235`** (the proxy — *not* 1234, which is the raw dongle) |
   | Sample rate | 1.024 MHz or higher (1.92 MHz works well)                   |
   | Bias-T      | leave off if you started `rtl_tcp` with `-T`                |

5. Press **Play**. The lock window reports one of these states:

   | State | Meaning |
   |---|---|
   | `SEARCHING` | no beacon found yet; the stream passes through unchanged |
   | `ACQUIRING` | beacon found, loop settling (first few measurements) |
   | `LOCKED` | tracking normally |
   | `HOLDOVER` | beacon briefly missed; coasting on the last drift estimate |
   | `LOST` | too many misses; last shift held while searching wide again |

   A healthy line looks like:

   ```
   LOCKED   shift  +25.0103 kHz  drift  +1.427 Hz/s  beacon line SNR 49.9 dB  centre 739.6550 MHz
   ```

   Tune to the lower CW beacon, the BPSK beacon and the upper beacon: they should now sit at
   **739.500, 739.750 and 740.000 MHz** (LNB LO 9750 MHz) and stay there.

> **Using PowerShell?** It does not understand `&&`. Use `;` between commands, or run the launcher.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--upstream HOST:PORT` | `127.0.0.1:1234` | Where the real `rtl_tcp` is listening |
| `--listen HOST:PORT` | `127.0.0.1:1235` | Where SDR++ connects |
| `--lnb-lo MHZ` | `9750` | Nominal LNB local oscillator; must match your LNB |
| `--beacon MHZ` | `10489.750` | Beacon to lock to |
| `--lnb-error-khz N` | `0` | Rough LNB error — the search starts around here |
| `--search-khz N` | `40` | Initial search half-width. Keep it under ~200 so the CW beacons are not mistaken for the BPSK one |
| `--gate-khz N` | `3` | Half-width of the window used once locked |
| `--meas SECONDS` | `0.5` | Measurement window |
| `--min-snr DB` / `--min-line DB` | `6` / `8` | Lock thresholds; lower them for a weak beacon |
| `--csv FILE` | off | Log `time, shift_Hz, drift_Hz/s, snr` |

## How it works

1. `rtl_tcp` streams raw 8-bit IQ. The proxy forwards SDR++'s control commands unchanged, so tuning,
   gain, bias-T and so on keep working.
2. Every 0.5 s a Hann-windowed FFT finds the beacon: a 1.6 kHz boxcar over the spectrum for a coarse
   position, then a fine estimate — isolate ±2 kHz, **square** the signal to strip the BPSK
   modulation, and read the resulting line at twice the carrier offset.
3. A small α-β tracking loop (offset + drift rate) smooths the measurements and coasts through
   dropouts.
4. The IQ stream is rotated by the tracked shift with a numerically controlled oscillator and handed
   to SDR++. Because the satellite translates all stations together, they follow the beacon.

The target position is absolute: `beacon − LNB LO − dongle centre frequency`, so a correct LNB LO
makes SDR++'s frequency scale come out right.

## Test results

- **Simulation** (`python tests/simulate.py [seconds] [speed] [scenario]`, exit code 0 = pass): fake
  `rtl_tcp` with an LNB 25 kHz off, drifting ~3 Hz/s with a ±4 Hz wobble. A test tone must stay
  within 15 Hz of nominal after lock (unlocked it is about 25 kHz off).

  | Scenario | What it does | Result (v1.1) |
  |---|---|---|
  | `drift` | offset + drift + wobble | pass, worst ≈ 5 Hz |
  | `jump` | 250 Hz step at t = 15 s | pass; error decays back within ~15 s |
  | `dropout` | beacon off for 5 s | pass; `HOLDOVER`, error stays < 10 Hz, re-locks |
  | `weak` | all signals 28 dB weaker (beacon line SNR ≈ 31 dB) | pass, worst ≈ 5 Hz |
- **Real hardware:** Windows 10, SDR++ 1.0.4, RTL-SDR (R820T) behind a Ku-band LNB — the
  frequency no longer runs away. (pic says lower CW beacon but its actually upper, my bad)

<img width="1908" height="839" alt="image" src="https://github.com/user-attachments/assets/f293f07b-d738-4d58-9932-bbe19e3c5956" />

## Troubleshooting

| Symptom | Fix |
|---|---|
| `No module named 'numpy'` | `py -m pip install numpy` (needs internet once) |
| Play does nothing in SDR++ | Port must be **1235**, host `127.0.0.1`. `rtl_tcp` serves one client at a time — close anything else connected to it, then restart |
| Still drifts | SDR++ is probably on port 1234 (raw dongle), bypassing the lock |
| Stays on `SEARCHING` | Set `--lnb-error-khz` from the waterfall; check the beacon is inside the SDR++ window; lower `--min-snr` / `--min-line` |
| `rtl_tcp` finds no device | Install WinUSB with Zadig; close other SDR programs |
| Lock window closes immediately | Run the command by hand in a terminal to read the error |

## Limitations

- The beacon must be within the received bandwidth. Retuning the centre pauses measurement for
  about 0.7 s; the last shift is kept.
- The output is re-quantised to 8 bits (a small amount of extra noise).
- Fast phase jitter from a noisy LNB cannot be removed — only offset and slow drift.
- The lock picks the strongest narrow signal near the expected beacon position. Keep
  `--search-khz` small, and note that stations on the transponder are supposed to be weaker than the
  beacon; if a stronger signal sits in the search window it can be mistaken for the beacon.
- The simulator generates synthetic signals only; it is not a substitute for on-air testing.
- RTL-SDR via `rtl_tcp` only. Other SDRs would need a different front end.

## Related projects

QO-100 beacon locking exists in other software, which inspired this: SDR Console's Geostationary
Beacon, SDRangel's Frequency Tracker and AFC plugin, and SDRoxide. I did not find an SDR++
equivalent, hence this proxy.

## Changelog

- **v1.1** — handle `rtl_tcp` closing or not answering during the handshake (10 s timeout with a
  hint that another client may be connected); shared state accessed under one lock; worker thread
  shut down per session; `LOCKED` / `HOLDOVER` / `LOST` states; `--version`; simulator scenarios
  (`jump`, `dropout`, `weak`) with pass/fail exit code.
- **v1.0** — first release.

## Contributing

Issues and pull requests are welcome — especially reports from other dongles, other SDR++ versions
and Linux/macOS.

73 de **KD3CSR**
