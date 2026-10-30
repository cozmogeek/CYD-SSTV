import numpy as np
from numpy.fft import rfft, rfftfreq
import miniaudio

path = r"E:\code\CYD-SSTV\tools\cupola.mp3"
decoded = miniaudio.decode_file(path)
print("format:", decoded.nchannels, "ch,", decoded.sample_rate, "Hz,", decoded.sample_format)
raw = np.frombuffer(decoded.samples, dtype=np.int16)
nch = decoded.nchannels
fs = decoded.sample_rate
frames = raw.reshape(-1, nch).astype(np.float32) / 32768.0
dur = frames.shape[0] / fs
print(f"duration: {dur:.2f}s  frames={frames.shape[0]}")
for c in range(nch):
    e = float(np.sqrt(np.mean(frames[:, c] ** 2)))
    peak = float(np.max(np.abs(frames[:, c])))
    print(f"ch{c}: rms={e:.4f} peak={peak:.4f}")

energies = [np.mean(frames[:, c] ** 2) for c in range(nch)]
ch = int(np.argmax(energies))
x = frames[:, ch]
print(f"using ch{ch}")

win = int(fs * 0.02)
hop = int(fs * 0.01)
freqs = []
times = []
mags = []
window = np.hanning(win)
for i in range(0, len(x) - win, hop):
    seg = x[i : i + win] * window
    spec = np.abs(rfft(seg))
    f = rfftfreq(win, 1 / fs)
    mask = (f >= 800) & (f <= 2500)
    if not np.any(mask):
        continue
    idx = np.argmax(spec[mask])
    freqs.append(f[mask][idx])
    times.append(i / fs)
    mags.append(spec[mask][idx])

freqs = np.array(freqs)
times = np.array(times)
mags = np.array(mags)
mags = mags / (np.median(mags) + 1e-9)


def pct(cond):
    return 100.0 * np.mean(cond)


print(f"tone windows: {len(freqs)}")
print(f"leader 1700-2100: {pct((freqs >= 1700) & (freqs <= 2100)):.1f}%")
print(f"sync 1100-1300: {pct((freqs >= 1100) & (freqs <= 1300)):.1f}%")

is_lead = (freqs >= 1700) & (freqs <= 2100) & (mags > 0.5)
runs = []
start = None
for i, v in enumerate(is_lead):
    if v and start is None:
        start = i
    elif not v and start is not None:
        runs.append((start, i - 1))
        start = None
if start is not None:
    runs.append((start, len(is_lead) - 1))

print("leader runs (>=150ms):")
for a, b in runs:
    t0, t1 = times[a], times[b] + hop / fs
    ms = (t1 - t0) * 1000
    if ms >= 150:
        print(f"  {t0:.2f}-{t1:.2f}s  {ms:.0f}ms  avgHz={freqs[a:b+1].mean():.0f}")

is_sync = (freqs >= 1140) & (freqs <= 1260) & (mags > 0.6)
sync_starts = []
prev = False
for i, v in enumerate(is_sync):
    if v and not prev:
        sync_starts.append(times[i])
    prev = v
sync_starts = np.array(sync_starts)
print(f"sync onsets: {len(sync_starts)}")
if len(sync_starts) >= 2:
    gaps = np.diff(sync_starts) * 1000
    gaps_f = gaps[(gaps >= 80) & (gaps <= 450)]
    print(f"line gaps 80-450ms: n={len(gaps_f)}")
    if len(gaps_f):
        print(
            f"  median={np.median(gaps_f):.1f}ms  mean={np.mean(gaps_f):.1f}ms"
            f"  p10={np.percentile(gaps_f, 10):.1f} p90={np.percentile(gaps_f, 90):.1f}"
        )
        for name, target in [
            ("R36", 150),
            ("R36x2", 300),
            ("R72", 300),
            ("MartinM1", 457),
            ("ScottieS1", 428),
            ("R24", 200),
        ]:
            n = np.sum(np.abs(gaps_f - target) < target * 0.05)
            print(f"  near {name} {target}ms (±5%): {n}")

print("\n0.5s spectrum peaks:")
for t0 in np.arange(0, dur, 0.5):
    i0 = int(t0 * fs)
    i1 = int(min((t0 + 0.5) * fs, len(x)))
    if i1 - i0 < fs * 0.2:
        break
    seg = x[i0:i1] * np.hanning(i1 - i0)
    spec = np.abs(rfft(seg))
    f = rfftfreq(i1 - i0, 1 / fs)
    mask = (f >= 900) & (f <= 2400)
    idx = np.argmax(spec[mask])
    fr = f[mask][idx]

    def band(lo, hi):
        m = (f >= lo) & (f <= hi)
        return float(np.mean(spec[m] ** 2))

    lead = band(1700, 2100)
    sync = band(1140, 1260)
    mid = band(1400, 1600)
    tot = lead + sync + mid + 1e-12
    print(
        f"  t={t0:5.1f}s peak={fr:6.0f}Hz  L={100*lead/tot:4.0f}% S={100*sync/tot:4.0f}% M={100*mid/tot:4.0f}%"
    )
