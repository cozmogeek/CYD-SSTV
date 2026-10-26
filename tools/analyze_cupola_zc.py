"""ZC-style freq track similar to SstvDemod, then run ToneScout rules."""
import numpy as np
import miniaudio

path = r"E:\code\CYD-SSTV\tools\cupola.mp3"
decoded = miniaudio.decode_file(path)
raw = np.frombuffer(decoded.samples, dtype=np.int16)
fs = decoded.sample_rate
nch = decoded.nchannels
frames = raw.reshape(-1, nch).astype(np.float32) / 32768.0
x = frames[:, 0]  # strong L

# Resample to 22050 like the device offline path
target = 22050
n_out = int(len(x) * target / fs)
idx = (np.arange(n_out) * fs / target).astype(np.int64)
idx = np.clip(idx, 0, len(x) - 1)
y = x[idx]
fs = target

# Simple ZC frequency
freqs = np.zeros(len(y), dtype=np.float32)
last_zc = -1
last_f = 0.0
for i in range(1, len(y)):
    if y[i - 1] <= 0 and y[i] > 0:
        if last_zc >= 0:
            period = i - last_zc
            if period > 0:
                last_f = fs / period
        last_zc = i
    freqs[i] = last_f

# Scout: 250ms leader 1680-2120
dt = 1000.0 / fs
leader_need = 250.0
leader_gap = 50.0
leader_ms = 0.0
gap_ms = 0.0
have = False
onset = 0
found = False
peak = 0.0
for i, f in enumerate(freqs):
    leader = 1680 <= f <= 2120
    sync = 1080 <= f <= 1320
    if leader or (sync and leader_ms >= 40):
        if not have:
            have = True
            onset = i
        leader_ms += dt
        peak = max(peak, leader_ms)
        gap_ms = 0.0
        if leader_ms >= leader_need:
            found = True
            print(f"Scout FOUND leader {leader_ms:.0f}ms at t={onset/fs:.2f}s (device rules)")
            break
    elif have:
        gap_ms += dt
        if gap_ms > leader_gap:
            have = False
            leader_ms = 0.0
            gap_ms = 0.0

print(f"found={found} peakLead={peak:.0f}ms")

# Histogram of leader streak lengths
streaks = []
run = 0
for f in freqs:
    if 1680 <= f <= 2120:
        run += dt
    else:
        if run >= 50:
            streaks.append(run)
        run = 0
if run >= 50:
    streaks.append(run)
streaks = np.array(streaks) if streaks else np.array([0.0])
print(f"leader streaks >=50ms: n={len(streaks)} max={streaks.max():.0f} median={np.median(streaks):.0f}")
print("top streaks:", sorted(streaks, reverse=True)[:10])

# Signal level around header
t0 = int(5.5 * fs)
t1 = int(6.5 * fs)
seg = y[t0:t1]
print(f"header 5.5-6.5s rms={np.sqrt(np.mean(seg**2)):.4f} peak={np.max(np.abs(seg)):.4f}")
# early noise
seg0 = y[: int(2 * fs)]
print(f"early 0-2s rms={np.sqrt(np.mean(seg0**2)):.4f}")
# image region
seg2 = y[int(10 * fs) : int(20 * fs)]
print(f"image 10-20s rms={np.sqrt(np.mean(seg2**2)):.4f}")
