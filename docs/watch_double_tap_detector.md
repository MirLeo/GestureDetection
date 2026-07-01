# Apple Watch Double-Tap Detector — Implementation Notes

Port of the heuristic developed in `notebooks/01_explore_sensor_data.ipynb` to a **running-window / streaming** detector for watchOS (Core Motion).

---

## Pipeline overview

**Offline notebook (batch):**

```
CMDeviceMotion samples
  → orientation gate (watch +X vs gravity)
  → local minima of userAcceleration.z
  → filter by prominence ≥ MINIMA_DEPTH_G
  → pair minima within 200 ms → double tap
```

**On Apple Watch (streaming):**

```
CMDeviceMotion update (100 Hz)
  → ring buffer
  → orientation gate (per sample)
  → streaming local-minimum detector
  → prominence filter
  → tap-pairing state machine
  → double-tap event
```

---

## Parameters (from notebook tuning)

| Parameter | Value | Meaning |
|-----------|-------|---------|
| Sample rate | **100 Hz** (10 ms) | `CMMotionManager.deviceMotionUpdateInterval` |
| `THETA_MAX_DEG` | **40°** | Max angle between watch +X and gravity |
| `TAP_PAIR_MAX_S` | **0.2 s** (200 ms) | Max time between tap 1 and tap 2 |
| `MINIMA_DISTANCE_SAMPLES` | **5** | Min 50 ms between accepted minima |
| `MINIMA_DEPTH_G` | **2.0 g** | Min dip depth (prominence) for a tap |
| `MINIMA_PROMINENCE` | **0.05 g** | Loose floor for candidate search (batch only) |
| Orientation signal | **`motion.gravity`** | Device-frame gravity vector (g) |
| Tap signal | **`motion.userAcceleration.z`** | User acceleration on device Z (g) |

Tune on-device after initial port; use Sensor Logger CSV replay to compare against the notebook.

---

## Sensor mapping (Sensor Logger ↔ Core Motion)

| Notebook / CSV column | Core Motion |
|----------------------|-------------|
| `gravityX`, `gravityY`, `gravityZ` | `CMDeviceMotion.gravity.x/y/z` |
| `accelerationX`, `accelerationY`, `accelerationZ` | `CMDeviceMotion.userAcceleration.x/y/z` |

Units are **g** in both. Sample rate in export: `sampleRateMs = 10` → 100 Hz.

**Axis convention:** detection assumes the watch **+X axis** aligns roughly with gravity when the wrist is in the valid pose. Confirm device-frame orientation matches your recording setup before shipping.

---

## Step 1 — Orientation gate

Valid gestures are only accepted when the watch +X axis points roughly in the direction of gravity.

### Formula

```
ĝ = normalize(gravity)
x̂ = [1, 0, 0]
xDotG = ĝ · x̂
angleDeg = acos(clamp(xDotG, -1, 1)) × 180 / π

gateOpen = (angleDeg ≤ THETA_MAX_DEG) && (xDotG > 0)
```

- **`xDotG > 0`**: X points with gravity, not opposite (90–180° hemisphere).
- **No lower angle bound** beyond 0° (perfect alignment).
- If gate is closed, **do not register taps**.

### Swift

```swift
func isGateOpen(motion: CMDeviceMotion, thetaMaxDeg: Double = 40) -> Bool {
    let g = motion.gravity
    let mag = sqrt(g.x * g.x + g.y * g.y + g.z * g.z)
    guard mag > 1e-6 else { return false }

    let xDotG = g.x / mag
    let angleDeg = acos(max(-1, min(1, xDotG))) * 180 / .pi
    return angleDeg <= thetaMaxDeg && xDotG > 0
}
```

### Optional: gate hysteresis

Require gate open for **3–5 consecutive samples** before arming the tap detector, to reduce flicker at the threshold.

---

## Step 2 — Ring buffer

Maintain a fixed-size buffer of recent samples for local-minimum and prominence checks.

```swift
struct MotionSample {
    let timestamp: TimeInterval   // motion.timestamp
    let accZ: Double              // motion.userAcceleration.z
    let gateOpen: Bool
}

// ~1 s at 100 Hz
let bufferCapacity = 100
var samples: [MotionSample] = []
```

On each update: append, drop oldest if over capacity.

---

## Step 3 — Streaming local minimum detection

### Batch notebook logic

```python
find_peaks(-accelerationZ, distance=5, prominence=0.05)
# then keep peaks with prominence >= MINIMA_DEPTH_G (2.0 g)
```

### Streaming equivalent

A sample at index `i` is a **candidate minimum** when:

1. `accZ[i] ≤ accZ[i-1]` and `accZ[i] ≤ accZ[i+1]` (local minimum — detect with **1-sample look-ahead** when sample `i+1` arrives).
2. `i - lastMinIndex ≥ MINIMA_DISTANCE_SAMPLES` (50 ms spacing).
3. Sample at `i` has `gateOpen == true`.
4. **Prominence** ≥ `MINIMA_DEPTH_G` (confirm after a short look-forward).

### Prominence (without scipy)

For valley value `v` at index `i`:

```
leftShoulder  = max(accZ[i - lookback .. i - 1])
rightShoulder = max(accZ[i + 1 .. i + lookforward])
prominence    = min(leftShoulder, rightShoulder) - v
```

Suggested starting values:

- `lookback = 15` samples (150 ms)
- `lookforward = 3` samples (30 ms) — defer acceptance until 3 samples after the valley

### Detection flow

```
On new sample at index n (n ≥ 2):
  1. i = n - 1
  2. If not gateOpen[i], skip
  3. If i - lastMinIndex < 5, skip
  4. If accZ[i] is not local min vs [i-1, i+1], skip
  5. Store pending minimum at i; confirm prominence when lookforward samples exist
  6. If prominence ≥ 2.0 g → emit tap at samples[i].timestamp, set lastMinIndex = i
```

---

## Step 4 — Tap pairing state machine

Two accepted minima within **200 ms** → one double-tap gesture.

### Streaming FSM (recommended for watch)

```swift
enum TapState {
    case idle
    case waitingForSecondTap(firstTime: TimeInterval)
}

var tapState: TapState = .idle
let pairMaxSeconds = 0.2

func onTapDetected(at time: TimeInterval) {
    switch tapState {
    case .idle:
        tapState = .waitingForSecondTap(firstTime: time)

    case .waitingForSecondTap(let t1):
        let dt = time - t1
        if dt <= pairMaxSeconds {
            emitDoubleTap(tap1: t1, tap2: time)
            tapState = .idle
        } else {
            // First tap expired; this tap starts a new pair
            tapState = .waitingForSecondTap(firstTime: time)
        }
    }
}
```

### Timeout

On every sample (or timer), if waiting for second tap and `now - t1 > pairMaxSeconds`, return to `.idle`.

### Cooldown

After firing a double-tap, ignore new pairs for **~300 ms** to avoid re-triggers from the same motion.

### Notebook vs streaming pairing

| Batch notebook | Streaming watch |
|----------------|-----------------|
| Scans all minima, pairs consecutive pairs non-overlapping | Pairs taps as they arrive via FSM |
| Retrospective | Real-time, ~20–50 ms latency |

---

## Step 5 — Core Motion setup

```swift
let motionManager = CMMotionManager()
motionManager.deviceMotionUpdateInterval = 1.0 / 100.0  // 10 ms

motionManager.startDeviceMotionUpdates(to: queue) { motion, error in
    guard let motion else { return }
    detector.process(motion)
}
```

- Use **`userAcceleration`** (gravity removed), not raw accelerometer.
- Reference frame: start with default; validate against Sensor Logger export axes.
- Run processing on a **background queue**; dispatch UI/haptic to main.

---

## Suggested Swift class structure

```swift
final class DoubleTapDetector {
    // Config
    var thetaMaxDeg: Double = 40
    var minDepthG: Double = 2.0
    var minDistanceSamples: Int = 5
    var pairMaxSeconds: Double = 0.2
    var bufferCapacity: Int = 100
    var lookbackSamples: Int = 15
    var lookforwardSamples: Int = 3
    var cooldownSeconds: Double = 0.3

    // Callbacks
    var onDoubleTap: ((TimeInterval, TimeInterval) -> Void)?

    func process(_ motion: CMDeviceMotion) { /* ... */ }
}
```

---

## Batch vs streaming differences

| Aspect | Notebook | Watch |
|--------|----------|-------|
| Minima detection | `scipy.find_peaks` on full series | Local min + delayed prominence |
| Pairing | Offline consecutive scan | Real-time FSM |
| Orientation gate | Computed, not yet wired to detection | **Must** gate before accepting taps |
| Latency | N/A | ~20–50 ms (look-ahead + prominence) |

---

## Validation plan

1. **Replay test:** Log watch motion to CSV (Sensor Logger format); run notebook batch detection and Swift streaming detector on the same file; compare tap times.
2. **Unit tests:** Feed saved `accelerationZ` / gravity arrays from `data/raw/` export into `DoubleTapDetector` in a test target.
3. **On-wrist:** Haptic on each accepted tap and on double-tap; tune thresholds by feel.
4. **Metrics (once labels are accurate):** precision, recall, timing error vs labelled tap times.

Match rule for evaluation: second tap within **±500 ms** of label (stopwatch labels mark lap press, not exact tap — prefer click-to-mark labels for accuracy work).

---

## Optional simplification

If full prominence is too costly on-watch, use a moving-average spike detector:

```swift
// Tap if accZ drops ≥ 2 g below 100 ms moving average, and gate is open
let baseline = movingAverage(accZ, window: 10)
if baseline - accZ >= minDepthG && gateOpen {
    onTapDetected(at: timestamp)
}
```

Validate against the notebook on recorded data before adopting.

---

## Related files in this repo

| Path | Description |
|------|-------------|
| `notebooks/01_explore_sensor_data.ipynb` | Batch analysis, gating plots, minima tuning |
| `data/raw/` | Sensor Logger zip exports (not in git) |
| `data/labels/` | Gesture timestamp labels (not in git) |

---

*Generated from GestureDetection notebook analysis. Last synced parameters: `THETA_MAX_DEG=40`, `MINIMA_DEPTH_G=2.0`, `TAP_PAIR_MAX_S=0.2`, `MINIMA_DISTANCE_SAMPLES=5`.*
