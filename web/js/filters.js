/* The One-Euro filter — smoothing for jittery hand-tracking signals.
 *
 * Raw MediaPipe landmarks tremble by a few millimeters frame to frame; fed
 * straight into the IK the robot's hands buzz. A plain low-pass filter fixes
 * the buzz but adds lag, which feels terrible in teleoperation. The One-Euro
 * filter (Casiez et al., CHI 2012) is the standard trick: it is a low-pass
 * filter whose cutoff RISES with speed —
 *
 *     slow hand  → low cutoff  → strong smoothing (no jitter at rest)
 *     fast hand  → high cutoff → weak smoothing  (no lag when it matters)
 *
 * Two knobs: `minCutoff` (jitter floor, Hz) and `beta` (how aggressively the
 * cutoff rises with speed). The webcam page has a toggle so you can feel the
 * difference — try pinching with the filter off.
 */

class LowPass {
  constructor() { this.y = null; }
  filter(x, alpha) {
    this.y = this.y === null ? x : alpha * x + (1 - alpha) * this.y;
    return this.y;
  }
}

export class OneEuro {
  constructor({ minCutoff = 1.0, beta = 0.03, dCutoff = 1.0 } = {}) {
    Object.assign(this, { minCutoff, beta, dCutoff });
    this._x = new LowPass();
    this._dx = new LowPass();
    this._t = null;
  }

  reset() { this._x.y = null; this._dx.y = null; this._t = null; }

  filter(x, tSec) {
    if (this._t === null) { this._t = tSec; this._dx.filter(0, 1); return this._x.filter(x, 1); }
    const dt = Math.max(tSec - this._t, 1e-4);
    this._t = tSec;
    const speed = this._dx.filter((x - (this._x.y ?? x)) / dt, alpha(this.dCutoff, dt));
    const cutoff = this.minCutoff + this.beta * Math.abs(speed); // the one trick
    return this._x.filter(x, alpha(cutoff, dt));
  }
}

/* Three independent One-Euro filters, for a 3-D position. */
export class OneEuroVec3 {
  constructor(opts) { this.f = [new OneEuro(opts), new OneEuro(opts), new OneEuro(opts)]; }
  reset() { this.f.forEach((f) => f.reset()); }
  filter(v, tSec) { return [this.f[0].filter(v[0], tSec), this.f[1].filter(v[1], tSec), this.f[2].filter(v[2], tSec)]; }
}

/* Cutoff frequency [Hz] → exponential smoothing factor for one step of dt. */
function alpha(cutoff, dt) {
  const tau = 1 / (2 * Math.PI * cutoff);
  return 1 / (1 + tau / dt);
}
