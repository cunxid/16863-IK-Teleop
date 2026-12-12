/* Camera-frame → robot-frame conversion + the clutch — the JavaScript mirror
 * of src/teleop/mapping.py (the position half; our robots track position only).
 *
 * The webcam page describes your hand in an XR-style camera frame:
 *
 *     camera/XR:  x = your right,  y = up,  z = toward you  (−z = where you face)
 *     MuJoCo:     x = robot forward,  y = robot left,  z = up
 *
 * Imagine standing behind the robot, facing the way it faces (the camera is
 * its eyes): "push forward" (−z) must become robot +x. Same fixed axis
 * shuffle as mapping.py's XR_TO_MJ_MAT:  x_mj = −z_xr, y_mj = −x_xr, z_mj = +y_xr.
 */

export function xrToMj(p) {
  return [-p[2], -p[0], p[1]];
}

/* The clutch (mapping.py's Clutch, translation-only) — a mouse you can lift.
 *
 *     released ── pinch closed ──▶ engaged (snapshot hand & target)
 *     engaged  ── pinch opened ──▶ released (target freezes where it is)
 *
 * While engaged, the target is the snapshot target plus the scaled *delta* of
 * the hand since the snapshot. Absolute hand position never matters — that is
 * what makes teleop usable without any calibration. */
export class Clutch {
  constructor(initialTarget, scale = 1.0) {
    this.scale = scale;
    this.target = initialTarget.slice();
    this.engaged = false;
    this._hand0 = null;
    this._target0 = null;
  }

  /* Feed one hand sample (MuJoCo-frame position or null = untracked);
   * returns the (possibly moved) target. */
  update(gripHeld, handPos) {
    if (!gripHeld || handPos === null) {
      this.engaged = false;
      return this.target.slice();
    }
    if (!this.engaged) {               // pinch just closed: take snapshots
      this.engaged = true;
      this._hand0 = handPos.slice();
      this._target0 = this.target.slice();
    }
    this.target = this._target0.map((t0, i) => t0 + this.scale * (handPos[i] - this._hand0[i]));
    return this.target.slice();
  }
}
