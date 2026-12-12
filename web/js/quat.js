/* Quaternion helpers — the JavaScript mirror of src/teleop/quat.py.
 *
 * Same conventions as the Python side, everywhere:
 *   - a quaternion is an array of 4 numbers in **wxyz order** (MuJoCo order);
 *   - a vector is an array of 3 numbers [x, y, z];
 *   - a unit quaternion is a rotation; conjugate = inverse.
 *
 * The Python file delegates to MuJoCo's C functions; here we spell the
 * arithmetic out (there is no MuJoCo in the browser) — compare the two files
 * and you will find the same six operations.
 */

export function normalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1.0;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/* Compose rotations: first apply q2, then q1 (like matrix product R1 · R2). */
export function mul(q1, q2) {
  const [w1, x1, y1, z1] = q1, [w2, x2, y2, z2] = q2;
  return [
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
  ];
}

/* Conjugate = inverse rotation (for unit quaternions). */
export function conj(q) {
  return [q[0], -q[1], -q[2], -q[3]];
}

/* Rotation of `angle` radians around `axis` (need not be unit length). */
export function fromAxisAngle(axis, angle) {
  const n = Math.hypot(axis[0], axis[1], axis[2]) || 1.0;
  const s = Math.sin(angle / 2);
  return [Math.cos(angle / 2), (axis[0] / n) * s, (axis[1] / n) * s, (axis[2] / n) * s];
}

/* Rotate a 3-vector by a unit quaternion:  v' = v + 2w(u×v) + 2u×(u×v). */
export function rotate(q, v) {
  const [w, x, y, z] = q;
  const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
  return [
    v[0] + w * t[0] + y * t[2] - z * t[1],
    v[1] + w * t[1] + z * t[0] - x * t[2],
    v[2] + w * t[2] + x * t[1] - y * t[0],
  ];
}

/* Rotation vector (world frame, axis·angle in radians) taking qCurrent onto
 * qTarget — the "orientation error" the IK uses (quat.py: error_world). */
export function errorWorld(qTarget, qCurrent) {
  let [w, x, y, z] = mul(qTarget, conj(qCurrent));
  if (w < 0) { w = -w; x = -x; y = -y; z = -z; }  // take the short way around
  const s = Math.hypot(x, y, z);
  if (s < 1e-12) return [0, 0, 0];  // already aligned
  const angle = 2 * Math.atan2(s, w);
  return [(x / s) * angle, (y / s) * angle, (z / s) * angle];
}
