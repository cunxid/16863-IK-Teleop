/* Webcam hand tracking → "controller" samples, via MediaPipe HandLandmarker.
 *
 * This module turns your webcam into a pair of VR controllers:
 *
 *   camera frames ──▶ MediaPipe (21 landmarks × 2 hands, in-browser WASM)
 *                 ──▶ wrist position in an XR-style camera frame [m]
 *                 ──▶ pinch gesture = the "grip button"
 *
 * The one genuinely hard problem is DEPTH: a single camera cannot measure it.
 * We use the oldest trick in vision — apparent size. The wrist→middle-knuckle
 * distance is a near-constant ~9 cm of real hand; with a pinhole camera its
 * size on the image is proportional to 1/distance, so
 *
 *     distance ≈ F · HAND_SPAN / (apparent span in image units)
 *
 * It is coarse and it wobbles (that's what the One-Euro filter is for), but
 * the clutch only uses *deltas*, so coarse absolute depth is good enough.
 *
 * MediaPipe is loaded from a CDN (pinned version) when the camera starts —
 * the only page in this project that needs the internet at runtime.
 */

const MEDIAPIPE = "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14";
const MODEL = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task";

const HAND_SPAN = 0.09;                       // [m] wrist → middle knuckle, average adult
const F = 1 / (2 * Math.tan((50 * Math.PI) / 360)); // focal length for a ~50° vertical FOV
const PINCH_ENGAGE = 0.60, PINCH_RELEASE = 0.90;    // hysteresis on pinch/span ratio

export class HandTracker {
  constructor() {
    this.swapHands = false;  // UI toggle, in case your camera/driver pre-mirrors
    this._pinch = { left: false, right: false };
    this._landmarker = null;
    this._video = null;
  }

  /* Open the camera and load the model. Call from a click handler (browsers
   * only allow camera prompts after a user gesture). */
  async init(video, onStatus = () => {}) {
    onStatus("asking for camera permission…");
    video.srcObject = await navigator.mediaDevices.getUserMedia({
      video: { width: { ideal: 1280 }, height: { ideal: 720 }, facingMode: "user" },
      audio: false,
    });
    await video.play();

    onStatus("loading the hand-tracking model (≈10 MB, first time only)…");
    const { FilesetResolver, HandLandmarker } = await import(`${MEDIAPIPE}/+esm`);
    const fileset = await FilesetResolver.forVisionTasks(`${MEDIAPIPE}/wasm`);
    this._landmarker = await HandLandmarker.createFromOptions(fileset, {
      baseOptions: { modelAssetPath: MODEL, delegate: "GPU" },
      runningMode: "VIDEO",
      numHands: 2,
    });
    this._video = video;
    onStatus("tracking");
  }

  /* One detection pass. Returns {left, right}, each null (not seen) or
   * { posXR: [x,y,z] meters in the camera/XR frame (x your right, y up,
   *   z toward you), pinch: bool, ratio: pinch distance / hand span,
   *   landmarks: the 21 raw points } — ready for mapping.js. */
  read(nowMs) {
    const out = { left: null, right: null };
    if (!this._landmarker || this._video.readyState < 2) return out;
    const result = this._landmarker.detectForVideo(this._video, nowMs);
    const aspect = this._video.videoWidth / this._video.videoHeight;
    const allHandedness = result.handednesses ?? result.handedness ?? [];

    result.landmarks.forEach((lm, i) => {
      // MediaPipe tasks-vision reports handedness for the hand as filmed
      // (measured: "Right" for the user's right hand on a raw, unmirrored
      // stream) — use the label directly. The "swap hands" toggle covers
      // cameras/drivers that pre-mirror the stream.
      const label = allHandedness[i]?.[0]?.categoryName ?? "Left";
      let hand = label === "Left" ? "left" : "right";
      if (this.swapHands) hand = hand === "left" ? "right" : "left";

      // Apparent hand span in image units (y-normalized; x scaled by aspect).
      const span = dist2(lm[0], lm[9], aspect);          // wrist → middle knuckle
      if (span < 1e-4) return;
      const depth = (F * HAND_SPAN) / span;              // size ∝ 1/distance

      // Back-project the wrist to meters. Image x grows to the LEFT of the
      // person being filmed, so "your right" is (0.5 − x); image y grows down.
      const posXR = [
        ((0.5 - lm[0].x) * aspect * depth) / F,  // x: your right
        ((0.5 - lm[0].y) * depth) / F,           // y: up
        depth,                                   // z: toward you (forward = −z)
      ];

      // Pinch = thumb tip touching index tip, relative to hand size so it
      // works at any distance. Hysteresis so it doesn't flicker at the edge.
      const ratio = dist2(lm[4], lm[8], aspect) / span;
      const was = this._pinch[hand];
      const pinch = was ? ratio < PINCH_RELEASE : ratio < PINCH_ENGAGE;
      this._pinch[hand] = pinch;

      out[hand] = { posXR, pinch, ratio, landmarks: lm };
    });
    return out;
  }
}

/* Draw the hand skeletons on an overlay canvas (which is CSS-mirrored
 * together with the video, so plain image coordinates line up). */
export function drawOverlay(canvas, hands) {
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  for (const [name, color] of [["left", "#e64535"], ["right", "#33b352"]]) {
    const hand = hands[name];
    if (!hand) continue;
    const px = (p) => [p.x * canvas.width, p.y * canvas.height];
    ctx.strokeStyle = color;
    ctx.lineWidth = hand.pinch ? 5 : 2.5;
    for (const [a, b] of BONES) {
      ctx.beginPath();
      ctx.moveTo(...px(hand.landmarks[a]));
      ctx.lineTo(...px(hand.landmarks[b]));
      ctx.stroke();
    }
    ctx.fillStyle = color;
    const [wx, wy] = px(hand.landmarks[0]);
    ctx.beginPath();
    ctx.arc(wx, wy, hand.pinch ? 10 : 6, 0, 2 * Math.PI); // the wrist = the "controller"
    ctx.fill();
  }
}

const BONES = [
  [0, 1], [1, 2], [2, 3], [3, 4],          // thumb
  [0, 5], [5, 6], [6, 7], [7, 8],          // index
  [5, 9], [9, 10], [10, 11], [11, 12],     // middle
  [9, 13], [13, 14], [14, 15], [15, 16],   // ring
  [13, 17], [17, 18], [18, 19], [19, 20],  // pinky
  [0, 17],                                 // palm edge
];

const dist2 = (a, b, aspect) => Math.hypot((a.x - b.x) * aspect, a.y - b.y);
