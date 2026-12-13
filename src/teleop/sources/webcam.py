"""Webcam source: hand-tracked wrists in, target poses out (lesson §11).

This file is deliberately tiny. The browser does all the computer vision —
``web/04-webcam-teleop.html`` runs MediaPipe hand tracking on your webcam and
streams ``{pos, quat_xyzw, grip, trigger}`` messages over a WebSocket, with
the **pinch gesture standing in for the grip button**. By the time a message
reaches Python, a webcam-tracked wrist and a PICO controller are
indistinguishable, so everything else is inherited from ``PicoSource``
unchanged: the HTTPS/WSS server, the self-signed certificate, the watchdog,
the XR→MuJoCo frame conversion and the clutch (lesson §8). One protocol, two
very different "controllers" — that is what interfaces buy you.

The two actual differences:

* the bridge serves the webcam page (plus the ``web/`` files it imports —
  js modules, the measured chain JSON, CSS) instead of the single WebXR page;
* the deadman is a *vision-based* pinch, not a physical button. Good enough
  for simulation; NOT trusted on hardware — ``run_real.py``'s argparse gate
  keeps ``--source webcam`` on the dry-run robot only (lesson §9).
"""

from __future__ import annotations

from teleop import REPO_ROOT
from teleop.sources import TargetFrame
from teleop.sources.pico import PicoSource, lan_ip

WEB_DIR = REPO_ROOT / "web"
PAGE = WEB_DIR / "04-webcam-teleop.html"


class WebcamSource(PicoSource):
    def __init__(self, initial: TargetFrame, scale: float = 1.0, port: int = 8443):
        if not PAGE.exists():
            raise FileNotFoundError(
                f"webcam page not found: {PAGE}\n"
                f"(the web/ playgrounds folder should be checked into the repo)")
        super().__init__(initial, scale=scale, port=port, page=PAGE, static_dir=WEB_DIR)

    def instructions(self) -> str:
        hint = ("" if (WEB_DIR / "chains" / "k1.json").exists() else
                "  (no web/chains/*.json yet — run `uv run export-chain` once if\n"
                "   you also want the in-page 3D preview)\n")
        return (
            f"\nWebcam bridge ready. In Chrome/Edge on this machine or any on the LAN:\n"
            f"  1. open  https://{lan_ip()}:{self.port}\n"
            f"  2. accept the certificate warning (self-signed, see lesson §8)\n"
            f"  3. click 'start camera' (needs internet once, for MediaPipe),\n"
            f"     then '🔌 also drive the MuJoCo simulator'\n"
            f"  4. PINCH (thumb+index) to grab a hand; open your fingers to freeze it\n"
            f"  5. wrong/gray camera? choose another in the browser's site settings\n"
            f"     (Chrome: the camera icon in the address bar), then reload\n"
            f"{hint}"
        )
