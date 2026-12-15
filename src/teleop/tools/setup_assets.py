"""Official K1 model → local MuJoCo scene (``uv run setup-assets``, lesson §2).

A sparse Git clone fetches the K1 folder from booster_assets. The teleop
scene must sit beside the vendor XML so MuJoCo can resolve its mesh paths.
Re-running keeps the downloaded model and refreshes our scene.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys

from teleop import ASSETS_DIR
from teleop.robot import K1, Robot

BOOSTER_GIT = "https://github.com/BoosterRobotics/booster_assets.git"


def main() -> None:
    parser = argparse.ArgumentParser(description="Download the K1 model and install its teleop scene.")
    parser.parse_args()
    if not K1.model_path().exists():
        download()
    else:
        print(f"model already present: {K1.model_dir()}")
    shutil.copyfile(ASSETS_DIR / K1.scene_template, K1.scene_path())
    print(f"scene installed: {K1.scene_path()}")
    verify()


def download() -> None:
    temporary = ASSETS_DIR / ".booster_tmp"
    shutil.rmtree(temporary, ignore_errors=True)
    ASSETS_DIR.mkdir(exist_ok=True)
    print("downloading the K1 from booster_assets (sparse clone, about 20 MB)...")
    try:
        run(["git", "clone", "--depth", "1", "--filter=blob:none", "--sparse",
             BOOSTER_GIT, str(temporary)])
        run(["git", "-C", str(temporary), "sparse-checkout", "set", K1.vendor_dir])
        shutil.move(str(temporary / K1.vendor_dir), str(K1.model_dir()))
        if (temporary / "LICENSE").exists():
            shutil.copyfile(temporary / "LICENSE", K1.model_dir() / "LICENSE")
    except (subprocess.CalledProcessError, FileNotFoundError) as error:
        sys.exit(f"download failed ({error}).\nManual fallback: clone {BOOSTER_GIT} "
                 f"and copy {K1.vendor_dir}/ into {K1.model_dir()}/")
    finally:
        shutil.rmtree(temporary, ignore_errors=True)
    print(f"model installed: {K1.model_dir()} (BSD-3-Clause; see LICENSE)")


def run(command: list[str]) -> None:
    subprocess.run(command, check=True, capture_output=True, text=True)


def verify() -> None:
    """Load the scene and show the student what arrived."""
    robot = Robot()
    robot.reset()
    print(f"\nloaded OK: {K1.scene_path()}")
    print(f"  qpos size (nq): {robot.model.nq}   dof size (nv): {robot.model.nv}")
    for arm in robot.arms.values():
        hand = robot.ee_pose(arm)
        print(f"  {arm.name:>5} arm: {len(arm.joint_names)} joints (position-only IK), "
              f"palm at [{hand.pos[0]:+.2f} {hand.pos[1]:+.2f} {hand.pos[2]:+.2f}] m")
    print("\nnext:  uv run test-in-sim\n")


if __name__ == "__main__":
    main()
