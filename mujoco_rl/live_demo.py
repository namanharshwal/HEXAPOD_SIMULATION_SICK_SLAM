# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Live Interactive MuJoCo 3D Viewer Demo for the Spider Robot 18-DOF Hexapod (REV 3.0).

Cycles smoothly at real-time 1x speed through ALL hexapod movements:
  Forward -> Backward -> Strafe Left -> Strafe Right ->
  Turn CCW -> Turn CW -> Diagonal -> Curved -> Stand

Runs with the exact trained RL policy (when --model is passed) or pure
Pentapod Wave Delta-IK baseline. Press ESC or close the window to quit.
"""

import argparse
import os
import time
import mujoco
import mujoco.viewer
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from hexapod_env import HexapodSpiderEnv


MOVEMENT_SEQUENCE = [
    ("FORWARD",       [1.0,  0.0,  0.0], 5.0),
    ("BACKWARD",      [-1.0, 0.0,  0.0], 5.0),
    ("STRAFE LEFT",   [0.0,  1.0,  0.0], 5.0),
    ("STRAFE RIGHT",  [0.0, -1.0,  0.0], 5.0),
    ("TURN CCW",      [0.0,  0.0,  1.0], 5.0),
    ("TURN CW",       [0.0,  0.0, -1.0], 5.0),
    ("DIAGONAL FL",   [0.75, 0.75, 0.0], 5.0),
    ("CURVED LEFT",   [0.75, 0.0,  0.75], 5.0),
    ("STAND / HOLD",  [0.0,  0.0,  0.0], 3.0),
]


def main():
    p = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    p.add_argument("--xml", default=os.path.join(here, "assets", "hexapod_spider_rev3_field.xml"))
    p.add_argument("--model", default=os.path.join(here, "pretrained", "omni_rev3_v2", "best_model.zip"))
    p.add_argument("--vecnorm", default=os.path.join(here, "pretrained", "omni_rev3_v2", "vecnormalize.pkl"))
    p.add_argument("--action-mode", choices=["residual_ik", "direct"], default="residual_ik")
    p.add_argument("--no-policy", action="store_true", help="Run zero-residual Delta-IK baseline")
    p.add_argument("--auto-reload", action="store_true", help="Automatically hot-reload model when updated during training")
    args = p.parse_args()

    raw_env = HexapodSpiderEnv(
        xml_path=args.xml,
        action_mode=args.action_mode,
        movement_mode="stand",
        episode_seconds=3600.0,
        use_governor_limits=True,
        use_encoder_feedback=True,
        use_lsc32_rate_limit=True,
        domain_rand=False,
        render_mode=None,
    )

    import pickle

    def try_load_policy():
        m, rms, clip = None, None, 10.0
        if not args.no_policy and args.model and os.path.exists(args.model):
            try:
                m = PPO.load(args.model, device="cpu")
                if args.vecnorm and os.path.exists(args.vecnorm):
                    with open(args.vecnorm, "rb") as f:
                        vn = pickle.load(f)
                    rms = vn.obs_rms
                    clip = vn.clip_obs
            except Exception as e:
                print(f"[live_demo] Reload skipped (file still writing): {e}", flush=True)
                return None, None, 10.0, 0.0
            mtime = os.path.getmtime(args.model)
            return m, rms, clip, mtime
        return None, None, 10.0, 0.0

    model, obs_rms, clip_obs, last_mtime = try_load_policy()
    if model is not None:
        print(f"[live_demo] Using trained RL policy: {args.model}", flush=True)
    else:
        print("[live_demo] Waiting for RL policy — running Pentapod Wave Delta-IK baseline meanwhile", flush=True)

    obs, _ = raw_env.reset(options={"cmd": [1.0, 0.0, 0.0]})

    def norm_obs(o):
        if obs_rms is None:
            return o
        return np.clip((o - obs_rms.mean) / np.sqrt(obs_rms.var + 1e-8), -clip_obs, clip_obs).astype(np.float32)

    dt = raw_env.control_dt
    seq_idx = 0
    mode_start = time.monotonic()
    last_check = mode_start
    label, cmd, dur = MOVEMENT_SEQUENCE[seq_idx]
    raw_env.cmd_norm = np.array(cmd, dtype=np.float64)
    print(f"[live_demo] >>> {label} (cmd={cmd})", flush=True)

    with mujoco.viewer.launch_passive(raw_env.model, raw_env.data) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = mujoco.mj_name2id(raw_env.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        viewer.cam.distance = 0.85
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -22.0

        while viewer.is_running():
            t0 = time.monotonic()

            if args.auto_reload and (t0 - last_check) >= 5.0:
                last_check = t0
                if args.model and os.path.exists(args.model):
                    cur_mtime = os.path.getmtime(args.model)
                    if cur_mtime > last_mtime:
                        nm, nrms, nclip, nmtime = try_load_policy()
                        if nm is not None:
                            model, obs_rms, clip_obs, last_mtime = nm, nrms, nclip, nmtime
                            print(f"[live_demo] HOT-RELOADED improved RL policy from {args.model}", flush=True)

            if (t0 - mode_start) >= dur:
                seq_idx = (seq_idx + 1) % len(MOVEMENT_SEQUENCE)
                label, cmd, dur = MOVEMENT_SEQUENCE[seq_idx]
                raw_env.cmd_norm = np.array(cmd, dtype=np.float64)
                mode_start = t0
                print(f"[live_demo] >>> {label} (cmd={cmd})", flush=True)

            if model is not None:
                action, _ = model.predict(norm_obs(obs), deterministic=True)
            else:
                action = np.zeros(18, dtype=np.float32)

            obs, _, terminated, _, info = raw_env.step(action)
            if terminated:
                print("[live_demo] Robot tilted/fell — resetting to standing pose", flush=True)
                obs, _ = raw_env.reset(options={"cmd": cmd})

            viewer.sync()
            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)

    raw_env.close()


if __name__ == "__main__":
    main()
