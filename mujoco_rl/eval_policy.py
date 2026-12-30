# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Evaluate Trained RL Policy (or Zero-Residual Delta-IK Baseline) Across ALL Hexapod Movements.
Prints tracking metrics, stability, tilt, stance legs, and electro-thermal Joule heating.
Can also open the interactive MuJoCo 3D viewer or render an MP4 demo video.
"""

import argparse
import math
import os
import imageio
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from hexapod_env import HexapodSpiderEnv


TEST_COMMANDS = [
    ("forward",      [1.0,  0.0,  0.0]),
    ("backward",     [-1.0, 0.0,  0.0]),
    ("strafe_left",  [0.0,  1.0,  0.0]),
    ("strafe_right", [0.0, -1.0,  0.0]),
    ("turn_ccw",     [0.0,  0.0,  1.0]),
    ("turn_cw",      [0.0,  0.0, -1.0]),
    ("diagonal_fl",  [0.75, 0.75, 0.0]),
    ("curved_left",  [0.75, 0.0,  0.75]),
    ("stand",        [0.0,  0.0,  0.0]),
]


def evaluate(args):
    env_kwargs = {
        "xml_path": args.xml,
        "action_mode": args.action_mode,
        "movement_mode": "stand",
        "episode_seconds": args.seconds,
        "use_governor_limits": True,
        "use_encoder_feedback": not args.no_encoder_sim,
        "use_lsc32_rate_limit": not args.no_lsc32_sim,
        "domain_rand": False,
        "residual_scale_rad": args.residual_scale,
        "render_mode": "rgb_array" if args.video else ("human" if args.viewer else None),
    }

    vec_env = DummyVecEnv([lambda: HexapodSpiderEnv(**env_kwargs)])
    model = None
    if args.model:
        if args.vecnorm and os.path.exists(args.vecnorm):
            vec_env = VecNormalize.load(args.vecnorm, vec_env)
            vec_env.training = False
            vec_env.norm_reward = False
        model = PPO.load(args.model, device="cpu")
        print(f"[eval] Loaded trained RL policy: {args.model}")
    else:
        print("[eval] Evaluating baseline (zero residual = pure Pentapod Wave Delta-IK)")

    raw_env: HexapodSpiderEnv = vec_env.envs[0] if not isinstance(vec_env, VecNormalize) else vec_env.venv.envs[0]
    frames = []

    print(f"\n{'Mode':<14} {'vx tgt/act (m/s)':>19} {'vy tgt/act (m/s)':>19} {'wz tgt/act (r/s)':>19} {'Tilt°':>7} {'W':>7} {'Stance':>7} {'Alive':>6}")
    print("-" * 105)

    for label, cmd in TEST_COMMANDS:
        if args.only and label != args.only:
            continue
        obs = vec_env.reset()
        # Reset raw env with explicit command
        raw_obs, _ = raw_env.reset(options={"cmd": cmd})
        if isinstance(vec_env, VecNormalize):
            obs = vec_env.normalize_obs(raw_obs[None, :])
        else:
            obs = raw_obs[None, :]

        vx_list, vy_list, wz_list, tilt_list, watt_list, stance_list = [], [], [], [], [], []
        alive = True
        tgt = None
        for step_i in range(raw_env.max_steps):
            if model is not None:
                action, _ = model.predict(obs, deterministic=True)
            else:
                action = np.zeros((1, 18), dtype=np.float32)

            obs, rew, dones, infos = vec_env.step(action)
            info = infos[0]
            tgt = info["target_vel"]
            act = info["actual_vel"]
            vx_list.append(act[0])
            vy_list.append(act[1])
            wz_list.append(act[2])
            tilt_list.append(info["tilt_deg"])
            watt_list.append(info["joule_watts"])
            stance_list.append(info["n_stance"])

            if args.video and step_i % 2 == 0:
                frames.append(raw_env.render())
            elif args.viewer:
                raw_env.render()

            if dones[0]:
                # In SB3 DummyVecEnv, dones is True on truncation (TimeLimit) too; only count real falls as not alive
                alive = bool(info.get("TimeLimit.truncated", False))
                break

        print(
            f"{label:<14} "
            f"{tgt[0]:+7.3f} / {np.mean(vx_list):+7.3f}  "
            f"{tgt[1]:+7.3f} / {np.mean(vy_list):+7.3f}  "
            f"{tgt[2]:+7.3f} / {np.mean(wz_list):+7.3f}  "
            f"{np.mean(tilt_list):6.2f}° "
            f"{np.mean(watt_list):6.2f} "
            f"{np.mean(stance_list):6.2f} "
            f"{'YES' if alive else 'NO':>6}"
        )

    if args.video and frames:
        os.makedirs(os.path.dirname(args.video), exist_ok=True)
        imageio.mimsave(args.video, frames, fps=25)
        print(f"\n[eval] Saved demo video ({len(frames)} frames) -> {args.video}")

    vec_env.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--xml", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "hexapod_spider_rev3_field.xml"))
    p.add_argument("--model", default=None, help="Path to trained PPO .zip (omit for Delta-IK baseline)")
    p.add_argument("--vecnorm", default=None, help="Path to vecnormalize.pkl")
    p.add_argument("--action-mode", choices=["residual_ik", "direct"], default="residual_ik")
    p.add_argument("--residual-scale", type=float, default=0.25)
    p.add_argument("--seconds", type=float, default=4.0)
    p.add_argument("--only", default=None, help="Evaluate single movement mode")
    p.add_argument("--viewer", action="store_true", help="Open interactive MuJoCo 3D viewer")
    p.add_argument("--video", default=None, help="Output MP4 path for headless demo render")
    p.add_argument("--no-encoder-sim", action="store_true")
    p.add_argument("--no-lsc32-sim", action="store_true")
    evaluate(p.parse_args())
