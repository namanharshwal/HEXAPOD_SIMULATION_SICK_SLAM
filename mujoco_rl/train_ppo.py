# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Parallel PPO Reinforcement Learning Trainer for the Spider Robot 18-DOF Hexapod (REV 3.0).

Uses:
  - Vectorized MuJoCo physics (SubprocVecEnv across CPU cores)
  - PyTorch MLP policy (GPU or CPU auto-detected; CPU is often faster for small MLPs in PPO)
  - Exact hardware constraints (ADS1115 20 Hz encoder feedback, 10 Hz LSC-32 rate/quantization,
    motor safety governor limits incl. 180° rl/rr rear femurs, 4.50 kg field load)
  - TensorBoard logging, periodic checkpoints, best-model evaluation callback, VecNormalize stats

Examples:
  # Full omnidirectional training (all movements: fwd, back, strafe, turn, diagonal, curved, stand)
  python train_ppo.py --movement-mode omni --total-timesteps 2000000 --n-envs 8

  # Quick smoke test
  python train_ppo.py --movement-mode omni --total-timesteps 16384 --n-envs 4 --eval-freq 4096
"""

import argparse
import os
import time
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CallbackList, CheckpointCallback, EvalCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecNormalize

from hexapod_env import MOVEMENT_MODES, HexapodSpiderEnv


class SyncVecNormalizeCallback(BaseCallback):
    """Keep eval_env observation normalization stats synced with train_env and save snapshot."""
    def __init__(self, eval_env: VecNormalize, train_env: VecNormalize, norm_save_path: str):
        super().__init__()
        self.eval_env = eval_env
        self.train_env = train_env
        self.norm_save_path = norm_save_path

    def _on_step(self) -> bool:
        self.eval_env.obs_rms = self.train_env.obs_rms
        if self.n_calls % 500 == 0:
            self.train_env.save(self.norm_save_path)
        return True


def make_env(rank: int, seed: int, kwargs: dict):
    def _init():
        env = HexapodSpiderEnv(seed=seed + rank, **kwargs)
        env = Monitor(env)
        return env
    return _init


def main():
    parser = argparse.ArgumentParser(description="Train PPO on Hexapod Spider REV 3.0 (MuJoCo)")
    parser.add_argument(
        "--xml",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "hexapod_spider_rev3_field.xml"),
    )
    parser.add_argument("--action-mode", choices=["residual_ik", "direct"], default="residual_ik")
    parser.add_argument("--movement-mode", choices=MOVEMENT_MODES, default="omni")
    parser.add_argument("--total-timesteps", type=int, default=1_000_000)
    parser.add_argument("--n-envs", type=int, default=8)
    parser.add_argument("--n-steps", type=int, default=512)
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--ent-coef", type=float, default=0.003)
    parser.add_argument("--residual-scale", type=float, default=0.25)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--eval-freq", type=int, default=25_000)
    parser.add_argument("--save-freq", type=int, default=50_000)
    parser.add_argument("--no-encoder-sim", action="store_true")
    parser.add_argument("--no-lsc32-sim", action="store_true")
    parser.add_argument("--no-domain-rand", action="store_true")
    parser.add_argument("--run-name", default=None)
    parser.add_argument("--resume", default=None, help="Path to existing .zip model to resume")
    parser.add_argument("--device", default="auto", choices=["auto", "cpu", "cuda"])
    args = parser.parse_args()

    ts = time.strftime("%Y%m%d_%H%M%S")
    run_name = args.run_name or f"ppo_{args.action_mode}_{args.movement_mode}_{ts}"
    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(here, "models", run_name)
    log_dir = os.path.join(here, "logs", run_name)
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(log_dir, exist_ok=True)

    env_kwargs = {
        "xml_path": args.xml,
        "action_mode": args.action_mode,
        "movement_mode": args.movement_mode,
        "use_governor_limits": True,
        "use_encoder_feedback": not args.no_encoder_sim,
        "use_lsc32_rate_limit": not args.no_lsc32_sim,
        "domain_rand": not args.no_domain_rand,
        "residual_scale_rad": args.residual_scale,
    }

    print(f"[train_ppo] Run: {run_name}")
    print(f"[train_ppo] XML: {args.xml}")
    print(f"[train_ppo] Action: {args.action_mode} | Movement: {args.movement_mode}")
    print(f"[train_ppo] Envs: {args.n_envs} | Steps: {args.total_timesteps:,} | Device: {args.device} (CUDA avail={torch.cuda.is_available()})")
    print(f"[train_ppo] Encoder 20Hz ADS1115 sim: {env_kwargs['use_encoder_feedback']} | LSC-32 10Hz sim: {env_kwargs['use_lsc32_rate_limit']} | Domain rand: {env_kwargs['domain_rand']}")

    vec_cls = SubprocVecEnv if args.n_envs > 1 else DummyVecEnv
    train_env = vec_cls([make_env(i, args.seed, env_kwargs) for i in range(args.n_envs)])
    train_env = VecNormalize(train_env, norm_obs=True, norm_reward=True, clip_obs=10.0)

    eval_kwargs = dict(env_kwargs)
    eval_kwargs["domain_rand"] = False
    eval_env = DummyVecEnv([make_env(0, args.seed + 1000, eval_kwargs)])
    eval_env = VecNormalize(eval_env, norm_obs=True, norm_reward=False, clip_obs=10.0, training=False)

    policy_kwargs = dict(
        activation_fn=torch.nn.ELU,
        net_arch=dict(pi=[256, 256], vf=[256, 256]),
    )

    if args.resume:
        model = PPO.load(args.resume, env=train_env, device=args.device, tensorboard_log=log_dir)
        print(f"[train_ppo] Resumed from {args.resume}")
    else:
        model = PPO(
            "MlpPolicy",
            train_env,
            learning_rate=args.lr,
            n_steps=args.n_steps,
            batch_size=args.batch_size,
            n_epochs=10,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            ent_coef=args.ent_coef,
            vf_coef=0.5,
            max_grad_norm=0.5,
            policy_kwargs=policy_kwargs,
            tensorboard_log=log_dir,
            verbose=1,
            seed=args.seed,
            device=args.device,
        )

    final_norm = os.path.join(out_dir, "vecnormalize.pkl")
    callbacks = CallbackList([
        SyncVecNormalizeCallback(eval_env, train_env, final_norm),
        CheckpointCallback(
            save_freq=max(1, args.save_freq // args.n_envs),
            save_path=os.path.join(out_dir, "checkpoints"),
            name_prefix="hexapod_ppo",
            save_vecnormalize=True,
        ),
        EvalCallback(
            eval_env,
            best_model_save_path=os.path.join(out_dir, "best"),
            log_path=log_dir,
            eval_freq=max(1, args.eval_freq // args.n_envs),
            n_eval_episodes=3,
            deterministic=True,
            render=False,
        ),
    ])

    t0 = time.time()
    model.learn(total_timesteps=args.total_timesteps, callback=callbacks, progress_bar=False)
    elapsed = time.time() - t0

    final_model = os.path.join(out_dir, "final_model")
    final_norm = os.path.join(out_dir, "vecnormalize.pkl")
    model.save(final_model)
    train_env.save(final_norm)
    print(f"[train_ppo] Done in {elapsed:.1f}s ({args.total_timesteps / max(elapsed, 1e-6):.0f} steps/s)")
    print(f"[train_ppo] Saved: {final_model}.zip + {final_norm}")

    train_env.close()
    eval_env.close()


if __name__ == "__main__":
    main()
