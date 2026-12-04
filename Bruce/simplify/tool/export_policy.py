#!/usr/bin/env python3
"""Export the dogurdf policy actor weights into a C++ header.

Reads the dogurdf RL training checkpoint (flax ``ActorCriticMLP`` state dict) — default
``weights/iteration_9754.pkl`` (入库副本，随 git 同步；--ckpt 可覆盖任意 .pkl) — extracts
the 4 actor layers, and writes:

  * ``include/strategy/policy_weights.h``  — const float arrays for the C++ MLP.
  * ``include/strategy/policy_test_ref.h`` — a fixed reference obs/action pair so
    the C++ forward pass can be checked numerically.

Run with the MJX conda env (needs jax/flax for the cross-check):

    /home/sysu/miniconda3/envs/MJX/bin/python tool/export_policy.py
"""

from __future__ import annotations

import os
import pickle
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)  # simplify/
# 训练框架（flax 交叉验证需其 src/networks.py；缺失则自动跳过验证）
TRAIN = "/home/sysu/Desktop/Project/Bruce/RL_Train/code"
# 默认指向入库的 weights/iteration_9754.pkl（smalllift_s45 stage4.5，2026-09-19，
# 来自 checkpoints_20260919_115617_smalllift_s45），导出到 policy_weights.h 供 wt_smalllift
# 变体使用。用 weights/ 副本而非 RL_Train 绝对路径：工程自包含，换电脑 git pull 即可导出。
# 导出其它版本（如 rw9_plain_v1.2_s4_hipy25/iteration_9002）时用 --ckpt 与 --out-weights/--out-ref 覆盖。
CKPT = os.path.join(PROJECT, "weights", "iteration_9754.pkl")
# 实际编译用的权重在 include/strategy/（include/rl/ 已废弃）
OUT_WEIGHTS = os.path.join(PROJECT, "include/strategy/policy_weights.h")
OUT_REF = os.path.join(PROJECT, "include/strategy/policy_test_ref.h")

HIDDEN = (512, 256, 128)
ACTOR_DIM = 64
ACTION_DIM = 16


def elu(x: np.ndarray) -> np.ndarray:
    return np.where(x > 0, x, np.expm1(x)).astype(np.float32)


def forward(obs: np.ndarray, W, b) -> np.ndarray:
    x = elu(obs @ W[0] + b[0])
    x = elu(x @ W[1] + b[1])
    x = elu(x @ W[2] + b[2])
    return (x @ W[3] + b[3]).astype(np.float32)


def fmt_float(v: float) -> str:
    """Format a float32 as a C++ float literal (round-trip safe, no bare '0f')."""
    s = f"{float(v):.9g}"
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    return s + "f"


def write_float_array(f, name, arr):
    """Write one const float array as static const, row-major."""
    arr = np.ascontiguousarray(arr, dtype=np.float32).reshape(-1)
    f.write(f"static const float {name}[{arr.size}] = {{\n")
    for i in range(0, arr.size, 8):
        chunk = arr[i:i + 8]
        f.write("    " + ", ".join(fmt_float(v) for v in chunk) + ",\n")
    f.write("};\n\n")


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser(description="导出 dogurdf actor 权重到 C++ header")
    ap.add_argument("--ckpt", default=CKPT, help="训练 checkpoint .pkl 路径")
    ap.add_argument("--out-weights", default=OUT_WEIGHTS,
                    help="输出权重 header（默认 include/strategy/policy_weights.h）")
    ap.add_argument("--out-ref", default=OUT_REF,
                    help="输出参考 obs/action header（默认 include/strategy/policy_test_ref.h）")
    ap.add_argument("--action-clip", type=float, default=2.5,
                    help="HIM 闭环序列参考所用的部署 action clip（新变体 2.5；仅 HIM checkpoint 用）")
    ap.add_argument("--no-him", action="store_true",
                    help="即使 checkpoint 带 estimator_params 也不导出 HIM（仅调试用）")
    args = ap.parse_args()
    ckpt = args.ckpt
    if not os.path.exists(ckpt):
        print(f"ERROR: checkpoint not found: {ckpt}", file=sys.stderr)
        return 1

    with open(ckpt, "rb") as f:
        data = pickle.load(f)
    params = data["params"]["params"]

    W = [
        np.asarray(params["actor_mlp_0"]["kernel"], dtype=np.float32),
        np.asarray(params["actor_mlp_1"]["kernel"], dtype=np.float32),
        np.asarray(params["actor_mlp_2"]["kernel"], dtype=np.float32),
        np.asarray(params["actor_out"]["kernel"], dtype=np.float32),
    ]
    b = [
        np.asarray(params["actor_mlp_0"]["bias"], dtype=np.float32),
        np.asarray(params["actor_mlp_1"]["bias"], dtype=np.float32),
        np.asarray(params["actor_mlp_2"]["bias"], dtype=np.float32),
        np.asarray(params["actor_out"]["bias"], dtype=np.float32),
    ]
    print("kernel shapes:", [w.shape for w in W])
    print("bias   shapes:", [x.shape for x in b])

    # Reference obs/action for the C++ numeric check.
    rng = np.random.RandomState(0)
    obs_ref = (rng.rand(ACTOR_DIM).astype(np.float32) * 2.0 - 1.0)
    action_np = forward(obs_ref, W, b)

    # Cross-check against the flax network if importable (MJX env).
    flax_err = None
    try:
        sys.path.insert(0, os.path.join(TRAIN, "src"))
        import jax  # noqa: F401
        from networks import ActorCriticMLP

        net = ActorCriticMLP(
            action_size=ACTION_DIM,
            actor_hidden_dims=HIDDEN,
            critic_hidden_dims=HIDDEN,
            init_noise_std=1.0,
            activation="elu",
        )
        action_flax = np.asarray(
            net.apply(data["params"], jax.numpy.asarray(obs_ref[None]),
                      method=net.act)
        )[0]
        flax_err = float(np.max(np.abs(action_flax - action_np)))
        print(f"flax-vs-numpy max err: {flax_err:.3e}")
    except Exception as exc:  # pragma: no cover
        print(f"flax cross-check skipped ({type(exc).__name__}: {exc})")

    os.makedirs(os.path.dirname(args.out_weights), exist_ok=True)
    os.makedirs(os.path.dirname(args.out_ref), exist_ok=True)

    # ---- HIM 速度估计器（velocity_v2 / --him 训练的 checkpoint 才有）----
    # 训练侧语义（RL_Train/code/src/components/subcomponents/him.py + him_runtime.py）：
    #   一帧 = actor obs[3:56]（53 维：ang_vel×0.25 | gravity | pos_rel | joint_vel×0.05 |
    #   last_action | command），6 帧栈 index 0 = 最新帧，展平为 318 维（最新帧在前）；
    #   每个控制步「先压入当前帧，再估计」，encoder = Dense+ELU ×2 → enc_head，
    #   输出前 3 维是机体系线速度估计，写回 obs[0:3] 后再进 actor。
    him = None
    est = None if args.no_him else data.get("estimator_params")
    if est is not None:
        ep = est["params"]
        layers = []
        i = 0
        while f"enc_layers_{i}" in ep:
            layers.append((np.asarray(ep[f"enc_layers_{i}"]["kernel"], np.float32),
                           np.asarray(ep[f"enc_layers_{i}"]["bias"], np.float32)))
            i += 1
        head = (np.asarray(ep["enc_head"]["kernel"], np.float32),
                np.asarray(ep["enc_head"]["bias"], np.float32))
        if len(layers) != 2 or layers[0][0].shape != (318, 128) or layers[1][0].shape != (128, 64) \
                or head[0].shape[0] != 64:
            print(f"ERROR: unexpected HIM shapes {[l[0].shape for l in layers]} / {head[0].shape}",
                  file=sys.stderr)
            return 1
        him = {"layers": layers, "head": head}
        print("HIM shapes:", [l[0].shape for l in layers], head[0].shape)

        def him_vel(hist_flat: np.ndarray) -> np.ndarray:
            x = hist_flat.astype(np.float32)
            for Wl, bl in layers:
                x = elu(x @ Wl + bl)
            return (x @ head[0] + head[1])[:3].astype(np.float32)

        # (a) 单次 HIM 前向参考
        hist_ref = (rng.rand(318).astype(np.float32) * 2.0 - 1.0)
        vel_ref = him_vel(hist_ref)
        # (b) 闭环序列参考：T 帧原始观测（obs[0:3]=0，与 C++ build_observation 一致）
        #     → 压栈 → 估计写回 obs[0:3] → actor → clip(±action_clip)
        T = 8
        seq_obs = (rng.rand(T, ACTOR_DIM).astype(np.float32) * 2.0 - 1.0)
        seq_obs[:, 0:3] = 0.0
        hist = np.zeros((6, 53), np.float32)
        seq_act = np.zeros((T, ACTION_DIM), np.float32)
        for t in range(T):
            hist = np.roll(hist, 1, axis=0)
            hist[0] = seq_obs[t, 3:56]
            o = seq_obs[t].copy()
            o[0:3] = him_vel(hist.reshape(-1))
            seq_act[t] = np.clip(forward(o, W, b), -args.action_clip, args.action_clip)
        him.update(hist_ref=hist_ref, vel_ref=vel_ref, seq_obs=seq_obs, seq_act=seq_act)

        # 与训练侧权威实现（him_runtime.HIMVelocityRuntime + flax actor）逐步交叉验证
        try:
            sys.path.insert(0, os.path.join(TRAIN, "src"))
            import jax.numpy as jnp
            from him_runtime import build_him_runtime
            from networks import ActorCriticMLP
            rt = build_him_runtime(data, verbose=False)
            net = ActorCriticMLP(action_size=ACTION_DIM, actor_hidden_dims=HIDDEN,
                                 critic_hidden_dims=HIDDEN, init_noise_std=1.0, activation="elu")
            err = 0.0
            for t in range(T):
                o = rt.apply_to_obs(seq_obs[t])
                a = np.clip(np.asarray(net.apply(data["params"], jnp.asarray(o[None]),
                                                 method=net.act))[0],
                            -args.action_clip, args.action_clip)
                err = max(err, float(np.max(np.abs(a - seq_act[t]))))
            print(f"HIM closed-loop seq: training-runtime vs numpy max err: {err:.3e}")
            if err > 1e-3:
                print("ERROR: HIM sequence mismatch vs training runtime", file=sys.stderr)
                return 1
        except Exception as exc:  # pragma: no cover
            print(f"HIM training-runtime cross-check skipped ({type(exc).__name__}: {exc})")

    with open(args.out_weights, "w") as f:
        f.write("// Auto-generated by tool/export_policy.py — DO NOT EDIT.\n")
        f.write("#pragma once\n\n")
        write_float_array(f, "ACTOR_W0", W[0])
        write_float_array(f, "ACTOR_B0", b[0])
        write_float_array(f, "ACTOR_W1", W[1])
        write_float_array(f, "ACTOR_B1", b[1])
        write_float_array(f, "ACTOR_W2", W[2])
        write_float_array(f, "ACTOR_B2", b[2])
        write_float_array(f, "ACTOR_WO", W[3])
        write_float_array(f, "ACTOR_BO", b[3])
        if him is not None:
            f.write("// ---- HIM velocity estimator: 318 -> 128 -> 64 -> head(vel3 + latent) ----\n")
            write_float_array(f, "HIM_W0", him["layers"][0][0])
            write_float_array(f, "HIM_B0", him["layers"][0][1])
            write_float_array(f, "HIM_W1", him["layers"][1][0])
            write_float_array(f, "HIM_B1", him["layers"][1][1])
            # 只导出 head 的前 3 列（速度）；latent 列无人消费（velocity-only v1）。
            write_float_array(f, "HIM_WH", np.ascontiguousarray(him["head"][0][:, :3]))
            write_float_array(f, "HIM_BH", him["head"][1][:3])

    with open(args.out_ref, "w") as f:
        f.write("// Auto-generated by tool/export_policy.py — DO NOT EDIT.\n")
        f.write("#pragma once\n\n")
        write_float_array(f, "REF_OBS", obs_ref)
        write_float_array(f, "REF_ACTION", action_np)
        if him is not None:
            f.write(f"// HIM 参考：单次前向 + {len(him['seq_obs'])} 步闭环序列"
                    f"（action clip ±{args.action_clip:g}）\n")
            write_float_array(f, "REF_HIM_HIST", him["hist_ref"])
            write_float_array(f, "REF_HIM_VEL", him["vel_ref"])
            f.write(f"static const int REF_SEQ_LEN = {len(him['seq_obs'])};\n\n")
            write_float_array(f, "REF_SEQ_OBS", him["seq_obs"])
            write_float_array(f, "REF_SEQ_ACTION", him["seq_act"])

    print(f"wrote {args.out_weights}")
    print(f"wrote {args.out_ref}")
    print("reference action[:6] =", action_np[:6])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
