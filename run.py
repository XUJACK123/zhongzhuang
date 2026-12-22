"""Portable offline checks. No hardware access."""
import argparse
import gzip
import hashlib
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "local_experiments" / "run91"
MODELS = ROOT / "models"
sys.path[:0] = [str(SRC), str(ROOT / "ref_document/fifty_mujoco/src")]


def verify():
    for name, digest in json.loads((ROOT / "checksums.json").read_text()).items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Checksum failed: {name}")
    with gzip.open(ROOT / "demo.json.gz", "rt") as f:
        data = json.load(f)
    weights = data["weights"]

    def mlp(name, x, layers):
        for i in range(layers):
            key = f"{name}.{2*i}"
            x = [b + sum(u*v for u, v in zip(row, x))
                 for b, row in zip(weights[key + ".bias"], weights[key + ".weight"])]
            if i < layers - 1:
                x = [max(0, z) if z >= 0 else math.expm1(z) for z in x]
        return x

    history, error = [], 0.0
    for row in data["frames"]:
        x = [max(-8, min(8, (a-b)/c)) for a,b,c in zip(row["x"], weights["avg"], weights["std"])]
        history = (history + [x])[-5:] if history else [x]*5
        v = mlp("speed", sum(history, []), 3)
        y = list(map(math.tanh, mlp("actor", x + v, 4)))
        error = max(error, max(abs(a-b) for a,b in zip(y+v, row["y"]+row["v"])))
    if error > 1e-4:
        raise ValueError(f"Inference mismatch {error}")
    print(f"PASS V91 warm020: {len(data['frames'])} frames, max error {error:.2g}")
    print("Last 6 actions:", [round(u, 5) for u in y])
    r = json.loads((ROOT/"results/replicate_decision.json").read_text())
    print("Recorded simulations only:", r["files"])
    for i, group in enumerate(r["groups"]):
        print(f"{group:10} " + " ".join(f"{s[i]:3}/{r['n']}" for s in r["success"]))


def run(args):
    import numpy as np
    import torch as t
    from student91 import model
    t.set_num_threads(2)
    t.manual_seed(91)
    np.random.seed(91)
    if args.mode == "ppo":
        os.environ["FIFTY_MODEL"] = "serial"
        from fifty_mujoco.config import load_configs
        from fifty_mujoco.learning.runner import OnPolicyRunner, RunnerConfig
        config = RunnerConfig(num_envs=4, num_steps_per_env=48, max_updates=args.steps,
                              log_dir=str(ROOT/"output/ppo"), device="cpu", seed=91)
        runner = OnPolicyRunner(load_configs(), runner_config=config)
        runner.stage_index = 8  # independent PPO, no teacher or critic-only warmup
        before = [v.detach().clone() for v in runner.policy.parameters()]
        runner.train()
        delta = sum((a-b.detach()).norm().item() for a,b in zip(before, runner.policy.parameters()))
        if not math.isfinite(delta) or delta == 0:
            raise ValueError("No finite parameter update")
        print("PASS CPU MuJoCo PPO, parameter delta", delta, "output/ppo/model_last.pt")
        return
    z = np.load(ROOT/"example.npz", allow_pickle=False)
    x = t.from_numpy(z["obs"])
    y = t.from_numpy(z["action"])
    v = t.from_numpy(z["velocity"])
    if args.mode == "replay":
        for f in json.loads((MODELS/"weights.json").read_text()):
            p = model(MODELS/f, "cpu")
            with t.no_grad():
                st, actions = None, []
                for row in x.unbind(1):
                    a, st, _ = p.step(row, st)
                    actions.append(a.tanh())
                out = t.stack(actions, 1)
                if not t.isfinite(out).all():
                    raise ValueError(f)
                rms = (out-y).square().mean().sqrt().item()
                print(f, list(out.shape), "action RMSE vs recorded V87", round(rms, 7))
                if f == "research_best.pt" and rms > 0.001:
                    raise ValueError("V87 replay mismatch")
        return
    p = model(MODELS/"warm020.pt","cpu").train()
    norm = p.features(x)
    h = t.cat([norm[:, :1].expand(-1, 4, -1),norm],1).unfold(1,5,1).transpose(-1,-2)
    opt = t.optim.Adam(p.parameters(), lr=1e-5)

    def loss(ix):
        logits, pred = p(h[ix])
        return (logits.tanh()-y[ix]).square().mean() + (pred-v[ix]).square().mean()

    before = loss(slice(6,None)).item()
    for _ in range(args.steps):
        ix = t.randint(6,(256,)), t.randint(x.size(1),(256,))
        opt.zero_grad()
        loss(ix).backward()
        t.nn.utils.clip_grad_norm_(p.parameters(), 1, error_if_nonfinite=True)
        opt.step()
    after = loss(slice(6,None)).item()
    if not math.isfinite(after):
        raise ValueError("nonfinite loss")
    t.save({"v91":p.state_dict()}, ROOT/"output/student.pt")
    print("PASS distillation. Example holdout loss", before, "->", after, "output/student.pt")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["check","replay","train","ppo"], default="check", nargs="?")
    parser.add_argument("--steps", type=int)
    args = parser.parse_args()
    if args.steps is None:
        args.steps = 2 if args.mode == "ppo" else 100
    if args.steps < 1:
        parser.error("--steps must be positive")
    verify()
    if args.mode != "check":
        (ROOT/"output").mkdir(exist_ok=True)
        run(args)