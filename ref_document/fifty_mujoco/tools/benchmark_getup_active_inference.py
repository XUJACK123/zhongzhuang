"""CUDA microbenchmark for selecting only active learner worlds, excluding physics."""
import argparse
import json
from pathlib import Path
import torch
from realdata_train import SamplePolicy31, verified_artifact


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    torch.manual_seed(3518999)
    policy = SamplePolicy31(verified_artifact("model_3050.pt"),"cuda").eval()
    results = []
    for worlds in (16,256):
        obs = torch.randn(worlds,31,device="cuda")
        for fraction in (.25,.75):
            mask = torch.randperm(worlds,device="cuda") < int(worlds*fraction)
            def compute(x):
                return policy.actor(x),policy.value(x)
            def active():
                idx = mask.nonzero().flatten()
                a,v = compute(obs.index_select(0,idx))
                return a,v
            full = compute(obs)
            partial = active()
            error = max((a[mask]-b).abs().max().item() for a,b in zip(full,partial))
            times = []
            for fn in (lambda:compute(obs),active):
                for _ in range(20):
                    fn()
                start,end = [torch.cuda.Event(enable_timing=True) for _ in range(2)]
                start.record()
                for _ in range(200):
                    fn()
                end.record()
                end.synchronize()
                times.append(start.elapsed_time(end)/200)
            results.append(dict(worlds=worlds,active_fraction=fraction,
                                full_ms=times[0],active_ms=times[1],max_abs_diff=error))
    args.out.write_text(json.dumps(results,indent=2))
    print(json.dumps(results))


if __name__=="__main__":
    main()
