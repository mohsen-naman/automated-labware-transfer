"""T024: train the agent's classifier (supervisor/agent_id.py IdNet) on the dataset crops (tools/t024_dataset.py).

Usage:
  .venv/bin/python tools/t024_train.py <dataset dir> <out checkpoint .pt> [--epochs 14] [--device cpu|mps] [--seed 0]
Reads <dataset dir>/train_*.npz and val_*.npz. Keeps the epoch with the best validation accuracy and writes the
checkpoint with its training record (sizes, class counts, per-epoch losses and accuracies) next to it as .json.
Augmentation (the scene geometry is unchanged by these): half turns and mirror flips of the crop, a random order of
the colour channels (caps come in any colour), and 1 mm of height noise on the visible cells.
"""
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "supervisor")]

import numpy as np  # noqa: E402
import torch  # noqa: E402
from torch import nn  # noqa: E402

import agent_id as ag  # noqa: E402
import labware as lw  # noqa: E402


def load(d, split):
    parts = sorted(Path(d).glob(f"{split}_*.npz"))
    if not parts:
        sys.exit(f"no {split}_*.npz in {d}")
    zs = [np.load(p) for p in parts]
    return (np.concatenate([z["x"] for z in zs]), np.concatenate([z["f"] for z in zs]),
            np.concatenate([z["y"] for z in zs]), np.concatenate([z["pose"] for z in zs]),
            np.concatenate([z["meta"] for z in zs]))


def augment(x, rng):
    """x: (B, 6, H, W) float tensor."""
    b = x.shape[0]
    flip0 = torch.from_numpy(rng.random(b) < 0.5)
    flip1 = torch.from_numpy(rng.random(b) < 0.5)
    x = torch.where(flip0[:, None, None, None], x.flip(2), x)
    x = torch.where(flip1[:, None, None, None], x.flip(3), x)
    perm = torch.from_numpy(np.stack([rng.permutation(3) for _ in range(b)]) + 2)
    idx = torch.cat([torch.tensor([[0, 1]]).expand(b, 2), perm, torch.tensor([[5]]).expand(b, 1)], 1)
    x = torch.gather(x, 1, idx[:, :, None, None].expand_as(x))
    noise = torch.from_numpy(rng.normal(0, 0.001 / 0.2, (b, 1, 1, 1)).astype(np.float32))
    x[:, :1] = x[:, :1] + x[:, 1:2] * (noise + torch.randn_like(x[:, :1]) * 0.0005 / 0.2)
    return x


def evaluate(net, X, F, Y, device, batch=1024):
    net.eval()
    pred = []
    with torch.no_grad():
        for k in range(0, len(X), batch):
            a, _ = net(torch.from_numpy(X[k:k + batch].astype(np.float32) / 255).to(device),
                       torch.from_numpy(F[k:k + batch]).to(device))
            pred.append(a.argmax(1).cpu().numpy())
    p = np.concatenate(pred)
    return float((p == Y).mean()), p


def main():
    args = sys.argv[1:]
    ds, out = Path(args[0]), Path(args[1])
    epochs = int(args[args.index("--epochs") + 1]) if "--epochs" in args else 14
    device = args[args.index("--device") + 1] if "--device" in args else "cpu"
    seed = int(args[args.index("--seed") + 1]) if "--seed" in args else 0
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    Xt, Ft, Yt, Qt, Mt = load(ds, "train")
    Xv, Fv, Yv, Qv, Mv = load(ds, "val")
    counts = np.bincount(Yt, minlength=len(lw.CLASSES))
    w = torch.tensor((counts.sum() / np.maximum(counts, 1)) ** 0.5, dtype=torch.float32)
    w = w / w.mean()
    print(f"train {len(Yt)} crops, val {len(Yv)}; class counts {dict(zip(lw.CLASSES, counts.tolist()))}", flush=True)
    net = ag.build_net().to(device)
    opt = torch.optim.AdamW(net.parameters(), lr=2e-3, weight_decay=1e-4)
    steps = epochs * ((len(Yt) + 255) // 256)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=2e-3, total_steps=steps, pct_start=0.15)
    ce = nn.CrossEntropyLoss(weight=w.to(device))
    ce_pose = nn.CrossEntropyLoss()
    record, best = [], (-1.0, None)
    t0 = time.perf_counter()
    for ep in range(epochs):
        net.train()
        order = rng.permutation(len(Yt))
        tot, n = 0.0, 0
        for k in range(0, len(order), 256):
            idx = np.sort(order[k:k + 256])
            x = augment(torch.from_numpy(Xt[idx].astype(np.float32) / 255), rng).to(device)
            f = torch.from_numpy(Ft[idx]).to(device)
            y = torch.from_numpy(Yt[idx]).to(device)
            q = torch.from_numpy(Qt[idx]).to(device)
            a, b = net(x, f)
            loss = ce(a, y)
            has = q >= 0
            if has.any():
                loss = loss + 0.3 * ce_pose(b[has], q[has])
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            tot += loss.item() * len(idx)
            n += len(idx)
        acc, _ = evaluate(net, Xv, Fv, Yv, device)
        record.append({"epoch": ep + 1, "loss": round(tot / n, 5), "val_acc": round(acc, 5),
                       "wall_s": round(time.perf_counter() - t0, 1)})
        print(record[-1], flush=True)
        if acc > best[0]:
            best = (acc, {k: v.detach().cpu().clone() for k, v in net.state_dict().items()})
    net.load_state_dict(best[1])
    acc, p = evaluate(net, Xv, Fv, Yv, device)
    conf = np.zeros((len(lw.CLASSES),) * 2, int)
    np.add.at(conf, (Yv, p), 1)
    out.parent.mkdir(parents=True, exist_ok=True)
    torch.save({"model": best[1], "classes": lw.CLASSES, "val_acc": acc}, out)
    meta = {"dataset": str(ds), "train_crops": int(len(Yt)), "val_crops": int(len(Yv)),
            "class_counts": dict(zip(lw.CLASSES, counts.tolist())), "epochs": epochs, "seed": seed, "device": device,
            "best_val_acc": round(acc, 5), "val_confusion": conf.tolist(), "record": record,
            "params": sum(p.numel() for p in net.parameters())}
    out.with_suffix(".json").write_text(json.dumps(meta, indent=1))
    print(f"best val acc {acc:.5f}; confusion (rows truth, columns predicted, {lw.CLASSES}):\n{conf}")


if __name__ == "__main__":
    main()
