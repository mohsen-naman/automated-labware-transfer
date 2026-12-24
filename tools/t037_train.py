"""T037 step 2: train the v5 agent's classifier (supervisor/agent_id_v5.py IdNet, 7-channel crops) on the dataset crops
(tools/t037_dataset.py). A copy of tools/t024_train.py (frozen with v4) for the v5 network; the method is unchanged.

Usage:
  .venv/bin/python tools/t037_train.py <dataset dir> <out checkpoint .pt> [--epochs 14] [--device cpu] [--seed 0]
      [--threads N] [--arch idnet|resnet18] [--pretrained <torchvision resnet18 .pth>] [--lr 2e-3] [--init <.pt>]
      [--fill-drop 0.25]
Step 4: --init starts from a trained checkpoint's weights (fine-tuning; the same arch); --fill-drop: augment().
D83: --arch resnet18 builds supervisor/agent_id_v5.py build_resnet18 and, with --pretrained, loads the ImageNet
weights by key (load_imagenet: RGB filters on the colour channels, their mean on the others) before fine-tuning all
layers. The checkpoint records its arch, so IdentificationAgentV5 builds the right network.
Reads <dataset dir>/train_*.npz and val_*.npz. Keeps the epoch with the best validation accuracy and writes the
checkpoint with its training record (sizes, class counts, per-epoch losses and accuracies) next to it as .json.
Augmentation (the scene geometry is unchanged by these): half turns and mirror flips of the crop, a random order of
the colour channels (caps come in any colour), and 1 mm of height noise on the visible cells. The validation accuracy
that picks the epoch is on single-frame views (the dataset's val split has only those).
"""
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402
import torch  # noqa: E402
from torch import nn  # noqa: E402

import agent_id_v5 as ag  # noqa: E402
import labware as lw  # noqa: E402


def load(d, split):
    """Every part, the crops into one preallocated array (the training set is several GB)."""
    parts = sorted(Path(d).glob(f"{split}_*.npz"))
    if not parts:
        sys.exit(f"no {split}_*.npz in {d}")
    n = [int(np.load(p)["y"].shape[0]) for p in parts]
    z0 = np.load(parts[0])
    cache = Path(d) / f"{split}_x.npy"      # the crops of every part in one file, read through the page cache, so two
    shape = (sum(n),) + z0["x"].shape[1:]   # trainings at once (D83) share one copy in memory
    if cache.exists() and np.load(cache, mmap_mode="r").shape == shape:
        X, fill = np.load(cache, mmap_mode="r"), False
    else:
        X, fill = np.lib.format.open_memmap(cache, "w+", np.uint8, shape), True
    F, Y, Q, M, k = [], [], [], [], 0
    for p, m in zip(parts, n):
        z = np.load(p)
        if fill:
            X[k:k + m] = z["x"]
        F.append(z["f"]), Y.append(z["y"]), Q.append(z["pose"]), M.append(z["meta"])
        k += m
    if fill:
        X.flush()
        X = np.load(cache, mmap_mode="r")
    return X, np.concatenate(F), np.concatenate(Y), np.concatenate(Q), np.concatenate(M)


def view_name(k):
    """The dataset's meta view code (tools/t037_dataset.py VIEW_CODE)."""
    import t024_eval as te
    import t037_dataset as tds
    k = int(k)
    if k >= 200:
        return "t024w_" + te.CONDITIONS[k - 200]
    if k >= 130:
        return "stress_" + tds.STRESS[k - 130]
    if k == 120:
        return "clean"
    return f"n{k - 100}" if k > 100 else f"k{k}"


def augment(x, rng, fill_drop=0.0):
    """x: (B, 7, H, W) float tensor. Step 4: with probability fill_drop a crop loses the colour of its cells without a
    height (the colour fill, agent_id_v5.FILL_COLOUR), as a map built without the fill gives it."""
    b = x.shape[0]
    if fill_drop:
        drop = torch.from_numpy(rng.random(b) < fill_drop)
        x[:, 2:5] = torch.where(drop[:, None, None, None], x[:, 2:5] * x[:, 1:2], x[:, 2:5])
    flip0 = torch.from_numpy(rng.random(b) < 0.5)
    flip1 = torch.from_numpy(rng.random(b) < 0.5)
    x = torch.where(flip0[:, None, None, None], x.flip(2), x)
    x = torch.where(flip1[:, None, None, None], x.flip(3), x)
    perm = torch.from_numpy(np.stack([rng.permutation(3) for _ in range(b)]) + 2)
    idx = torch.cat([torch.tensor([[0, 1]]).expand(b, 2), perm, torch.tensor([[5, 6]]).expand(b, 2)], 1)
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
    threads = int(args[args.index("--threads") + 1]) if "--threads" in args else 4
    arch = args[args.index("--arch") + 1] if "--arch" in args else "idnet"
    pretrained = args[args.index("--pretrained") + 1] if "--pretrained" in args else None
    lr = float(args[args.index("--lr") + 1]) if "--lr" in args else 2e-3
    init = args[args.index("--init") + 1] if "--init" in args else None     # step 4: fine-tune from a checkpoint
    fill_drop = float(args[args.index("--fill-drop") + 1]) if "--fill-drop" in args else 0.0
    torch.set_num_threads(threads)
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    Xt, Ft, Yt, Qt, Mt = load(ds, "train")
    Xv, Fv, Yv, Qv, Mv = load(ds, "val")
    counts = np.bincount(Yt, minlength=len(lw.CLASSES))
    w = torch.tensor((counts.sum() / np.maximum(counts, 1)) ** 0.5, dtype=torch.float32)
    w = w / w.mean()
    print(f"train {len(Yt)} crops, val {len(Yv)}; class counts {dict(zip(lw.CLASSES, counts.tolist()))}", flush=True)
    net = ag.build_net(arch)
    loaded = ag.load_imagenet(net, pretrained) if pretrained else []
    if pretrained:
        print(f"{len(loaded)} pretrained tensors loaded from {pretrained}", flush=True)
    if init:
        ck = torch.load(init, map_location="cpu")
        net.load_state_dict(ck["model"])
        print(f"initialised from {init} (val acc {ck.get('val_acc')})", flush=True)
    net = net.to(device)
    opt = torch.optim.AdamW(net.parameters(), lr=lr, weight_decay=1e-4)
    steps = epochs * ((len(Yt) + 255) // 256)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=lr, total_steps=steps, pct_start=0.15)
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
            x = augment(torch.from_numpy(Xt[idx].astype(np.float32) / 255), rng, fill_drop).to(device)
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
            if (k // 256) % 50 == 49:
                print(f"  epoch {ep + 1}: {n}/{len(order)} crops, loss {tot / n:.4f} ({time.perf_counter() - t0:.0f} s)",
                      flush=True)
        acc, _ = evaluate(net, Xv, Fv, Yv, device)
        record.append({"epoch": ep + 1, "loss": round(tot / n, 5), "val_acc": round(acc, 5),
                       "wall_s": round(time.perf_counter() - t0, 1)})
        print(record[-1], flush=True)
        if acc > best[0]:
            best = (acc, {k: v.detach().cpu().clone() for k, v in net.state_dict().items()})
            out.parent.mkdir(parents=True, exist_ok=True)     # the best so far, so a run cut short leaves a model
            torch.save({"model": best[1], "classes": lw.CLASSES, "val_acc": acc, "arch": arch, "epoch": ep + 1}, out)
    net.load_state_dict(best[1])
    acc, p = evaluate(net, Xv, Fv, Yv, device)
    conf = np.zeros((len(lw.CLASSES),) * 2, int)
    np.add.at(conf, (Yv, p), 1)
    out.parent.mkdir(parents=True, exist_ok=True)
    torch.save({"model": best[1], "classes": lw.CLASSES, "val_acc": acc, "arch": arch}, out)
    meta = {"dataset": str(ds), "parts": sorted(p.name for p in Path(ds).glob("*.npz")), "threads": threads,
            "train_views": {view_name(k): int((Mt[:, 2] == k).sum()) for k in np.unique(Mt[:, 2])},
            "arch": arch, "pretrained": pretrained, "pretrained_tensors": len(loaded), "lr": lr, "init": init, "fill_drop": fill_drop,
            "fill_colour": bool(ag.FILL_COLOUR),
            "per_class_val": {c: round(float((p[Yv == k] == k).mean()), 4) for k, c in enumerate(lw.CLASSES) if (Yv == k).any()},
            "val_by_view": {view_name(k): round(float((p[Mv[:, 2] == k] == Yv[Mv[:, 2] == k]).mean()), 4)
                            for k in np.unique(Mv[:, 2])},
            "torch": torch.__version__, "train_crops": int(len(Yt)), "val_crops": int(len(Yv)),
            "class_counts": dict(zip(lw.CLASSES, counts.tolist())), "epochs": epochs, "seed": seed, "device": device,
            "best_val_acc": round(acc, 5), "val_confusion": conf.tolist(), "record": record,
            "params": sum(p.numel() for p in net.parameters())}
    out.with_suffix(".json").write_text(json.dumps(meta, indent=1))
    print(f"best val acc {acc:.5f}; confusion (rows truth, columns predicted, {lw.CLASSES}):\n{conf}")


if __name__ == "__main__":
    main()
