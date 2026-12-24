"""T009 training: the holding network (supervisor/agent1.py HoldNet) on t009_dataset.py episodes, CPU.

Usage:
  .venv/bin/python tools/t009_train.py <out dir> <dataset dir> [<dataset dir> ...] [--inputs both|image|feedback]
      [--epochs 20] [--max-minutes 90] [--val-frac 0.2] [--split-seed 0] [--seed 0] [--batch 128] [--lr 0.002]
      [--width 16] [--threads 3] [--held-stride 1] [--slip-weight 1.0]

--inputs: the ablation. "both" (image + gripper feedback), "image" (crop only) or "feedback" (gap, gap rate, effort,
command only). Same split, epochs and budget for the three.
The split is by episode (a whole job goes to train or to validation), stratified by mode and kind
(t009_eval.split_episodes); it depends only on the episode names and --split-seed, so all three models share it.
--held-stride K keeps every K-th "held" frame for training (frames 20 ms apart are nearly identical); "not held"
and "slipping" frames are all kept. Validation always uses every frame.
Loss: binary cross-entropy for "holding" (each class weighted to half the total) plus --slip-weight x binary
cross-entropy for the auxiliary "slipping" head (t009_eval.slip_labels; classes weighted the same way; only frames
that have a slip label). Augmentation (training only): crop shift up to 3 px, brightness and contrast of the
colour channels +-10 %, finger-gap noise 0.1 mm.
Model selection: the epoch with the best validation balanced accuracy of "holding" (mean of 1 - false holding
rate and 1 - false not-holding rate). Writes checkpoint.pt (that epoch), last.pt, train_log.json, eval_val.json.
"""
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import agent1  # noqa: E402
import t009_eval as ev  # noqa: E402


def load(episodes, held_stride, with_images):
    rgb, dep, feat, y, ys, ms = [], [], [], [], [], []
    for d, n in episodes:
        ep = ev.load_episode(d / "episodes" / f"{n}.npz")
        sl, mask = ev.slip_labels(ep)
        keep = (ep["label"] == 0) | (sl == 1) | (np.arange(len(ep["label"])) % held_stride == 0)
        if with_images:
            rgb.append(ep["rgb"][keep])
            dep.append(ep["depth"][keep])
        feat.append(ep["feat"][keep])
        y.append(ep["label"][keep])
        ys.append(sl[keep])
        ms.append(mask[keep])
    cat = np.concatenate
    return (cat(rgb) if with_images else None, cat(dep) if with_images else None, cat(feat),
            cat(y).astype(np.float32), cat(ys).astype(np.float32), cat(ms).astype(np.float32))


def augment(torch, img, feat, gen):
    b = feat.shape[0]
    if img is not None:
        dx, dy = (int(v) for v in torch.randint(-3, 4, (2,), generator=gen))
        img = torch.roll(img, shifts=(dy, dx), dims=(2, 3))
        gain = 1 + (torch.rand(b, 1, 1, 1, generator=gen) - 0.5) * 0.2
        bias = (torch.rand(b, 1, 1, 1, generator=gen) - 0.5) * 0.2
        img = torch.cat([(img[:, :3] * gain + bias).clamp(0, 1), img[:, 3:]], dim=1)
    feat = feat.clone()
    feat[:, 0] += torch.randn(b, generator=gen) * (0.1 / agent1.GAP_SCALE_MM)
    return img, feat


def class_weights(y, mask=None):
    m = np.ones_like(y) if mask is None else mask
    n, pos = float(m.sum()), float((y * m).sum())
    if pos == 0 or pos == n:
        return 1.0, 1.0
    return 0.5 * n / pos, 0.5 * n / (n - pos)


def main():
    a = sys.argv[1:]

    def opt(name, default, cast=int):
        if name in a:
            k = a.index(name)
            v = cast(a[k + 1])
            del a[k:k + 2]
            return v
        return default
    cfg = {"inputs": opt("--inputs", "both", str), "epochs": opt("--epochs", 20),
           "max_minutes": opt("--max-minutes", 90.0, float),
           "val_frac": opt("--val-frac", 0.2, float), "split_seed": opt("--split-seed", 0), "seed": opt("--seed", 0),
           "batch": opt("--batch", 128), "lr": opt("--lr", 0.002, float), "width": opt("--width", 16),
           "threads": opt("--threads", 3), "held_stride": opt("--held-stride", 1),
           "slip_weight": opt("--slip-weight", 1.0, float)}
    if len(a) < 2 or cfg["inputs"] not in agent1.INPUTS:
        sys.exit(__doc__)
    import torch
    torch.set_num_threads(cfg["threads"])
    torch.manual_seed(cfg["seed"])
    out = Path(a[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dirs = [Path(x).resolve() for x in a[1:]]
    names = ev.episode_names(dirs)
    train_eps, val_eps = ev.split_episodes(names, cfg["val_frac"], cfg["split_seed"])
    rates = set()
    for d in dirs:
        for f in d.glob("setup_*.json"):
            rates.add(json.loads(f.read_text())["rate_hz"])
    if len(rates) != 1:
        sys.exit(f"datasets disagree on the frame rate: {rates}")
    cfg.update({"rate_hz": rates.pop(), "data_dirs": [str(d) for d in dirs],
                "train_episodes": [[str(d), n] for d, n in train_eps], "val_episodes": [[str(d), n] for d, n in val_eps],
                "crop_m": agent1.CROP_M, "crop_px": agent1.CROP_PX, "crop_below_pinch_m": agent1.CROP_BELOW_PINCH_M,
                "slip_mm": ev.SLIP_MM, "slip_window_s": ev.SLIP_WINDOW_S,
                "input_description": {"both": "main-camera crop (RGB + relative depth) and gripper feedback",
                                      "image": "main-camera crop only",
                                      "feedback": "gripper feedback only (gap, gap rate, effort, command)"}[cfg["inputs"]]})
    with_images = cfg["inputs"] != "feedback"
    t_load = time.perf_counter()
    rgb, dep, feat, y, ys, ms = load(train_eps, cfg["held_stride"], with_images)
    print(f"[{cfg['inputs']}] train: {len(train_eps)} episodes, {len(y)} frames ({int(y.sum())} held, "
          f"{int((ys * ms).sum())} slipping); validation: {len(val_eps)} episodes "
          f"(loaded in {time.perf_counter() - t_load:.1f} s)", flush=True)
    if len(y) == 0 or y.min() == y.max():
        sys.exit("training data needs both held and not-held frames")
    w_pos, w_neg = class_weights(y)
    s_pos, s_neg = class_weights(ys, ms)
    net = agent1.build_net(cfg["width"], cfg["inputs"])
    opt_ = torch.optim.AdamW(net.parameters(), lr=cfg["lr"], weight_decay=1e-4)
    steps_per_epoch = int(np.ceil(len(y) / cfg["batch"]))
    sched = torch.optim.lr_scheduler.OneCycleLR(opt_, max_lr=cfg["lr"], total_steps=cfg["epochs"] * steps_per_epoch)
    gen = torch.Generator().manual_seed(cfg["seed"])
    yt, yst, mst = torch.from_numpy(y), torch.from_numpy(ys), torch.from_numpy(ms)
    bce = torch.nn.functional.binary_cross_entropy_with_logits
    log, best, started = [], -1.0, time.perf_counter()
    for epoch in range(cfg["epochs"]):
        net.train()
        perm = torch.randperm(len(y), generator=gen).numpy()
        tot, n, t_ep = 0.0, 0, time.perf_counter()
        for i in range(0, len(y), cfg["batch"]):
            b = np.sort(perm[i:i + cfg["batch"]])
            img = torch.from_numpy(agent1.dequantise(rgb[b], dep[b])) if with_images else None
            img, f = augment(torch, img, torch.from_numpy(feat[b]), gen)
            if img is None:
                img = torch.zeros(len(b), 1)
            hold, slip = net(img, f)
            t_h, t_s, m_s = yt[b], yst[b], mst[b]
            w = torch.where(t_h > 0.5, torch.tensor(w_pos), torch.tensor(w_neg))
            ws = torch.where(t_s > 0.5, torch.tensor(s_pos), torch.tensor(s_neg)) * m_s
            loss = bce(hold, t_h, weight=w) + cfg["slip_weight"] * (bce(slip, t_s, weight=ws, reduction="sum")
                                                                     / max(1.0, float(m_s.sum())))
            opt_.zero_grad()
            loss.backward()
            opt_.step()
            sched.step()
            tot += loss.item() * len(b)
            n += len(b)
        train_s = time.perf_counter() - t_ep
        net.eval()
        val = ev.evaluate(net, val_eps) if val_eps else None
        o = val["overall"] if val else {}
        bal = (1 - (o["false_holding_rate"] + o["false_not_holding_rate"]) / 2) if val else 0.0
        row = {"epoch": epoch + 1, "train_loss": round(tot / max(1, n), 5), "val_accuracy": o.get("accuracy"),
               "val_false_holding": o.get("false_holding"), "val_false_holding_rate": o.get("false_holding_rate"),
               "val_false_not_holding_rate": o.get("false_not_holding_rate"), "val_balanced_accuracy": round(bal, 4),
               "val_slip_recall": (o.get("slip") or {}).get("recall"),
               "val_false_slip_rate": (o.get("slip") or {}).get("false_slip_rate"),
               "train_s": round(train_s, 1), "minutes": round((time.perf_counter() - started) / 60, 2)}
        log.append(row)
        print(json.dumps(row), flush=True)
        state = {"state_dict": net.state_dict(), "config": cfg, "epoch": epoch + 1, "val": o}
        torch.save(state, out / "last.pt")
        if bal > best:
            best = bal
            torch.save(state, out / "checkpoint.pt")
        if (time.perf_counter() - started) / 60 > cfg["max_minutes"]:
            print(f"stopped by the {cfg['max_minutes']} min limit after epoch {epoch + 1}", flush=True)
            break
    (out / "train_log.json").write_text(json.dumps({"config": cfg, "log": log}, indent=1))
    net, ck = ev.load_net(out / "checkpoint.pt")
    if val_eps:
        res = ev.evaluate(net, val_eps)
        res.update({"checkpoint_epoch": ck["epoch"], "inputs": cfg["inputs"], "split": "val"})
        (out / "eval_val.json").write_text(json.dumps(res, indent=1, default=float))
        print(ev.report_line(res, f"{cfg['inputs']} / val, best epoch {ck['epoch']}"), flush=True)


if __name__ == "__main__":
    main()
