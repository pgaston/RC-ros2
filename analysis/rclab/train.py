"""Fine-tunes a Depth Anything V2 metric model on the lab's image-depth pairs.

The lidar labels are sparse: the loss and every score use labelled pixels only.
Validation is by whole bags, never by frames: neighbouring frames of one drive
are near copies, and would make a model that memorises look good.

A picture alone cannot tell a wide lens from a near object, so depths are
trained as if every camera had one focal length (f_model, in pixels at the
network's input size) and scaled back by the real one. A cheaper camera with
another lens then needs only its own calibrated focal length."""
import json
import math
import pathlib
import random

import numpy as np

from . import db

MEAN, STD = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)
BINS = ((0.2, 2), (2, 5), (5, 10), (10, 30))


def input_size(size, width):
    """(w, h) of the network's input: multiples of its 14-pixel patches, near the camera's shape."""
    w = round(width / 14) * 14
    return w, max(14, round(size[1] / size[0] * w / 14) * 14)


def load_pairs(root, bags):
    out = []
    for bag in bags:
        manifest = db.read_manifest(root, bag, 'pairs')
        if not manifest:
            raise SystemExit(f'{bag} has no pairs yet: run "lab pairs {bag}" first')
        s = manifest['summary']
        if s['calibration'] == 'guess':
            print(f'WARNING {bag}: its labels use a guessed camera pose')
        folder = db.derived(root, bag, 'pairs')
        for row in db.query(root, 'SELECT image, depth FROM pairs WHERE bag=? ORDER BY stamp_ns', (bag,)):
            out.append((folder / row['image'], folder / row['depth'], s['size'], s['fx_fy_cx_cy'][0]))
    return out


class Pairs:
    def __init__(self, items, width, f_model, augment):
        self.items, self.f_model, self.augment = items, f_model, augment
        self.size = input_size(items[0][2], width)

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        import cv2
        import torch
        image_path, depth_path, size, fx = self.items[i]
        w, h = self.size
        image = cv2.cvtColor(cv2.resize(cv2.imread(str(image_path)), (w, h), interpolation=cv2.INTER_AREA),
                             cv2.COLOR_BGR2RGB).astype(np.float32) / 255
        raw = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
        # Shrinking a sparse map by interpolation would mix depths with holes: move
        # each measurement to its new pixel instead, the nearest one winning.
        v, u = np.nonzero(raw)
        z = raw[v, u].astype(np.float32) / 1000
        depth = np.full((h, w), np.inf, np.float32)
        np.minimum.at(depth, (v * h // raw.shape[0], u * w // raw.shape[1]), z)
        depth[~np.isfinite(depth)] = 0
        scale = self.f_model / (fx * w / size[0])   # metres to the model's camera
        if self.augment:
            if random.random() < 0.5:
                image, depth = image[:, ::-1].copy(), depth[:, ::-1].copy()
            image = np.clip(image * random.uniform(0.7, 1.3) * np.random.uniform(0.9, 1.1, 3), 0, 1)
            image = image.astype(np.float32) ** random.uniform(0.8, 1.25)
        image = (image - np.float32(MEAN)) / np.float32(STD)
        return (torch.from_numpy(image.transpose(2, 0, 1)), torch.from_numpy(depth.copy()),
                torch.tensor(scale, dtype=torch.float32))


def silog(prediction, target, balance=0.5):
    """Scale-invariant log error, weighted so that absolute scale still counts."""
    import torch
    e = torch.log(prediction.clamp(min=1e-3)) - torch.log(target)
    return torch.sqrt((e**2).mean() - balance * e.mean() ** 2 + 1e-8)


def evaluate(model, loader, device, autocast):
    """Scores in real metres over all labelled pixels."""
    import torch
    model.eval()
    sums, bins = np.zeros(4), np.zeros((len(BINS), 2))
    ratios = []
    with torch.no_grad():
        for image, depth, scale in loader:
            with autocast():
                p = model(pixel_values=image.to(device)).predicted_depth
            p = p.float().cpu() / scale[:, None, None]
            ok = depth > 0
            p, t = p[ok].clamp(min=1e-3).numpy(), depth[ok].numpy()
            relative = np.abs(p - t) / t
            sums += [relative.sum(), ((p - t) ** 2).sum(), (np.maximum(p / t, t / p) < 1.25).sum(), len(t)]
            for i, (low, high) in enumerate(BINS):
                inside = (t >= low) & (t < high)
                bins[i] += [relative[inside].sum(), inside.sum()]
            ratios.append(np.median(t / p))
    n = max(sums[3], 1)
    return {'abs_rel': round(sums[0] / n, 4), 'rmse_m': round(math.sqrt(sums[1] / n), 3),
            'within_25pct': round(sums[2] / n, 4), 'median_scale_error': round(float(np.median(ratios)), 3),
            'abs_rel_by_range_m': {f'{low}-{high}': round(a / c, 4) if c else None
                                   for (low, high), (a, c) in zip(BINS, bins)}}


def show(label, s):
    ranges = ', '.join(f'{k} m {v:.1%}' for k, v in s['abs_rel_by_range_m'].items() if v is not None)
    print(f"{label}: mean error {s['abs_rel']:.1%} of the distance, RMSE {s['rmse_m']} m, "
          f"{s['within_25pct']:.1%} within 25%  ({ranges})", flush=True)


def setup(model_name, device=None):
    import contextlib
    import torch
    from transformers import AutoModelForDepthEstimation
    device = device or ('cuda' if torch.cuda.is_available() else 'cpu')
    model = AutoModelForDepthEstimation.from_pretrained(model_name).float().to(device)

    def autocast():
        if device != 'cuda':
            return contextlib.nullcontext()
        return torch.autocast('cuda', dtype=torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16)
    return model, device, autocast


def fit(root, name, train_bags, val_bags, base, epochs, batch, width, lr, unfreeze, workers):
    import torch
    from torch.utils.data import DataLoader
    shared = set(train_bags) & set(val_bags)
    if shared:
        raise SystemExit(f'{", ".join(shared)} is in both --train and --val: the score would mean nothing')
    out = root / 'models' / name
    if (out / 'manifest.json').exists():
        raise SystemExit(f'{out} exists: choose another --name')
    train_items, val_items = load_pairs(root, train_bags), load_pairs(root, val_bags)
    if len({tuple(i[2]) for i in train_items + val_items}) > 1:
        raise SystemExit('the bags have different picture sizes; train on one size at a time')
    size = train_items[0][2]
    w, h = input_size(size, width)
    f_model = float(np.mean([i[3] for i in train_items]) * w / size[0])
    model, device, autocast = setup(base)
    print(f'{len(train_items)} training and {len(val_items)} validation pairs, input {w}x{h}, on {device}')
    if device == 'cpu':
        print('WARNING no NVIDIA GPU in use: this will be very slow')
    train_set = Pairs(train_items, width, f_model, True)
    loader = DataLoader(train_set, batch, shuffle=True, num_workers=workers, drop_last=len(train_set) > batch)
    val_loader = DataLoader(Pairs(val_items, width, f_model, False), batch, num_workers=workers)

    model.backbone.requires_grad_(unfreeze)
    head = [p for n, p in model.named_parameters() if not n.startswith('backbone.')]
    groups = [{'params': head, 'lr': lr}]
    if unfreeze:
        groups.append({'params': list(model.backbone.parameters()), 'lr': lr / 10})
    optimiser = torch.optim.AdamW(groups, weight_decay=0.01)
    schedule = torch.optim.lr_scheduler.LambdaLR(
        optimiser, lambda step: max(0.0, 1 - step / max(1, epochs * len(loader))) ** 0.9)
    scaler = torch.amp.GradScaler('cuda', enabled=device == 'cuda' and not torch.cuda.is_bf16_supported())

    before = best = evaluate(model, val_loader, device, autocast)
    show('before training', before)
    out.mkdir(parents=True, exist_ok=True)
    history, saved = [], False
    for epoch in range(1, epochs + 1):
        model.train()
        losses = []
        for image, depth, scale in loader:
            target = (depth * scale[:, None, None]).to(device)
            with autocast():
                p = model(pixel_values=image.to(device)).predicted_depth
            loss = silog(p.float()[target > 0], target[target > 0])
            optimiser.zero_grad(set_to_none=True)
            scaler.scale(loss).backward()
            scaler.unscale_(optimiser)
            torch.nn.utils.clip_grad_norm_([p for g in groups for p in g['params']], 1.0)
            scaler.step(optimiser)
            scaler.update()
            schedule.step()
            losses.append(loss.item())
        score = evaluate(model, val_loader, device, autocast)
        history.append({'epoch': epoch, 'loss': round(float(np.mean(losses)), 4), **score})
        show(f'epoch {epoch}', score)
        if score['abs_rel'] < best['abs_rel']:
            best, saved = score, True
            model.save_pretrained(out / 'model')
    if not saved:
        print('No epoch beat the model as downloaded, so no model was saved.')
    record = {'name': name, 'created': db.now(), 'base_model': base, 'train_bags': train_bags,
              'val_bags': val_bags, 'train_pairs': len(train_items), 'val_pairs': len(val_items),
              'abs_rel_before': before['abs_rel'], 'abs_rel_after': best['abs_rel'],
              'rmse_before': before['rmse_m'], 'rmse_after': best['rmse_m'],
              'details': {'input': [w, h], 'f_model_px': f_model, 'epochs': epochs, 'batch': batch, 'lr': lr,
                          'unfreeze': unfreeze, 'before': before, 'best': best, 'history': history}}
    (out / 'manifest.json').write_text(json.dumps(record, indent=1))
    show('best', best)
    return out


def predict(root, name, bag, count):
    """Pictures of a trained model beside its lidar labels, for looking at."""
    import cv2
    import torch
    folder = root / 'models' / name
    record = json.loads((folder / 'manifest.json').read_text())['details']
    if not (folder / 'model').exists():
        raise SystemExit(f'{name} has no saved model')
    model, device, autocast = setup(str(folder / 'model'))
    model.eval()
    items = load_pairs(root, [bag])
    items = [items[i] for i in np.linspace(0, len(items) - 1, min(count, len(items))).astype(int)]
    data = Pairs(items, record['input'][0], record['f_model_px'], False)
    out = folder / 'predictions' / pathlib.PurePath(bag).name
    out.mkdir(parents=True, exist_ok=True)
    for item, (image, depth, scale) in zip(items, data):
        with torch.no_grad(), autocast():
            p = model(pixel_values=image[None].to(device)).predicted_depth[0]
        p, t = p.float().cpu().numpy() / float(scale), depth.numpy()
        top = max(np.percentile(p, 98), 1.0)

        def colour(z):
            return cv2.applyColorMap((255 * (1 - np.clip(z / top, 0, 1))).astype(np.uint8), cv2.COLORMAP_TURBO)
        picture = cv2.resize(cv2.imread(str(item[0])), p.shape[::-1])
        labels = colour(cv2.dilate(t.astype(np.float32), np.ones((3, 3))))
        labels[cv2.dilate(t.astype(np.float32), np.ones((3, 3))) == 0] = 0
        cv2.imwrite(str(out / item[0].name), np.hstack([picture, colour(p), labels]))
    print(f'picture | predicted depth | lidar labels, red near, blue {top:.0f} m: {out}')
