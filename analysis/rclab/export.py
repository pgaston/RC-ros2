"""Packs a depth model for the car: exports/<name>/ with model.onnx, model.json and check.npz,
which rc_hardware_control's camera_depth.py runs through TensorRT."""
import json
import math
import pathlib

import numpy as np

from . import db
from .train import MEAN, STD, Pairs, input_size, load_pairs


def fixed_size(model, w, h):
    """The model for one input size only. Its position embedding is resized to the picture on
    every run; done once here, the graph loses a bicubic resize TensorRT need not know."""
    import torch
    embeddings = model.backbone.embeddings
    patch = model.config.backbone_config.patch_size
    tokens = torch.zeros(1, (w // patch) * (h // patch) + 1, embeddings.position_embeddings.shape[-1])
    with torch.no_grad():
        positions = embeddings.interpolate_pos_encoding(tokens, h, w).clone()
    embeddings.interpolate_pos_encoding = lambda *_: positions

    class Fixed(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.model = model

        def forward(self, image):
            return self.model(pixel_values=image).predicted_depth
    return Fixed().eval()


def sample(w, h):
    """A picture with shading, edges and texture, when there is no real one to check with."""
    y, x = np.mgrid[0:h, 0:w] / h
    image = np.stack([0.4 + 0.3 * y, 0.5 + 0.2 * np.sin(9 * x), 0.6 - 0.3 * y], axis=-1)
    image[int(h * .4):int(h * .8), int(w * .3):int(w * .5)] = (0.8, 0.3, 0.2)
    image += np.random.default_rng(0).normal(0, 0.02, image.shape)
    return ((image - MEAN) / STD).astype(np.float32).transpose(2, 0, 1)


def run(root, name, base, camera, width):
    import torch
    from transformers import AutoModelForDepthEstimation
    out = root / 'exports' / name
    if base:
        # As downloaded: it has no focal length of its own, so its depths are left alone.
        w, h = input_size(camera, width)
        source, f_model, image = base, None, None
    else:
        folder = root / 'models' / name
        if not (folder / 'model').exists():
            raise SystemExit(f'there is no trained model "{name}"; for one as downloaded, add --base')
        record = json.loads((folder / 'manifest.json').read_text())
        (w, h), f_model = record['details']['input'], record['details']['f_model_px']
        source = str(folder / 'model')
        items = load_pairs(root, record['val_bags'])
        image = Pairs([items[len(items) // 2]], w, f_model, False)[0][0].numpy()
    model = AutoModelForDepthEstimation.from_pretrained(source).float().eval()
    if model.config.depth_estimation_type != 'metric':
        raise SystemExit(f'{source} gives relative depth, not metres: use a "Metric" model')
    if image is None:
        image = sample(w, h)
    tensor = torch.from_numpy(image[None])
    with torch.no_grad():
        expected = model(pixel_values=tensor).predicted_depth.numpy()[0]
        fixed = fixed_size(model, w, h)
        out.mkdir(parents=True, exist_ok=True)
        torch.onnx.export(fixed, (tensor,), str(out / 'model.onnx'), input_names=['image'],
                          output_names=['depth'], opset_version=17, dynamo=False)
        # The exported module still runs in PyTorch: it must not have changed the answer.
        drift = float(np.abs(fixed(tensor).numpy()[0] / expected - 1).max())
    if not math.isfinite(drift) or drift > 1e-3:
        raise SystemExit(f'fixing the input size changed the depth by {drift:.1%}: not exported')
    np.savez(out / 'check.npz', image=tensor.numpy(), depth=expected)
    (out / 'model.json').write_text(json.dumps(
        {'name': name, 'source': base or f'models/{name}', 'created': db.now(), 'input': [w, h],
         'f_model_px': f_model, 'mean': MEAN, 'std': STD}, indent=1))
    try:
        import onnxruntime
    except ImportError:
        print('onnxruntime is not here, so model.onnx is untried; the car checks it before use')
    else:
        session = onnxruntime.InferenceSession(str(out / 'model.onnx'), providers=['CPUExecutionProvider'])
        got = session.run(['depth'], {'image': tensor.numpy()})[0][0]
        off = float(np.percentile(np.abs(got / expected - 1), 95))
        if not off < 0.01:
            raise SystemExit(f'model.onnx gives other depths than PyTorch ({off:.1%} off)')
        print(f'model.onnx gives the same depths as PyTorch (95% of pixels within {off:.3%})')
    size = sum(f.stat().st_size for f in out.iterdir() if f.name in ('model.onnx', 'model.json', 'check.npz'))
    print(f'{out}: input {w}x{h}, {size / 1e6:.0f} MB')
    return out


def send_command(out, jetson):
    """How to copy it to where the car's container sees it as ~/.ros/depth_models."""
    if not jetson.get('bags'):
        return f'copy {out} to runs/depth_models/ in the workspace on the Jetson (~/.ros/depth_models in its container)'
    runs = pathlib.PurePosixPath(jetson['bags']).parent
    return (f"ssh -p {jetson.get('port', 22)} {jetson['ssh']} mkdir -p {runs}/depth_models && "
            f"rsync -av -e 'ssh -p {jetson.get('port', 22)}' {out} {jetson['ssh']}:{runs}/depth_models/")
