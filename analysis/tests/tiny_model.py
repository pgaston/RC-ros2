"""A small untrained Depth Anything model, to exercise training without a download."""
import sys
from transformers import DepthAnythingConfig, DepthAnythingForDepthEstimation, Dinov2Config
backbone = Dinov2Config(hidden_size=48, num_hidden_layers=4, num_attention_heads=3, image_size=518, patch_size=14,
                        out_indices=[1, 2, 3, 4], reshape_hidden_states=False, apply_layernorm=True)
DepthAnythingForDepthEstimation(DepthAnythingConfig(
    backbone_config=backbone, reassemble_hidden_size=48, neck_hidden_sizes=[16, 24, 32, 32], fusion_hidden_size=24,
    head_hidden_size=16, depth_estimation_type='metric', max_depth=20)).save_pretrained(sys.argv[1])
