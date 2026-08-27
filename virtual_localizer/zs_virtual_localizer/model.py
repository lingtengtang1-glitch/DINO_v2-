"""DINOv2 特征提取封装。"""

import numpy as np
import torch
import torch.nn.functional as F

IMAGENET_MEAN = torch.tensor([0.485, 0.456, 0.406]).view(3, 1, 1)
IMAGENET_STD = torch.tensor([0.229, 0.224, 0.225]).view(3, 1, 1)


class DinoV2Extractor:
    """加载 DINOv2 ViT-B/14，从 RGB 图像提取 768 维全局特征。"""

    def __init__(self, model_name='dinov2_vitb14', device=None):
        self.device = device or ('cuda' if torch.cuda.is_available() else 'cpu')
        self.model = torch.hub.load('facebookresearch/dinov2', model_name)
        self.model.to(self.device).eval()

    @staticmethod
    def preprocess(rgb_np, size=224):
        """rgb_np: HxWx3 uint8 -> 1x3x224x224 归一化张量（Resize + CenterCrop + Normalize）。"""
        x = torch.from_numpy(np.ascontiguousarray(rgb_np)).permute(2, 0, 1).float() / 255.0
        _, h, w = x.shape
        scale = size / min(h, w)
        nh, nw = int(round(h * scale)), int(round(w * scale))
        x = F.interpolate(x.unsqueeze(0), size=(nh, nw), mode='bicubic', align_corners=False).squeeze(0)
        top, left = (nh - size) // 2, (nw - size) // 2
        x = x[:, top:top + size, left:left + size]
        mean = IMAGENET_MEAN.to(x.device)
        std = IMAGENET_STD.to(x.device)
        return ((x - mean) / std).unsqueeze(0)

    @torch.no_grad()
    def extract_global(self, rgb_np):
        """返回 L2 归一化后的 768 维全局特征（numpy float32）。"""
        x = self.preprocess(rgb_np).to(self.device)
        out = self.model(x)
        if isinstance(out, dict):
            feat = out['x_norm_clstoken']   # 旧版接口
        else:
            feat = out                       # 新版接口：直接 (1, 768)
        feat = feat.squeeze(0)
        feat = F.normalize(feat, dim=-1)
        return feat.cpu().numpy().astype('float32')
