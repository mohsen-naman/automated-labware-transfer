"""Agent 1 for ALT (T009, decision D29): "holding / not holding" from the main camera and the gripper.

Inputs at runtime, and nothing else:
  * one colour image and one depth image from the fixed main camera (cell_config.MAIN_CAMERA);
  * the robot's own joint encoders (arm and gripper), used with the robot's kinematic model and the camera's
    fixed calibration to find where the gripper is in the image, and the finger gap;
  * the gripper's own actuator effort (MuJoCo actuator_force of the fingers actuator: the 2F-85's current)
    and its commanded position (the controller's own command).
It never reads tube poses, contacts or any other simulator ground truth. Truth is used only by the dataset
tool (tools/t009_dataset.py) to label frames, and by the evaluation to score.

Pipeline (shared by the dataset tool, training and runtime, so the network sees the same thing everywhere):
  Kinematics.state(arm_q, grip_q)  -> pinch position (world) and finger gap (mm), from encoders only
  crop(rgb, depth, calib, pinch)   -> 4 x CROP_PX x CROP_PX array: RGB in [0, 1] and depth relative to the
                                      crop centre, in [-1, 1] (rounded to 1/255 and 1/127, as stored); a fixed
                                      CROP_M square in the world, centred CROP_BELOW_PINCH_M below the pinch
                                      (the held tube hangs below it)
  features(gap, dgap/dt, effort, command) -> N_FEATURES numbers
  HoldNet                          -> logits of "a tube is held between the pads" (primary) and of "the tube is
                                      slipping along its axis in the fingers" (auxiliary)
Agent1 wraps the three for runtime and returns the holding probability. It is not wired into the
supervisor's decisions yet (after T013b).
"""
import copy
import math

import mujoco
import numpy as np

CROP_M = 0.24               # side of the square crop in the world, metres (gripper body above, tube below the pinch)
CROP_BELOW_PINCH_M = 0.04   # crop centre this far below the pinch, along world z (the gripper points down)
CROP_PX = 96                # network input size (phase 2; 64 in phase 1)
SUPERSAMPLE = 2             # bilinear samples per output pixel side, averaged (anti-aliasing)
DEPTH_RANGE_M = 0.15        # depth channel: (depth - depth at the crop centre) / this, clipped to [-1, 1]
GAP_SCALE_MM = 40.0
DGAP_CLIP_MM_S = 200.0
DGAP_SCALE_MM_S = 100.0
EFFORT_SCALE = 5.0          # the 2F-85 model's forcerange is -5..5
COMMAND_SCALE = 255.0       # ctrlrange 0..255
N_FEATURES = 4
PAD_THICKNESS = 0.008       # as cell_config.PAD_THICKNESS (gates.Supervisor uses the same gap formula)


class Calibration:
    """Fixed camera: intrinsics from the model's field of view and image size; pose from the mount (the model)."""

    def __init__(self, model, name, size):
        m = copy.deepcopy(model)
        d = mujoco.MjData(m)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)            # a fixed camera's pose does not depend on any joint
        cid = m.camera(name).id
        self.w, self.h = size
        self.f = (self.h / 2) / math.tan(math.radians(m.cam_fovy[cid]) / 2)
        self.cx, self.cy = (self.w - 1) / 2, (self.h - 1) / 2
        self.pos = d.cam_xpos[cid].copy()
        self.rot = d.cam_xmat[cid].reshape(3, 3).copy()

    def project(self, p):
        """World point -> (u, v, depth along the optical axis)."""
        c = self.rot.T @ (np.asarray(p, float) - self.pos)
        z = -c[2]
        return self.cx + self.f * c[0] / z, self.cy - self.f * c[1] / z, z


class MainCamera:
    """The simulated sensor: renders colour and depth from the fixed main camera (as a real RGB-D camera would)."""

    def __init__(self, model, name, size):
        self.cam = model.camera(name).id
        self.w, self.h = size
        self.renderer = mujoco.Renderer(model, height=self.h, width=self.w)

    def capture(self, data):
        self.renderer.update_scene(data, camera=self.cam)
        self.renderer.disable_depth_rendering()
        rgb = self.renderer.render().copy()
        self.renderer.enable_depth_rendering()
        depth = self.renderer.render().copy()
        self.renderer.disable_depth_rendering()
        return rgb, depth

    def close(self):
        self.renderer.close()


class Kinematics:
    """The robot's own kinematic model: pinch position and finger gap from joint encoders only."""

    def __init__(self, model, arm_qadr, grip_qadr, pinch_site, pad_geoms, pad_thickness=PAD_THICKNESS):
        self.m = copy.deepcopy(model)
        self.d = mujoco.MjData(self.m)
        self.arm_qadr, self.grip_qadr = np.asarray(arm_qadr), np.asarray(grip_qadr)
        self.pinch, self.pads, self.pad_t = pinch_site, pad_geoms, pad_thickness

    def state(self, arm_q, grip_q):
        self.d.qpos[self.arm_qadr] = arm_q
        self.d.qpos[self.grip_qadr] = grip_q
        mujoco.mj_kinematics(self.m, self.d)
        y = self.d.site_xmat[self.pinch].reshape(3, 3)[:, 1]
        centre = abs(float(np.dot(self.d.geom_xpos[self.pads[0]] - self.d.geom_xpos[self.pads[1]], y)))
        return self.d.site_xpos[self.pinch].copy(), (centre - self.pad_t) * 1000


def _bilinear(img, u, v):
    """Sample img (H x W x C) at float pixel coordinates; outside the image -> 0."""
    h, w = img.shape[:2]
    inside = (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
    u, v = np.clip(u, 0, w - 1), np.clip(v, 0, h - 1)
    u0, v0 = np.floor(u).astype(int), np.floor(v).astype(int)
    u1, v1 = np.minimum(u0 + 1, w - 1), np.minimum(v0 + 1, h - 1)
    a, b = (u - u0)[..., None], (v - v0)[..., None]
    out = (img[v0, u0] * (1 - a) * (1 - b) + img[v0, u1] * a * (1 - b)
           + img[v1, u0] * (1 - a) * b + img[v1, u1] * a * b)
    return out * inside[..., None], inside


def crop(rgb, depth, calib, pinch):
    """The network's image input around the gripper. Returns (4, CROP_PX, CROP_PX) float32 and the crop box
    (u, v, half side in pixels) for display."""
    centre = np.asarray(pinch, float) - [0.0, 0.0, CROP_BELOW_PINCH_M]
    u, v, z = calib.project(centre)
    half = CROP_M / 2 * calib.f / z
    n = CROP_PX * SUPERSAMPLE
    s = (np.arange(n) + 0.5) / n * 2 - 1          # -1..1 across the crop
    uu, vv = np.meshgrid(u + s * half, v + s * half)
    col, _ = _bilinear(rgb, uu, vv)                 # sampled from the uint8 image: no full-frame conversion
    col = col / 255.0
    dep, inside = _bilinear(np.asarray(depth, np.float32)[..., None], uu, vv)
    rel = np.clip((dep[..., 0] - z) / DEPTH_RANGE_M, -1, 1) * inside
    x = np.concatenate([col, rel[..., None]], axis=-1)
    x = x.reshape(CROP_PX, SUPERSAMPLE, CROP_PX, SUPERSAMPLE, 4).mean(axis=(1, 3)).transpose(2, 0, 1)
    return dequantise(*quantise(x)), (u, v, half)


def quantise(x):
    """Crop -> (uint8 RGB, int8 depth): how the dataset stores it. crop() returns the same rounded values, so the
    network sees identical numbers in training and at runtime."""
    rgb = np.clip(np.rint(x[:3] * 255), 0, 255).astype(np.uint8)
    dep = np.clip(np.rint(x[3] * 127), -127, 127).astype(np.int8)
    return rgb, dep


def dequantise(rgb, dep):
    """(uint8 RGB (..., 3, H, W), int8 depth (..., H, W)) -> float32 (..., 4, H, W)."""
    return np.ascontiguousarray(np.concatenate([rgb.astype(np.float32) / 255,
                                                dep.astype(np.float32)[..., None, :, :] / 127], axis=-3))


def features(gap_mm, dgap_mm_s, effort, command):
    return np.array([gap_mm / GAP_SCALE_MM,
                     float(np.clip(dgap_mm_s, -DGAP_CLIP_MM_S, DGAP_CLIP_MM_S)) / DGAP_SCALE_MM_S,
                     effort / EFFORT_SCALE, command / COMMAND_SCALE], dtype=np.float32)


INPUTS = ("both", "image", "feedback")   # the ablation (T009 phase 2): which inputs the network may use


def build_net(width=16, inputs="both"):
    """A few conv layers on the crop and a small MLP on the gripper feedback, joined by one hidden layer, with two
    outputs: the logit of "holding" (primary) and of "slipping" (auxiliary: the tube slides along its axis in the
    fingers). inputs: "both", "image" (the feedback is ignored) or "feedback" (the image is ignored)."""
    import torch
    from torch import nn
    if inputs not in INPUTS:
        raise ValueError(f"inputs must be one of {INPUTS}")

    class HoldNet(nn.Module):
        def __init__(self):
            super().__init__()
            w = width
            self.inputs = inputs
            n = 0
            if inputs != "feedback":
                self.conv = nn.Sequential(
                    nn.Conv2d(4, w, 5, stride=2, padding=2), nn.BatchNorm2d(w), nn.ReLU(),              # 48
                    nn.Conv2d(w, 2 * w, 3, stride=2, padding=1), nn.BatchNorm2d(2 * w), nn.ReLU(),      # 24
                    nn.Conv2d(2 * w, 4 * w, 3, stride=2, padding=1), nn.BatchNorm2d(4 * w), nn.ReLU(),  # 12
                    nn.Conv2d(4 * w, 4 * w, 3, stride=2, padding=1), nn.BatchNorm2d(4 * w), nn.ReLU(),  # 6
                    nn.AdaptiveAvgPool2d(1), nn.Flatten())
                n += 4 * w
            if inputs != "image":
                self.feat = nn.Sequential(nn.Linear(N_FEATURES, 32), nn.ReLU(), nn.Linear(32, 32), nn.ReLU())
                n += 32
            self.trunk = nn.Sequential(nn.Linear(n, 64), nn.ReLU())
            self.hold = nn.Linear(64, 1)
            self.slip = nn.Linear(64, 1)

        def forward(self, img, feat):
            parts = []
            if self.inputs != "feedback":
                parts.append(self.conv(img))
            if self.inputs != "image":
                parts.append(self.feat(feat))
            h = self.trunk(torch.cat(parts, dim=1))
            return self.hold(h).squeeze(1), self.slip(h).squeeze(1)

    return HoldNet()


class Agent1:
    """Runtime wrapper: image + gripper feedback -> probability that a tube is held between the pads.

    Call reset() when the fingers have closed on a tube, then holding_probability() at the training rate
    (checkpoint["config"]["rate_hz"]); the finger-gap rate is taken between consecutive calls."""

    def __init__(self, checkpoint_path, model, arm_qadr, grip_qadr, pinch_site, pad_geoms, camera, size):
        import torch
        self.torch = torch
        ck = torch.load(checkpoint_path, map_location="cpu", weights_only=False)
        self.config = ck["config"]
        self.net = build_net(self.config.get("width", 16), self.config.get("inputs", "both"))
        self.net.load_state_dict(ck["state_dict"])
        self.net.eval()
        self.calib = Calibration(model, camera, size)
        self.kin = Kinematics(model, arm_qadr, grip_qadr, pinch_site, pad_geoms)
        self.reset()

    def reset(self):
        self.prev = None          # (time, gap) of the previous call

    def inputs(self, rgb, depth, arm_q, grip_q, effort, command, t):
        pinch, gap = self.kin.state(arm_q, grip_q)
        dgap = 0.0 if self.prev is None or t <= self.prev[0] else (gap - self.prev[1]) / (t - self.prev[0])
        self.prev = (t, gap)
        img, _ = crop(rgb, depth, self.calib, pinch)
        return img, features(gap, dgap, effort, command), gap

    def holding_probability(self, rgb, depth, arm_q, grip_q, effort, command, t):
        """Returns (probability of holding, {"gap_mm", "p_slip": probability that the tube is slipping})."""
        img, feat, gap = self.inputs(rgb, depth, arm_q, grip_q, effort, command, t)
        with self.torch.no_grad():
            hold, slip = self.net(self.torch.from_numpy(img)[None], self.torch.from_numpy(feat)[None])
        return float(self.torch.sigmoid(hold)[0]), {"gap_mm": round(gap, 2), "p_slip": float(self.torch.sigmoid(slip)[0])}
