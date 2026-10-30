"""Fast-FoundationStereo depth from camera_left + camera_right.

Uses NVLabs Fast-FoundationStereo
(https://github.com/NVlabs/Fast-FoundationStereo) with flifltbot camera
intrinsics (640x480, hfov=1.047 → fx≈554.38) and baseline B=0.605 m.

Publishes:
  /camera_stereo/image  — TURBO disparity colormap (rgb8, reliable)
  /camera_stereo/depth  — float32 meters (optional)
"""
from __future__ import annotations

import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image


def _workspace_root() -> str:
    # src/fliftbot_sim/control/stereo_stitch.py → repository root
    return os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))


def _default_ffs_root() -> str:
    return os.path.join(_workspace_root(), 'third_party', 'Fast-FoundationStereo')


def _default_model_dir() -> str:
    return os.path.join(
        _default_ffs_root(), 'weights', '23-36-37', 'model_best_bp2_serialize.pth'
    )


def _default_intrinsic() -> str:
    return os.path.join(
        _workspace_root(), 'simulation', 'config', 'common', 'stereo_K.txt'
    )


def _camera_K_from_sdf(width: int = 640, height: int = 480, hfov: float = 1.047):
    """Pinhole K matching Gazebo camera <horizontal_fov> and image size."""
    fx = (width / 2.0) / math.tan(hfov / 2.0)
    fy = fx
    cx = (width - 1) * 0.5
    cy = (height - 1) * 0.5
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float32)
    return K


def _load_intrinsics(path: str):
    if path and os.path.isfile(path):
        with open(path, 'r', encoding='utf-8') as f:
            lines = [ln.strip() for ln in f.readlines() if ln.strip()]
        K = np.array(list(map(float, lines[0].split())), dtype=np.float32).reshape(3, 3)
        baseline = float(lines[1])
        return K, baseline
    # Fallback: flifltbot SDF left/right at y=±0.3025
    return _camera_K_from_sdf(), 0.605


def _to_rgb8(msg: Image):
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    if h <= 0 or w <= 0 or step < w:
        return None
    try:
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, step)
    except ValueError:
        return None
    enc = (msg.encoding or 'rgb8').lower()
    if enc in ('rgb8', 'bgr8'):
        bpp = 3
    elif enc in ('rgba8', 'bgra8'):
        bpp = 4
    else:
        bpp = max(1, step // w)
    row = raw[:, : w * bpp]
    if bpp == 1:
        rgb = np.repeat(row.reshape(h, w, 1), 3, axis=2)
    else:
        rgb = row.reshape(h, w, bpp)[:, :, :3]
        if enc.startswith('bgr'):
            rgb = rgb[:, :, ::-1]
    return np.ascontiguousarray(rgb, dtype=np.uint8)


def _vis_disparity(disp: np.ndarray) -> np.ndarray:
    """RGB TURBO colormap of disparity (invalid → black)."""
    d = disp.copy()
    valid = np.isfinite(d) & (d > 0)
    out = np.zeros((*d.shape, 3), dtype=np.uint8)
    if not np.any(valid):
        return out
    lo = float(d[valid].min())
    hi = float(d[valid].max())
    if hi <= lo:
        hi = lo + 1.0
    norm = ((d - lo) / (hi - lo)).clip(0, 1) * 255.0
    bgr = cv2.applyColorMap(norm.astype(np.uint8), cv2.COLORMAP_TURBO)
    out[valid] = bgr[valid][:, ::-1]
    return out


class StereoStitch(Node):
    def __init__(self):
        super().__init__('stereo_stitch')
        self.declare_parameter('left_topic', '/camera_left/image')
        self.declare_parameter('right_topic', '/camera_right/image')
        self.declare_parameter('out_topic', '/camera_stereo/image')
        self.declare_parameter('depth_topic', '/camera_stereo/depth')
        self.declare_parameter('ffs_root', _default_ffs_root())
        self.declare_parameter('model_dir', _default_model_dir())
        self.declare_parameter('intrinsic_file', _default_intrinsic())
        self.declare_parameter('valid_iters', 8)
        self.declare_parameter('max_disp', 416)
        self.declare_parameter('publish_depth', True)
        self.declare_parameter('device', 'auto')  # auto | cuda | cpu
        self.declare_parameter('min_interval_sec', 0.2)

        left = self.get_parameter('left_topic').value
        right = self.get_parameter('right_topic').value
        out = self.get_parameter('out_topic').value
        depth_topic = self.get_parameter('depth_topic').value

        self._K, self._baseline = _load_intrinsics(
            self.get_parameter('intrinsic_file').value
        )
        self._left = None
        self._right = None
        self._busy = False
        self._last_t = 0.0
        self._n = 0

        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.pub = self.create_publisher(Image, out, pub_qos)
        self.depth_pub = None
        if bool(self.get_parameter('publish_depth').value):
            self.depth_pub = self.create_publisher(Image, depth_topic, pub_qos)

        self._model = None
        self._device = None
        self._padder_cls = None
        self._torch = None
        self._amp_dtype = None
        ok = self._load_model()
        if not ok:
            self.get_logger().error(
                'Fast-FoundationStereo not ready — run: ./fliftbot_simulation/scripts/simulator/setup_ffs.sh'
            )

        self.create_subscription(Image, left, self._on_left, qos_profile_sensor_data)
        self.create_subscription(Image, right, self._on_right, qos_profile_sensor_data)
        fx = float(self._K[0, 0])
        zmin = fx * self._baseline / float(self.get_parameter('max_disp').value)
        self.get_logger().info(
            f'FFS stereo {left}+{right} → {out} | '
            f'B={self._baseline:.3f}m fx={fx:.1f} max_disp='
            f'{int(self.get_parameter("max_disp").value)} Zmin≈{zmin:.2f}m '
            f'device={self._device}'
        )

    def _load_model(self) -> bool:
        ffs_root = os.path.abspath(self.get_parameter('ffs_root').value)
        model_path = os.path.abspath(self.get_parameter('model_dir').value)
        if not os.path.isdir(ffs_root):
            self.get_logger().error(f'Missing FFS root: {ffs_root}')
            return False
        if not os.path.isfile(model_path):
            self.get_logger().error(f'Missing weights: {model_path}')
            return False
        cfg_path = os.path.join(os.path.dirname(model_path), 'cfg.yaml')
        if not os.path.isfile(cfg_path):
            self.get_logger().error(f'Missing cfg.yaml next to weights: {cfg_path}')
            return False

        if ffs_root not in sys.path:
            sys.path.insert(0, ffs_root)

        try:
            import torch
            import yaml
            from core.utils.utils import InputPadder
            from Utils import AMP_DTYPE
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'FFS import failed: {exc}')
            return False

        want = str(self.get_parameter('device').value).lower()
        if want == 'auto':
            device = 'cuda' if torch.cuda.is_available() else 'cpu'
        else:
            device = want
        if device == 'cuda' and not torch.cuda.is_available():
            self.get_logger().warn('CUDA requested but unavailable — using CPU (slow)')
            device = 'cpu'

        try:
            with open(cfg_path, 'r', encoding='utf-8') as ff:
                cfg = yaml.safe_load(ff) or {}
            model = torch.load(model_path, map_location='cpu', weights_only=False)
            # Merge cfg + ROS params into model.args (OmegaConf DictConfig).
            defaults = {
                'normalize': True,
                'low_memory': 0,
                'mixed_precision': True,
                'hiera': 0,
            }
            defaults.update(cfg)
            defaults['valid_iters'] = int(self.get_parameter('valid_iters').value)
            defaults['max_disp'] = int(self.get_parameter('max_disp').value)
            for k, v in defaults.items():
                try:
                    model.args[k] = v
                except Exception:  # noqa: BLE001
                    setattr(model.args, k, v)
            model = model.to(device).eval()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Failed to load FFS weights: {exc}')
            return False

        self._torch = torch
        self._model = model
        self._device = device
        self._padder_cls = InputPadder
        self._amp_dtype = AMP_DTYPE
        self.get_logger().info(f'Loaded Fast-FoundationStereo on {device}: {model_path}')
        return True

    def _on_left(self, msg: Image):
        self._left = msg
        self._try_infer()

    def _on_right(self, msg: Image):
        self._right = msg
        self._try_infer()

    def _try_infer(self):
        if self._model is None or self._busy:
            return
        if self._left is None or self._right is None:
            return
        now = time.monotonic()
        min_dt = float(self.get_parameter('min_interval_sec').value)
        if now - self._last_t < min_dt:
            return
        left_msg, right_msg = self._left, self._right
        self._busy = True
        self._last_t = now
        try:
            self._infer_and_publish(left_msg, right_msg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'FFS inference failed: {exc}')
        finally:
            self._busy = False

    def _infer_and_publish(self, left_msg: Image, right_msg: Image):
        torch = self._torch
        rgb_l = _to_rgb8(left_msg)
        rgb_r = _to_rgb8(right_msg)
        if rgb_l is None or rgb_r is None:
            return
        if rgb_l.shape[:2] != rgb_r.shape[:2]:
            h = min(rgb_l.shape[0], rgb_r.shape[0])
            w = min(rgb_l.shape[1], rgb_r.shape[1])
            rgb_l = rgb_l[:h, :w]
            rgb_r = rgb_r[:h, :w]
        H, W = rgb_l.shape[:2]

        img0 = torch.as_tensor(rgb_l, device=self._device).float()[None].permute(0, 3, 1, 2)
        img1 = torch.as_tensor(rgb_r, device=self._device).float()[None].permute(0, 3, 1, 2)
        padder = self._padder_cls(img0.shape, divis_by=32, force_square=False)
        img0, img1 = padder.pad(img0, img1)

        iters = int(self.get_parameter('valid_iters').value)
        use_cuda = self._device == 'cuda'
        with torch.no_grad():
            if use_cuda:
                with torch.amp.autocast('cuda', enabled=True, dtype=self._amp_dtype):
                    disp = self._model.forward(
                        img0, img1, iters=iters, test_mode=True,
                        optimize_build_volume='pytorch1',
                    )
            else:
                disp = self._model.forward(
                    img0, img1, iters=iters, test_mode=True,
                    optimize_build_volume='pytorch1',
                )
        disp = padder.unpad(disp.float())
        disp_np = disp.data.cpu().numpy().reshape(H, W)
        disp_np = np.clip(disp_np, 0.0, None)

        # Mark pixels that project outside the right image as invalid.
        xx = np.arange(W, dtype=np.float32)[None, :].repeat(H, axis=0)
        us_right = xx - disp_np
        disp_np = disp_np.copy()
        disp_np[us_right < 0] = 0.0

        vis = _vis_disparity(disp_np)
        out = Image()
        out.header = left_msg.header
        out.header.frame_id = 'camera_left'
        out.height = H
        out.width = W
        out.encoding = 'rgb8'
        out.is_bigendian = False
        out.step = W * 3
        out.data = np.ascontiguousarray(vis).tobytes()
        self.pub.publish(out)

        if self.depth_pub is not None:
            fx = float(self._K[0, 0])
            depth = np.zeros((H, W), dtype=np.float32)
            good = disp_np > 0.1
            depth[good] = (fx * self._baseline) / disp_np[good]
            dmsg = Image()
            dmsg.header = out.header
            dmsg.height = H
            dmsg.width = W
            dmsg.encoding = '32FC1'
            dmsg.is_bigendian = False
            dmsg.step = W * 4
            dmsg.data = np.ascontiguousarray(depth).tobytes()
            self.depth_pub.publish(dmsg)

        self._n += 1
        if self._n == 1 or self._n % 20 == 0:
            valid = disp_np > 0.1
            med = float(np.median(disp_np[valid])) if np.any(valid) else 0.0
            self.get_logger().info(
                f'FFS frame#{self._n} valid={int(valid.sum())}/{H * W} med_disp={med:.1f}'
            )


def main():
    rclpy.init()
    node = StereoStitch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
