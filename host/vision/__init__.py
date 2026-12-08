"""视觉：赛道线、二维码、物块、C 区圆环、AprilTag。"""

from .blocks import Block, BlockDetector
from .camera import Camera
from .line import Detection, LineDetector
from .qr import QRReader, Task, parse_task
from .rings import Ring, RingDetector
from .tags import Tag, TagDetector

__all__ = [
    "Block",
    "BlockDetector",
    "Camera",
    "Detection",
    "LineDetector",
    "QRReader",
    "Ring",
    "RingDetector",
    "Tag",
    "TagDetector",
    "Task",
    "parse_task",
]
