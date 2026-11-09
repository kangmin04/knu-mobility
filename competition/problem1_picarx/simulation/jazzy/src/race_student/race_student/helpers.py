"""카메라 관측 데이터 형식입니다."""
from dataclasses import dataclass
import numpy as np


@dataclass
class Observation:
    pose: tuple
    route: list
    image: np.ndarray
    stop_distance: float
    settings: dict = None
    image_stamp: float = None
