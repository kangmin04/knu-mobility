"""시뮬레이션과 실차가 함께 읽는 카메라 보정 설정입니다."""
import json
from pathlib import Path


def load_vision_config(path=None):
    path = Path(path) if path else Path(__file__).with_name('figure_eight.json')
    return json.loads(path.read_text(encoding='utf-8'))
