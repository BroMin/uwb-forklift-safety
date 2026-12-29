"""UWB 장치 등록 그룹과 독립적으로 실제 호스트의 LED 드라이버를 선택한다."""

from pathlib import Path
import re


def detect_pi_model() -> str:
    """Linux 장치 트리에서 Raspberry Pi 4·5 보드 모델을 확인한다."""
    for path in ("/proc/device-tree/model", "/sys/firmware/devicetree/base/model"):
        try:
            model = Path(path).read_bytes().split(b"\0", 1)[0].decode(errors="replace").strip()
        except OSError:
            continue
        if not model:
            continue
        match = re.match(r"Raspberry Pi ([45])(?:\s|$)", model)
        if match:
            return "PI" + match[1]
        raise RuntimeError(f"LED 매트릭스 미지원 호스트 · {model}")
    raise RuntimeError("LED 매트릭스 호스트 모델 확인 불가 · Raspberry Pi 4 또는 5가 필요합니다.")


def open_display():
    """실제 보드에 해당하는 드라이버와 그 의존성만 불러온다."""
    model = detect_pi_model()
    if model == "PI4":
        from .pi4 import Pi4Display
        return Pi4Display()
    if model == "PI5":
        from .pi5 import Pi5Display
        return Pi5Display()
    raise RuntimeError(f"LED 매트릭스 미지원 호스트 · {model}")
