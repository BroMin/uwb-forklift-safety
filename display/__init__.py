"""실행 장치에 맞는 LED 매트릭스 드라이버를 선택한다."""


def open_display(group):
    """장치 그룹명(PI4 또는 PI5)에 해당하는 드라이버를 초기화한다."""
    if group == "PI5":
        from .pi5 import Pi5Display
        return Pi5Display()
    if group == "PI4":
        from .pi4 import Pi4Display
        return Pi4Display()
    raise ValueError(f"LED 매트릭스를 지원하지 않는 장치 그룹 {group!r}")
