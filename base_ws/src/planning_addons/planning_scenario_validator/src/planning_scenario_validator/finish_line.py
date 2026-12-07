"""Directional finish segment in raw MORAI coordinates."""
import math


def validate_finish_line(value):
    if not isinstance(value, dict) or set(value) != {"x", "y", "yaw_deg", "half_width_m"}:
        raise ValueError("finish_line에는 x, y, yaw_deg, half_width_m이 필요합니다")
    if any(type(item) not in (int, float) or not math.isfinite(item) for item in value.values()):
        raise ValueError("finish_line 값은 유한한 숫자여야 합니다")
    if value["half_width_m"] <= 0:
        raise ValueError("finish_line.half_width_m은 양수여야 합니다")
    return value


class FinishLine:
    def __init__(self, value):
        self.value = validate_finish_line(value)
        angle = math.radians(value["yaw_deg"])
        self.normal = (math.cos(angle), math.sin(angle))
        self.previous = None

    def update(self, x, y):
        if not math.isfinite(x) or not math.isfinite(y):
            self.previous = None
            return False
        dx, dy = x - self.value["x"], y - self.value["y"]
        nx, ny = self.normal
        current = (dx * nx + dy * ny, -dx * ny + dy * nx)
        previous, self.previous = self.previous, current
        if previous is None or not previous[0] < 0 <= current[0]:
            return False
        fraction = -previous[0] / (current[0] - previous[0])
        lateral = previous[1] + fraction * (current[1] - previous[1])
        return abs(lateral) <= self.value["half_width_m"]
