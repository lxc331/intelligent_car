"""Red-cone detector: trained OpenVINO model first, HSV fallback second."""
from dataclasses import dataclass
import io
import math
from pathlib import Path

from carapp.core.color_tracker import detect_color


@dataclass(frozen=True)
class RedConeObject:
    label: str
    score: float
    box: tuple


@dataclass(frozen=True)
class RedConeDetection:
    objects: tuple
    image_size: tuple

    @property
    def visible(self):
        return bool(self.objects)


class RedConeDetector:
    """Detect central red cones with the trained model or HSV fallback."""

    def __init__(self, *, model_path=None, confidence=.25, imgsz=320,
                 min_area=.0008, center_x=(.15, .85),
                 center_y=(.05, .95), aspect=(.55, 2.5)):
        self.model_path = Path(model_path) if model_path else None
        self.confidence = float(confidence)
        self.imgsz = int(imgsz)
        self.min_area = float(min_area)
        self.center_x = tuple(float(v) for v in center_x)
        self.center_y = tuple(float(v) for v in center_y)
        self.aspect = tuple(float(v) for v in aspect)
        self._model = None

    def _model_detector(self):
        if self._model is None:
            from carapp.core.vision.detector import VisionDetector
            detector = VisionDetector(model_path=self.model_path,
                                      imgsz=self.imgsz,
                                      confidence=self.confidence)
            detector.ensure_available()
            self._model = detector
        return self._model

    def detect(self, payload, mode="jpeg"):
        from PIL import Image, UnidentifiedImageError

        if mode not in ("jpeg", "jpg", "png"):
            raise ValueError("红色锥桶识别不支持该图像格式")
        try:
            with Image.open(io.BytesIO(payload)) as source:
                width, height = source.size
                if width < 8 or height < 8:
                    raise ValueError("红色锥桶画面尺寸过小")
        except (UnidentifiedImageError, OSError, TypeError) as exc:
            raise ValueError("红色锥桶画面无法解码") from exc
        if self.model_path is not None:
            result = self._model_detector().detect(payload, mode)
            found = []
            for item in result.objects:
                if item.label != "red_cone":
                    continue
                x, y, box_width, box_height = item.box
                center_x = (x + box_width / 2.) / width
                center_y = (y + box_height / 2.) / height
                if (self.center_x[0] <= center_x <= self.center_x[1]
                        and self.center_y[0] <= center_y <= self.center_y[1]):
                    found.append(RedConeObject("red_cone", item.score, item.box))
            return RedConeDetection(tuple(found), (width, height))
        minimum = max(24, int(width * height * self.min_area))
        target = detect_color(payload, "red", min_area=minimum)
        if not target:
            return RedConeDetection((), (width, height))
        left, top, right, bottom = target["bbox"]
        center_x = (left + right) / 2.
        center_y = (top + bottom) / 2.
        box_width = max(1e-6, right - left)
        ratio = (bottom - top) / box_width
        if not (self.center_x[0] <= center_x <= self.center_x[1]
                and self.center_y[0] <= center_y <= self.center_y[1]
                and self.aspect[0] <= ratio <= self.aspect[1]):
            return RedConeDetection((), (width, height))
        box = (round(left * width), round(top * height),
               max(1, round(box_width * width)),
               max(1, round((bottom - top) * height)))
        score = max(0., min(1., math.sqrt(max(0., target["area"]))))
        return RedConeDetection((RedConeObject("red_cone", score, box),),
                                (width, height))
