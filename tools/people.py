"""Private, local human and hand detection worker. Input is a stream of JPEGs."""

import hashlib
import json
import struct
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "build/people"
FILES = {
    "hand.task": (
        "gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task",
        "97952348cf6a6a4915c2ea1496b4b37ebabc50cbbf80571435643c455f2b0482",
    ),
    "objects.tflite": (
        "object_detector/efficientdet_lite0/int8/1/efficientdet_lite0.tflite",
        "0720bf247bd76e6594ea28fa9c6f7c5242be774818997dbbeffc4da460c723bb",
    ),
}


def check(download=False):
    for name, (url, expected) in FILES.items():
        dest = ROOT / name
        if download and not dest.exists():
            with urllib.request.urlopen(
                "https://storage.googleapis.com/mediapipe-models/" + url, timeout=60
            ) as response:
                data = response.read()
            if hashlib.sha256(data).hexdigest() != expected:
                raise ValueError(name)
            dest.write_bytes(data)
        if hashlib.sha256(dest.read_bytes()).hexdigest() != expected:
            raise ValueError(name)


def main():
    if "--setup" in sys.argv:
        check(True)
        return
    check()
    import cv2
    import mediapipe as mp
    import numpy as np
    from mediapipe.tasks.python import BaseOptions, vision

    hand = vision.GestureRecognizer.create_from_options(
        vision.GestureRecognizerOptions(
            base_options=BaseOptions(model_asset_path=str(ROOT / "hand.task"))
        )
    )
    body = vision.ObjectDetector.create_from_options(
        vision.ObjectDetectorOptions(
            base_options=BaseOptions(model_asset_path=str(ROOT / "objects.tflite")),
            category_allowlist=["person"],
            score_threshold=0.48,
        )
    )

    def analyze(data):
        rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(data, np.uint8), 1), cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = hand.recognize(image)
        gesture = ""
        if result.gestures:
            label = result.gestures[0][0]
            gesture = label.category_name if label.score > 0.6 else "Hand"
        detections = body.detect(image).detections
        box = None
        if len(detections) == 1:
            b = detections[0].bounding_box
            box = [b.origin_x / w, b.origin_y / h, b.width / w, b.height / h]
        center = None
        if result.hand_landmarks:
            center = [
                float(np.mean([getattr(p, k) for p in result.hand_landmarks[0]]))
                for k in ("x", "y")
            ]
        elif detections:
            b = detections[0].bounding_box
            center = [(b.origin_x + b.width / 2) / w, (b.origin_y + b.height / 2) / h]
        return {"person": bool(detections), "box": box, "gesture": gesture, "center": center}

    if len(sys.argv) > 1:
        for f in sys.argv[1:]:
            print(f, analyze(Path(f).read_bytes()))
    else:
        source = sys.stdin.buffer
        while prefix := source.read(4):
            size = struct.unpack("!I", prefix)[0]
            if not 0 < size < 4000000:
                raise ValueError("Invalid image length")
            print(json.dumps(analyze(source.read(size))), flush=True)
    hand.close()
    body.close()


if __name__ == "__main__":
    main()
