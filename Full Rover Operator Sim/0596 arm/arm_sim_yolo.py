"""CPU YOLO inference on camera pixels, with a bounded latest-frame queue."""

from pathlib import Path
from queue import Empty, Full, Queue
from threading import Thread


class ObjectDetector:
    def __init__(self, weights):
        self.requests = Queue(maxsize=1)
        self.result = None
        self.status = "YOLO off · supply --yolo-weights"
        if weights:
            self.status = "Loading YOLO"
            Thread(target=self.run, args=(weights,), daemon=True).start()

    def submit(self, frame):
        if not self.status.startswith(("YOLO off", "YOLO unavailable")):
            try:
                self.requests.put_nowait(frame)
            except Full:
                pass

    def run(self, weights):
        try:
            if not Path(weights).is_file():
                raise FileNotFoundError(weights)
            from ultralytics import YOLO
            import torch
            torch.set_num_threads(2)
            model = YOLO(weights, task="detect")
            self.status = "YOLO ready"
            while True:
                try:
                    image, capture = self.requests.get(timeout=.2)
                except Empty:
                    continue
                result = model.predict(image, imgsz=320, device="cpu", conf=.35,
                                       max_det=12, verbose=False)[0]
                boxes = [
                    (result.names[int(kind)], box, float(score))
                    for kind, box, score in zip(result.boxes.cls.tolist(),
                                                 result.boxes.xyxy.cpu().numpy(),
                                                 result.boxes.conf.tolist(), strict=True)
                ]
                self.result = capture, boxes
        except Exception as error:
            self.status = f"YOLO unavailable ({type(error).__name__})"
