"""Serve the local camera demo and estimate tag poses from its rendered pixels."""

import argparse
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np


DEMO = Path(__file__).with_name("camera-demo.html")
MARKER_SIDE_M = 0.90
HALF = MARKER_SIDE_M / 2
MARKER_CORNERS = np.array(
    [[-HALF, HALF, 0], [HALF, HALF, 0], [HALF, -HALF, 0], [-HALF, -HALF, 0]],
    dtype=np.float64,
)

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def estimate(image, field, radial, detector):
    """Detect IDs in the input image and solve for each pose in the optical frame."""
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None:
        return []

    height, width = image.shape
    fx, fy = [
        pixels / (2 * math.tan(math.radians(degrees) / 2))
        for pixels, degrees in zip((width, height), field)
    ]
    center = np.array([(width - 1) / 2, (height - 1) / 2])
    camera = np.array([[fx, 0, center[0]], [0, fy, center[1]], [0, 0, 1]])
    results = []
    for marker_id, detected in zip(ids.flat, corners):
        pixels = detected.reshape(4, 2).astype(np.float64)
        # Match the shader's distorted-pixel to ideal-ray mapping before PnP.
        uv = (pixels - center) * (2 / width)
        radius_sq = (uv ** 2).sum(axis=1)
        scale = 1 + radial[0] * radius_sq + radial[1] * radius_sq ** 2
        ideal = center + (pixels - center) * scale[:, None]
        ok, rotation, translation = cv2.solvePnP(
            MARKER_CORNERS, ideal, camera, None, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        position = translation.ravel() if ok else np.zeros(3)
        if not ok or not np.isfinite(position).all() or position[2] <= 0:
            results.append({"id": int(marker_id), "corners": pixels.tolist()})
            continue
        reprojection, _ = cv2.projectPoints(MARKER_CORNERS, rotation, translation, camera, None)
        residual = reprojection.reshape(4, 2) - ideal
        results.append({
            "id": int(marker_id),
            "corners": pixels.tolist(),
            "position": position.tolist(),
            "rotation": rotation.ravel().tolist(),
            "error": float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))),
        })
    return results


def unpack(metadata, body):
    if len(metadata) != 6:
        raise ValueError("Expected six camera views.")
    position = 0
    for width, height, field, radial in metadata:
        if type(width) is not int or type(height) is not int or not (
            16 <= width <= 640 and 16 <= height <= 640
        ):
            raise ValueError("Invalid image size.")
        if len(field) != 2 or not all(0 < value < 170 for value in field):
            raise ValueError("Invalid field of view.")
        if len(radial) != 2 or not all(abs(value) <= 1 for value in radial):
            raise ValueError("Invalid distortion coefficients.")
        size = width * height
        image = np.frombuffer(body, dtype=np.uint8, count=size, offset=position).reshape(height, width)
        yield image, field, radial
        position += size
    if position != len(body):
        raise ValueError("Unexpected frame data.")


class DemoHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    disable_nagle_algorithm = True
    wbufsize = 16 * 1024

    def do_GET(self):
        if self.path == "/":
            self.send_data("text/html; charset=utf-8", DEMO.read_bytes())
        elif self.path == "/camera-fidelity.md":
            self.send_data("text/plain; charset=utf-8", DEMO.with_name("camera-fidelity.md").read_bytes())
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/detect":
            self.send_error(404)
            return
        if self.headers.get("Origin") != f"http://{self.headers.get('Host')}":
            self.send_error(403)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 6 * 640 * 640:
                raise ValueError("Invalid frame batch size.")
            metadata = json.loads(self.headers["X-Demo-Cameras"])
            frames = list(unpack(metadata, self.rfile.read(length)))
            detector = cv2.aruco.ArucoDetector(dictionary)
            response = [estimate(image, field, radial, detector) for image, field, radial in frames]
        except (TypeError, ValueError, cv2.error):
            self.send_error(400, "Invalid camera frames")
            return
        self.send_data("application/json", json.dumps(response, allow_nan=False).encode())

    def send_data(self, content_type, content):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def log_request(self, code="-", size="-"):
        if str(code) != "200":
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    with ThreadingHTTPServer(("127.0.0.1", args.port), DemoHandler) as server:
        print(f"Open http://127.0.0.1:{server.server_port} to run the camera demo.", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
