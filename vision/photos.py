"""Offline RGB screening only. The detector receives a grayscale array, no paths."""

import csv
from collections import Counter
from pathlib import Path

import cv2 as cv
import numpy as np


def screen(gray):
    h, w = gray.shape
    scale = 640 / max(h, w)
    img = cv.resize(gray, (int(w * scale), int(h * scale)), interpolation=cv.INTER_AREA)
    if np.percentile(img, 99) < 120:
        return "dark", None
    holes = []
    for threshold in (238, 80):
        contours, _ = cv.findContours(
            (img > threshold).astype("uint8"), cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE
        )
        if threshold == 238:
            for contour in contours:
                # Enclosed dark blobs on a bright face. Exclude thin thread shadows.
                x, y, width, height = cv.boundingRect(contour)
                if (
                    min(width, height) >= 6
                    and max(width, height) <= 25
                    and min(width, height) / max(width, height) > 0.48
                    and cv.contourArea(contour, oriented=True) > 0.45 * width * height
                    and img[y : y + height, x : x + width].min() < 145
                ):
                    holes.append((x + width / 2, y + height / 2))
        # A visible missing corner creates a concave notch with two long sides.
        for contour in sorted(contours, key=cv.contourArea, reverse=True)[:2]:
            if cv.contourArea(contour) < 2400 or cv.contourArea(contour, oriented=True) > 0:
                continue
            points = cv.approxPolyDP(contour, 3, True)[:, 0]
            for i, pt in enumerate(points):
                a, b = points[i - 1] - pt, points[(i + 1) % len(points)] - pt
                da, db = np.linalg.norm(a), np.linalg.norm(b)
                if a[0] * b[1] - a[1] * b[0] >= 0 or min(da, db) < (50 if threshold == 238 else 35):
                    continue
                angle = np.degrees(np.arccos(np.clip(a @ b / (da * db), -1, 1)))
                if abs(angle - 90) < (45 if threshold == 238 else 15):
                    return "notch", tuple(np.round(pt / scale).astype(int))
    if holes:
        return "pit", tuple(np.round(np.array(holes[0]) / scale).astype(int))
    return "no_evidence", None


def evaluate():
    directory = Path(__file__).parent
    totals = Counter()
    output = Path("outputs/vision")
    output.mkdir(parents=True, exist_ok=True)
    with (output / "photos.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["image", "group", "finding", "x_px", "y_px"])
        for path in sorted((directory / "samples").glob("*.png")):
            gray = cv.imdecode(np.fromfile(path, np.uint8), cv.IMREAD_GRAYSCALE)
            finding, center = screen(gray)
            group = {"D": "defect", "G": "good", "R": "uncertain"}[path.stem[0]]
            totals[group, finding] += 1
            writer.writerow([path.name, group, finding, *(center or ("", ""))])
    print(totals)


if __name__ == "__main__":
    evaluate()
