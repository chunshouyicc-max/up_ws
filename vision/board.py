"""Metric ChArUco target, origin at upper left of the patterned area."""
from pathlib import Path

import cv2
import numpy as np

a = cv2.aruco
DICT = a.getPredefinedDictionary(a.DICT_5X5_100)
NAME = 'BR-7x5-35-24.5-5x5_100-v1'
if hasattr(a, 'CharucoBoard_create'):
    BOARD = a.CharucoBoard_create(7, 5, .035, .0245, DICT)
else:
    BOARD = a.CharucoBoard((7, 5), .035, .0245, DICT)
XY = np.array([(x, y) for y in range(1, 5) for x in range(1, 7)]) * .035


def detect(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if hasattr(a, 'CharucoDetector'):
        corners, ids, _, _ = a.CharucoDetector(BOARD).detectBoard(gray)
    else:
        markers, labels, _ = a.detectMarkers(gray, DICT)
        if labels is None:
            return [], []
        _, corners, ids = a.interpolateCornersCharuco(markers, labels, gray, BOARD)
    if ids is None:
        return [], []
    return ids.flatten().tolist(), corners.reshape(-1, 2).tolist()


def pdf(path):
    from reportlab.pdfgen.canvas import Canvas
    from reportlab.lib.units import mm

    page = Canvas(str(path), pagesize=(297*mm, 210*mm), invariant=1)
    page.setTitle('BR D435 | ChArUco 7 x 5 | 35 mm | A4 landscape')
    page.scale(mm, mm)
    page.setFont('Helvetica-Bold', 3.3)
    page.drawString(26, 198, 'TL     BR   /   D435     +     ChArUco  7 x 5')
    page.setFont('Helvetica', 3.0)
    page.drawRightString(271, 198, 'DICT_5X5_100     /     35 mm square     /     24.5 mm marker      TR')
    # One module spans 3.5 mm, 20 half-modules per square. Use exact vector edges.
    raster = (BOARD.generateImage((700, 500)) if hasattr(BOARD, 'generateImage')
              else BOARD.draw((700, 500)))
    cells = raster[2::5, 2::5]
    for row, values in enumerate(cells):
        edges = np.flatnonzero(np.diff(np.r_[False, values == 0, False]))
        for start, end in edges.reshape(-1, 2):
            page.rect(26+1.75*start, 191.25-1.75*row, 1.75*(end-start), 1.75, stroke=0, fill=1)
    page.drawString(26, 10, 'BL     A4   /   100%   /   NO FIT     |     245 x 175 mm')
    page.setLineWidth(.22)
    page.line(171, 11, 271, 11)
    for x in (171, 271):
        page.line(x, 9.5, x, 12.5)
    page.drawCentredString(221, 7, '100 mm')
    page.save()


if __name__ == '__main__':
    pdf(Path(__file__).with_name('BR-Charuco-A4.pdf'))
