"""Live view for operators. Only the detector reads the original camera pixels."""
import cv2
import numpy as np


CYAN = (245, 213, 40)
GREEN = (113, 236, 76)
AMBER = (30, 180, 255)
WHITE = (246, 246, 246)
DARK = (30, 24, 18)


def annotate(pixels, encoding, camera, phase, result, outlines):
    """Return an independent BGR preview, including during gated standby."""
    if encoding == "mono8":
        canvas = cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR)
    elif encoding == "rgb8":
        canvas = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    else:
        canvas = pixels.copy()
    height, width = canvas.shape[:2]
    origin = (camera.k[:2, 2] if camera else ((width-1)/2, (height-1)/2))
    center = tuple(np.rint(origin).astype(int))
    aa = cv2.LINE_AA

    def text(value, xy, color, scale=.54):
        for stroke, weight in ((DARK, 3), (color, 1)):
            cv2.putText(canvas, value, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, stroke, weight, aa)

    color = CYAN if result is None else AMBER
    fixed = phase in ("PAD_LOCKED", "ALIGN", "DESCEND", "HOLD", "SETTLE", "HANDOFF", "LAND_HOME", "HOME_LOCKED")
    status = ("FIXED PAD" if fixed else "STANDBY") if result is None else result.reason.upper()
    target = None
    for ident, quad in outlines.items():
        pts = np.rint(quad).astype(np.int32)
        cv2.polylines(canvas, [pts], True, DARK, 4, aa)
        cv2.polylines(canvas, [pts], True, GREEN, 2, aa)
        x, y = pts.min(axis=0)
        if y < 55:
            # Near the upper edge, keep labels away from both the HUD and the center code.
            x = x-49 if x >= 51 else int(pts[:, 0].max()) + 5
            y = max(y+16, 48)
        else:
            y -= 6
        text("ID %d" % ident, (max(2, min(x, width-63)), min(y, height-41)), GREEN, .46)
    if result is not None and result.pixel is not None:
        target = tuple(np.rint(result.pixel).astype(int))
        if result.reason == "ok":
            color, status = GREEN, {"COARSE": "CENTERING", "FINE_SAMPLE": "SAMPLING"}.get(phase, "DETECTED")
        if np.linalg.norm(result.delta) > 10:
            cv2.arrowedLine(canvas, center, target, AMBER, 2, aa, tipLength=.14)
        line = "du %+.1f   dv %+.1f px" % result.delta
        if result.camera_m is not None:
            line += "     camera XYZ  %+.3f  %+.3f  %.3f m" % result.camera_m
        cv2.rectangle(canvas, (0, height-32), (width, height), DARK, -1)
        text(line, (11, height-10), WHITE)
    for stroke, thickness in ((DARK, 4), (CYAN, 2)):
        cv2.drawMarker(canvas, center, stroke, cv2.MARKER_CROSS, 25, thickness, aa)
    if target is not None:
        cv2.circle(canvas, target, 7, DARK, 4, aa)
        cv2.circle(canvas, target, 7, AMBER, 2, aa)
        cv2.circle(canvas, target, 2, AMBER, -1, aa)
    cv2.rectangle(canvas, (0, 0), (width, 31), DARK, -1)
    text("%s    |    %s" % (phase, status), (11, 21), color)
    if width >= 750:
        text("+  optical axis", (width-300, 21), CYAN, .48)
        text("o  pad center", (width-144, 21), AMBER, .48)
    return canvas
