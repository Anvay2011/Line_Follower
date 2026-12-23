"""
node_detector.py — fixed false positive on straight lines
"""

import cv2
import numpy as np
import sys

# ─── Tunable parameters ───────────────────────────────────────────────────────
THRESH        = 80     # below this = black
BLACK_RATIO   = 0.45   # raised — node squares are mostly filled, lines are thin
LINE_RATIO    = 0.25   # fraction of line-check strip that must be black
H_SPREAD      = 0.40   # black pixels must span at least 40% of quadrant WIDTH
                       # this kills false positives from thin vertical lines

ROI_CX   = 0.50
ROI_CY   = 0.50
ROI_SIZE = 0.30
LINE_W   = 0.08
LINE_H   = 0.12
# ─────────────────────────────────────────────────────────────────────────────


def get_rois(frame):
    H, W = frame.shape[:2]
    half = int(min(W, H) * ROI_SIZE)
    cx   = int(W * ROI_CX)
    cy   = int(H * ROI_CY)
    x0, y0 = cx - half, cy - half
    x1, y1 = cx,        cy
    x2, y2 = cx + half, cy + half
    quad = {
        'A': (x0, y0, x1, y1),
        'B': (x1, y0, x2, y1),
        'C': (x0, y1, x1, y2),
        'D': (x1, y1, x2, y2),
    }
    lw = int(W * LINE_W)
    lh = int(H * LINE_H)
    line_above = (cx - lw, y0 - lh, cx + lw, y0)
    line_below = (cx - lw, y2,      cx + lw, y2 + lh)
    return quad, line_above, line_below


def black_fraction(gray, rect):
    x0, y0, x1, y1 = rect
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(gray.shape[1], x1), min(gray.shape[0], y1)
    if x1 <= x0 or y1 <= y0:
        return 0.0
    patch = gray[y0:y1, x0:x1]
    return float(np.sum(patch < THRESH)) / patch.size


def horizontal_spread(gray, rect):
    """
    Returns the fraction of COLUMNS in the quadrant that contain
    at least one black pixel. A thin vertical line scores ~0.1-0.2.
    A filled node square scores ~0.8-1.0.
    """
    x0, y0, x1, y1 = rect
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(gray.shape[1], x1), min(gray.shape[0], y1)
    if x1 <= x0 or y1 <= y0:
        return 0.0
    patch = gray[y0:y1, x0:x1]
    # Count columns that have any black pixel
    col_has_black = np.any(patch < THRESH, axis=0)
    return float(np.sum(col_has_black)) / patch.shape[1]


def is_quadrant_active(gray, rect):
    """
    A quadrant counts as 'active' (filled node square) only if:
      - overall black fraction > BLACK_RATIO  (enough black pixels)
      - horizontal spread > H_SPREAD          (black is wide, not just a line)
    """
    return (black_fraction(gray, rect) > BLACK_RATIO and
            horizontal_spread(gray, rect) > H_SPREAD)


def classify_node(gray, quads, line_above, line_below):
    above_ok = black_fraction(gray, line_above) > LINE_RATIO
    below_ok = black_fraction(gray, line_below) > LINE_RATIO
    is_node  = above_ok and below_ok

    flags  = {q: is_quadrant_active(gray, rect) for q, rect in quads.items()}
    active = [q for q in ('A', 'B', 'C', 'D') if flags[q]]

    if not active:
        label = "NONE"
    elif len(active) == 4:
        label = "ALL"
    else:
        label = "".join(active)

    return label, is_node, flags, above_ok, below_ok


def draw_overlay(frame, quads, line_above, line_below,
                 label, is_node, flags, above_ok, below_ok):
    overlay = frame.copy()
    GREEN = (0, 220, 0)
    RED   = (0, 60, 220)
    BLUE  = (220, 120, 0)

    for q, rect in quads.items():
        x0, y0, x1, y1 = rect
        colour = GREEN if flags[q] else BLUE
        cv2.rectangle(overlay, (x0, y0), (x1, y1), colour, 2)
        sub  = overlay[y0:y1, x0:x1]
        fill = np.full_like(sub, colour)
        alpha = 0.25 if flags[q] else 0.08
        cv2.addWeighted(fill, alpha, sub, 1 - alpha, 0, sub)
        cx_t = (x0 + x1) // 2 - 10
        cy_t = (y0 + y1) // 2 + 8
        cv2.putText(overlay, q, (cx_t, cy_t),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    GREEN if flags[q] else (100, 100, 100), 2)

    for strip in (line_above, line_below):
        x0, y0, x1, y1 = strip
        cv2.rectangle(overlay, (x0, y0), (x1, y1), (0, 255, 255), 1)

    cv2.putText(overlay, "LINE ^" if above_ok else "no ^",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
    cv2.putText(overlay, "LINE v" if below_ok else "no v",
                (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)

    status_colour = GREEN if is_node else RED
    node_text = f"NODE: {label}" if is_node else f"no node  ({label})"
    cv2.putText(overlay, node_text,
                (10, frame.shape[0] - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, status_colour, 2)
    return overlay


def process(frame, debug=False):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)

    quads, line_above, line_below = get_rois(frame)
    label, is_node, flags, above_ok, below_ok = classify_node(
        gray, quads, line_above, line_below)

    vis = draw_overlay(frame.copy(), quads, line_above, line_below,
                       label, is_node, flags, above_ok, below_ok)

    if debug:
        _, thresh = cv2.threshold(gray, THRESH, 255, cv2.THRESH_BINARY_INV)
        thresh_bgr = cv2.cvtColor(thresh, cv2.COLOR_GRAY2BGR)
        vis = np.hstack([vis, cv2.resize(thresh_bgr, (vis.shape[1], vis.shape[0]))])

    return vis, label, is_node


def main():
    debug     = "--debug" in sys.argv
    image_arg = next((a for a in sys.argv[1:] if not a.startswith("--")), None)

    if image_arg:
        frame = cv2.imread(image_arg)
        if frame is None:
            print(f"Could not open {image_arg}"); sys.exit(1)
        vis, label, is_node = process(frame, debug)
        print(f"Result: {'NODE = ' + label if is_node else 'No node  (pattern: ' + label + ')'}")
        cv2.imshow("Node Detector", vis)
        cv2.waitKey(0)
    else:
        cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            print("Could not open webcam"); sys.exit(1)
        print("Node Detector — press Q to quit")
        prev_label = ""
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            vis, label, is_node = process(frame, debug)
            if is_node and label != prev_label:
                print(f">>> NODE DETECTED: {label}")
                prev_label = label
            elif not is_node:
                prev_label = ""
            cv2.imshow("Node Detector  (Q=quit)", vis)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        cap.release()

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()