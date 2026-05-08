# test_vision.py  – run this standalone first:
# python3 test_vision.py

import cv2
import numpy as np

def process(frame):
    h, w = frame.shape[:2]

    # ── Step 1: Greyscale ─────────────────────────────────────────
    grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # ── Step 2: Blur ──────────────────────────────────────────────
    blur = cv2.GaussianBlur(grey, (5, 5), 0)

    # ── Step 3: Canny edges ───────────────────────────────────────
    edges = cv2.Canny(blur, 50, 150)

    # ── Step 4: ROI  (keep bottom 45% of image) ───────────────────
    roi_top = int(h * 0.55)
    mask    = np.zeros_like(edges)
    cv2.fillPoly(mask, [np.array([
        (0,  h),
        (0,  roi_top),
        (w,  roi_top),
        (w,  h)
    ])], 255)
    masked = cv2.bitwise_and(edges, mask)

    # ── Step 5: Hough lines ───────────────────────────────────────
    lines = cv2.HoughLinesP(masked,
                            rho=1,
                            theta=np.pi / 180,
                            threshold=30,
                            minLineLength=20,
                            maxLineGap=50)

    # ── Step 6: Separate left / right ─────────────────────────────
    left_pts, right_pts = [], []
    cx = w // 2

    if lines is not None:
        for line in lines:
            x1, y1, x2, y2 = line[0]
            if x2 == x1:
                continue
            slope = (y2 - y1) / (x2 - x1)
            if abs(slope) < 0.3:            # ignore flat lines
                continue
            b        = y1 - slope * x1
            x_bottom = int((h - b) / slope) # where line hits bottom

            if slope < 0:
                left_pts.append(x_bottom)
                cv2.line(frame, (x1,y1),(x2,y2),(0,255,0),2)
            else:
                right_pts.append(x_bottom)
                cv2.line(frame, (x1,y1),(x2,y2),(255,0,0),2)

    # ── Step 7: Compute error ─────────────────────────────────────
    error = 0.0
    if left_pts and right_pts:
        lane_centre = (np.mean(left_pts) + np.mean(right_pts)) / 2.0
        error       = lane_centre - cx
    elif left_pts:
        error =  float(w)     # lost right line → turn right
    elif right_pts:
        error = -float(w)     # lost left line  → turn left

    # Draw debug lines
    cv2.line(frame, (cx, h),           (cx, int(h*0.55)),   (0,0,255),  1)
    cv2.line(frame, (int(cx+error), h),(int(cx+error), int(h*0.55)), (0,255,255), 2)
    cv2.putText(frame, f'error={error:.1f}px', (10,30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255,255,255), 2)

    return frame, edges, masked, error


# Load a test image (take a screenshot from Gazebo)
img = cv2.imread('test_frame.png')
if img is None:
    # create a fake test image with two white lines on black
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.line(img, (160, 480), (240, 270), (255,255,255), 5)  # left line
    cv2.line(img, (480, 480), (400, 270), (255,255,255), 5)  # right line

result, edges, masked, err = process(img.copy())

cv2.imshow('Original',  img)
cv2.imshow('Edges',     edges)
cv2.imshow('ROI Masked',masked)
cv2.imshow('Result',    result)
print(f'Lane error = {err:.1f} pixels')
cv2.waitKey(0)
cv2.destroyAllWindows()