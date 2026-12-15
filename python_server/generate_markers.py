import os
import cv2
import numpy as np

OUTPUT_DIR = "markers"
os.makedirs(OUTPUT_DIR, exist_ok=True)

aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

MARKERS = [
    # 4 Arena Boundary Corners
    (0, "CORNER_TL_0"),
    (1, "CORNER_TR_1"),
    (2, "CORNER_BR_2"),
    (3, "CORNER_BL_3"),
    # 3 Robots
    (10, "BOT_10"),
    (11, "BOT_11"),
    (12, "BOT_12"),
    # 4 Obstacles
    (20, "OBSTACLE_20"),
    (21, "OBSTACLE_21"),
    (22, "OBSTACLE_22"),
    (23, "OBSTACLE_23"),
    # 3 Physical Goals
    (30, "GOAL_30"),
    (31, "GOAL_31"),
    (32, "GOAL_32"),
]

def create_labeled_marker(marker_id: int, label: str, size_px: int = 400) -> np.ndarray:
    # Generate raw black/white marker
    raw = cv2.aruco.generateImageMarker(aruco_dict, marker_id, size_px)

    # Add generous white quiet zone (required for reliable OpenCV corner detection)
    border = 70
    canvas = np.full((size_px + border * 2 + 40, size_px + border * 2), 255, dtype=np.uint8)
    canvas[border:border + size_px, border:border + size_px] = raw

    # Draw subtle cut guide border & label text below marker
    cv2.rectangle(canvas, (4, 4), (canvas.shape[1] - 5, canvas.shape[0] - 5), 180, 2)
    cv2.putText(
        canvas,
        f"ID {marker_id} - {label}",
        (border, size_px + border + 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        0,
        2,
        cv2.LINE_AA,
    )
    return canvas

# 1. Save individual marker PNGs
tiles = []
for mid, name in MARKERS:
    img = create_labeled_marker(mid, name)
    filename = os.path.join(OUTPUT_DIR, f"aruco_{mid:02d}_{name}.png")
    cv2.imwrite(filename, img)
    tiles.append(img)
    print(f"Saved: {filename}")

# 2. Pack onto an A4-proportioned sheet (4 columns x 4 rows) for one-click printing
cols = 4
rows = (len(tiles) + cols - 1) // cols
th, tw = tiles[0].shape
sheet = np.full((rows * th, cols * tw), 255, dtype=np.uint8)

for idx, tile in enumerate(tiles):
    r, c = divmod(idx, cols)
    sheet[r * th:(r + 1) * th, c * tw:(c + 1) * tw] = tile

sheet_path = os.path.join(OUTPUT_DIR, "print_sheet_A4.png")
cv2.imwrite(sheet_path, sheet)
print(f"\nReady to print on matte paper: {sheet_path}")
