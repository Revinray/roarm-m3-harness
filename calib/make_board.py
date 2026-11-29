"""Generate a ChArUco board (5x7 squares, DICT_4X4_50) for wrist-camera intrinsics + hand-eye calibration."""
import cv2
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
board = cv2.aruco.CharucoBoard((5, 7), 0.030, 0.022, d)      # nominal 30 mm squares; MEASURE the real printed size
img = board.generateImage((1500, 2100), marginSize=60, borderBits=1)
cv2.imwrite("calib/charuco_5x7.png", img); print("calib/charuco_5x7.png", img.shape)
