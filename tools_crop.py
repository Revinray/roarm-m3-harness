import sys, cv2
# usage: tools_crop.py out.jpg y0 y1 x0 x1 img1 img2 ...  -> stacked crops
out, y0, y1, x0, x1, *imgs = sys.argv[1:]
y0, y1, x0, x1 = map(int, (y0, y1, x0, x1))
cv2.imwrite(out, cv2.vconcat([cv2.imread(i)[y0:y1, x0:x1] for i in imgs]))
