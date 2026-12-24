import cv2
import os

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

for i in range(24):
    marker_image = cv2.aruco.generateImageMarker(dictionary, i, 400)
    marker = cv2.copyMakeBorder(marker_image, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=[255, 255, 255])
    cv2.imwrite(f"arUco/arUco_marker_{i}.png", marker)

