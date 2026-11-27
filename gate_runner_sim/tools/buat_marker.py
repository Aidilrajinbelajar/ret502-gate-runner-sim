#!/usr/bin/env python3
"""Buat gambar marker ArUco (4x4, ID 0) dengan tepi putih."""
import os
import cv2

ID = 0
SISI = 300   # piksel area marker
PAD = 50     # tepi putih (quiet zone), wajib supaya mudah terdeteksi

kamus = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, 'generateImageMarker'):
    img = cv2.aruco.generateImageMarker(kamus, ID, SISI)
else:
    img = cv2.aruco.drawMarker(kamus, ID, SISI)
img = cv2.copyMakeBorder(img, PAD, PAD, PAD, PAD,
                         cv2.BORDER_CONSTANT, value=255)

folder = os.path.dirname(os.path.abspath(__file__))
tujuan = os.path.normpath(os.path.join(
    folder, '..', 'models', 'robot_gerbang', 'materials', 'textures',
    f'aruco_id{ID}.png'))
cv2.imwrite(tujuan, img)
print('Marker ditulis ke', tujuan)
