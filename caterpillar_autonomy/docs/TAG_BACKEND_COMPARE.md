# pupil_apriltags vs OpenCV ArUco on synthetic tags (0.2 m tag, 1280x720, 5 images per row; UNVERIFIED on real images)

| distance m | tag turned deg | blur px | noise | pupil: found / range err m | aruco: found / range err m |
|---|---|---|---|---|---|
| 2 | 0 | 0 | 0 | 100 % / 0.159 | 100 % / 0.163 |
| 2 | 50 | 0 | 0 | 100 % / 0.161 | 100 % / 0.168 |
| 2 | 70 | 0 | 0 | 100 % / 0.160 | 100 % / 0.166 |
| 2 | 0 | 2 | 0 | 100 % / 0.157 | 100 % / 0.177 |
| 2 | 0 | 0 | 12 | 100 % / 0.158 | 100 % / 0.162 |
| 4 | 0 | 0 | 0 | 100 % / 0.146 | 0 % / nan |
| 4 | 50 | 0 | 0 | 100 % / 0.134 | 100 % / 0.107 |
| 4 | 70 | 0 | 0 | 100 % / 0.115 | 0 % / nan |
| 4 | 0 | 2 | 0 | 100 % / 0.135 | 100 % / 0.237 |
| 4 | 0 | 0 | 12 | 100 % / 0.146 | 100 % / 0.167 |
| 6 | 0 | 0 | 0 | 100 % / 0.071 | 100 % / 0.026 |
| 6 | 50 | 0 | 0 | 100 % / 0.024 | 100 % / 0.121 |
| 6 | 70 | 0 | 0 | 0 % / nan | 0 % / nan |
| 6 | 0 | 2 | 0 | 100 % / 0.078 | 0 % / nan |
| 6 | 0 | 0 | 12 | 100 % / 0.071 | 100 % / 0.022 |
| 8 | 0 | 0 | 0 | 0 % / nan | 0 % / nan |
| 8 | 50 | 0 | 0 | 0 % / nan | 0 % / nan |
| 8 | 70 | 0 | 0 | 0 % / nan | 0 % / nan |
| 8 | 0 | 2 | 0 | 0 % / nan | 0 % / nan |
| 8 | 0 | 0 | 12 | 0 % / nan | 0 % / nan |

backends actually used: ['pupil_apriltags'] and ['aruco']

## Reading it (2026-12-24)
- On these synthetic images pupil_apriltags found the tag more often than OpenCV ArUco at 4 m (flat and 70 deg) and with blur at 6 m; ArUco was never better in the rate. This does NOT support the older note that ArUco reads small / oblique tags pupil misses: keep `vision.backend: auto` (pupil first) and `fallback_passes`; test ArUco as a fallback pass only on REAL photos (`tools/vision_accuracy.py`).
- The 0.1-0.16 m range error at 2 m is a rendering artefact (the drawn tag includes its white quiet zone, so it is larger than `tag_size_m`); compare the two columns, not the absolute error.
- Beyond 6-8 m neither finds a 0.2 m tag at 1280x720: marker memory and the search matter more than the detector there.
