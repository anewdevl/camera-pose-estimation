"""Camera pose estimation from depth and point tracking (the course-proposal pipeline).

Conventions used everywhere in this package:

* metres and radians; OpenCV camera frame (+x right, +y down, +z forward);
* ``T_wc`` is a 4x4 camera-to-world pose, ``X_w = R @ X_c + t``;
* ``T_ab`` maps frame-a camera coordinates to frame-b camera coordinates,
  ``X_b = T_ab @ X_a``, so ``T_ab = inv(T_wc[b]) @ T_wc[a]``;
* ``K`` is always at the resolution of the array it is paired with;
* a pixel is ``(u, v) = (column, row)`` and the centre of pixel (0, 0) is at (0, 0).
"""
