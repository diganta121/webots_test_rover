| case | injected | truth | recovered | error | tolerance | result |
|---|---|---|---|---|---|---|
| cam_focal | Webots camera fieldOfView 0.80; config camera.hfov_rad 1.04 | 0.8 | 0.8106 | 1.32 | 2 % | PASS |
| camera (tag scale) | same world | 0.8 | 0.8106 | 1.32 | proposes the focal-length fix (single distance: 5 %) | PASS |
| cam_yaw | Webots camera rotated 4 deg (CCW) on the rover | 4.0 | 4.03 | 0.03 | +-0.7 deg | PASS |
| turn_check | none (normal rover): left 90 then right 90 | +90 / -90 deg | 85.8 / -85.8 | None | +-10 deg, no wrong-direction fix | PASS |
