# Caterpillar autonomy test build

This build is intended for staged bench and Webots testing, not unattended operation.

1. Confirm marker family and physical black-square size in `config/robot.yaml`.
2. Confirm IDs are 0 (start), 1 (excavation), 2 (dump).
3. Confirm `mission.marker_offsets.0.distance_m` is the required target offset from marker 0.
4. With wheels raised, test SmartElex serial frames using `tools/test_smartelex10d.py`.
5. Run camera-only mode before enabling motors.
6. Test at the lowest practical speed with an accessible hardware power cutoff.

SmartElex serial control is open-loop and the supplied manual does not specify a communication-loss watchdog or telemetry. The local map is therefore approximate when physical encoders/IMU are absent.
