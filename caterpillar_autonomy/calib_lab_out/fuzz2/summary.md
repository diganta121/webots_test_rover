# fuzz_core: 36 cases, 27 with findings, 830 s

| signature | cases | example (case, stage, miscal, faults) |
|---|---|---|
| I4 footprint # m through a wall at (#, #) | 2062 | (15, 1, 'track+30', ['time_back']) |
| I7 core.step took # ms | 468 | (0, 6, 'wheel_r-20', ['kidnap', 'cam_size']) |
| I6 core caught an exception: core exception: TypeError("bad operand type | 1 | (18, 4, 'lidar_yaw+8', ['param_garbage', 'manual']) |

end states: DONE 18, FAULT 10, GOTO 8
