# fuzz_core: 60 cases, 23 with findings, 1727 s

| signature | cases | example (case, stage, miscal, faults) |
|---|---|---|
| I7 core.step took # ms | 17 | (61, 4, 'none', ['cam_freeze']) |
| I6 core caught an exception: core exception: TypeError("bad operand type | 5 | (74, 5, 'none', ['param_garbage']) |
| I4 footprint # m through a wall at (#, #) | 2 | (98, 1, 'track+30', ['lidar_huge', 'wheel_slip_stuck']) |

end states: DONE 31, GOTO 13, FAULT 13, PAUSE 3
