"""4-DOF excavation arm (workstream ARM of PLAN_v8): kinematics + IK (kinematics.py), the mechanism-board protocol (protocol.py),
current sensing and overload detection (current.py), the excavation state machine (excavate.py) and a simulated arm with soil (sim.py).
Everything here is pure Python / numpy and does no I/O: the adapters (hardware / simulator) move the bytes. Config: robot.yaml `arm:`."""
