from rover_control.logic import (ERROR, OK, STALE, WARN, MuxLogic, Watch, level_to_bytes,
                                 level_to_int, summarize)


# ---------------------------------------------------------------- mux

def test_idle_is_zero():
    m = MuxLogic()
    assert m.output(0.0) == (0.0, 0.0, 'idle')


def test_teleop_beats_nav_and_times_out():
    m = MuxLogic(teleop_timeout=0.5, nav_timeout=0.5)
    m.set_nav(0.0, 0.3, 0.0)
    m.set_teleop(0.0, 0.1, 0.2)
    assert m.output(0.2) == (0.1, 0.2, 'teleop')
    m.set_nav(0.5, 0.3, 0.0)                         # the planner keeps publishing, the GUI went quiet
    assert m.output(0.6) == (0.3, 0.0, 'nav')        # navigation resumes
    assert m.output(1.2) == (0.0, 0.0, 'idle')       # everything quiet: stop


def test_zero_teleop_still_holds_control():
    m = MuxLogic()
    m.set_nav(0.0, 0.3, 0.0)
    m.set_teleop(0.0, 0.0, 0.0)
    assert m.output(0.1) == (0.0, 0.0, 'teleop')    # an explicit stop is not handed to nav


def test_estop_overrides_everything_and_latches():
    m = MuxLogic()
    m.set_teleop(0.0, 0.4, 0.4)
    m.set_nav(0.0, 0.4, 0.4)
    m.set_estop(True)
    assert m.output(0.1) == (0.0, 0.0, 'estop')
    m.set_teleop(0.2, 0.4, 0.4)                     # fresh commands do not clear it
    assert m.output(0.2) == (0.0, 0.0, 'estop')
    m.set_estop(False)
    assert m.output(0.25)[2] == 'teleop'


def test_speed_limits_and_bad_numbers():
    m = MuxLogic(max_linear=0.5, max_angular=1.0)
    m.set_teleop(0.0, 9.0, -9.0)
    assert m.output(0.0) == (0.5, -1.0, 'teleop')
    m.set_teleop(1.0, float('nan'), float('inf'))
    assert m.output(1.0) == (0.0, 0.0, 'teleop')


# ---------------------------------------------------------------- watches

def test_level_conversion_handles_bytes_and_ints():
    assert level_to_int(b'\x02') == ERROR
    assert level_to_int(1) == WARN
    assert level_to_int(b'') == OK
    assert level_to_bytes(3) == b'\x03'


def test_topic_watch_states():
    w = Watch('LiDAR', '/scan', max_age=1.0, required=True)
    assert w.state(0.0)[0] == ERROR and 'never received' in w.state(0.0)[1]
    for t in (0.0, 0.1, 0.2, 0.3):
        w.on_message(t)
    level, text = w.state(0.4)
    assert level == OK and 'connected' in text
    assert w.rate(0.4) == (3 / 0.3) or abs(w.rate(0.4) - 10.0) < 0.1
    level, text = w.state(2.0)
    assert level == ERROR and 'no data' in text
    # an optional device that is missing is only a warning
    opt = Watch('IMU', '/imu', required=False)
    assert opt.state(5.0)[0] == WARN


def test_status_watch_passes_the_bridge_report_through():
    w = Watch('ESP32 #1 Drive', '/drive/status', max_age=2.0, required=True, kind='status')
    assert w.state(0.0)[0] == ERROR and 'bridge node' in w.state(0.0)[1]
    w.on_message(0.0, OK, 'connected on /dev/ttyUSB0')
    assert w.state(0.5) == (OK, 'connected on /dev/ttyUSB0')
    w.on_message(1.0, ERROR, 'not connected: board silent')
    assert w.state(1.2) == (ERROR, 'not connected: board silent')
    assert w.state(5.0)[0] == ERROR                 # the bridge itself stopped publishing


def test_summarize_ready_only_when_required_devices_are_ok():
    a = Watch('A', '/a', required=True)
    b = Watch('B', '/b', required=False)
    ready, rows = summarize([a, b], 1.0)
    assert ready is False and [r['level'] for r in rows] == [ERROR, WARN]
    a.on_message(1.0)
    ready, rows = summarize([a, b], 1.1)
    assert ready is True                            # the optional one may still be missing
    assert rows[0]['level'] == OK and rows[1]['level'] == WARN
    assert STALE == 3
