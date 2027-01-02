import queue
import time

from rover_control.serial_link import CONNECTED, DISCONNECTED, SerialLink


class FakeBoard:
    """A serial port that behaves like an ESP32: answers HELLO, then streams telemetry."""

    def __init__(self, name, telemetry='ENC,1,0,0,0,0\n', alive=True):
        self.name = name
        self.telemetry = telemetry
        self.alive = alive
        self.out = b''
        self.written = []
        self.closed = False
        self.hello_seen = False

    def reset_input_buffer(self):
        pass

    def write(self, data):
        if self.closed:
            raise OSError('port closed')
        self.written.append(data.decode())
        if data.startswith(b'HELLO'):
            self.hello_seen = True
            if self.alive:
                self.out += ('HELLO_ACK,1,%s,2\n' % self.name).encode()

    def read(self, n):
        if self.closed:
            raise OSError('device disconnected')
        time.sleep(0.005)
        if self.hello_seen and self.alive:
            self.out += self.telemetry.encode()
        data, self.out = self.out[:n], self.out[n:]
        return data

    def close(self):
        self.closed = True


def make_link(boards, ident, port='auto', **kw):
    opened = []

    def opener(path, baud):
        if path not in boards:
            raise OSError('no such port %s' % path)
        opened.append(path)
        board = boards[path]
        board.closed = False
        board.hello_seen = False
        board.out = b''
        return board

    link = SerialLink(port, 115200, ident, opener=opener, port_lister=lambda: list(boards),
                      handshake_timeout=0.5, retry_period=0.05, **kw)
    return link, opened


def wait_for(predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def drain(link):
    items = []
    while True:
        try:
            items.append(link.rx.get_nowait()[1])
        except queue.Empty:
            return items


def test_auto_finds_the_right_board_among_several():
    boards = {'/dev/a': FakeBoard('ESP32_MECHANISM'), '/dev/b': FakeBoard('ESP32_ROVER')}
    link, _ = make_link(boards, 'ESP32_ROVER')
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        assert link.port == '/dev/b' and link.board_name == 'ESP32_ROVER'
        assert boards['/dev/a'].closed                       # the wrong board was let go
        assert wait_for(lambda: 'ENC,1,0,0,0,0' in drain(link) or link.rx.qsize() > 0)
        assert link.send('DRIVE,1,0,0') is True
        assert 'DRIVE,1,0,0\n' in boards['/dev/b'].written
    finally:
        link.close()


def test_fixed_port_with_the_wrong_board_is_refused():
    boards = {'/dev/a': FakeBoard('ESP32_MECHANISM')}
    link, _ = make_link(boards, 'ESP32_ROVER', port='/dev/a')
    link.start()
    try:
        assert not wait_for(lambda: link.connected, timeout=1.0)
        assert 'ESP32_MECHANISM' in link.last_error and 'ESP32_ROVER' in link.last_error
        assert 'is ESP32_MECHANISM, not ESP32_ROVER' in link.last_error
        assert link.send('STOP,1') is False
    finally:
        link.close()


def test_silent_port_does_not_connect_and_reports_why():
    boards = {'/dev/a': FakeBoard('ESP32_ROVER', alive=False)}
    link, _ = make_link(boards, 'ESP32_ROVER')
    link.start()
    try:
        assert not wait_for(lambda: link.connected, timeout=1.0)
        assert 'no HELLO_ACK' in link.last_error
    finally:
        link.close()


def test_unplug_is_detected_and_reconnect_works():
    first = FakeBoard('ESP32_ROVER')
    boards = {'/dev/a': first}
    link, _ = make_link(boards, 'ESP32_ROVER')
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        assert CONNECTED in drain(link)
        first.closed = True                                   # cable pulled: reads now fail ...
        boards.pop('/dev/a')                                  # ... and the device node is gone
        assert wait_for(lambda: not link.connected)
        assert 'read failed' in link.drop_reason
        assert link.send('STOP,1') is False
        boards['/dev/a'] = FakeBoard('ESP32_ROVER')           # plugged back in
        assert wait_for(lambda: link.connected)
        assert link.connect_count == 2
        assert DISCONNECTED in drain(link)
    finally:
        link.close()


def test_a_board_that_stops_talking_is_dropped():
    board = FakeBoard('ESP32_ROVER')
    link, _ = make_link({'/dev/a': board}, 'ESP32_ROVER', silence_timeout=0.3)
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        board.alive = False                                   # firmware hangs: no more bytes
        assert wait_for(lambda: not link.connected, timeout=3.0)
        assert 'silent' in link.drop_reason
    finally:
        link.close()


def test_no_ports_at_all():
    link, _ = make_link({}, 'ESP32_ROVER')
    link.start()
    try:
        assert wait_for(lambda: link.last_error == 'no serial ports found', timeout=1.0)
        assert not link.connected
    finally:
        link.close()
