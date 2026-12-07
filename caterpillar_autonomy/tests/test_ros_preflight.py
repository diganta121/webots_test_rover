"""ros/preflight.py: the pure checks (the live ROS part needs a ROS machine)."""
import unittest

from ros import messages as M
from ros import preflight as P

OSR_2404 = 'PRETTY_NAME="Ubuntu 24.04.1 LTS"\nNAME="Ubuntu"\nVERSION_ID="24.04"\nID=ubuntu\n# c\n'


class StaticChecks(unittest.TestCase):
    def setUp(self):
        self.cfg = M.load_ros_config()

    def test_parse_os_release(self):
        d = P.parse_os_release(OSR_2404)
        self.assertEqual((d["ID"], d["VERSION_ID"]), ("ubuntu", "24.04"))

    def test_os_matches_distro(self):
        osr = P.parse_os_release(OSR_2404)
        self.assertEqual(P.check_os(osr, "jazzy")[0], P.PASS)
        self.assertEqual(P.check_os(osr, "humble")[0], P.FAIL)
        self.assertEqual(P.check_os(dict(ID="debian", VERSION_ID="12"), "jazzy")[0], P.FAIL)

    def test_ros_distro(self):
        self.assertEqual(P.check_ros_distro({"ROS_DISTRO": "jazzy"}, "jazzy")[0], P.PASS)
        self.assertEqual(P.check_ros_distro({"ROS_DISTRO": "humble"}, "jazzy")[0], P.FAIL)
        self.assertEqual(P.check_ros_distro({}, "jazzy")[0], P.FAIL)

    def test_domain(self):
        want = str(self.cfg["domain_id"])
        self.assertEqual(P.check_domain({"ROS_DOMAIN_ID": want}, self.cfg)[0], P.PASS)
        self.assertEqual(P.check_domain({"ROS_DOMAIN_ID": "7"}, self.cfg)[0], P.WARN)
        self.assertEqual(P.check_domain({}, self.cfg)[0], P.WARN)

    def test_serial_and_dialout(self):
        ok = P.check_serial(["/dev/ttyUSB0"], {"dialout"})
        self.assertEqual([c[0] for c in ok], [P.PASS, P.PASS])
        bad = P.check_serial([], set())
        self.assertEqual([c[0] for c in bad], [P.WARN, P.FAIL])

    def test_telemetry_checks(self):
        tel = dict(stage=5, mission="STOPPED", seq=3, guard=dict(link_ok=False, estop_latched=True), tx_kbps=3500.0, problems=["no lidar"])
        res = {(s, n) for s, n, _ in P.check_telemetry(tel, self.cfg)}
        self.assertIn((P.WARN, "heartbeat"), res)
        self.assertIn((P.WARN, "estop"), res)
        self.assertIn((P.WARN, "bandwidth"), res)              # 3500 of 4000 is over 80 %
        self.assertIn((P.WARN, "problem"), res)

    def test_healthy_telemetry(self):
        tel = dict(stage=5, mission="STOPPED", seq=3, guard=dict(link_ok=True), tx_kbps=300.0)
        self.assertTrue(all(s == P.PASS for s, _, _ in P.check_telemetry(tel, self.cfg)))

    def test_main_static_only_returns_a_code_without_ros(self):
        rc = P.main(["--no-live"])                              # on Windows /etc/os-release is missing: WARN, ROS_DISTRO unset: FAIL
        self.assertIn(rc, (0, 1))


if __name__ == "__main__":
    unittest.main()
