import unittest

from autonomy.ai.discovery import _hosts_from_system, candidates, find_ollama


class DiscoveryTests(unittest.TestCase):
    def test_candidate_order_and_no_duplicates(self):
        ai = {"url": "http://127.0.0.1:11434/", "discovery": {"hosts": ["10.0.0.5", "http://x:1"], "port": 11434, "auto": True}}
        c = candidates(ai, env={"OLLAMA_HOST_URL": "http://127.0.0.1:11434"}, system_hosts=["172.20.0.1", "10.0.0.5"])
        self.assertEqual(c, ["http://127.0.0.1:11434", "http://10.0.0.5:11434", "http://x:1", "http://172.20.0.1:11434"])

    def test_auto_off_uses_no_system_hosts(self):
        c = candidates({"url": "http://a:1", "discovery": {"auto": False}}, env={}, system_hosts=["1.2.3.4"])
        self.assertEqual(c, ["http://a:1"])

    def test_first_answering_server_with_the_model(self):
        def fetch(u, t):
            if "a" in u:
                raise OSError("down")
            if "b" in u:
                return {"models": [{"name": "other:1b"}]}
            return {"models": [{"name": "qwen2.5vl:3b"}]}
        ai = {"url": "http://a:1", "discovery": {"hosts": ["http://b:1", "http://c:1"], "auto": False}}
        url, why = find_ollama(ai, "qwen2.5vl:3b", fetch=fetch, env={})
        self.assertEqual(url, "http://c:1")

    def test_nothing_found_says_what_was_tried(self):
        def fetch(u, t):
            raise OSError("down")
        url, why = find_ollama({"url": "http://a:1", "discovery": {"auto": False}}, "m", fetch=fetch, env={})
        self.assertIsNone(url)
        self.assertIn("http://a:1: OSError", why)

    def test_system_files_missing_is_empty(self):
        def read(p):
            raise FileNotFoundError(p)
        self.assertEqual(_hosts_from_system(read), [])

    def test_parses_resolv_and_route(self):
        files = {"/etc/resolv.conf": "nameserver 172.30.0.1\n", "/proc/net/route": "Iface Destination Gateway\neth0 00000000 0100A8C0 0003\n"}
        self.assertEqual(_hosts_from_system(files.__getitem__), ["172.30.0.1", "192.168.0.1"])


if __name__ == "__main__":
    unittest.main()
