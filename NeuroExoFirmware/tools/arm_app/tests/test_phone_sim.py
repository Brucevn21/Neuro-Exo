import asyncio
import json
from pathlib import Path
import sys
import threading
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import phone_sim  # noqa: E402


class FakeLink(phone_sim.Link):
    def __init__(self):
        super().__init__(None)
        self.sent = []
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()

    async def send(self, command):
        self.sent.append(command)

    def show(self, line):
        self.shown = line


class PhoneSimWebTest(unittest.TestCase):
    def setUp(self):
        self.link = FakeLink()
        PhoneSimWebTest.port_offset = getattr(PhoneSimWebTest, "port_offset", 0) + 1
        self.port = 18790 + self.port_offset  # each test starts its own server
        phone_sim.web_server(self.link, self.port)
        self.token = self.link.shown.split("#")[1].split()[0]

    def post(self, path, body, token=None):
        request = urllib.request.Request("http://127.0.0.1:%d%s" % (self.port, path), json.dumps(body).encode(),
                                         {"X-Token": token if token is not None else self.token})
        return urllib.request.urlopen(request, timeout=5).read().decode()

    def test_send_needs_token_and_forwards(self):
        with self.assertRaises(urllib.error.HTTPError):
            self.post("/send", {"command": "ARM_HOME"}, token="wrong")
        self.post("/send", {"command": "START_SEQUENCE"})
        self.assertEqual(self.link.sent, ["START_SEQUENCE"])

    def test_save_stays_in_session_folder(self):
        path = Path(self.post("/save", {"name": "../../evil.txt", "text": "x"}))
        try:
            self.assertEqual(path.parent.parent, phone_sim.HERE / "session_files")
            self.assertEqual(path.read_text(), "x")
        finally:
            path.unlink()
            path.parent.rmdir()

    def test_settings_command(self):
        command = phone_sim.settings_command(["Mode=Assistive"])
        self.assertTrue(command.startswith("SEND_SETTINGS:Random=20;"))
        self.assertIn(";Mode=Assistive;", command)


if __name__ == "__main__":
    unittest.main()
