"""read_dimensions.py を、寸法のずれた偽のコントローラ（127.0.0.1）を相手に確かめる。"""

import json
import math
import re
import socket
import sys
import tempfile
import threading
import unittest
import unittest.mock
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
import read_dimensions as rd  # noqa: E402

TRUE = [dict(row) for row in rd.NOMINAL]
for joint, key, change in ((4, "theta_deg", -0.4), (3, "d_mm", -1.7), (1, "a_mm", 0.35), (2, "beta_deg", 0.08),
                           (0, "alpha_deg", -0.05), (5, "d_mm", 0.6)):
    TRUE[joint][key] += change


def said(pose):
    """手先の行列を、コントローラの書き方（x y z rx ry rz）で。"""
    ry = math.degrees(math.atan2(-pose[2][0], math.hypot(pose[0][0], pose[1][0])))
    rx, rz = (math.degrees(math.atan2(*v)) for v in ((pose[2][1], pose[2][2]), (pose[1][0], pose[0][0])))
    return ",".join(f"{v:.6f}" for v in (pose[0][3], pose[1][3], pose[2][3], rx, ry, rz))


class Fake:
    """1つのクライアントに答える。heard に、届いた文を残す。"""

    def __init__(self, answer=None, greets=None, rows=TRUE, flange=None):
        self.heard, self._answer, self._greets = [], answer, greets
        self._rows, self._flange = rows, flange or rd.turn(2, 0.0)
        self._listener = socket.create_server(("127.0.0.1", 0))
        self.port = self._listener.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    def close(self):
        self._listener.close()

    def _serve(self):
        try:
            client, _ = self._listener.accept()
        except OSError:
            return
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with client, client.makefile("r", encoding="ascii") as lines:
            if self._greets:
                client.sendall(self._greets)
                return
            for line in lines:
                self.heard.append(line.strip())
                reply = self._answer(line) if self._answer else self._positive_kin(line)
                half = len(reply) // 2  # 答えは分かれて届くことがある
                client.sendall(reply[:half].encode())
                client.sendall(reply[half:].encode())

    def _positive_kin(self, line):
        q = [float(v) for v in re.match(r"PositiveKin\(([^u]*),user", line)[1].split(",")]
        if abs(q[0]) > 140:  # 断る姿勢もある
            return f"-1,{{}},{line.strip()};"
        return f"0,{{{said(rd.forward(self._rows, q, self._flange))}}},{line.strip()};"


class ReadDimensions(unittest.TestCase):
    def run_tool(self, fake, out):
        self.addCleanup(fake.close)
        text, wrong = StringIO(), StringIO()
        with redirect_stdout(text), redirect_stderr(wrong):
            code = rd.main(["--host", "127.0.0.1", "--port", str(fake.port), "--out", str(out)])
        return code, text.getvalue(), wrong.getvalue()

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.out = Path(folder.name) / "new" / "dimensions.json"

    def test_the_nominal_rows_are_the_urdf(self):
        # 公式の URDF の各関節（xyz m, rpy）。公式から変えたのは、軸の向き（0 0 -1 を実機の 0 0 1）と、第6関節の 90 mm（88）
        joints = (((0, 0, .2234), (0, 0, 0)), ((0, 0, 0), (90, 90, 0)), ((-.21, 0, 0), (0, 0, 0)),
                  ((-.17, 0, .1175), (0, 0, -90)), ((0, -.12, 0), (90, 0, 0)), ((0, .088, 0), (-90, 0, 0)))
        q = (20, -35, 60, 15, -80, 130)
        pose = rd.turn(2, 0.0)
        for (xyz, (r, p, y)), angle in zip(joints, q, strict=True):
            origin = rd.mul(rd.mul(rd.turn(2, y), rd.turn(1, p)), rd.turn(0, r))
            for i in range(3):
                origin[i][3] = xyz[i] * 1000
            pose = rd.mul(rd.mul(pose, origin), rd.turn(2, angle))
        here = rd.forward(rd.NOMINAL, q, rd.turn(2, 0.0))
        for i in range(3):
            for j in range(4):
                self.assertAlmostEqual(here[i][j], pose[i][j], places=9)

    def test_the_dimensions_are_found_and_only_a_calculation_is_asked(self):
        fake = Fake(flange=rd.turn(2, 90))
        code, text, wrong = self.run_tool(fake, self.out)
        self.assertEqual((code, wrong), (0, ""))
        found = json.loads(self.out.read_text(encoding="utf-8"))
        for row, true in zip(found["controller"], TRUE, strict=True):
            for key in rd.KEYS:
                self.assertAlmostEqual(row[key], true[key], delta=2e-3)
        self.assertLess(found["check"]["max_mm"], 1e-3)
        self.assertGreater(found["tool_difference"]["max_mm"], 1)
        self.assertEqual(found["rotation_convention"], "euler_xyz_fixed")
        self.assertIn("腕は動きません", text)
        self.assertTrue(all(re.fullmatch(r"PositiveKin\([-\d.,]+,user=0,tool=0\)", h) for h in fake.heard))

    def test_the_file_before_is_kept(self):
        self.out.parent.mkdir()
        self.out.write_text("old", encoding="utf-8")
        self.assertEqual(self.run_tool(Fake(), self.out)[0], 0)
        kept = [p for p in self.out.parent.iterdir() if ".before-" in p.name]
        self.assertEqual([p.read_text(encoding="utf-8") for p in kept], ["old"])

    def test_a_file_that_cannot_be_written_leaves_the_one_before(self):
        self.out.parent.mkdir()
        self.out.write_text("old", encoding="utf-8")
        with unittest.mock.patch.object(rd.os, "fsync", side_effect=OSError("disk full")):
            code, _, wrong = self.run_tool(Fake(), self.out)
        self.assertEqual(code, 1)
        self.assertIn("保存できませんでした", wrong)
        self.assertEqual([p.name for p in self.out.parent.iterdir()], [self.out.name])
        self.assertEqual(self.out.read_text(encoding="utf-8"), "old")

    def test_what_goes_wrong_is_said_and_nothing_is_written(self):
        other = [dict(row, a_mm=row["a_mm"] * 1.4) for row in rd.NOMINAL]
        for fake, words in (
                (Fake(greets=b"Connection refused, IP:Port has been occupied\t"), "止めてから"),
                (Fake(answer=lambda _: "Control Mode Is Not Tcp"), "TCP/IP モード"),
                (Fake(answer=lambda line: f"-10000,{{}},{line.strip()};"), "知りません"),
                (Fake(answer=lambda line: f"-2,{{}},{line.strip()};"), "断りました"),
                (Fake(answer=lambda line: f"0,{{1,2,x,4,5,6}},{line.strip()};"), "6つの数でない"),
                (Fake(answer=lambda _: "0,{1,2,3,4,5,6},PositiveKin(1,2,3,4,5,6,user=0,tool=0);"), "違う答え"),
                (Fake(answer=lambda line: f"0,{{1,2,3,4,5,6}},{line.strip()};".replace("tool=0", "tool=1")),
                 "違う答え"),
                (Fake(answer=lambda _: "x" * 5000), "終わりません"),
                (Fake(rows=other), "30 mm")):
            with self.subTest(words):
                code, _, wrong = self.run_tool(fake, self.out)
                self.assertEqual(code, 1)
                self.assertIn(words, wrong)
                self.assertFalse(self.out.exists())

    def test_a_controller_that_does_not_reckon_by_dh_is_not_believed(self):
        def bent(line):
            q = [float(v) for v in re.match(r"PositiveKin\(([^u]*),user", line)[1].split(",")]
            pose = rd.forward(rd.NOMINAL, q, rd.turn(2, 0.0))
            pose[2][3] -= 2 * math.sin(math.radians(3 * q[1]))
            return f"0,{{{said(pose)}}},{line.strip()};"
        code, _, wrong = self.run_tool(Fake(answer=bent), self.out)
        self.assertEqual(code, 1)
        self.assertIn("DH の形ではない", wrong)

    def test_one_odd_answer_among_many_is_noticed(self):
        fake = Fake()
        plain, count = fake._positive_kin, [0]

        def once(line):
            reply = plain(line)
            if reply.startswith("0,"):
                count[0] += 1
                if count[0] == 1:
                    x, y, z, rest = reply[3:].split(",", 3)
                    reply = f"0,{{{x},{y},{float(z) + 0.5},{rest}"
            return reply
        fake._answer = once
        code, _, wrong = self.run_tool(fake, self.out)
        self.assertEqual(code, 1)
        self.assertIn("おかしい答え", wrong)
        self.assertFalse(self.out.exists())

    def test_the_address_is_read_from_the_hardware_file(self):
        path = self.out.parent.parent / "hardware.yaml"
        path.write_text("# robot_ip: 1.2.3.4\nnova2s:\n  robot_ip: 10.0.0.9  # x\n", encoding="utf-8")
        self.assertEqual(rd.address_in(path), ("10.0.0.9", None))
        path.write_text("robot_ip: 10.0.0.9\ndashboard_port: 30000\n", encoding="utf-8")
        self.assertEqual(rd.address_in(path), ("10.0.0.9", 30000))
        for text in ("nothing: 1\n", "robot_ip: 10.0.0.9\ndashboard_port: \"30000\"\n",
                     "a:\n  robot_ip: 10.0.0.8\nhardware:\n  robot_ip: 10.0.0.9\n"):
            path.write_text(text, encoding="utf-8")
            with self.assertRaises(rd.Problem):
                rd.address_in(path)


if __name__ == "__main__":
    unittest.main()
