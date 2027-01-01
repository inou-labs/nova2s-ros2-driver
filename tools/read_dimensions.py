#!/usr/bin/env python3
"""この Nova 2s のコントローラが持つ寸法（DH パラメータ）を、計算だけを頼んで求める。**腕は動かない。**

  python3 tools/read_dimensions.py --hardware-file ~/.local/state/inou-robot-studio-ros2/nova2s_hardware.yaml

公式の URDF は理論値で、コントローラは1台ごとに校正した寸法で計算する（Dobot-Arm/DOBOT_6Axis_ROS2_V4 の
verify_dh.py と README）。寸法そのものを読む指令は無いので、決まった関節角を PositiveKin（順運動学の計算）に渡し、
答えの手先の位置に合う寸法を最小二乗で求める。求めるのに使わなかった姿勢でも合うかを確かめてから書く。

- 送る文は PositiveKin(…,user=0,tool=0) だけ。
- 29999 はクライアントを1つしか受けない。**ロボットの ROS（腕のサービス）を止めてから**使う。
- 標準ライブラリだけで動く。
"""

import argparse
import fcntl
import hashlib
import json
import math
import os
import random
import re
import socket
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

SCHEMA = "inou-arm-dimensions/1"
ROBOT = "dobot/Nova2S"
KEYS = ("theta_deg", "d_mm", "a_mm", "alpha_deg", "beta_deg")
# Robot Studio の URDF（公式の nova2s_robot.urdf）の関節の位置を、標準の DH にしたもの。手先は Link6。
# 第6関節の d だけは、公式の 90 でなく 88：3台のコントローラがどれも 88 で計算していた（2027-01-01）
# 軸の向きだけは、公式の 0 0 -1 でなく、実機の回る向き 0 0 1（角度はコントローラの値と同じ）
NOMINAL = [dict(zip(KEYS, row, strict=True)) for row in (
    (0.0, 223.4, 0.0, 90.0, 0.0),
    (-90.0, 0.0, -210.0, 0.0, 0.0),
    (0.0, 0.0, -170.0, 0.0, 0.0),
    (-90.0, 117.5, 0.0, 90.0, 0.0),
    (0.0, 120.0, 0.0, -90.0, 0.0),
    (0.0, 88.0, 0.0, 0.0, 0.0))]
# 第2〜4軸はほぼ平行なので、d は第4関節の1つにまとめ、平行からの外れは beta（y まわり）で表す
FREE = [(i, key) for i in range(6) for key in KEYS
        if not (key == "d_mm" and i in (1, 2)) and not (key == "beta_deg" and i not in (1, 2))]
RANGE_DEG = (150, 100, 130, 150, 150, 170)
FIT, CHECK = 60, 20
ROTATION_MM = 200.0  # 向きの差 1 rad を、この長さの位置の差と同じに扱う
FAR_MM, FAR_DEG = 30.0, 5.0  # 理論値とこれより違えば、寸法の違いではない（座標系か機種が違う）
GOOD_MM, GOOD_DEG = 0.1, 0.02  # 求めた寸法での外れの上限（求めるのに使った姿勢も、使わなかった姿勢も）
REPLY_S, REPLY_MOST = 3.0, 4096  # 1つの答えを待つ長さと、文字数の上限


class Problem(Exception):
    """人に見せる理由。"""


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def turn(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    i, j = (axis + 1) % 3, (axis + 2) % 3
    m = [[float(r == k) for k in range(4)] for r in range(4)]
    m[i][i], m[i][j], m[j][i], m[j][j] = c, -s, s, c
    return m


def shift(x=0.0, z=0.0):
    m = [[float(r == k) for k in range(4)] for r in range(4)]
    m[0][3], m[2][3] = x, z
    return m


def after_joint(row):
    """関節の回転の後の、動かない部分。"""
    m = mul(shift(row["a_mm"], row["d_mm"]), turn(0, row["alpha_deg"]))
    return mul(m, turn(1, row["beta_deg"])) if row["beta_deg"] else m


def forward(rows, joints_deg, flange):
    pose = turn(2, 0.0)
    for row, q in zip(rows, joints_deg, strict=True):
        pose = mul(mul(pose, turn(2, q + row["theta_deg"])), after_joint(row))
    return mul(pose, flange)


def from_controller(values, convention):
    x, y, z, rx, ry, rz = values
    if convention == "euler_xyz_fixed":
        m = mul(mul(turn(2, rz), turn(1, ry)), turn(0, rx))
    else:
        size = math.radians(math.sqrt(rx * rx + ry * ry + rz * rz))
        m = turn(2, 0.0)
        if size > 1e-12:
            k = [math.radians(v) / size for v in (rx, ry, rz)]
            c, s = math.cos(size), math.sin(size)
            cross = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]
            for i in range(3):
                for j in range(3):
                    m[i][j] = c * (i == j) + s * cross[i][j] + (1 - c) * k[i] * k[j]
    m[0][3], m[1][3], m[2][3] = x, y, z
    return m


def apart(a, b):
    """（位置の差 mm ×3、向きの差 rad ×3）。向きは小さい差のときだけ正しい。"""
    r = [[sum(a[i][k] * b[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    return ([a[i][3] - b[i][3] for i in range(3)],
            [(r[2][1] - r[1][2]) / 2, (r[0][2] - r[2][0]) / 2, (r[1][0] - r[0][1]) / 2])


def angle_deg(a, b):
    trace = sum(a[i][k] * b[i][k] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1) / 2))))


def off(rows, flange, samples):
    """姿勢ごとの（位置の外れ mm、向きの外れ °）。"""
    found = []
    for q, pose in samples:
        here = forward(rows, q, flange)
        move, _ = apart(here, pose)
        found.append((math.hypot(*move), angle_deg(here, pose)))
    return found


def worst(found):
    return max(p for p, _ in found), max(a for _, a in found)


def solve_linear(a, b):
    n = len(b)
    m = [[*row, v] for row, v in zip(a, b, strict=True)]
    for i in range(n):
        best = max(range(i, n), key=lambda r: abs(m[r][i]))
        m[i], m[best] = m[best], m[i]
        if abs(m[i][i]) < 1e-12:
            raise Problem("寸法が1つに決まりません（姿勢の散らばりが足りません）")
        for r in range(i + 1, n):
            f = m[r][i] / m[i][i]
            for c in range(i, n + 1):
                m[r][c] -= f * m[i][c]
    x = [0.0] * n
    for i in reversed(range(n)):
        x[i] = (m[i][n] - sum(m[i][c] * x[c] for c in range(i + 1, n))) / m[i][i]
    return x


def fit(samples, flange):
    rows = [dict(row) for row in NOMINAL]
    step = {"theta_deg": 1e-3, "alpha_deg": 1e-3, "beta_deg": 1e-3, "d_mm": 1e-2, "a_mm": 1e-2}

    def left():
        out = []
        for q, pose in samples:
            move, rotate = apart(forward(rows, q, flange), pose)
            out += [*move, *(v * ROTATION_MM for v in rotate)]
        return out

    for _ in range(15):
        now, columns = left(), []
        for i, key in FREE:
            was = rows[i][key]
            rows[i][key] = was + step[key]
            more = left()
            rows[i][key] = was - step[key]
            less = left()
            rows[i][key] = was
            columns.append([(m - n) / (2 * step[key]) for m, n in zip(more, less, strict=True)])
        normal = [[sum(x * y for x, y in zip(p, q, strict=True)) for q in columns] for p in columns]
        change = solve_linear(normal, [-sum(x * y for x, y in zip(p, now, strict=True)) for p in columns])
        for (i, key), v in zip(FREE, change, strict=True):
            rows[i][key] += v
        if max(abs(v) for v in change) < 1e-7:
            return rows
    raise Problem("寸法の計算が収束しませんでした")


def understand(raw):
    """角度の書き方（オイラー角か回転ベクトルか）と、フランジの座標の向きを、理論値と見比べて決める。"""
    best = None
    for convention in ("euler_xyz_fixed", "rotation_vector"):
        samples = [(q, from_controller(v, convention)) for q, v in raw]
        here = [forward(NOMINAL, q, turn(2, 0.0)) for q, _ in raw]
        # Link6 から見たフランジの向き。90° 単位の付け方の違いだけを認める
        first = [[sum(here[0][k][i] * samples[0][1][k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        flange = [[*(float(round(v)) for v in row), 0.0] for row in first] + [[0.0, 0.0, 0.0, 1.0]]
        if any(sum(abs(v) for v in row[:3]) != 1 for row in flange[:3]):
            continue
        middle = sorted(a for _, a in off(NOMINAL, flange, samples))[len(samples) // 2]
        if best is None or middle < best[0]:
            best = (middle, convention, flange, samples)
    if best is None or worst(off(NOMINAL, best[2], best[3]))[1] > FAR_DEG:
        raise Problem("コントローラの答えの向きが、Nova 2s の理論値と合いません。"
                      "機種が違うか、角度の書き方が知らない形です")
    _, convention, flange, samples = best
    if worst(off(NOMINAL, flange, samples))[0] > FAR_MM:
        raise Problem("コントローラの答えの位置が、Nova 2s の理論値と 30 mm より違います。機種か座標系が違います")
    return convention, flange, samples


class Dashboard:
    def __init__(self, host, port, timeout_s=REPLY_S):
        try:
            self._socket = socket.create_connection((host, port), timeout=timeout_s)
        except OSError as error:
            raise Problem(f"コントローラにつながりません（{error}）") from None
        self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._left = ""

    def close(self):
        self._socket.close()

    def positive_kin(self, joints_deg):
        """手先（フランジ）の x y z rx ry rz。計算だけで、腕は動かない。コントローラが断った姿勢は None。"""
        said = ",".join(f"{v:.6f}" for v in joints_deg)
        try:
            self._socket.sendall(f"PositiveKin({said},user=0,tool=0)\n".encode("ascii"))
        except OSError as error:
            raise Problem(f"送れませんでした（{error}）") from None
        reply = self._reply()
        found = re.match(r"\s*(-?\d+)\s*,\s*\{([^}]*)\}\s*,\s*PositiveKin\(([^)]*)\)\s*", reply, re.IGNORECASE)
        if not found:
            raise Problem(f"知らない形の答えです：{reply!r}")
        if int(found[1]) == -10000:
            raise Problem("このコントローラの版は PositiveKin を知りません（-10000）")
        if not self._same(found[3], joints_deg):  # 前の答えや、別の座標系の答えを使わない
            raise Problem(f"頼んだ計算と違う答えです：{reply!r}")
        if int(found[1]) != 0:
            return None
        try:
            values = [float(v) for v in found[2].split(",")]
        except ValueError:
            values = []
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            raise Problem(f"6つの数でない答えです：{reply!r}")
        return values

    @staticmethod
    def _same(echo, joints_deg):
        said = [part.strip().lower().replace(" ", "") for part in echo.split(",")]
        try:
            same = all(abs(float(a) - b) < 1e-3 for a, b in zip(said[:6], joints_deg, strict=True))
        except ValueError:
            return False
        return same and sorted(said[6:]) == ["tool=0", "user=0"]

    def _reply(self):
        until = time.monotonic() + REPLY_S
        while ";" not in self._left:
            if time.monotonic() > until or len(self._left) > REPLY_MOST:
                raise Problem(f"コントローラの答えが終わりません（届いた文字：{self._left[:80]!r}…）")
            try:
                got = self._socket.recv(4096)
            except socket.timeout:
                raise self._unfinished("コントローラが答えません") from None
            except OSError as error:
                raise self._unfinished(f"通信が切れました（{error}）") from None
            if not got:
                raise self._unfinished("コントローラが接続を閉じました")
            self._left += got.decode("ascii", "replace")
        reply, self._left = self._left.split(";", 1)
        return reply

    def _unfinished(self, what):
        """; で終わらない答え。言い終わったと分かってから読む。"""
        said = self._left.strip().lower()
        if "port has been occupied" in said:
            return Problem("ほかのプログラムがコントローラにつながっています。"
                           "ロボットの ROS（腕のサービス）を止めてから、もう一度実行してください")
        if said == "control mode is not tcp":
            return Problem("コントローラが TCP/IP 制御モードではありません。"
                           "ペンダントで TCP/IP モードにしてから、もう一度実行してください")
        return Problem(f"{what}（届いた文字：{self._left!r}）")


def ask(dashboard, count, say=lambda _: None):
    """決まった乱数の姿勢（いつも同じ）。断られた姿勢は飛ばす。"""
    pick, raw, refused = random.Random(20261231), [], 0
    while len(raw) < count:
        q = [round(pick.uniform(-r, r), 3) for r in RANGE_DEG]
        values = dashboard.positive_kin(q)
        if values is None:
            refused += 1
            if refused > count:
                raise Problem("コントローラが、ほとんどの姿勢の計算を断りました（アラームが出ていないか見てください）")
            continue
        raw.append((q, values))
        say(len(raw))
    return raw


def measure(raw, address=""):
    convention, flange, samples = understand(raw)
    rows = fit(samples[:FIT], flange)
    checked = worst(off(rows, flange, samples[FIT:]))
    fitted = worst(off(rows, flange, samples[:FIT]))  # 1つだけおかしい答えも、ここで分かる
    far = max(checked[0], fitted[0]), max(checked[1], fitted[1])
    if far[0] > GOOD_MM or far[1] > GOOD_DEG:
        raise Problem(f"求めた寸法が、答えと合いません（最大 {far[0]:.3f} mm・{far[1]:.4f}°）。"
                      "コントローラの計算が DH の形ではないか、おかしい答えが混ざっています。何も書いていません")
    nominal = off(NOMINAL, flange, samples)
    middle = sorted(p for p, _ in nominal)[len(nominal) // 2]
    return {
        "schema": SCHEMA, "robot": ROBOT, "source": "controller PositiveKin",
        "measured_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "controller_address": address,  # 個体の番号を読む指令は無い。どの1台かは、これと日時で見分ける
        "assumes": "user=0 is the base and tool=0 is the bare flange. Were either off, that would be in "
                   "the rows as well (most of it in joints 1 and 6), and nothing here could tell it from the arm's own",
        "program": {"sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), "fit_poses": FIT,
                    "rotation_mm_per_rad": ROTATION_MM, "accepted_mm": GOOD_MM, "accepted_deg": GOOD_DEG},
        "order": "Rz(theta + q) Tz(d) Tx(a) Rx(alpha) Ry(beta)",
        "nominal": NOMINAL,
        "controller": [{k: round(v, 5) for k, v in row.items()} for row in rows],
        "tool_difference": {"median_mm": round(middle, 3), "max_mm": round(worst(nominal)[0], 3),
                            "max_deg": round(worst(nominal)[1], 4)},
        "fit": {"poses": FIT, "max_mm": round(fitted[0], 4), "max_deg": round(fitted[1], 5)},
        "check": {"poses": len(samples) - FIT, "max_mm": round(checked[0], 4), "max_deg": round(checked[1], 5)},
        "rotation_convention": convention, "link6_to_flange": [row[:3] for row in flange[:3]],
        "samples": [{"joints_deg": q, "flange_mm_deg": v} for q, v in raw]}


def table(said):
    names = ("θ °", "d mm", "a mm", "α °", "β °")
    lines = ["関節  " + "".join(f"{n:>26}" for n in names)]
    for i, (was, now) in enumerate(zip(said["nominal"], said["controller"], strict=True), 1):
        lines.append(f"  {i}   " + "".join(f"{now[k]:>14.3f} ({now[k] - was[k]:+8.3f})" for k in KEYS))
    return "\n".join(lines)


def keep(path, said):
    """書き終えてから入れ替える。前の値は .before-<時刻> に残す（どこで失敗しても、前の値は path かそこにある）。"""
    part = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, prefix=path.name, suffix=".part",
                                         delete=False) as file:
            part = Path(file.name)
            file.write(json.dumps(said, ensure_ascii=False, indent=1) + "\n")
            file.flush()
            os.fsync(file.fileno())
        part.chmod(0o644)
        folder = os.open(path.parent, os.O_RDONLY)
        try:
            fcntl.flock(folder, fcntl.LOCK_EX)  # 残すことと入れ替えることの間に、ほかの保存を入れない
            if path.exists():
                at = f"{time.strftime('%Y%m%d-%H%M%S')}-{time.time_ns() % 10**9}"
                os.link(path, path.with_name(f"{path.name}.before-{at}"))
            part.replace(path)
        finally:
            os.close(folder)
    except OSError as error:
        if part is not None:
            part.unlink(missing_ok=True)
        raise Problem(f"保存できませんでした（{error}）。前のファイルはそのままです") from None


def address_in(path):
    """（アドレス、ポート）。ポートは、書いてなければ None。"""
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        raise Problem(f"設定のファイルを読めません（{error}）") from None
    hosts = re.findall(r"^\s*robot_ip:\s*[\"']?([\w.:-]+)", text, re.MULTILINE)
    ports = re.findall(r"^\s*dashboard_port:\s*(.*?)\s*(?:#.*)?$", text, re.MULTILINE)
    if len(ports) > 1 or not all(re.fullmatch(r"\d+", p) for p in ports):
        raise Problem(f"{path} の dashboard_port を読めません（{ports}）。--host と --port で渡してください")
    if len(hosts) != 1:  # YAML の節は見分けないので、迷う書き方なら使わない
        raise Problem(f"{path} の robot_ip が1つに決まりません（{len(hosts)} 個）。--host で渡してください")
    return hosts[0], int(ports[0]) if ports else None


def main(argv=None):
    parser = argparse.ArgumentParser(description="Nova 2s のコントローラが持つ寸法（DH）を求める。腕は動かない。")
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument("--hardware-file", type=Path, help="robot_ip を書いた nova2s_hardware.yaml")
    where.add_argument("--host", help="コントローラのアドレス")
    parser.add_argument("--port", type=int, help="既定は、設定のファイルの dashboard_port か 29999")
    parser.add_argument("--out", type=Path, default=Path.home() / ".config/inou/nova2s-dimensions.json")
    args = parser.parse_args(argv)
    dashboard = None
    try:
        host, port = (args.host, None) if args.host else address_in(args.hardware_file)
        port = args.port or port or 29999
        dashboard = Dashboard(host, port)
        print("コントローラに計算だけを頼みます。腕は動きません。")
        raw = ask(dashboard, FIT + CHECK, lambda n: print(f"\r{n}/{FIT + CHECK}", end="", flush=True))
        print("\n寸法を計算しています…")
        said = measure(raw, f"{host}:{port}")
        keep(args.out, said)
    except Problem as problem:
        print(f"\n求められませんでした：{problem}", file=sys.stderr)
        return 1
    finally:
        if dashboard:
            dashboard.close()
    print("コントローラの寸法（かっこは理論値との差）")
    print(table(said))
    print("ベースかフランジの座標の取り方に違いがあれば、それも混ざります（おもに第1・第6関節の行）。")
    d, c = said["tool_difference"], said["check"]
    print(f"手先の違い（理論値で計算したとき）：中央 {d['median_mm']} mm・最大 {d['max_mm']} mm・最大 {d['max_deg']}°")
    print(f"求めるのに使わなかった {c['poses']} 姿勢での外れ：最大 {c['max_mm']} mm・{c['max_deg']}°")
    print(f"保存しました：{args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
