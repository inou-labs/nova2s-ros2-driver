# nova2s-ros2-driver

Dobot Nova 2s の ROS 2（Jazzy・Humble）ドライバ。

2026-12-20 に `nova2s-ros2` から名前を変えた（ドライバのリポジトリの名前の最後に `-driver` を付ける、ユーザー依頼。GitHub は前の名前を転送する）。

- [`nova2s_driver`](nova2s_driver/README.md)：ros2_control のハードウェアインタフェース（`nova2s_driver/Nova2sSystem`）。
  29999 に `ServoJ` を周期ごとに送り、30004 の 8 ms のパケットから状態を読む。
  電源・アラーム解除・IO・安全状態は、同じ 29999 を分け合う別のコンポーネント（`Nova2sDashboard`）が GPIO で受ける。
- [`nova2s_controllers`](nova2s_controllers/README.md)：ダッシュボードの GPIO をサービスと
  `~/safety_state` にするコントローラ（`DashboardController`）。
- [`nova2s_msgs`](nova2s_msgs)：そのメッセージとサービス。
- 設計：[`docs/nova2s-driver-design.md`](docs/nova2s-driver-design.md)
- 規約：[AGENTS.md](AGENTS.md)

`inou-powder-grinding-ros2` の `grinding_nova2s_driver` を 2026-12-16 に履歴ごと移し、名前を変えた（Nova 2s 一般のドライバなので、名前に inou を付けない）。
使う側（粉砕の `grinding_robot_description`・`grinding_robot_bringup`、Inou Robot Studio の ROS 2 側）は
このリポジトリを `.repos` で取り込む。

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽のコントローラを相手にしたときの振る舞いだけ。

## この腕の寸法（DH）を求める

公式の URDF は理論値で、コントローラは1台ごとに校正した寸法で計算する。その寸法を直接読む指令は無いので、
`tools/read_dimensions.py` が `PositiveKin`（関節角から手先の位置を計算するだけの指令）に決まった 80 姿勢を訊き、
答えに合う DH を求める。**腕は動かない。**

```bash
# ロボットの ROS（腕のサービス）を止めてから。29999 はクライアントを1つしか受けない
python3 tools/read_dimensions.py --hardware-file ~/.local/state/inou-robot-studio-ros2/nova2s_hardware.yaml
```

- 60 姿勢で求め、残りの 20 姿勢も含めて全部が 0.1 mm・0.02° 以内に合わなければ、何も書かずに終わる。
- 答えは `~/.config/inou/nova2s-dimensions.json`（形は `inou-arm-dimensions/1`、長さ mm・角度 °、訊いた姿勢と答えも残す）。前のファイルは
  `.before-<時刻>` に残す。**URDF も設定も書き換えない。** Robot Studio の画面（ⓘ）は、このファイルを見せるだけ。
- 第2〜4軸はほぼ平行なので、`d` は第4関節の1つにまとめ、平行からの外れを `beta`（y まわり）で表す。
- 分かるのは、コントローラが信じている寸法。実物がそれともずれていれば（零点など）、ここには出ない。
- 個体の番号を読む指令は見つからないので、**どの1台の値かは確かめられない**。訊いたアドレスと日時を残す。腕を替えたら、求め直す。
- `user=0` はベース、`tool=0` は何も付けないフランジとする（公式の説明の初期値。指令で書き換えられるのは 1〜50 だけ）。もしずれていれば、
  その分も値に混ざり（おもに第1・第6関節の行。ほかの行にも少し）、腕の寸法とは見分けられない。
- 実機では未確認（2026-12-31）。確かめたのは、寸法をずらした偽のコントローラに対してだけ。

## テスト（機械なし）

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test && colcon test-result --verbose
python3 -m unittest discover -s tools/test
tools/check-dashboard-services.sh "$PWD"   # ネットワークの無いコンテナで。CI は tools/ci-dashboard-e2e.sh <distro>
```
