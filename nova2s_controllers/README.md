# nova2s_controllers

`nova2s_driver/Nova2sDashboard`（ダッシュボードのハードウェアコンポーネント）の GPIO を、ROS の
サービスとトピックにするコントローラ。

- プラグイン：`nova2s_controllers/DashboardController`
- メッセージとサービス：[`nova2s_msgs`](../nova2s_msgs)

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽のコントローラを相手にしたときの振る舞いだけ
> （`tools/check-dashboard-services.sh`）。

## 名前

コントローラの名前は `*_controller` で終える（例：`nova2s_dashboard_controller`）。ほかの名前は configure で断る。
`inou-robot-studio-ros2` の SROS2 の既定の enclave は `rq/*_controller/*Request` を拒むので、名前がそうなっていれば
このサービスを呼べるのは監督ノードだけになる。同じ controller manager に別のコントローラを読み込んで GPIO に書く
経路は、まだ塞いでいない（設計書 §4 (g) の残存リスク。段階2で塞ぐ）。

## パラメータ（既定値なし）

| 名前 | 意味 |
|---|---|
| `dashboard` | ダッシュボードのハードウェアの名前（`<ros2_control name>`）。GPIO の接頭辞 |
| `answer_timeout_s` | 1つの要求の答えを待つ時間。(0, 60]。ハードウェアの `power_timeout_ms` の2倍に余裕を足した値にする（応答と見張り）。`~/request_control` を使うなら、`connect_timeout_ms` の2倍と `power_timeout_ms` の2倍の和に余裕を足した値以上（2つの接続と探り・応答・後の探り。ハードウェアはこの和を締め切りにし、残りが足りなければ送らない） |
| `safety_state_rate_hz` | `~/safety_state` を出す頻度。(0, 100] |

## サービス

すべて `nova2s_msgs/msg/DashboardResult`（`code`・`meaning`・`value`・`error_id`）で答える。

| サービス | 型 | すること |
|---|---|---|
| `~/enable` | `Power` | `EnableRobot()`。DISABLED（4）からだけ。アラームなし・静止のとき |
| `~/disable` | `Power` | `DisableRobot()`。ENABLE（5）からだけ。アラームなし・静止のとき |
| `~/clear_error` | `Power` | `ClearError()`。アラーム中・静止のときだけ。有効化はしない |
| `~/request_control` | `Power` | `RequestControl()`。POWER_OFF（3）か DISABLED（4）からだけ。新しい接続の `RobotMode()` が答えたら済み |
| `~/start_drag` | `Power` | `StartDrag()`。ENABLE（5）・静止から。BACKDRIVE（6）を読んだら済み |
| `~/stop_drag` | `Power` | `StopDrag()`。BACKDRIVE（6）から。ENABLE（5）を読んだら済み |
| `~/set_output` | `SetOutput` | デジタル出力を設定し、読み戻す。腕が静止のとき |
| `~/read_output` | `ReadSignal` | デジタル出力を読む（`value` が 0 か 1） |
| `~/read_input` | `ReadSignal` | デジタル入力を読む（`value` が 0 か 1） |

- 腕のハードウェアが active（servo 中）の間は、読み（`~/read_input`・`~/read_output`）のほかは `ARM_SERVOING` で断る。
  電源・アラーム解除・出力は、腕を inactive にしてから。
  - 読みは、腕が静止していて腕の ServoJ が残っていないときだけ通る（ハードウェアの静止中の読みの規則、
    設計書 §4 (g2)）。動いている・送ったばかり・キューに残っているときは `ARM_SERVOING`。
  - 通った読みの応答を待つのは、腕の `reply_timeout_ms`（雛形で 40 ms）まで。その間、腕の ServoJ は待たされる。
- 要求は1つずつ。前の要求が終わる前の要求、ドライバが自分でアラーム番号を読んでいる間の要求は `BUSY` で断る（待たせない）。
- 答えが `answer_timeout_s` の内に来なければ `NOT_ANSWERED_BY_HARDWARE`。送られたかどうかは分からない。
- 電源の確かめが時間切れなら `NOT_REACHED`、解除してもアラームが残れば `STILL_IN_ALARM`。どちらも失敗と答えるだけ
  （2026-12-16 ユーザー決定）。

## トピック

`~/safety_state`（`nova2s_msgs/msg/SafetyState`）：30004 のモード・有効・動作中・アラーム・衝突と、
オフセット 1420 の安全状態（アクティブロー。0 は読めない、とする。**実機で未確認**）。

アラーム番号：`alarm_ids_known` が true のときだけ、`alarm_ids` に `GetErrorID()` の番号を応答の順で出す（制御器の分、
続いて各関節のサーボの分。重複も残す）。`alarm` が false なら、`alarm_ids_known` は false で `alarm_ids` は空。
ハードウェアの状態インタフェース（`alarm_ids_known`・`alarm_id_count`・`alarm_id_1`〜`alarm_id_32`）の値が欠けた・整数でない
ときも false にする。これらのインタフェースは `Nova2sDashboard` が記述に関わらず出すので、記述の `<gpio>` に書いていない
（番号を足す前の）記述でもこのコントローラは起動する（`nova2s_driver/README.md`）。番号の意味（Dobot のアラーム表）は使う側が引く。**実機の応答の形は未確認**（文書 V4 の形に合わせた）。

ツールと荷重（2026-12-24）：`tool_known` が true のときだけ、`tool_index`・`tool_position_mm`（フランジから）・
`tool_rotation_deg`（回転の順はベンダが公開していない）・`payload_mass_kg`・`payload_cog_mm` が、コントローラが使っている値を言う。
`fresh` が false か、ハードウェアの状態インタフェースのどれかが有限でない（番号が int8 でない）なら false で、ほかは 0。
表示だけで、このコントローラも使う側も、これで何も決めない。オフセットは**実機で未確認**（`docs/nova2s-driver-design.md` §4 (g3)）。
腕の故障の種類（2026-12-25）：`arm_fault_kind`（`ARM_FAULT_*`）・`arm_stop_unconfirmed` は、同じコントローラの腕のハードウェアが
最後に落ちた理由（`nova2s_driver/README.md`「故障の種類」）。`fresh` によらず出す。名前の無い数は `ARM_FAULT_OTHER`。監督ノードは
これが `ARM_FAULT_COMMUNICATION` のときだけ腕のハードウェアを自動で戻す。

欄を足したので `SafetyState` の型が変わった。購読する側（Studio の監督ノードなど）は、このメッセージ定義で建て直すこと（古い定義のままでは型が合わず受け取れない）。

## 端から端までの確かめ（機械なし）

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
docker run --network none ...   # ループバックしか無いところで
tools/check-dashboard-services.sh <ワークスペース>
```

偽のコントローラ（127.0.0.1）を相手に、`robot_state_publisher`・`ros2_control_node`・spawner を立てる。腕と
ダッシュボードの2つのハードウェアコンポーネントで、無効化・有効化・出力・入力・servo 中の拒否をサービスで確かめる。
CI でも走らせる。
