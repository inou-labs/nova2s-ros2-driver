# nova2s_driver

Dobot Nova 2s の実機用 ros2_control ハードウェアインターフェース。同じコントローラに2つのコンポーネントを置く。

- **`nova2s_driver/Nova2sSystem`（腕）**
  - 指令は 29999 に `ServoJ` を周期ごとに送る。
  - 状態は 30004 の 8 ms のパケットから読む。
- **`nova2s_driver/Nova2sDashboard`（ダッシュボード）**
  - 有効化・無効化・アラーム解除・デジタル IO を GPIO のコマンドインタフェースで受ける。
  - 安全状態を 30004 から GPIO の状態インタフェースに出す。
  - アラーム中は、アラーム番号を `GetErrorID()` で読み、GPIO の状態インタフェースに出す。

設計・根拠・確かめ方は [`docs/nova2s-driver-design.md`](../docs/nova2s-driver-design.md) にある。

> **実機ではまだ一度も動かしていない。** 確かめたのは、`test/fake_nova2s.cpp` の偽のコントローラを
> 相手にしたときの振る舞いだけである。実機での最初の動作は人の承認ゲートにあたる。

## 29999 は2つのコンポーネントで1本

Nova 2s の 29999 は、クライアントを1つしか受けない。2本目には `IP:Port has been occupied` と言って閉じる。
移動・停止・電源・アラーム・IO はすべてこの1本に載る。

UR のドライバは、ダッシュボードを別のポートの別のクライアントにしている。Nova 2s ではそれができないので、
2つのコンポーネントは同じプロセスの中で1本の接続を共有する（`shared_link.hpp`）。

ダッシュボードを腕と別のコンポーネントにした理由：
- ros2_control では、inactive のハードウェアのコマンドインタフェースをコントローラが使えない。
- 電源は、腕が inactive の間に入れる。手順は「有効化 → 腕を activate → 動かす」になる。

DobotStudio Pro、Inou Robot Studio の `nova2s` アダプタ、Dobot の ROS ドライバは閉じておく。

## 送るもの・送らないもの

- 腕（`Nova2sSystem`）は、`EnableRobot()`・`DisableRobot()`・`ClearError()`・`RequestControl()` をどの経路からも送らない。
  動かせない状態（無効・アラーム・動作中）なら activate を断るだけ。
- ダッシュボードは、要求されたときだけ `EnableRobot()`・`DisableRobot()`・`ClearError()`・`RequestControl()`・
  `StartDrag()`・`StopDrag()` を送る（後の3つは 2026-12-22 のユーザー決定で足した）。
  - 腕が servo している（active）間は、読み（`DI`・`GetDO`・`GetErrorID`）のほかは何も送らない。
    読みも、腕が静止していて、腕の ServoJ がキューに残っておらず、最後の ServoJ から2周期以上たっている
    ときだけ送る（静止中の読みの規則、設計 §4 (g2)）。そうでなければ `ARM_SERVOING` で断る。
  - 腕が動いている間は何も送らない。
  - 有効化は DISABLED から、無効化は ENABLE からだけ送る。
  - アラーム解除はアラーム中だけ送る。解除は有効化しない。
  - `RequestControl()`（TCP/IP 制御モードにする）は POWER_OFF（3）か DISABLED（4）からだけ送る。TCP/IP モードでない
    制御盤はほかの文に「Control Mode Is Not Tcp」と答えるので、新しい接続の上で送る。済んだと言うのは、その後に開いた
    新しい接続の `RobotMode()` が答えたときだけ（返事の ErrorID 0 では言わない）。もう TCP/IP モードなら何も送らない。
    送るのは、探りの `RobotMode()` が「Control Mode Is Not Tcp」と断られたときだけ（時間切れ・切断・ほかの文では送らない）で、
    腕が静止していて、締め切り（`connect_timeout_ms` の2倍と `power_timeout_ms` の2倍の和）の残りに応答と後の探りが収まるときだけ。
    TCP/IP モードでない制御盤でも、起動（configure）は通す（`~/request_control` で出られるように）。ほかの要求と腕の有効化は
    そのまま断られる。
    ペンダント（TP）へ戻す文は V4 に見当たらない。戻すのはペンダントか DobotStudio Pro で人が行う。
    「Control Mode Is Not Tcp」は、後に 100 ms 何も続かないときだけその答えとする。繋ぎ直すのは「occupied」の断りの文そのものだけ。
    **既知の穴**（Codex、#11 3回目。2026-12-22 ユーザー判断：直さずに記録する）：(1) 断りの文の続きが 100 ms より遅れて届けば、
    「Control Mode Is Not Tcp」で始まる別の文を、TCP/IP モードでない答えと読みうる。(2) 「occupied」の断りの文で始まる長い文の
    残りが届かなければ、RequestControl() を送り直しうる。(3) 探りの RobotMode は整数であることだけを見て、値の範囲は見ない。
    (4) ドライバの締め切り（`2*connect_timeout_ms + 2*power_timeout_ms`）は、`~/request_control` の `answer_timeout_s` と比べていない：
    設定の上限の組では、サービスが答えを打ち切った後にも送りうる（`answer_timeout_s` を締め切りより長くする。README の目安）。
  - `StartDrag()` は ENABLE（5）・静止から、`StopDrag()` は BACKDRIVE（6）からだけ送る（人が腕を持っていてよいので
    静止は求めない）。済んだと言うのは、返事より新しい 30004 のパケットが 6・5 を言ったとき。
- **腕のボタンやペンダントで始めたドラッグ**（2026-12-31 ユーザー依頼）：servo している腕でも、こちらの ServoJ がキューに残って
  おらず、最後の ServoJ から2周期以上たっていれば（止まって保持しているだけなら）、`ERROR` にせずに譲る。次の activate まで
  ServoJ も `Stop()` も送らない（`Stop()` はドラッグを終わらせる。2026-12-29 に実機で見た）。位置は読み続ける。
  - 動いている途中のドラッグは、今までどおり `Stop()` を送って `ERROR` にする。
  - 譲った後に新しい動きを指令されたら `ERROR`（黙って動かないままにしない）。アラーム・衝突・ほかのモードも `ERROR`。
  - ドラッグが終わっても、自分では指令に戻らない。使う側が、JTC を inactive → 腕のハードウェアを
    deactivate・activate → JTC を active の順で入れ直す（JTC が active のままだと、手で動かす前の位置を書き続け、腕がそこへ戻りうる）。
- どの文も再送しない。応答が無ければ「送ったかどうか分からない」と答え、その接続は捨てる。
  次の要求（または腕の activate）が新しい接続を開く（UR ドライバと同じ）。腕の ERROR で閉じた接続も同じ。
  効いたかどうかは 30004 の状態で見る。

## ダッシュボードの GPIO

接頭辞は `<ros2_control name>` で、たとえば `nova2s_dashboard/request_seq` になる。
記述では、同じ名前の `<gpio>` に下の command・state のインタフェースをすべて書く（例は `tools/dashboard_check_description.py`）。
- アラーム番号の状態インタフェース（`alarm_ids_known`・`alarm_id_count`・`alarm_id_1`〜`alarm_id_32`）は、記述に書いていなくても
  ハードウェアが自分で出す（`export_state_interfaces`）。
  - それらを足す前に書かれた記述でも、そのまま起動し、`DashboardController` はアラーム番号を出す。
  - これは `tools/check-dashboard-services.sh <ws> --without-alarm-ids` で確かめている。CI も両方を走らせる。
  - 使う側は、記述をこの表とそろえるために、これらを `<gpio>` に足してよい（足さなくても動きは同じ）。
  - ツールと荷重の状態インタフェース（2026-12-24、下の表）も同じ。`--without-alarm-ids` の記述はこれらも書かない。

| 種類 | 名前 | 意味 |
|---|---|---|
| command | `request_seq` | 前より大きい整数（2^53−1 まで）を書くと要求が始まる |
| command | `request_kind` | 1 有効化、2 無効化、3 アラーム解除、4 出力を設定、5 出力を読む、6 入力を読む |
| command | `request_terminal` | IO の端子（1 から） |
| command | `request_value` | 出力を設定するときの 0／1 |
| state | `request_done` | 最後に終わった要求の `request_seq` |
| state | `request_result` | `RequestResult`（`nova2s_dashboard.hpp`）。1 が完了で、ほかは断った理由・分からない理由 |
| state | `request_value` | 電源の要求の後に 30004 で見た RobotMode、または読んだ IO の値 |
| state | `request_error_id` | コントローラが断ったときの ErrorID |
| state | `request_busy` | 前の要求が終わる前に来たので断った要求の `request_seq`。結果の欄とは別に持つ |
| state | `robot_mode`・`enable_status`・`running_status`・`error_status`・`collision_state`・`safety_state`・`feedback_age_ms` | 30004 の最新のパケット。`stale_after_ms` より古ければ NaN。`idle_stale_after_ms` より古ければ `read()` が ERROR（下の「つなぎ直し」） |
| state | `alarm_ids_known` | 1：下のアラーム番号を、今のアラームの間に `GetErrorID()` で読んだ（アラームが始まった後、かつここから送った最後の `ClearError()` の後）。0：読んでいない・読めなかった・33個以上だった・アラームが無い |
| state | `alarm_id_count` | 番号の数（0〜32）。`alarm_ids_known` が 0 なら 0 |
| state | `alarm_id_1`〜`alarm_id_32` | 応答の順（制御器の分、続いて各関節のサーボの分）の番号。重複も残す。数より後ろは NaN |
| state | `tool_index`・`tool_x_mm`・`tool_y_mm`・`tool_z_mm`・`tool_rx_deg`・`tool_ry_deg`・`tool_rz_deg`・`payload_mass_kg`・`payload_cog_x_mm`・`payload_cog_y_mm`・`payload_cog_z_mm` | コントローラが使っているツールと荷重（30004 の `Tool` 1013・`Tool[6]` 1248・`Load` 1168・`CenterX/Y/Z` 1176、**実機で未確認**）。表示だけ。パケットが古いか、1つでも有限でなければ全部 NaN |
| state | `arm_fault_kind`・`arm_stop_unconfirmed` | 同じコントローラ（`robot_ip`・`dashboard_port`）の腕のハードウェアが最後に落ちた理由（2026-12-25）。30004 によらず毎周期写す。種類は SafetyState の `ARM_FAULT_*` の数（0 なし・1 通信断・2 アラーム・3 衝突・4 モード・5 止めた後の静止の未確認・6 その他）、`arm_stop_unconfirmed` は 0/1。下の「故障の種類」 |

要求の扱い：
- 要求は1つずつ。前の要求が終わる前に来た要求は待たせず、断る（`request_busy`）。
- ダッシュボードを deactivate すると、それ以後の要求は受けない。受けてまだ始めていない要求は始めない。
  始めた要求は、終わるまで見届けてから deactivate を返す。
- 結果は、送った後に 30004 で見た状態で言う。電源の要求は `power_timeout_ms` の間、モードが変わるのを見る。
  アラーム解除は、文を送る前から 30004 のパケットを1つ残らず見る。
  - 腕が動いたら `Stop()` を送る。ただし `Stop()` を送れるのは `ClearError()` の応答を待ち終えた後で、
    待つのは最長 `reply_timeout_ms`（接続が1本で、文は1つずつしか送れない）。応答が来ていなくても送る。
  - 見ている間にパケットが `stale_after_ms` より空いたら、やはり `Stop()` を1回送り、分からないと答える。
- 独自のロックはかけない（2026-12-16 ユーザー決定：UR ドライバに合わせ、ROS の標準の扱いにする）。
  - 応答が来なかったら `no_answer` と答え、その接続は使わない。次の要求（または腕の activate）が新しくつなぎ直す。
    新しい接続には遅れた応答が混ざらない。文が効いたかどうかは 30004 の状態で分かる。
  - 腕の 30004 が途切れたときは、`Stop()` を送って `read()` が ERROR を返す。ros2_control が `on_error` に入れ、
    controller manager から設定し直して戻す（ros2_control の標準の道筋）。下の「つなぎ直し」。
- 同じコントローラの腕のコンポーネントが2つあれば、servo できるのは1つだけ。止めたと言えるのも、servo している本人だけ。
- 出力を設定したら `GetDO` で読み返す。
- アラーム番号（`GetErrorID()`）は、要求の合間と、要求を1つ終えるたびに、要求と同じスレッドが読む。
  - アラームを見たら1回読む。読めなければ、1秒以上空けて読み直す。それより速くは送らない。
  - ここから `ClearError()` を送り、アラームが残ったとき（`STILL_IN_ALARM`・`CONTROLLER_REFUSED`）は、同じ要求の中ですぐ読み直す。
  - アラームが消えれば（30004 で見て）番号を捨てる。前のアラームの番号を次のアラームの番号として出すことは無い。
  - 番号は、応答の後に届いたパケットが同じアラームを示すときだけ持つ（最大 `stale_after_ms` 待つ）。
  - この読みの間に来た要求は `BUSY` で断る（待ち行列に入れない）。受け付け済みの要求があれば、その要求を先にする。
  - 30004 で読めないバイトを捨てたら、その場で番号を出すのをやめる（次の良いパケットを待たない）。
  - 応答は厳しく読む。届いたままの括弧の中が `[`・`]`・`,`・`-`・数字・空白（タブ・改行は含まない）だけで、リストのリストでなければ読めないとする。33個以上も読めないとする（切り詰めない）。
  - 腕が servo している間は、静止中の読みの規則が通すときだけ送る。

`request_seq` を書いてサービスにするのは、同じリポジトリの `nova2s_controllers/DashboardController`（設定とサービスは `nova2s_controllers/README.md`）。

<hardware> の項目は次のとおり。端子の数には既定値が無い。制御盤ごとに違うため。

| 項目 | 意味 |
|---|---|
| `robot_ip` | |
| `dashboard_port`・`feedback_port` | |
| `connect_timeout_ms` | |
| `reply_timeout_ms` | IO・`GetErrorID()`・`Stop()` の応答を待つ時間。腕が servo している間の読みは、これと腕の `reply_timeout_ms` の短い方 |
| `power_timeout_ms` | 電源・解除の応答を待つ時間と、その後に状態を見る時間 |
| `stale_after_ms` | これより古いパケットは表示せず（NaN）、要求の判断にも使わない |
| `idle_stale_after_ms` | 省けば 500 と `stale_after_ms` の大きい方。`stale_after_ms` 以上。これより新しいパケットが無ければ `read()` が ERROR |
| `at_rest_below_deg_s` | |
| `outputs`・`inputs` | 端子の数 |

## 使い方

```bash
cp $(ros2 pkg prefix nova2s_driver)/share/nova2s_driver/config/nova2s_hardware_template.yaml \
   ~/.config/nova2s/nova2s_hardware.yaml
$EDITOR ~/.config/nova2s/nova2s_hardware.yaml     # robot_ip と、FILL_IN の欄

# 読みだけ（雛形は read_only: true）：29999 を開かず、joint_state_broadcaster だけ起動する
ros2 launch grinding_robot_bringup nova2s_bringup.launch.py \
  use_mock_hardware:=false hardware_file:=$HOME/.config/nova2s/nova2s_hardware.yaml

# アームサーバ（ros2_jtc）からも使う
ros2 launch grinding_arm_server_bridge nova2s_with_arm_server.launch.py \
  use_mock_hardware:=false hardware_file:=$HOME/.config/nova2s/nova2s_hardware.yaml
```

指令するには、設定ファイルを `read_only: false` にする。

既知の限界：ドライバは、関節の対応・可動範囲・周期・待ち時間を人が確かめたかを知らない。`read_only: false` にすれば、雛形の提案値（実機で確かめていない）のままでも指令する。確かめた人の名前を書く欄（`joint_map_checked_by`・`limits_checked_by`）は、2026-12-17 のユーザー決定（まだ初期検証なので人の記名は外し、要るときに足す）で外した。値の範囲の検査と `FILL_IN` を断ることは残っている。

設定ファイルの項目はすべて雛形にコメントがある。ドライバには、ポート番号と `idle_stale_after_ms`（500）のほかに既定値が無い。

## つなぎ直し（LAN を抜いた後、2026-12-24）

- 古さの限度は2つ。指令している腕（active で `read_only: false`）は `stale_after_ms`（50）、指令していない腕（inactive・読み専用）と
  ダッシュボードは `idle_stale_after_ms`（既定 500）。超えると `read()` が ERROR を返し、ros2_control がハードウェアを
  unconfigured にする。プロセスは生きたまま。指令していない腕も、`stale_after_ms` より古いパケットの位置と速度は NaN にする
  （ERROR にはしない）。
- 戻すのは controller manager の `set_hardware_component_state`。ダッシュボード → active、腕 → inactive の順にする
  （ダッシュボードの要求は active でしか受けない。腕の servo は人が入れる）。`on_configure` が 30004（と 29999）を開き直す。
  送るのは `RobotMode()` だけ。
- コントローラがまだ無い・黙っているときは、`on_configure` が FAILURE を返し、ハードウェアは unconfigured のまま次の試みを受ける。
  1回の失敗は最長でおよそ `connect_timeout_ms` の2倍かかる。
- 試みるのは監督ノード（`inou-robot-studio-ros2`）。ドライバは自分ではつなぎ直さない。
- **途切れの記録**（2026-12-30）：30004 が 30 ms 以上（ふつうは 8 ms ごと）黙ると、黙っていた長さを標準エラーに1行書く
  （`30004 was silent for 62 ms (...)`）。記録だけで、止める判断は変えない。腕とダッシュボードは別々に 30004 を読むので、
  それぞれが書く。腕の受信が故障で閉じた後も、ダッシュボードの受信は `idle_stale_after_ms` まで続くので、長さはそちらに残る。
  - `the reading thread was away for at least N ms of it`：そのうち、読むスレッドが確かに待たされていた長さ（下限の推定）。
    黙っていた長さに近ければ、このPCの側の遅れが主。短いだけでは、このPCの側でないとは言い切れない（1回の受信は最長 20 ms
    待つ作りなので、その中に隠れた遅れは見えない）。
  - `N packets came at once`：黙った後にまとめて届いた数（途中で増えうるので目安）。経路とコントローラのどちらかを
    これだけで決めない（溜まって届いたら経路の遅れを、1つだけならコントローラが送っていなかったことを、先に疑う）。
  - 書くのは最短1秒おき。その間の途切れは、数と一番長いものを1行にまとめる。書くのは別のスレッドで、受信を待たせない。
    ROS のログは通さない（出力のロックを停止の経路と共有するため）。標準エラーが 100 ms 受け取らなければ、その行は捨てる。
  - 閉じたときにまだ黙っていれば、`had been silent for N ms when its reading ended` と書く（長さは受信を終えるまで）。
- **xacro**：`grinding_robot_description` の `nova2s.ros2_control.xacro` は自分が知っている項目しか書き出さない。
  `idle_stale_after_ms` を書き出すまでは、設定ファイルに書いても 500 になる。
- 偽のコントローラで確かめたこと：`test/test_reconnect.cpp`（偽物を消す・黙らせる → ERROR → 失敗する configure → 戻す → configure・activate）と、
  `tools/check_dashboard_services.py` の最後（本物の controller manager の上で、偽物を SIGSTOP → 両方 unconfigured → 失敗 → SIGCONT → 戻る）。
  **実機では確かめていない。**

## スレッドの優先度（2026-12-30）

- `ServoJ` を送るスレッドは `SCHED_FIFO` 46、腕の30004を読むスレッドは45で動く（`realtime.hpp`）。通常の優先度では、
  同じPCで動くほかの処理（カメラ・画面など）とCPUを取り合い、混むと送信や受信が遅れるため。
- controller manager の制御ループと、PREEMPT_RT カーネルの割り込みスレッドは50。どちらよりも下にした。
  制御ループと共有するロックは、待つ側の優先度を引き継ぐ種類（`InheritingMutex`）で、持っている間だけ引き上げられる。
- `ServoJ` と `Stop()` を送るスレッドは、30004 を読むスレッドより上。データが途切れず届き続けても、指令と停止は送れる。
- rtprio の上限（`ulimit -r`、docker なら `--ulimit rtprio=99`）が46以上要る。無いと警告を1行ずつ出し、通常の優先度で
  これまでどおり動く。止めはしない。
- 上げないもの：途切れを書くスレッド、ダッシュボードのスレッドと受信。29999 はダッシュボードと共有なので、
  ダッシュボードが読みに使っている間、`ServoJ` は優先度によらず待つ。
- 効くのはこのPCの中のCPU待ちだけ。LAN とコントローラの側の遅れは変わらない。**実機では確かめていない。**

## 故障の種類（2026-12-25）

- 腕のハードウェアは、ERROR にした最初の理由の種類を、同じプロセスの記録（`robot_ip`・`dashboard_port` ごと。プロセスが
  終わるまで残り、腕とダッシュボードが接続を離しても消えない。`arm_fault.hpp`）に書く。止めた後に静止を見られなかったこと
  （`arm_stop_unconfirmed`）も別に書く。腕のハードウェアの `on_configure` が成功したら両方を消す（失敗した configure では消さない）。
  - 通信断（1）：30004 のパケットが無い・古い、ServoJ に答えが無い（時間切れ）、指令のポートが何も言わずに閉じた・つながっていない。
    理由を言って閉じたら、TCP/IP モードでないならモード（4）、ほかはその他（6）。
  - アラーム（2）・衝突（3）・モード（4、指令中に Enable/Running を出た）・止めた後の静止の未確認（5、取り消しで止めた後）・
    その他（6：ServoJ の拒否・読めない答え・番号の飛び・controller manager の書き込みが止まった）。
  - 止めた後に静止を見られず、そのときコントローラの声（Stop() への何かの答え、その後のパケット）があれば、最初に通信断と
    書いていても止めた後の静止の未確認（5）に上げる（つながったままの未確認は、人に任せる）。何も聞こえなければ通信断のまま
    `arm_stop_unconfirmed`（LAN 断の間に動いていた腕：Stop() は届かない）。
  - 記録は `robot_ip`・`dashboard_port` ごとに1つ。同じコントローラに腕のハードウェアを2つ置くと混ざる（今の構成は1つ）。
- ダッシュボードのハードウェアがそれを state interface で出し、ダッシュボードのコントローラが SafetyState の `arm_fault_kind`・
  `arm_stop_unconfirmed` に載せる（`fresh` によらない。名前の無い数は OTHER）。ダッシュボードは腕より先に戻せるので、
  監督ノードはダッシュボードを戻した後にこれを読み、**通信断のときだけ**腕のハードウェアを自動で戻す（それ以外は人）。
- 変わった振る舞い：指令中に 30004 が古くなったときは、古いパケットがアラームを言っていても通信断として扱い、Stop() を送る
  （前は古いパケットのアラームを見て送らなかった）。

## テスト（機械なし）

```bash
colcon build --packages-select nova2s_driver
colcon test --packages-select nova2s_driver && colcon test-result --verbose
```

`test_nova2s_system`・`test_nova2s_dashboard`・`test_reconnect` は、127.0.0.1 の空いているポートで偽のコントローラを立て、ライフサイクル全体を通す。偽のコントローラが起こせることは次のとおり。

- 応答の遅れ・取りこぼし
- ErrorID
- 30004 の沈黙・遅れ
- アラーム
- ほかからの指令
- 2本目の接続の拒否
- TCP モードでない

どの経路でも上の4つの指令が送られていないことも確かめる。

## 偽のコントローラで起動する

テストと一緒にビルドされる `fake_nova2s_server`（インストールはしない）を立てれば、起動ファイル全体を機械なしで通せる。

```bash
./build/nova2s_driver/fake_nova2s_server 39999 40004   # 偽物。ロボットではない
# 設定ファイルの robot_ip を 127.0.0.1、dashboard_port を 39999、feedback_port を 40004 にして起動する
```

### 2026-11-05 にこれで確かめたこと

Docker（Humble、hardware_interface 2.54）で行った。アームサーバは inou-robot-studio#495 のブランチである。

- **読み専用**：
  - `joint_state_broadcaster` だけが起動した。
  - コマンドインターフェースは1つも無かった。
  - 偽物は1つも文を受けなかった。
- **指令**：
  - `arm_controller` が active になった。
  - `ros2 action send_goal` で joint1 を 0.2 rad へ動かし、SUCCEEDED で着いた。
- **アームサーバから**：
  - reconcile → PTP 移動が到着まで通った。
  - 移動中の停止で JTC がキャンセルし、ドライバが `Stop()` を送り、15 ms 後に止まったのを見た。ハードウェアは ERROR にならなかった。
  - 次の移動は測った位置から送り直され、到着した。
- **Ctrl-C**：ハードウェアが deactivate され、`Stop()` を送り、止まったのを見た。
- **偽物を殺したとき**：ハードウェアは ERROR → unconfigured になった。
  - controller manager は `arm_controller` を active のまま残し、JTC は動いていない腕のゴールを SUCCEEDED と返した。
  - そのため、ERROR の後は位置と速度を NaN にした。
  - アームサーバは unknown になった（「ROS が数でない位置を言った」）。

### この起動で見つけて直したこと

- 読み専用でコマンドインターフェースを出さないと、記述との食い違いで ros2_control_node が落ちた。今は xacro が、読み専用のときコマンドインターフェースを書かない。
- アームサーバの停止で ERROR になった。JTC のキャンセルが、測った位置への後ろ向きの跳びになるためである。今は止めてほしいという意味に取る（設計 §4 (b2)）。
- ERROR の後に、凍った位置が出続けた。今は NaN にする（設計 §4 (c)）。
