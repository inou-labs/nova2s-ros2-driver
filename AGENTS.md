# nova2s-ros2-driver 開発ルール

> この文書が引用する `docs/development/*.md` は、このリポジトリには無い。ワークスペース共有の
> ルールディレクトリで、一つ上の `../docs/development/` にある。

## 0. このリポジトリの位置づけ（2026-12-15 ユーザー決定）

- Dobot Nova 2s の ROS 2 ドライバ（ros2_control のハードウェアインタフェース `nova2s_driver`）。
  **Robot Studio が持つ**（ロボットの所有は Inou Robot Studio。2026-08-30、`inou-labs/inou-xrd-flattening#7`）。
- `inou-powder-grinding-ros2` の `grinding_nova2s_driver` を履歴ごと移した（2026-12-16、名前を変えた）。
  粉砕は、このパッケージを使う側になる。
- Web アプリの機能を ROS 2 から動かす計画（`inou-robot-studio-ros2` の `docs/ros2-backend-plan.md`）の段階1。
  29999 はクライアントを1つしか受けないので、有効化・アラーム解除・IO・安全状態は、このドライバの同じ接続に載せる。

## 1. 安全

- **実機を動かすコマンドは、ユーザーの明示の指示なしに実行しない。** 確かめは偽のコントローラ
  （`nova2s_driver/test/fake_nova2s.cpp`）か mock で行う。偽物で通ることは実機の確認ではない。
- `docs/development/hardware-safety-rules.md` と `docs/development/human-approval-gates.md` に従う。
- **`RequestControl()` は、それ専用のサービス（`~/request_control`）で呼ばれたときだけ送る**（2026-12-22 ユーザー決定
  「RequestControl() は送っていいよ」。それまでは送らない決まりで、TCP/IP 制御モードにするのは部屋にいる人だった）。
  ペンダントへ戻す文は無いので、戻すのは人。
- **`EnableRobot()`・`DisableRobot()`・`ClearError()`・`StartDrag()`・`StopDrag()` は、それ専用のサービスで呼ばれたときだけ送る**
  （Web アプリの規則「有効化タブのボタンからだけ」を保つ）。接続・起動・指令・停止・回復・終了の経路からは送らない。
- 受理は到着でも停止でもない。停止と到着は、指令より新しい読み（30004 のパケット）で言う。
- 指令できるのは監督ノード（`inou-robot-studio-ros2` の `inou_arm_supervisor`）を通したものだけにする。
  サービスを足したら、SROS2 の権限（同リポジトリの `security/`）で監督ノードにだけ開く。

## 2. 書き方

- `ament_cmake`。C++17。ベンダの語彙（V4 の文・30004 のオフセット・ErrorID）はこのパッケージに閉じ込め、
  外へは ROS のインタフェースと単位付きの値で出す。
- 物理量は名前か型に単位を持たせる。

## 3. Git・レビュー・検証

- git flow：トピックブランチは `develop` から切り、PR は `develop` へ。`main`・`develop` に直接コミットしない。
- 重要な変更は、実装したエージェントと別のエージェントがレビューする（`skills/hardware-module-review`）。
- CI はハードウェアも認証情報も要らない。何を確かめ、何を確かめていないか、実機で未確認のことは何かを報告する。
- 返答と文書は日本語。
