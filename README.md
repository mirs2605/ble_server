# ble_server (ROS 2 Package)

スマホ（Android/Flutter）から清掃範囲・開始位置 JSON を BLE 経由で受信し、
ROS 2 トピックへ配信する ROS 2 パッケージです。

## パッケージ構成

```
ble_server/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/ble_server
└── ble_server/
    ├── __init__.py
    ├── ble_interface.py       # IBleGattServer (抽象インターフェース)
    ├── bluez_server.py        # BluezBleGattServer (BlueZ 実装)
    ├── converter.py           # IPayloadConverter & JsonPolygonConverter
    └── ble_receiver_node.py   # ROS 2 Node 本体 (エントリーポイント)
```

## ビルド & 実行方法 (Jazzy コンテナ内)

```bash
# 1. ビルド
colcon build --packages-select ble_server
source install/setup.bash

# 2. 実行
ros2 run ble_server ble_receiver_node
```

他パッケージのlaunchから使う場合は、このパッケージが公開する起動APIをincludeします。
トピックや時刻設定はlaunch引数で渡せます。

```bash
ros2 launch ble_server ble_receiver.launch.py \
  cleaning_zone_topic:=/cleaning_zone initial_pose_topic:=/initialpose \
  use_sim_time:=false
```

## トピック確認

```bash
ros2 topic echo /cleaning_zone
ros2 topic echo /initialpose
```

## 受信契約

| `type` | 配信先 | 型 |
|-----|------|----|
| `cleaning_zone` | `/cleaning_zone`（変更可） | `geometry_msgs/PolygonStamped`（`frame_id=map`、頂点3以上、±1000m、閉路の末尾重複は除去、その他の重複・微小面積・自己交差を拒否） |
| `initial_pose` | `/initialpose`（変更可） | `geometry_msgs/PoseWithCovarianceStamped`（`x,y[m]`、`yaw[rad]` 省略時0、`frame_id=map`、±1000m） |

```json
{"type": "initial_pose", "frame_id": "map", "x": 1.0, "y": 2.0, "yaw": 0.0}
```

`/initialpose` は AMCL が直接購読するため、`coverage_bridge` を経由しません。

## UUID

| 項目 | UUID |
|-----|------|
| Service | `12345678-1234-1234-1234-123456789abc` |
| Mission Characteristic | `12345678-1234-1234-1234-123456789abd` |

## BLEによる予約の同期

`enable_schedule_ble:=true` のとき、`schedule_pull`、
`schedule_upsert` を `/cleaning_schedule/manage`
に中継する。既存の送受信Characteristicに認証付き暗号化を要求するため、
機体側で許可した端末をBlueZで認証付きペアリングできるよう設定する。

- 要求は改行区切りのJSON。予約要求には16桁の16進数の `request_id` を付ける。
  取得はID順の index（0始まり）。登録・削除には id、取得した expected_revision（新規0）、変更後の revision、deleted が必要。登録では enabled、frame_id=map、時刻 `HH:mm`、曜日 `1..7`、
  地図識別子 `map_revision` と範囲 `polygon` を送る。
- 応答は `@<request_id>:<offset>\n` を書き込み、応答Characteristicから読む。
  `offset` は4桁の16進数で、応答の先頭からの位置 [bytes]。
  準備中は `WAIT`。ページは `P` 1 byte、ビッグエンディアンの位置2 bytes、
  UTF-8のJSONデータ最大18 bytes。末尾の改行まで連結し、応答の `request_id` を照合する。
- 予約応答は端末ごとに最大60 s保持する。変更の成功はROSサービスが保存を確定した後に返す。
  途中で切断したときは再接続後に取得して、機体に保存された内容を確認する。
- 予約応答の `upcoming_days` は、`next_run` の地方日付を起点とした実行日 [日] の一覧。
  予約がある場合は `0` が次回の実行日で、`1..6` はその翌日以降を表す。
