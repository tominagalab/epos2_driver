# epos2_driver

## 1. 概要

Maxon EPOS2をUSBおよびUSB-to-CANゲートウェイ経由で操作するROS 2 Humble向けC++パッケージです。
1つのノードで、USB接続の1台からUSB-to-CAN経由の複数台まで操作できます。
MaxonのEPOS Command Libraryを使い、モータの有効化・無効化、速度または位置の指令、
電流・速度・位置のフィードバック配信を行います。

> **重要：安全に関する注意**
>
> 初回は、モータに接続した機構を動かしても人や物に危険がない状態にし、
> 可能であれば負荷を外して試してください。モータを動かすときは、すぐに
> 電源を切れる人が近くにいてください。このパッケージは非常停止装置ではなく、
> 安全を保証するものでもありません。

### 1.1 ノード構成

| 項目 | 内容 |
|---|---|
| 実行ファイル・ROSノード名 | `epos2_driver_node` |
| 起動ファイル | [`launch/epos2_driver.launch.py`](./launch/epos2_driver.launch.py) |
| 設定ファイル | 既定（5台）: [`config/config.yaml`](./config/config.yaml)、ノード4・5用: [`config/config_node4_node5.yaml`](./config/config_node4_node5.yaml) |
| 接続 | PC — USB — EPOS2ノード4 — CAN — ノード1、2、3、5 |
| 制御モード | モータごとに `velocity` または `position` |

実装は `src/` 内で次の責務に分けています。いずれも1つの実行ファイルにまとめられ、
ROS 2ノードの数は増えません。

| ファイル | 責務 |
|---|---|
| [`main.cpp`](./src/main.cpp) | ROS 2の初期化とノードの実行 |
| [`epos_driver_node.cpp`](./src/epos_driver_node.cpp) | パラメータの検証とトピック・サービスの作成 |
| [`epos_connection.cpp`](./src/epos_connection.cpp) | USB・CANゲートウェイ接続の管理 |
| [`epos_motor.cpp`](./src/epos_motor.cpp) | モータごとの状態、有効化・停止と指令 |

1つのROSノードが共有USB接続とCANサブデバイスを管理し、各モータに個別の名前空間を設けます。
既定の設定は全5台を `velocity`（profile velocity）モードで制御します。
名前空間は設定ファイルの各 `namespace` を編集して変更できます。既定の名前空間と役割は次のとおりです。

| EPOSノードID | 役割 | 名前空間 |
|---|---|---|
| 1 | 右車輪 | `/epos2/right_wheel` |
| 2 | 後方車輪 | `/epos2/rear_wheel` |
| 3 | 左車輪 | `/epos2/left_wheel` |
| 4 | アクティブフィンガー右側 | `/epos2/right_active_finger` |
| 5 | アクティブフィンガー左側 | `/epos2/left_active_finger` |

車輪用モータ・ギアヘッドの組み合わせは次のとおりです。

| 項目 | 仕様 |
|---|---|
| 製品番号 | 402385 |
| ギアヘッド | プラネタリギアヘッド GP 42 C、製品番号 260551、ギア比 6:1 |
| モータ | RE 40、150 W |
| センサ | エンコーダ HEDL 5540、500カウント、3チャンネル |

アクティブフィンガー用の組み合わせは次のとおりです。

| 項目 | 仕様 |
|---|---|
| 製品番号 | 462145 |
| ギアヘッド | プラネタリギアヘッド GP 32、製品番号 166931、ギア比 4.8:1 |
| モータ | EC-i 40、50 W、ホールセンサ内蔵 |
| 速度フィードバック | EPOS2 70/10がホールセンサを使用。エンコーダなし |

ギアヘッド出力の先に2:1のベルト・プーリ減速機構があります。モータ軸から
ベルト出力軸までの合計減速比は9.6:1です。ドライバの`gear_ratio`はギアヘッド
のみの比4.8であり、出力軸換算値にベルト比は含まれません。
アクティブフィンガーの位置カウントの意味と角度への換算は未確認です。
現在のエンコーダ向けの換算値を、フィンガーの位置・角度として使用しないでください。

### 1.2 トピック

以下の `<ns>` は各モータの名前空間です。

| 種別 | 名前 | 型 | 用途 |
|---|---|---|---|
| Subscribe | `<ns>/cmd_vel_rpm` | `std_msgs/msg/Int32` | 速度指令 [rpm]。`velocity` モードのみ |
| Subscribe | `<ns>/cmd_position_counts` | `std_msgs/msg/Int32` | 絶対位置指令 [エンコーダカウント]。`position` モードのみ |
| Publish | `<ns>/feedback` | `epos2_driver/msg/MotorFeedback` | 電流・速度・位置の実測値 |

購読とフィードバック配信のQoSはReliable、Volatile、深さ10です。
モータの有効状態や指令結果は配信しません。指令処理のエラーはログに出ます。

位置指令はEPOS2の現在の基準座標に対する絶対位置で、新しい指令を直ちに適用します。
この基準は永続的な絶対座標とは限りません。電源投入時に希望する位置がゼロになること、
エンコーダの分解能・方向・基準の再現性を実機設定で確認してください。原点復帰や、
位置指令を角度からカウントに変換する機能はありません。

### 1.3 サービス

| 名前 | 型 | 用途 |
|---|---|---|
| `<ns>/enable` | `std_srvs/srv/SetBool` | `true` で有効化、`false` で停止・無効化 |

`enable` は成功時に `success: true`、失敗時に `success: false` とエラー内容を返します。
起動時に各モータを無効化し、有効なモータのみに指令を受け付けます。
終了時は有効なモータの停止・無効化を試みます。

### 1.4 フィードバックメッセージ

[`msg/MotorFeedback.msg`](./msg/MotorFeedback.msg) の各フィールドは次のとおりです。

| フィールド | 型 | 内容 |
|---|---|---|
| `header.stamp` | `builtin_interfaces/msg/Time` | 3値の取得完了時刻（ROS時刻） |
| `header.frame_id` | `string` | 空文字列（座標系は設定しません） |
| `current_ma` | `int32` | 電流実測値 [mA] |
| `velocity_actual` | `int32` | 速度実測値。単位はEPOS2の速度単位設定に従い、rpmとは限りません |
| `position_counts` | `int32` | 位置実測値 [quadcounts。通常エンコーダ1周期あたり4カウント] |
| `output_shaft_velocity` | `float64` | 出力軸速度 = `velocity_actual / gear_ratio`。単位はモータ速度と同じ |
| `output_shaft_position_motor_counts` | `float64` | 出力軸位置 = `position_counts / gear_ratio`。モータ軸のquadcountを基準とした換算値 |
| `output_shaft_position_rad` | `float64` | 出力軸の推定位置 [rad]。EPOS2の位置基準に対する値 |

値は `VCS_GetCurrentIsEx`、`VCS_GetVelocityIs`、`VCS_GetPositionIs` で順番に取得します。
出力軸の値は同じメッセージ内のモータ側実測値から計算します。速度単位がrpmの場合、
出力軸速度もrpmです。出力軸位置の1回転あたりの換算値はモータ軸の1回転あたりのquadcount数
と同じで、出力軸のエンコーダ実測値や角度ではありません。500 pulse/回転のエンコーダなら
4逓倍で2000 quadcount/回転です。出力軸角度は次の式で計算します。

```text
output_shaft_position_rad = position_counts × 2π / (4 × encoder_pulses_per_revolution × gear_ratio)
```

各モータの `encoder_pulses_per_revolution` は、4逓倍前のモータ軸1回転あたりの
パルス数です。設定例の `500` は仮値なので、実機のエンコーダ仕様とEPOS2の設定を
確認してください。この設定はROS側の換算にのみ使い、EPOS2本体には書き込みません。
フィンガーにはエンコーダがないため、この仮値による `output_shaft_position_rad` は
信頼できません。また、`position_counts` と `output_shaft_position_motor_counts` も
ホールセンサ使用時の意味・単位を確認するまで位置として使用しないでください。
符号はモータ側と同じと仮定し、減速機の回転方向の反転、バックラッシ、軸のずれは補正しません。
位置はモータ側の基準座標に依存し、電源投入時に出力軸の絶対角度が得られるものではありません。

各実測値は同時刻の測定値ではなく、車輪の並進速度への変換は行いません。モータの有効・無効にかかわらず
取得を試み、3値すべての取得が成功した場合のみ発行します。1つでも失敗した場合はログに
エラーを出し、その回は発行せず、失敗したモータは1秒後以降に再試行します。上位システムでは
受信途絶や `header.stamp` を監視し、古い値を現在値として扱わないでください。

共有通信は単一スレッドで順次処理します。取得は1台ずつ交互に実行しますが、
通信時間やタイムアウト中は他のモータの指令・サービスも遅れることがあります。
指定周波数は保証値ではなく、実機で負荷と指令遅延を確認してください。

### 1.5 安全上の制限

**安全上の制限：** 指令の受信タイムアウト、位置のソフトリミット、非常停止機能はありません。
通信途絶やプロセス異常終了時の停止も保証しません。上位システムおよび独立した安全回路で
対策してください。速度上限も安全機能の代わりにはなりません。

## 2. How to use

### 2.1 起動方法

事前に3章「Requirements（必要なもの）」の手順でインストール・ビルドしてください。
使用する設定ファイルの `motor_names`、接続設定、各モータの
名前空間・モード・プロファイルを実機に合わせて設定し、ビルドし直してください。
従来の単体USB用トピック `/enable` と `/cmd_vel_rpm` は使用せず、
設定した各モータの名前空間を付けて操作します。
統合後のノードは、単体USBの場合も設定された速度上限をEPOS2に設定し、
上限を超える速度指令を拒否します。以前の設定ファイルを使用する場合は、
ROSパラメータの先頭キーも `epos2_driver_node` に変更し、各ノードIDと名前空間の
対応を上記の表に合わせてください。名前空間は同じでも制御対象の実機が変わるため、
上位システムの設定も確認してください。
既存のインストール先には古い実行ファイルや起動ファイルが残る場合がありますが、
この起動ファイルからは新しい `epos2_driver_node` のみが起動します。

実行時にもライブラリを見つけられるよう、`LD_LIBRARY_PATH` に追加して起動します。
次はIntel/AMD 64-bit PC（`x86_64`）の例です。ARM 64-bit PC（`aarch64`）では
`intel/x86_64` を `arm/v8` に置き換えてください。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

export EPOS_LIB_DIR="$HOME/opt/epos-command-library/EPOS_Linux_Library/lib/intel/x86_64"
export LD_LIBRARY_PATH="$EPOS_LIB_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

ros2 launch epos2_driver epos2_driver.launch.py
```

起動時、ノードはEPOS2に接続しますが、モータは無効のままです。
既定では本番の5台構成を想定した [`config/config.yaml`](./config/config.yaml) を読み込みます。
ノード4がUSBゲートウェイで、他の4台はCAN経由です。
エンコーダ分解能など未確認の値は仮値のため、全設定を実機で確認してから使用してください。

### 2.2 設定ファイル

設定を切り替えるには、[`launch/epos2_driver.launch.py`](./launch/epos2_driver.launch.py)
の `DEFAULT_CONFIG_FILE` を編集し、ビルドし直してください。例えばノード4・5用にする場合は
次のように変更します。

```python
DEFAULT_CONFIG_FILE = 'config_node4_node5.yaml'
```

切り替え後も同じ `ros2 launch epos2_driver epos2_driver.launch.py` で起動できます。
一時的に別の設定ファイルを使用する場合は、従来どおり絶対パスを指定することもできます。

```bash
ros2 launch epos2_driver epos2_driver.launch.py config:=/absolute/path/to/config.yaml
```

#### 設定項目

| 項目 | 説明 |
|---|---|
| `device_name`, `protocol_stack_name`, `interface_name`, `port_name` | USB接続のEPOS Command Library設定 |
| `usb_baudrate`, `timeout_ms` | USBプロトコルの通信速度とタイムアウト [ms] |
| `feedback_rate_hz` | 各モータのフィードバック発行目標 [Hz]。浮動小数点数 `0.1`〜`100.0`、既定値 `10.0` |
| `can_baudrate` | ゲートウェイのCAN通信速度の期待値 [bit/s]。例は `1000000` |
| `gateway_node_id` | USBで直接接続されたEPOS2のノードID。例は `4` |
| `motor_names` | 制御するモータ設定名のリスト（1台以上） |
| `motors.<名前>.node_id` | EPOS2のノードID（1〜127、重複不可） |
| `motors.<名前>.namespace` | モータの絶対名前空間（`/` で開始、重複不可） |
| `motors.<名前>.mode` | `velocity` または `position` |
| `motors.<名前>.gear_ratio` | モータ軸回転数 ÷ 出力軸回転数（正の有限な浮動小数点数、4.8:1なら `4.8`） |
| `motors.<名前>.encoder_pulses_per_revolution` | モータ軸1回転のエンコーダパルス数（4逓倍前の整数、1〜4294967295、設定例 `500` は仮値） |
| `motors.<名前>.velocity.acceleration`, `deceleration` | 速度制御時の加速度・減速度 |
| `motors.<名前>.velocity.max_velocity` | 速度制御時の速度上限 |
| `motors.<名前>.position.acceleration`, `deceleration` | 位置制御時の加速度・減速度 |
| `motors.<名前>.position.profile_velocity` | 位置制御時のプロファイル速度 |
| `motors.<名前>.position.max_velocity` | 位置制御時の速度上限 |

既定の5台用設定のギア比は車輪が `6.0`、アクティブフィンガーが `4.8` です。
速度制御の加減速度は `10000 rpm/s`、モータ軸の速度上限は車輪が `7608 rpm`、
アクティブフィンガーが `8000 rpm`、CAN速度は `1000000 bit/s` です。
車輪の上限は回転数定数 `317 rpm/V` とモータ端子電圧を `24 V` と仮定して、
`317 × 24 = 7608 rpm` と算出しています。これは無負荷速度の推定値であり、
許容最大回転速度や安全な運転速度を保証するものではありません。モータ・ギアヘッドの
許容値、電圧変動、負荷を確認し、必要に応じて上限を下げてください。
アクティブフィンガーでは、回転数定数 `1070 rpm/V` とモータ端子電圧 `24 V` を仮定すると
無負荷速度の推定値は `25680 rpm` です。ただし、ギアヘッド 166931 の
[最大連続入力回転数は8000 rpm](https://www.maxongroup.com/medias/sys_master/root/8846280261662/20-FR-V2-387-388-389.pdf)
のため、速度上限は `8000 rpm` のままとしています。これは安全を保証する値ではありません。
実際のモータ端子電圧やモータ・ギアヘッド・機構の許容値を確認してください。
位置プロファイル速度 `6000` は
位置制御を選択しない場合も必要な仮設定です。ギア比の変更はフィードバックの換算にのみ影響し、
速度・位置指令や各プロファイルの単位・値は引き続きモータ軸側のままです。
エンコーダ分解能も角度フィードバックの換算にのみ影響し、位置指令の単位は変わりません。
独自の既存設定ファイルにも、制御対象の各モータについてこの項目を追加してください。
`MotorFeedback` のメッセージ型が変わったため、本パッケージとこのメッセージを使用する
パッケージを再ビルドし、ワークスペースの `install/setup.bash` を再読み込みしてください。
想定単位は速度がrpm、加減速度がrpm/sですが、EPOS2の速度単位設定とモータの許容値を必ず
確認してください。速度上限は選択されたモードの値をEPOS2に設定します。速度指令が上限を
超えた場合は送信せず、ログにエラーを出します。位置プロファイル速度は位置速度上限以下に
設定してください。パラメータは起動時に読み込み、実行中の変更は反映しません。

制御台数は `motor_names` に列挙した設定の数で決まります。選ばれていない `motors` の
設定は使用しません。たとえばUSB接続のノード4だけを制御する場合は、次のようにします。

```yaml
gateway_node_id: 4
motor_names: [node_4]
```

USBで接続したEPOS2のIDが1の場合は、`gateway_node_id: 1` と `motor_names: [node_1]`
に変更してください。USB接続のモータのみを選んだ場合、CANサブデバイスは開きません。
CAN側だけを制御する場合は `motor_names: [node_1, node_2]` のように設定できますが、
`gateway_node_id` は実際にUSB接続されたEPOS2のIDのままにします。ゲートウェイのモータを
リストに含めない場合、そのモータには指令を出しません。

設定例のCAN速度 `1 Mbit/s` はEPOS2の最大値です。全ノードのCAN速度と配線長、
終端抵抗などが適切であることを事前に確認してください。起動時にゲートウェイの設定速度を
読み取り、期待値と異なる場合はCAN側の操作を受け付けません（CAN側を選択した場合のみ）。
CAN速度を自動変更することは
ありません。USBゲートウェイの再接続やCAN速度の修正後はノードを再起動してください。

CAN側の1台が応答しない場合、そのモータのエラーをログとサービス応答に出し、他のモータの
操作を継続します。起動時の個別モータの初期化失敗は、そのモータのサービス呼び出し時に
再試行します。ただしUSBゲートウェイやCANバス自体の障害は複数台に影響します。
共有通信は順次処理され、通信タイムアウト中は他のモータの応答も遅れることがあります。

### 2.3 モータを有効にする

以前の `/epos2/node_1` などの名前空間は使われなくなるため、上位システムの
トピック・サービス名も変更してください。以下の速度制御の操作例は、既定で起動する
ノード4（アクティブフィンガー右側）を対象にしています。

別の端末でROS 2とワークスペースの環境を読み込み、サービスを呼び出します。
モータが動作可能になるため、機構の周囲に人や障害物がないことを確認してください。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 service call /epos2/right_active_finger/enable std_srvs/srv/SetBool "{data: true}"
```

### 2.4 速度を指令する

例としてノード4の `/epos2/right_active_finger/cmd_vel_rpm` に目標速度 [rpm] を送ります。
事前にサービス応答の `success: true` を確認してください。モータの安全な速度範囲を確認し、
小さな値から試してください。

```bash
ros2 topic pub --once /epos2/right_active_finger/cmd_vel_rpm std_msgs/msg/Int32 "{data: 100}"
```

継続して指令する場合は、`--once` の代わりに `-r 10`（10 Hz）などを指定します。
停止するには `{data: 0}` を送るか、モータを無効化します。

### 2.5 モータを停止・無効化する

```bash
ros2 service call /epos2/right_active_finger/enable std_srvs/srv/SetBool "{data: false}"
```

### 2.6 位置を指令する

例えば5台用設定でノード3の `mode` を `position` に変更した場合は、同じサービスで有効化し、
位置をエンコーダカウント単位で指定します。実際の可動範囲と基準を確認してから送信してください。

```bash
ros2 service call /epos2/left_wheel/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /epos2/left_wheel/cmd_position_counts std_msgs/msg/Int32 "{data: 100}"
ros2 service call /epos2/left_wheel/enable std_srvs/srv/SetBool "{data: false}"
```

### 2.7 フィードバックを確認する

別端末でROS 2とワークスペースの環境を読み込んでから、例えば左側アクティブフィンガーの
フィードバックを確認します。モータが無効でも、通信可能であれば発行されます。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /epos2/left_active_finger/feedback
```

型と発行周期は次のコマンドで確認できます。周期は通信状況によって変動します。

```bash
ros2 interface show epos2_driver/msg/MotorFeedback
ros2 topic hz /epos2/left_active_finger/feedback
```

### 2.8 アクティブフィンガー2台のサンプル制御ノード

[`src/active_finger_publisher.cpp`](./src/active_finger_publisher.cpp) は、左右のアクティブフィンガーに
`50 rpm` を10 Hzで配信する最小構成のサンプルです。速度はソースコード内に固定しています。
既定の5台用設定やノード4・5用設定のように、両モータが `velocity` モードで、名前空間が
`/epos2/left_active_finger` と `/epos2/right_active_finger` の場合に使用できます。

まず別端末でドライバを起動し、左右のモータを有効化します。

```bash
ros2 service call /epos2/left_active_finger/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /epos2/right_active_finger/enable std_srvs/srv/SetBool "{data: true}"
```

続いて、サンプルノードを実行します。

```bash
ros2 run epos2_driver active_finger_publisher
```

速度を変更する場合は、ソース内の左右それぞれの `left_message.data` / `right_message.data` を編集し、
パッケージを再ビルドしてください。`50` は例示値です。実機に合う速度・符号・許容範囲を確認し、
低速から安全に試してください。

停止する場合は、サンプルノードを終了してから左右のモータを無効化します。

```bash
# サンプルノードを実行している端末で Ctrl-C
ros2 service call /epos2/left_active_finger/enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /epos2/right_active_finger/enable std_srvs/srv/SetBool "{data: false}"
```

このノードはモータを有効化せず、サンプルノードの終了や通信途絶による停止も保証しません。
停止時は上記のとおりモータを無効化してください。非常停止装置や安全機能の代用にはなりません。

### 2.9 アクティブフィンガー2台の状態表示サンプル

[`src/active_finger_subscriber.cpp`](./src/active_finger_subscriber.cpp) は、左右のフィードバックを購読し、
受信した時点で各モータの電流・速度・位置・出力軸速度・出力軸角度をコンソールに表示します。
ドライバノードを起動した状態で、次のコマンドを実行してください。

```bash
ros2 run epos2_driver active_finger_subscriber
```

このノードはモータ指令を送らず、状態を表示するだけです。出力される速度の単位はEPOS2の設定に依存します。

## 3. Requirements（必要なもの）

- Ubuntu 22.04（Jammy）
- ROS 2 Humble（インストール済みであること）
- ビルドツール：`colcon`、`libusb-1.0-0-dev`、`unzip`、`wget`
- Maxon EPOS2と、PCに接続するためのUSBケーブル
- MaxonのEPOS Command Library（Linux版。入手方法は3.2節）
- EPOS2に接続するモータ、電源、エンコーダなどの機器

EPOS2本体の設定（ノードIDや通信設定など）が必要です。モータとEPOS2の配線、電源、
モータの種類に応じた設定は、本体のマニュアルに従ってください。

### 3.1 ビルドツールの準備

```bash
sudo apt update
sudo apt install ros-dev-tools libusb-1.0-0-dev unzip wget
```

### 3.2 EPOS Command Libraryの入手と展開

EPOS Command Libraryは、EPOS2と通信するためにMaxonが提供しているライブラリです。
ROSのパッケージとは別にインストールします。次のコマンドで、Maxon公式サイトからLinux版の
ZIPファイルをダウンロードして展開します。

```bash
mkdir -p ~/opt/epos-command-library
wget -O ~/opt/epos-command-library/EPOS-Linux-Library-En.zip \
  'https://www.maxongroup.co.uk/medias/sys_master/root/9443687202846/EPOS-Linux-Library-En.zip'

unzip ~/opt/epos-command-library/EPOS-Linux-Library-En.zip \
  -d ~/opt/epos-command-library
```

このZIPファイルのリンクは[Maxonのダウンロードページ](https://www.maxongroup.co.uk/maxon/view/product/326343)
に掲載されている「EPOS Linux Library (ARM/Intel 32/64-Bit)」です。

展開後、次のファイルがあることを確認します。

```text
~/opt/epos-command-library/EPOS_Linux_Library/include/Definitions.h
~/opt/epos-command-library/EPOS_Linux_Library/lib/intel/x86_64/libEposCmd.so.6.8.1.0
```

2番目のファイルはIntel/AMD 64-bit PC向けの例です。コンピュータの種類は
`uname -m` で確認できます。`x86_64`以外の場合は、展開した `lib` フォルダから対応する
ライブラリを選んでください（`intel/x86`、`arm/v6`、`arm/v7`、`arm/v8` など）。

### 3.3 USB機器へのアクセス権

USB機器を開けない場合は、Maxonのアーカイブに含まれるUSBアクセス用ルールを登録します。
内容を確認してから、必要な場合だけ実行してください。

```bash
sudo cp ~/opt/epos-command-library/EPOS_Linux_Library/misc/99-ftdi.rules \
  /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

登録後、EPOS2のUSBケーブルを抜き差ししてください。

Maxonのアーカイブには `install.sh` も含まれますが、システム全体へのファイル配置に加え、
`ip` コマンドをパスワードなしで実行できる設定も追加するため、本手順では実行しません。

### 3.4 パッケージのビルド

このリポジトリをワークスペースの `src` 以下に置き、ワークスペースのルートでビルドします。
CMakeは、ホームディレクトリに展開したMaxonライブラリを自動で参照し、CPUの種類に応じた
ライブラリを選びます。

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select epos2_driver --symlink-install
source ~/ros2_ws/install/setup.bash
```

異なる場所にワークスペースを作成した場合は、`~/ros2_ws` を読み替えてください。

## 4. トラブルシューティング

- **`Maxon EPOS Command Library was not found`**  
  `EPOS_COMMAND_INCLUDE_DIR` と `EPOS_COMMAND_LIBRARY` が実際の `Definitions.h` と
  ライブラリファイルを指しているか確認して、もう一度ビルドします。
- **`error while loading shared libraries`**  
  起動前に、使用中のPCに合ったライブラリのフォルダを `LD_LIBRARY_PATH` に追加したか
  確認します。
- **USBデバイスを開けない（`VCS_OpenDevice failed`）**  
  USBケーブルと接続を確認し、必要なら「3.3 USB機器へのアクセス権」を行います。
  USBルールを変更した場合は、ケーブルを抜き差しします。
- **ノードIDや通信設定のエラー（`VCS_SetProtocolStackSettings failed` など）**  
  EPOS2に保存されたノードID、通信速度と、起動設定の値が一致しているか確認します。
- **速度を送ってもモータが動かない**  
  `enable` サービスで `data: true` を呼び出し、`success: true` が返っているか確認します。
  無効のときの指令は無視され、警告ログが出ます。
- **`enable` が `success: false` を返す**  
  `message` のエラーコード（`error 0x........`）を、Maxon EPOS Command Libraryのマニュアルで
  確認します。電源、モータの配線、EPOS2のエラー状態を確認してください。
- **`CAN baudrate mismatch`**
  全EPOS2とノード4のゲートウェイのCAN速度を確認し、`can_baudrate` と一致させてから
  ノードを再起動します。速度は本ノードから変更されません。

詳しい関数や通信設定については、[Maxon EPOS Command Libraryのマニュアル（英語）](https://www.maxongroup.ch/medias/sys_master/root/9157360353310/EPOS-Command-Library-En.pdf)
も参照してください。
