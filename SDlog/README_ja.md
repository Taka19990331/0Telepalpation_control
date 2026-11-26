# 共通ロギング転送

このフォルダは複数プロジェクトから共有する転送部品の置き場です。各プロジェクトのSD保存形式・CSV列・制御処理は個別のままにし、TeensyとPowerShell間のログ取得だけを共通化します。

## 使用方法

PowerShellから次を実行します（既定ポートはCOM3、既定対象は最新ログ）。

```powershell
powershell -ExecutionPolicy Bypass -File C:\0Telepalpation_control\SDlog\fetch_log.ps1
```

ポートや過去ログを指定するときは`-Port COM6`、`-Which PREVIOUS`を付けます。取得CSVは`C:\0Telepalpation_control\data`に`Teensyプログラム名_yyyyMMdd_HHmmss.csv`で保存されます。同秒に同名が存在するときだけ連番を付け、既存ファイルを上書きしません。

## 通信仕様 v1

ホストはLF終端の`LOG,1,IDENTIFY`を送り、ファームウェアは`LOG,1,IDENTIFY,<firmware_id>,<schema_id>`を返します。続いてホストは`LOG,1,FETCH,LATEST`または`LOG,1,FETCH,PREVIOUS`を送ります。

```text
LOG,1,FILE,<firmware_id>,<schema_id>,<source_filename>,<byte_length>,<crc32>,<epoch_seconds>
LOG,1,BLOCK,<offset>,<length>,<crc32>\n
<length bytes of payload>
LOG,1,END,<byte_length>,<crc32>
```

データブロックは最大4096 byteです。ホストは1ブロックを受信しCRCを検証してから`+`を返します。不完全または破損したブロックには`-`を返し、Teensyが当該ブロックを再送します。全体の長さとCRC、および終端情報が一致した後にだけファイルを確定します。サイズに独自の上限を設けず、ホストは一時ファイルへ逐次書き込みます。Teensy上の原本は取得後も自動削除しません。

共通のファームウェア送信処理は`LogProtocol.h`です。変換はスキーマ別の既存コンバーターを使います。

| Firmware ID | Schema | 保存形式 | 変換 |
|---|---|---|---|
| `chirp_multi-cycle_LOGtest` | `CHIRPMC1` | MC1バイナリ | `convert_multi_cycle.py` |
| `gravity_estimate_PD` | `GRAVPD1` | CSV | メタデータ・列・行数を検証してそのまま保存 |
| `fric_exp_1LSBmethod2_LOGtest` | `CSV-FRIC2` | CSV | 検証後そのまま保存 |
| `trans_ctrl_test3_LOGtest` | `TCBIN2` | TCBIN2バイナリ | `convert_trans_log.py` |
| `trans_ctrl_RFOB_Gravity_Fric2_SD` | `RFOBFR2` | バイナリ | `convert_motion_log.py` |

### RFOB Gravity Fric2 SD ログ

`trans_ctrl_RFOB_Gravity_Fric2_SD` はTeensy 4.1内蔵microSDへ、500 µs周期（2,000 Hz）、132 byte/レコードで記録します。`S`でSDファイルを準備し、正常に受理された最初の`ON`から記録を開始します。`OFF`中も同じファイルへの記録を続け、再度`ON`にしても記録番号・開始時刻・ヘッダーはリセットしません。`X`または既存の異常停止処理でフッターを書き込み、正常終了したファイルを`.bin`として確定します。

CSV先頭にはRTCから得た開始日時（RTC利用不可時は`unknown`）、開始時刻µs、制御周期、RFOB・摩擦・重力設定、角度変換、トルク制限、CAN設定、記録件数などを`# key=value`形式で記録します。CSVデータ本体は36列です。各モータの角度(rad)、角速度(rad/s)、トルク(Nm)、RFOB推定値、指令成分、フィードバック系列番号・経過時間、ゲイン、ON/OFF、状態、Fault、CAN送信・フィードバック状態フラグを含みます。`sample_index`が飛んだ位置はリングバッファの欠損箇所を示します。

取得は共通の`LOG,1,FETCH,LATEST`／`PREVIOUS`を使い、通常どおり`SDlog\fetch_log.ps1`がCRC検証後に`convert_motion_log.py`でCSVへ変換します。

同じ受信器は各通常版にも対応しています。

| 分類 | 対象プログラム | スキーマ |
|---|---|---|
| 制御 | `gravity_estimate_PD`、`trans_ctrl_notch1`～`trans_ctrl_notch5`、`trans_ctrl_test1`～`trans_ctrl_test3`、`trans_ctrl_test2_startup_diag`、`trans_ctrl_test3_LOGtest` | GRAVPD1/TCBIN2/TCBIN3 |
| 摩擦同定 | `fric_identification`、`fric_ConstVel`、`fric_ConstVel2`、`fric_exp_1LSBmethod`、`fric_exp_1LSBmethod2`、`fric_exp_1LSBmethod2_LOGtest`、`fric_StepTor`、`fric_VelRamp` | FRIC001/CONSTVL1/CSV-RAW/CSV-FRIC2/STEPTOR1/VELRAMP1 |
| システム同定 | `chirp_multi-cycle`、`chirp_multi-cycle_LOGtest`、`chirp_sd_test`、`chirp_simplified_test1` | CHIRPMC1/CHIRPSD6/CHIRPSI1 |

上記はテスト複製を含むSD有効の22スケッチです。`noSD`の2スケッチとSD記録を持たないタイマーテストは対象外です。すべて取得CSVは共通の`data`フォルダにプログラム名と取得日時で保存します。PREVIOUS取得は複数ログを選択できるスケッチで使えます。

## テスト複製

共通仕様の試験対象は`*_LOGtest`複製です。通常版スケッチの記録・転送処理にはこの試験移行を反映しません。各複製をコンパイルしてからTeensyへ一つずつ書き込み、取得時に`fetch_log.ps1`を共通して使います。実験の開始コマンドは取得試験では送信しません。

制御ログのテスト複製には、実験やCAN送信を行わずに1行のTCBIN2試験ファイルをSDへ作る`LOG,1,TESTDATA`コマンドがあります。実ログがない状態で転送と変換を検証するときだけ使います。
