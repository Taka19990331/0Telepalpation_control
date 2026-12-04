# AK80 backdrive_power-off

AK80を能動的に動かさず、外部から手動で逆駆動したときのセンサ値を同期記録する実験プログラムです。チャープ等の加振指令は使いません。取得項目と同期済みCSVの列は既存のMIT_test実験に合わせています。

## 動作

- Teensyは実験開始前の待機中も、取得中も、AK80へMITトルク指令 `0 Nm` を送ります。取得中に位置・速度の目標値や加振トルクを指令しません。
- `power-off`はファイル名の識別キーワードです。計測中にモータ電源を切る意味ではなく、MIT通信を有効にしてゼロトルク指令を継続します。
- GUIの`Initiate Experiment`でLeptrinoのPCロギングと事前SYNCを行い、TeensyのSD記録を開始してから手動逆駆動計測に入ります。
- 実験中のTeensyサンプルはDMAMEMリングバッファからSDへ保存し、サンプルごとのUSB送信は行いません。LeptrinoはPCへ連続記録し、GUI波形表示も維持します。
- GUIの`End & Save`で計測停止、SDログ確定、事後SYNC、Leptrinoログ終了、CRC付きSD回収、CSV変換、同期CSV生成を順に行います。計測時間はGUI操作で任意です。
- `Abort Experiment`は中断理由を記録してSDとLeptrinoのrawログを回収します。中断データは正常終了と区別され、統合同期CSVを完了データとして作りません。ゼロ点補正は測定開始前に実行できます。
- AK80のMIT通信を開始してゼロトルクを周期送信する構成です。取得終了時には既存ファームウェアと同様にゼロトルク送信後にモード終了コマンドを送ります。

## 実行

1. Teensy 4.1に対応するSDカードを装着します。Arduino IDEで`firmware/AK80_Leptrino_backdrive_power-off`を開き、`AK80_Leptrino_backdrive_power-off.ino`をTeensy 4.1へ書き込みます。使用するモータに応じて`MOTOR_SELECT`を設定してください（初期値`80B`）。
2. `experiment_backdrive_power-off.py`の冒頭にあるTeensy/Leptrino COMポートを環境に合わせます。
3. `python experiment_gui_backdrive_power-off.py`でGUIを起動します。AK通信がonlineになったら必要に応じて`Zero Calibration`を押し、`Initiate Experiment`を押します。
4. 手動でセンサを逆駆動し、終了したい時点で`End & Save`を押します。

## 出力

実験ごとに次のファイルを保存します。

- `teensy_raw.bin`: CRC32検証後に回収したBACKDRV1固定長バイナリログ。
- `teensy_raw.csv`: 制御周期時刻、角度・速度・トルク、サンプル番号、AK CANフィードバック時刻・連番・経過時間・生値。`pc_receive_timestamp_ns`は空欄です。
- `teensy_raw_metadata.txt`: ファームウェア、スキーマ、モータ、制御周期などのSDログメタデータ。
- `leptrino_raw.csv`: 生の6軸値とゼロ補正値、および既存の受信時刻・バッチ情報。
- `sync_pre.csv` / `sync_post.csv`: 各100回のSYNC試行。PC送信直前・応答受信直後の時刻も含みます。
- `fetch_log.txt`: SDバイナリ回収のログとCRC32検証結果。
- `sync_info.json`: 実験条件、ゼロトルク要求値とCANエンコード値、時刻定義、同期係数、カウンタ、診断情報、終了状態。
- `sync_diagnostics.csv`: 欠損・異常・統合時に除外したLeptrinoサンプルと理由、通信統計。
- `AK80_Leptrino_backdrive_power-off_<日時>.csv`: 既存列を維持した統合同期データ。末尾に受信時刻、補間元サンプル番号・時刻、フィードバック情報を追加します。

`chirp_index`と`phase`列は互換性のため残し、どちらも0です。モータ指令の要求値は0 Nmですが、MITエンコード後の離散値をメタデータに記録します。要求値はエンコード後の指令値や実際の発生トルクが厳密に0 Nmであることを保証しません。

BACKDRV1はMIT_testとは異なるファームウェアID、スキーマID、`BACKDRV_` SDファイル接頭辞を使います。終了時はフッターのattempted/recorded/dropped数、サンプル番号、ファイルサイズ、CRC32、stop reason、前後SYNCを照合します。異常終了でも確定済みSDファイルとLeptrino rawログは保持します。SD保存が確認できない場合は、以前のファイルを今回の実験データとして回収しません。

## オフライン再同期

保存済みrawログから、機器へ接続せずに統合同期CSVを再生成できます。既存のrawログや統合同期CSVは上書きしません。

```powershell
python .\experiment_backdrive_power-off.py --resync ".\data\20261202_170000_000000"
```

Leptrino回帰は既定で`time_pc_ns`（パケット解析時刻）を使います。`--leptrino-time-mode read_end`は読み取りバッチ終了時刻、`robust`はHuber重み付き回帰を選びます。`--feedback-time`を付けると、重複した制御周期スナップショットを独立サンプルとして数えず、ユニークなAKフィードバック連番ごとの解析CSVも生成します。各AKフィードバック時刻に対する最近傍Leptrinoサンプルと時刻差を記録し、物理的な応答遅延は補正しません。

post-SYNCがないフォルダも再同期できますが、その場合Teensyクロックのドリフト補正は行わず、使った基準と制約を出力に明記します。SD回収時刻をサンプル時刻として使わず、TeensyのISR内`micros()`を前後SYNCで補正します。AK内部計測時刻やLeptrino内部遅延は推測で補正しません。

Teensyサンプルは2 kHzです。記録中はTeensyのCOMポートをシリアルモニタ等で開かないでください。
