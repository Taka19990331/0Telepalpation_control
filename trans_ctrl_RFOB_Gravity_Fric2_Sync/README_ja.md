# Teensy・Leptrino 同期実験システム

## 構成

- `trans_ctrl_RFOB_Gravity_Fric2_Sync/`：Teensy 4.1用スケッチ、制御器、RFOBFR3 SDロガー
- `experiment.py`：Teensy操作、Leptrino取得、同期、Fetch、変換、データ統合を行う共通APIとCLI
- `experiment_gui.py`：Tkinter操作画面とLeptrinoライブ表示
- `../data_sync/`：日時別の実験データ保存先

制御演算、CAN処理、500 µs制御周期、100 µs受信ポーリング、SDリングバッファ、共通CRC Fetchは既存実装を基にしています。スキーマはRFOBFR3です。RFOBFR2も既存変換器で引き続き変換できます。

## 起動・アップロード

Teensy用フォルダ名と`.ino`名は同一です。Arduino CLIでのコンパイル例：

```powershell
cd C:\0Telepalpation_control
arduino-cli compile --fqbn teensy:avr:teensy41 .\trans_ctrl_RFOB_Gravity_Fric2_Sync\trans_ctrl_RFOB_Gravity_Fric2_Sync
```

アップロード後、GUIを起動します。

```powershell
cd C:\0Telepalpation_control\trans_ctrl_RFOB_Gravity_Fric2_Sync
python experiment_gui.py
```

CLIは `python experiment.py --cli` です。操作語は `communication_on`、`gravity`、`tare`、`start`、`status`、`stop`、`fetch`、`communication_off`、`exit` です。既定ポートはTeensy COM4、Leptrino COM10です。必要に応じて `--teensy-port` と `--leptrino-port` を指定します。

## 操作

1. 実験者がモータとセンサの電源、機構状態を確認します。
2. Communication ONでモータ通信を開始し、M1/M2双方のフィードバックを確認します。
3. Start Gravity Modeで重力補償を開始します。RFOB推定は継続し、各KR/KFゲインはゼロです。
4. Zero Calibrationで直近約0.5秒分のLeptrinoサンプル平均をゼロオフセットとして設定します。
5. Start ExperimentでLeptrino記録、前同期、実験開始を行います。Teensy制御周期に基づきmode 1/2/3を各15秒実行し、合計90,000周期をSDに記録します。
6. 実験終了後、Teensyはmode 3の制御とCAN通信を維持します。GUIにExperiment Completedが表示された後、Controller & Communication OFFを押すと制御停止、CRC付きSD Fetch、CSV変換、同期・統合、Teensy再接続を行います。

条件は `experiment.py` 冒頭の `EXPERIMENT_SEQUENCE`、ゲインはArduino側 `controller.h` の `ModeGains` で変更します。実行時状態・ゲインはTeensyから取得します。

## データ

1実験につき `teensy.bin`、`teensy.csv`、`leptrino.csv`、`synchronized.csv`、`sync_pre.csv`、`sync_post.csv`、`sync_info.json`、`fetch_log.txt`、`report.txt` を保存します。TeensyとLeptrinoの計測時間が重なる範囲だけを統合し、Teensyの連続量を同じmode内で線形補間、離散量を直前値保持します。記録欠損区間が3 msを超える場合は補間対象から外し、外挿しません。

Teensy CSVは既存36列と `mode_id`、アンラップ時刻、ドリフト補正PC時刻、共通時刻を含みます。Leptrino CSVはロガー既存列、各軸のtare補正値、PC推定時刻、共通時刻を含みます。`synchronized.csv` はLeptrinoサンプル基準です。

同期は前後各100回のソフトウェアSYNC、最小RTTの中点、micros()アンラップ、前後点による一次ドリフト補正です。センサ内部・USB遅延を含む絶対時刻精度は評価していません。

## コマンド

Teensyは既存の `S`、`ON`、`OFF`、`STATUS`、`X`、ゲイン設定、`LOG,1,IDENTIFY`、`LOG,1,SYNC`、`LOG,1,FETCH,LATEST` に加え、`EXP_CONFIG,1:30000,2:30000,3:30000`、`EXP_START`、`EXP_STATUS` を受け付けます。共通LOG転送プロトコルは変更していません。

## 実機確認状況

実機アップロードおよびモータを駆動する45秒エンドツーエンド試験は、実験者が機構を確認できる状態で行う必要があります。現段階ではソース実装とデスクトップ側の最小実行確認までを対象とし、実測周波数、記録件数、RTT、ドリフト、Fetch結果は実機試験後に `sync_info.json` と `report.txt` で確認してください。
