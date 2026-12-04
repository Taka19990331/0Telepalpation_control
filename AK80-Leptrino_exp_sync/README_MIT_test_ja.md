# AK80 MIT_test

AK80のMITモードでトルク指令を与え、TeensyのフィードバックとLeptrinoの6軸計測値を同期記録する実験プログラムです。既存の手動チャープ実験はそのまま残しています。

## 実験条件

- 対数チャープ: 0.5〜100 Hz、20秒
- 振幅: 0.3、0.5、0.7、1、3、5 Nm（各3試行、計18試行）
- 各試行の前後にゼロトルクを1秒ずつ保持
- MITゲイン: Kp=0、Kd=0
- 制御周期: 2 kHz（500 µs）
- 1試行22秒、全体6分36秒

振幅順に各3回を連続実行します。Initiate後に全試行が自動で進み、試行間でTeensyまたはLeptrinoの記録を停止・再開しません。Leptrinoの記録は開始前同期を始める直前に開始し、実験後同期が終わってから停止します。

## 実行

1. Arduino IDEで`firmware/AK80_Leptrino_MIT_test`を開き、`AK80_Leptrino_MIT_test.ino`を対象のTeensy 4.1へ書き込みます。モーター選択はスケッチ冒頭の`MOTOR_SELECT`で設定します（初期値は`80B`）。
2. `experiment_MIT_test.py`冒頭のTeensy/Leptrino COMポートをPCに合わせます。
3. `python experiment_gui_MIT_test.py`を起動し、Teensyのモーター通信がonlineになったら`Initiate Experiment`を押します。必要ならInitiate前に`Zero Calibration`を実行します。
4. 進捗が18/18になるまで実験装置に触れずに待ちます。完了後、同期済みCSVの保存先が表示されます。

## 記録データ

各試行には`chirp_index`（1〜18）と`phase`（0=加振前保持、1=チャープ、2=加振後保持）が付きます。データ項目は既存実験と同じです。AKの位置・速度・指令トルク・AK内部のトルク推定値、およびLeptrinoのFx〜Mzとゼロ補正列を出力します。トルク推定値とLeptrino実測トルクは別の信号です。

Teensyは制御サンプルをUSBへ逐次送信せず、SDカードへバイナリ記録します。実験完了後にLeptrino記録を閉じてからTeensyのSDログをCRC検証付きで転送し、CSVに変換して時刻同期します。各実験フォルダには`teensy_raw.bin`、`teensy_raw.csv`、`teensy_raw_metadata.txt`、`leptrino_raw.csv`、`sync_pre.csv`、`sync_post.csv`、`sync_info.json`、`sync_diagnostics.csv`、同期済みCSVを保存します。Teensy CSVの`pc_receive_timestamp_ns`は記録しないため空欄です。Teensy時刻は前後100回のSYNCから求めたアフィン変換でPC時刻へ対応付けます。

中断時も、TeensyがSDログを確定できれば取得済みバイナリと変換CSVを保存します。転送できなかった場合でもTeensyのSDカード上のログは残ります。`sync_info.json`に完了状態や転送・変換の結果を記録します。同期済みCSVのファイル名は`AK80_Leptrino_MIT_test_<日時>.csv`です。

保存済みデータから、機器へ接続せずに同期CSVを再生成できます。

```powershell
python experiment_MIT_test.py --resync "data\<実験フォルダ>"
```

再同期処理は生ログを上書きしません。同期係数、推定Leptrinoサンプリング周波数、ドリフト、受信・フィードバック診断値は`sync_info.json`に保存し、同期対象から外したLeptrinoサンプルと理由は`sync_diagnostics.csv`に記録します。

実験中もTeensyとのUSB通信は操作・状態通知・同期に使うため、計測中に同じCOMポートをシリアルモニタ等で開かないでください。実験後のSDログ転送中はGUIがTeensyポートを一時的に閉じ、転送完了後に再接続します。トルク上限は既存スケッチを踏襲して15 Nmです。実機の安全性・応答・SD記録性能・同期精度は未検証のため、モーター選択、SDカード、機械的拘束、通信状態を実験前に確認してください。
