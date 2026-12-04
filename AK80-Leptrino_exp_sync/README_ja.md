# AK80 + Leptrino 同期チャープ同定

MITモードで18試行を連続自動実行する追加プログラムは[README_MIT_test_ja.md](README_MIT_test_ja.md)を参照してください。既存の手動チャープ実験は以下の説明どおりです。

チャープ加振を行わず、AK80へ常時0 Nmを指令して外部からの手動逆駆動を計測する実験は[README_backdrive_power-off_ja.md](README_backdrive_power-off_ja.md)を参照してください。

Teensy 4.1でAK80をチャープ加振し、AK側の位置・速度・入力トルク指令・AKフィードバックのトルク推定値と、Leptrinoの6軸実測値を同期して記録します。15回を1実験とし、ローター位置は各チャープの前に手動で調整します。

## フォルダ

- `firmware/AK80_Leptrino_Chirp_Sync/AK80_Leptrino_Chirp_Sync.ino`: Teensy 4.1用スケッチ。元の `chirp_multi-cycle_noSD` のCAN通信、AKフィードバック変換、チャープ計算、保持制御、異常停止を流用し、1回ずつの手動開始とシリアルサンプル出力を追加。
- `experiment_gui.py`: GUI。
- `experiment.py`: GUIから使う同期取得・統合処理。
- `leptrino_logger.py`: `Leptrino_logger`から流用したPFSセンサドライバ。
- `data/`: 実験ごとの出力フォルダ。

## 準備と実行

1. Arduino IDEで`firmware/AK80_Leptrino_Chirp_Sync`フォルダを開き、対象Teensy 4.1へ書き込みます。モーター選択、CANポート、チャープ条件、制御ゲイン、トルク上限はino冒頭で設定します。標準設定は元のプロトコルと同じく`MOTOR_SELECT="80B"`です。
2. `experiment.py`冒頭の`TEENSY_PORT`と`LEPTRINO_PORT`をPC上のCOMポートに合わせます。Leptrinoは既定で1200 Hz、Teensyは2000 Hzです。
3. Python 3環境に`pyserial`を入れ、`python experiment_gui.py`を実行します。
4. Teensyの起動後、自動再接続でモーター通信が`communication online`になるまで待ちます。必要なら開始前にLeptrinoのZero Calibrationを実行します。
5. `Initiate Experiment`を押します。PCは同期試行を行ってからTeensyの実験セッションを開始します。Leptrinoは連続して読み取りますが、CSV書き込みは各チャープ中だけ行います。
6. GUIの案内に従い、ローター位置を合わせて`Start Chirp`を押します。各チャープ後は`n/15 chirp done. Set the rotor position and press Start Chirp.`と表示されます。位置調整後、次のチャープを手動で開始します。
7. 15回目の終了後に事後同期とCSV統合が行われ、保存先とファイル名がGUIに表示されます。

GUIの`Abort Experiment`は実験を停止します。未完了実験の一時取得データは統合CSVとして確定しません。完了後、実験フォルダには統合CSVを1つだけ残します。

## 出力CSV

CSV冒頭の`#`行に実験日時、取得条件、同期情報、Leptrinoゼロオフセット、同期誤差等を記録し、その後にヘッダーと統合データ行を記録します。ローターの手動位置調整中はLeptrinoの読み取りとサンプル番号更新を続け、CSVへの書き込みを止めます。次のチャープ開始時もセンサ時刻・サンプル番号は連続しているため、調整にかかった時間を圧縮せず同期を維持できます。各データ行はLeptrinoのサンプル時刻を基準にし、Teensy値を共通クロック上で線形補間します。

- `teensy_input_torque_nm`: AK80へ送ったトルク指令（チャープと位置保持制御の合成値）。
- `ak_output_torque_estimate_nm`: AK80 CANフィードバックから復号したトルク推定値。Leptrino実測トルクとは別の信号です。
- `Fx_N`〜`Mz_Nm`: Leptrinoの6軸実測値。`*_tare`列には開始前にZero Calibrationしたオフセットを差し引いた値を記録します。
- `chirp_index`: 1〜15。`phase`: 0=前保持、1=チャープ、2=後保持。

同期は開始前・終了後の最小RTT時刻対応を使い、Teensyクロックの線形ドリフトを補正します。LeptrinoはPC受信時刻とサンプル番号から時刻を推定します。センサ内部およびUSB伝送の遅延はこのソフトウェア同期では補正していません。

## メモ

- Teensyの高頻度サンプルはUSBシリアルでPCへ送ります。通信中はシリアルモニタ等で同じCOMポートを開かないでください。
- 完了処理でTeensyサンプルキューのオーバーランを確認します。1件以上ある場合、GUIは保存成功と表示しません。
- この実装は既存プロジェクトの設定・データ取得構成を引き継いだもので、実機での安全性・応答・同期精度の検証を代替しません。トルク上限、機械的可動域、モーター選択、通信を実験前に確認してください。
