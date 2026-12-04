# LuGre-RFOB 第1版 Q1 オンライン推定試験

このスケッチは、手動逆駆動中の外力推定値をSDへ記録する専用版です。MIT指令は常に既存のゼロトルク指令（Kp=Kd=0）で、推定値を指令へ加算する経路はありません。MIT量子化によるゼロ指令の実トルクコードも従来と同じです。実機への書き込み・実験は本作業では実行していません。

## モデルとパラメータ

- 正式なモデル: `../controller_optimization/estimation/estimator.py`。
- パラメータ: `backdrive_20261204_094420_477084/q1/best_params.json`、第1版、10000試行、best trial 5816。
- パラメータSHA256: `25559d3b5d889a911903c699a9b3911551075c98c4162840ca7a7e68d8ff7909`。
- `rfob_parameters.h`は固定スナップショットです。学習中のJSONを実行時に参照しません。モデル識別子、試行数、出典、SHA256をSDメタデータにも保存します。
- `lugre_rfob.h`はハードウェア非依存です。累積位置不感帯、速度入力不感帯、位置差分の帯域制限、相補融合、共通LPF、融合後不感帯、LuGre、Q1、出力不感帯をPythonと同じ順序で計算します。摩擦・出力計算の後にQ1状態、LuGre状態を更新します。
- Q1は `x += alpha * (friction - tau_fb - J*g*v - x)` の厳密ZOH形式です。速度から加速度を算出しません。`g`、`alpha`、融合・LPF係数は事前計算済みです。
- Teensyではfloat32、ホスト比較では同じヘッダーをfloat32/float64で実行します。新規取得の開始時に全状態をリセットし、最初の有効入力でPythonと同じ初期化を行います。
- CAN受信の有無によらず500 usごとに更新します。受信がない周期には同一の完全なフィードバックスナップショットを使用し、既存の20 ms通信タイムアウトを維持します。

## ファイル構成と共用範囲

新規:

- `firmware/AK80_Leptrino_RFOB_test/AK80_Leptrino_RFOB_test.ino`: 既存スケッチの派生版。CAN、安全停止、通信監視、時刻同期、取得コマンドを継承。非ゼロ励振経路は削除。
- 同フォルダーの `lugre_rfob.h`、`rfob_parameters.h`、`rfob_sd_logger.h`。
- `experiment_RFOB_test.py`、`experiment_gui_RFOB_test.py`: 既存PC実装を読み込み、ファームウェア・ログ識別子のみ切り替える起動ファイル。
- `verification/rfob_replay.cpp`、`verification/verify_rfob.py`: 記録済み入力による数値比較、初期化、異常フラグ、ログ互換性、同期CSVの確認。
- `verification/generate_rfob_parameters.py`: JSONから係数・出典付き固定ヘッダーを生成。

既存ファイルの最小変更:

- `firmware/AK80_Leptrino_backdrive_power-off/backdrive_sd_logger.h`: RFOB用の条件付きレコード・メタデータを追加。リングバッファ、SD書き込み、終了処理、取得処理は共通。既存`.ino`は変更していません。
- `convert_backdrive_sd.py`: マジックとレコード長で旧形式・新形式を判別。NaN/Inf診断レコードは異常フラグがある場合だけ保存可能。欠損数とインデックスを検証。
- `experiment_backdrive_power-off.py`: 既定値を維持した識別子の設定化、実行時間サマリーの保存、同期CSVへの追加列保持。
- `../SDlog/fetch_log.ps1`: 既存のCRC検証付きバイナリ受信に`RFOB001`を追加。

Leptrino通信、GUI本体、時刻同期、バイナリ転送は二重実装していません。既存GUI・既存スケッチは従来の識別子と48バイト形式を引き続き使用します。

## ログと時間計測

| 項目 | 旧形式 | RFOB形式 |
|---|---|---|
| schema | BACKDRV1 | RFOB001 |
| header magic | BACKSD01 | RFOBSD01 |
| footer magic | ENDBD001 | ENDRF001 |
| レコード | 48 bytes | 68 bytes |
| header / footer | 36 / 28 bytes | 36 / 28 bytes |
| レコードレート | 96,000 bytes/s | 136,000 bytes/s |

RFOB形式は旧レコード48バイトの後ろに、`tau_ext_hat_nm`、`velocity_hat_rad_s`、`tau_friction_hat_nm`（float32）、`estimator_execution_time_us`、`estimator_fault`（uint32）を追加します。ABIはC++のstatic_assertとPythonのstructで検証します。旧専用リーダーは新形式を拒否します。更新した共通リーダーは両形式を読めます。

SD内のファイル名は共有ロガーの`BACKDRV_000001.bin`形式を継承します。旧・新両形式の通し番号で衝突を防ぎ、取得時は各ファームウェアが自身のマジック・レコード長に一致するファイルを選びます。

リングは4096件（278,528 bytes、約2.048秒）、128件単位でloopからSDへ書き込みます。取得中のサンプル単位シリアル送信はありません。停止後にCRC検証付きでダウンロードします。

`teensy_raw.csv`が2 kHzの正本です。推定値と、同じ呼び出しに使用した位置・速度・MITフィードバックトルク・受信時刻を同じ行へ記録します。通常の同期CSVでは従来の入力列はLeptrino時刻へ補間されますが、推定器列は最近傍の実サンプルを保持し、対応する`estimator_input_timestamp_us`、`estimator_input_position_rad`、`estimator_input_speed_rad_s`、`estimator_input_tau_fb_nm`も付けます。推定値の検証にはこの組またはraw CSVを使用してください。

停止後の`RFOB_TIMING`をPCが`sync_info.json`の`rfob_timing`に保存します。

- `estimator_mean_us` / `estimator_max_us`: 推定器update単体（有限性検査を含む）の平均・最大。
- `control_mean_us` / `control_max_us`: 2 kHz処理を実行する通信ISRの入口から、CAN受信ポーリングと制御ISR終了までの平均・最大。待機・停止移行周期も取得中は含みます。残り4回の100 us受信専用ISRやloopのSD処理は含みません。
- `period_overruns`: 上記2 kHzコールバックが500 us以上となった回数。
- `estimator_faults`: 推定器のNaN/Inf等の異常回数。異常サンプルをフラグ付きでキューへ入れ、既存の`NONFINITE_CONTROL`停止へ移行します。

計測は`micros()`で分解能1 us、計測呼び出しのオーバーヘッドを含みます。従来の100 us通信ISR締切、制御ギャップ監視、非常停止・CAN異常停止を維持しているため、500 us未満でも安全停止する場合があります。締切を緩和して実験を継続しないでください。

欠損は既存の`attempted / recorded / dropped`とsample_indexの欠番で確認します。CAN異常は既存の`teensy_stop_result`内のCAN/ACK/TX/RXカウンターで確認します。異常終了でもrawバイナリ、変換CSV、停止情報を残し、正常試験として扱いません。

## ビルド・オフライン検証

作業ディレクトリを`C:\0Telepalpation_control`とし、PowerShellで実行します。

```powershell
& 'C:/Program Files/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe' compile --fqbn teensy:avr:teensy41 --config-file build/diagnostics-arduino-cli.yaml --build-path C:/0Telepalpation_control/build/AK80_Leptrino_RFOB_test AK80-Leptrino_exp_sync/firmware/AK80_Leptrino_RFOB_test
& C:/Python/.venv/Scripts/python.exe AK80-Leptrino_exp_sync/verification/verify_rfob.py
```

検証は実機へ接続しません。公式Pythonファイル・JSON・NPZは読取のみで、Python/Numbaのキャッシュも作業ルート内のbuildへ出します。結果は`data/rfob_validation_<timestamp>/report.json`に保存します。入力・C++出力バイナリと使用JSONも保存します。判定閾値は倍精度最大誤差1e-9 Nm、単精度1e-3 Nmです。これはオフライン移植検証の閾値であり、実機性能の許容値ではありません。

今回の確認結果:

- 新規RFOB版・既存逆駆動版ともTeensy 4.1 / Teensyduino 1.60.0でビルド成功。
- RFOB版のRAM2使用量290,944 bytes、RAM1のローカル変数用空き393,344 bytes。
- コンパイラ警告は既存FlexCAN_T4と共有ロガーの`strncpy`警告。
- 記録済み278,982サンプル: 倍精度最大2.1316e-14 Nm、RMS 1.1230e-15 Nm。単精度最大2.5375e-4 Nm、RMS 3.4965e-5 Nm。
- 同一CAN入力を5周期保持する再生、静止・反転・不感帯入力、全状態リセット、NaN/Inf検出、旧・新ログ変換と同期CSVの入力対応を確認。
- これらはホスト上の比較結果です。Teensyの浮動小数演算/FMA/libmによる差と実行時間は実機で確認する必要があります。実機の時間・超過・欠損・CAN異常は未計測です。

詳細は`rfob_compile.log`、`backdrive_regression_compile.log`、`rfob_verification.log`と、最終検証フォルダーの`report.json`を参照してください。

## 実機手順（ユーザーが実施）

1. 既存と同じCAN2/ID2の80B、CAN終端・非常停止・SDカード・Leptrino配線を確認します。モータ選択を変更する場合は新しい`.ino`の`MOTOR_SELECT`だけを既存条件に合わせ、再ビルドします。
2. 新しい`.ino`をArduino IDEで開き、Teensy 4.1へ手動で書き込みます。元の逆駆動スケッチを選ばないよう確認します。
3. 作業ルート内の`AK80-Leptrino_exp_sync`で次を実行します。COM4/COM10は既存の既定値です。

   ```powershell
   & C:/Python/.venv/Scripts/python.exe experiment_gui_RFOB_test.py
   ```

4. Teensy/Leptrino接続と`communication online`、SD READYを確認します。既存GUIと同じゼロ校正を行い、Initiate Experimentを押します。開始前の時刻同期後、ゼロトルクのまま手で逆駆動します。まず短い取得で停止・保存まで確認します。
5. End & Saveで終了します。終了後同期、SDのCRC検証付き転送、変換が終わるまで待ちます。保存先は既存の`data/<timestamp>/`です。異常時はAbortまたは既存の非常停止を使用します。
6. `sync_info.json`で実行時間・CAN異常・停止理由・欠損を確認し、`teensy_raw.csv`でMIT指令ゼロ、推定器異常フラグゼロを確認します。生成数=記録数、dropped=0、period_overruns=0を確認してください。
7. 静止・低速・反転を含む手動逆駆動で、同期済みLeptrino信号と推定値の誤差・遅れを評価します。力センサの符号・座標・慣性補正は正式なデータ処理側の定義に合わせてください。生のMzをそのまま外力正解と決めないでください。生ログと同期情報は再解析用に残します。

手動変換・再同期（PCの大量オンライン送信は不要）:

```powershell
& C:/Python/.venv/Scripts/python.exe convert_backdrive_sd.py data/<timestamp>/teensy_raw.bin -o data/<timestamp>/teensy_raw.csv
& C:/Python/.venv/Scripts/python.exe experiment_RFOB_test.py --resync data/<timestamp>
```

次版のQ1パラメータへ切り替えるときは、明示的に選んだJSONを次の生成器へ渡し、ヘッダーを更新してから、同じ参照モデルに対する再生比較とビルドを行ってください。Q2への変更はこの生成器では拒否します。検証スクリプトの比較対象JSONも選んだ版に合わせる必要があります。

```powershell
& C:/Python/.venv/Scripts/python.exe verification/generate_rfob_parameters.py <selected_best_params.json> -o firmware/AK80_Leptrino_RFOB_test/rfob_parameters.h
```
