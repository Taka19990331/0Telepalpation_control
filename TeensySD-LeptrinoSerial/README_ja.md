# Teensy SD と Leptrino の時刻同期試験

## 目的

モータを使わず、Teensy 4.1の2 kHz SDロギングとLeptrino 6軸センサのPCロギングを同時に行い、共通のPC単調時刻へ変換する試験システムです。既存のセンサクラスとSDlogのCRC付き転送プロトコルを利用します。

## ファイル

- `Teensy_sync_test/Teensy_sync_test.ino`: 2 kHz疑似データ取得、SD記録、LOGコマンド
- `sync_logger.py`: 同時収録、SYNC試行、時刻変換、補間統合
- `convert_sync_log.py`: SYNC0001バイナリの検証とCSV変換
- `run_sync.ps1`: PowerShell起動用
- `../SDlog/fetch_log.ps1`: SDlog共通転送。SYNC0001変換と出力先指定に対応

## 時刻と通信

SYNCはPCから`LOG,1,SYNC\n`を送り、Teensyが認識した直後の`micros()`値を`LOG,1,SYNC,<timestamp_us>`で返します。同期PC時刻はLeptrinoロガーと同じ`time.perf_counter_ns()`です。各試行のRTTは送受信時刻差、PC対応時刻は往復時刻の中点とし、RTT最小試行を代表値にします。SYNCはループ側で処理し、割り込み内からUSBシリアル通信を行いません。

Teensyのraw `micros()`値は32 bitで周回するため、PC側で差分をアンラップします。計測前後の最小RTT試行を結ぶ一次変換でドリフトを推定し、前同期オフセットだけの時刻も比較用に残します。半RTTはPC–Teensyの中点推定不確かさの目安であり、センサ内部・USB遅延や力学イベントを含む絶対同期精度ではありません。

Leptrinoの`time_pc_ns`は既存ロガーの`time.perf_counter_ns()`で、受信側処理時刻です。`time_sensor_s`は`sample_index / 1200 Hz`の推定時刻です。元列を保持し、サンプル番号由来時刻をPC受信時刻へ一次近似して対応付けます。この対応は固定通信遅延やセンサフィルタ遅延を除きません。

Teensyコマンド: `LOG,1,IDENTIFY`, `LOG,1,SYNC`, `LOG,1,START`, `LOG,1,STOP`, `LOG,1,STATUS`, `LOG,1,FETCH,LATEST`。停止応答はSDフッタを書き込み、syncした後に返ります。ログは64 byteヘッダ、28 byte/レコード (CRC32付き)、16 byteフッタです。SDファイル名は`SY0000.BIN`形式です。

## セットアップと実行

Arduino IDE/CLIでTeensy 4.1を選択し、`Teensy_sync_test/Teensy_sync_test.ino`をコンパイル・アップロードしてください。スケッチは既存の`C:/0Telepalpation_control/SDlog/LogProtocol.h`を参照します。Pythonには既存ロガー依存の`pyserial`が必要です。

この環境ではArduino CLI 1.5.1とTeensyコア1.62.0を使いました。通常のCLIビルドでTeensyのPCHメモリマップエラーが出る場合は、PCH生成フックを空にしてビルドできます。

```powershell
arduino-cli compile --fqbn teensy:avr:teensy41 --build-path C:\0Telepalpation_control\build\sync-test --build-property 'recipe.hooks.sketch.prebuild.1.pattern=' C:\0Telepalpation_control\TeensySD-LeptrinoSerial\Teensy_sync_test
arduino-cli upload --fqbn teensy:avr:teensy41 --port COM4 --input-file C:\0Telepalpation_control\build\sync-test\Teensy_sync_test.ino.hex
```

通常の10秒計測:

```powershell
powershell -ExecutionPolicy Bypass -File C:\0Telepalpation_control\TeensySD-LeptrinoSerial\run_sync.ps1
```

引数の例:

```powershell
powershell -ExecutionPolicy Bypass -File C:\0Telepalpation_control\TeensySD-LeptrinoSerial\run_sync.ps1 -TeensyPort COM4 -LeptrinoPort COM10 -Duration 30 -SyncTrials 100 -OutputDir C:\0Telepalpation_control\data_sync
```

Teensy照会のみ:

```powershell
powershell -ExecutionPolicy Bypass -File C:\0Telepalpation_control\TeensySD-LeptrinoSerial\run_sync.ps1 -SyncOnly
```

各実行は`data_sync/yyyyMMdd_HHmmss_ffffff`に保存します。主な成果物は`teensy.bin`, `teensy.csv`, `leptrino.csv`, `sync_pre.csv`, `sync_post.csv`, `sync_info.json`, `teensy_synced.csv`, `leptrino_synced.csv`, `synchronized.csv`, `report.txt`です。グラフは追加パッケージなしでSVG保存します。

- `teensy.csv`: `sample_index,timestamp_us,sine_1Hz,sine_10Hz,sine_50Hz,square_1Hz`
- `teensy_synced.csv`: 上記に`timestamp_us_unwrapped,timestamp_pc_offset_only_ns,timestamp_pc_drift_corrected_ns,time_common_offset_only_s,time_common_s`を追加
- `leptrino.csv`: 既存ヘッダ`sample_index,time_sensor_s,time_pc_s,time_pc_ns,Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm`
- `leptrino_synced.csv`: 元列を保ち、`timestamp_pc_est_ns,time_common_rx_s,time_common_s`を追加
- `sync_pre.csv` / `sync_post.csv`: `trial_index,t0_ns,t1_ns,teensy_us,teensy_us_unwrapped,rtt_ns,pc_mid_ns,offset_ns`
- `synchronized.csv`: `time_common_s,leptrino_sample_index`, Leptrinoの6軸、補間した`teensy_sine_1Hz,teensy_sine_10Hz,teensy_sine_50Hz,teensy_square_1Hz`

統合CSVはセンサ推定時間で重なる区間に限り、連続Teensy波形を線形補間し、矩形波を直前値保持します。外挿はしません。

## 実機検証結果 (2026-11-25)

Teensy 4.1用ファームウェアをArduino CLIでコンパイルし、COM4へアップロードしました。初回はLoaderにHEXではなくスケッチ名を渡して失敗しましたが、コンパイル済みHEXを明示して成功しました。最終ソースは警告なしで再コンパイル・再アップロードし、追加の100回SYNCと10秒同時計測も完了しました。

最終版の前に実施した所定の検証セットは、10秒×3回、60秒×1回、120秒×1回です。最終版で10秒をもう1回実施しました。計6回の同時計測結果は次のとおりです。

- Teensy実効周波数: 1,999.978–1,999.981 Hz。行数は各10秒で20,001–20,002、60秒で120,000、120秒で239,999。記録したサンプル番号の欠損は全回0。
- Leptrino PC受信実効周波数: 1,199.995–1,200.133 Hz。受信フレーム診断は全回BCC/長さ/フレーミングエラー0、rejected_samplesは各回1。
- 1,200回のSYNC試行（各計測の前後100回）をまとめたRTT: 最小0.2596 ms、中央値0.3254 ms、平均0.3473 ms、最大1.322 ms。個別計測の前同期RTT中央値は0.310–0.332 ms。
- 前後同期の最小RTT代表値から推定したクロックドリフト: 9.262–10.833 ppm。
- 同一計測内の最小RTT代表オフセット変化: 10秒では約93–109 µs、60秒で571 µs、120秒で1.145 ms。約10 ppmのドリフト傾向と整合しますが、各対応時刻の半RTT不確かさも約0.13–0.18 msあります。ファームウェア再アップロードでTeensyのmicros()原点がリセットされるため、別ブート間の絶対オフセットは直接比較しません。
- 60秒・120秒計測でもSD転送CRC検証、バイナリからCSV変換、統合CSV生成が完了。各同時計測フォルダに9種類のSVGグラフを保存。
- 配布用PowerShellラッパーもCOM4/COM10で1秒のエンドツーエンド試験を行い、SD取得と統合まで完了。

実験フォルダは`data_sync/yyyyMMdd_HHmmss_ffffff`にあり、個別の実測値・ポート診断・時刻変換係数は各`sync_info.json`、概要は`report.txt`に保存しています。rejected_samplesの1件は各実行で観測された拒否フレーム数です。センサ内部・USB遅延が原因か、ストリーム開始時のフレームかは既存ロガーが拒否理由を区別していないため未確定です。

同期精度の評価では、Teensy時刻とPC単調時刻の対応を往復通信中点で推定しました。力センサとTeensyへ同時に与える物理イベントを測っていないため、Leptrinoセンサ内部の時刻遅延を含む絶対同期誤差は評価していません。短い1秒試験ではドリフト推定が不安定になり得ます。実験判断には10秒以上の実測値を用いてください。

## 既存システムへ取り込む際

モータ制御ファームウェアに導入する場合は、共通LOGコマンド処理で同じSYNC応答を追加し、2 kHz制御/記録ISRとSD書込み処理を変更しないこと。まず同期要求処理の競合とバッファ余裕をベンチ試験してください。この試験スケッチ自体はモータ、CAN、補償、RFOBを含みません。
