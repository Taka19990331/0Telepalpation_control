# AK80-8 微小位置ディザ実験（DITHER1）

AK80-8 KV60、80B、CAN2、Motor ID2専用。Teensy 4.1の同じファームウェアで、Arduino IDEだけのMANUAL試験と、Leptrino同期計測のACQUISITION試験を切り替える。

この実装はコンパイル・ホストテスト済み。実機へ書き込み、モータ駆動、USB抜き差し、SDカード実測、Leptrino実測は実施していない。実時間性能の確認は末尾の評価手順に従う。

## ファイルと既存処理の扱い

新規ファイル：

- `experiment_Dither_test.py`：1回のディザ実験、設定照合、前後100回SYNC、回収、アフィン同期、再同期。
- `experiment_gui_Dither_test.py`：COM、矩形／正弦、振幅、ディザ周波数、極配置／直接ゲイン、時間を設定。
- `convert_Dither_test_sd.py`：DITHER1検証とraw・物理量CSV変換。
- `README_Dither_test_ja.md`、`dither_compile.log`、`dither_verification.log`。
- `firmware/AK80_Leptrino_Dither_test/AK80_Leptrino_Dither_test.ino`。
- 同ディレクトリの `dither_parameters.h`、`dither_controller.h`、`dither_mit_protocol.h`、`dither_sample.h`、`dither_ring_buffer.h`、`dither_plotter.h`、`dither_sd_logger.h`、`dither_diagnostics.h`。
- `tests/test_dither_controller.cpp`、`test_dither_mit_protocol.cpp`、`test_dither_ring_buffer.cpp`、`test_Dither_test_logging_sync.py`。
- 追加の統合検証：`tests/test_dither_firmware.cpp`、`verification/verify_dither_host.py`。実際のinoをホスト用CAN／USB／SD代替で動かす。実機へ接続しない。

変更した既存ファイルは `../SDlog/fetch_log.ps1` のみ。既存switchへDITHER1分岐を追加し、CRC検証済みペイロードを`.bin`として残す。既存分岐と `LogProtocol.h` は変更していない。既存実験ファイル、ユーザーの既存変更も維持した。

MIT_testから、FlexCAN_T4設定、キュー付きwrite、TX滞留検出、受信ポーリング、フレームデコード、CANエラー監視、位置境界・非物理的ジャンプ検出、通信タイムアウト、FC／FDとキュー排出による停止、停止失敗時の再始動ロックを流用した。AK60／複数モータ処理、チャープ自動連続試行、15 Nmのチャープ用指令制限は新実験へ持ち込んでいない。RFOB_control_v2のコードはコピーしていない。

PythonのLeptrino取得クラスは既存 `experiment_MIT_test.LepAcquisition` を直接importし、既存 `leptrino_logger.py` を利用する。センサ通信を二重実装していない。前後SYNC、RTT、時刻ラップ処理、アフィン同期、同期除外診断はMIT_testを基に新実験へ適合した。

## 最初の実機試験に関する条件

最初のMANUAL試験は、Leptrinoなどの低定格センサや人体へ負荷を与えない単体モータ環境で行う。緊急停止・電源遮断手段を確保し、回転部から離れる。ドライバ側の電流・温度等の保護設定を解除・緩和しない。

±32 NmはMIT通信の符号化範囲であり、安全な出力範囲ではない。内部PD出力はFFトルクのクリッピングで制限できない。根拠のない0.3 Nm、0.5 rad/s、±0.5°等の閾値や自動ゲイン低下は追加していない。

Leptrino接続前に、使用センサ・負荷の定格を保護できるドライバ設定、機械的保護、停止手段を確認する。ソフトウェア監視だけで衝撃荷重を防げるとは扱わない。

## 制御と指令

単一IntervalTimerが100 µsごとにCAN受信（1回最大4フレーム）を処理し、5回ごとに500 µsの制御を行う。CANは1 Mbps。CAN送受信はloop速度に依存させていない。

`IDLE → START_DELAY → WAIT_FEEDBACK → REFERENCE_AVERAGING → DITHER_RUNNING → STOPPING → STOPPED → IDLE`。

開始猶予は既定5秒。その後ゼロゲイン・公称ゼロFFで新規フィードバックだけを1秒平均し、位置raw平均を四捨五入して中心を固定する。ディザ中には中心を変更しない。原点リセットも絶対ゼロへの移動も行わない。

既定矩形波：2000 Hz制御、ディザ2 Hz、1000 tick周期。tick 0〜499は中心+8、500〜999は中心−8。20秒で40,000サンプル、40周期。整数rawで位置指令を生成する。正弦波も同じ中心と片振幅を使い整数rawへ量子化する。要求周波数は対称な偶数周期tickへ丸め、実現周波数も記録する。

片振幅8 step = 0.003051804379339 rad = 0.174855510836°。全幅は約0.349711°、公称バックラッシュ全幅0.38°の92.0292%。実機バックラッシュ幅や応答の保証ではない。

Kp、KdをMITパケットへ格納し、AK80内部PDを使う。Teensyで再計算する`tau_cmd_est`は観察用で、FFへ使用しない。位置指令の微分、独自LPF、不感帯、平滑化、摩擦・重力補償、RFOBはない。公称速度指令とFFは常にゼロで、実験中は位置rawだけを更新する。

`J=0.0116806`、`B=0.0222278`、同定遅延`L=0.001477 s`を記録する。`Kp=J(2πfn)^2`、`Kd=2ζJ(2πfn)−B`。遅延補償は追加していない。次表の要求値はζ=0.9：

| fn [Hz] | Kp要求 | Kd要求 |
|---:|---:|---:|
| 5 | 11.528290117 | 0.638294569 |
| 8 | 29.512422699 | 1.034607990 |
| 10 | 46.113160467 | 1.298816937 |
| 12 | 66.402951072 | 1.563025885 |

既定5 Hzで、Kp raw=94、実送信Kp=11.477411477、Kd raw=522、実送信Kd=0.637362637。目標条件のfn=10 Hzとディザ周波数2 Hzを混同しない。範囲外、NaN、Infは拒否し、ゲインを黙ってクリップしない。

標準AK80 MIT 8 byte構成：

```text
byte0 p[15:8]     byte1 p[7:0]
byte2 v[11:4]     byte3 v[3:0] | kp[11:8]
byte4 kp[7:0]     byte5 kd[11:4]
byte6 kd[3:0] | t[11:8]        byte7 t[7:0]
```

位置16 bit、他12 bit。既存方式と同じ切り捨て符号化なので、公称ゼロも`v_raw=2047`（−0.009157509 rad/s）、`t_raw=2047`（−0.007814408 Nm）になる。独自補正は行わず、rawと復号値を残す。トルクフィードバックも内部の出力軸トルク相当推定値であり、外部トルクセンサ実測値とは区別する。

電流換算は既定で無効。定義を確認した出力軸等価`DITHER_KT_EQ`と根拠文字列`DITHER_KT_SOURCE`をビルド時に設定した場合だけ、`PLOT CURRENT`とCSVの`i_cmd_est_a`、`i_fb_est_a`を利用できる。未確認時はトルク相当値とrawを使う。

## Arduino IDEで最初に動かす手順

1. `firmware/AK80_Leptrino_Dither_test/AK80_Leptrino_Dither_test.ino`を開く。
2. Teensy 4.1、USB Type **Serial**、既存と同じTeensy core／ライブラリを選ぶ。検証環境はTeensy core 1.60.0。
3. 通常実機版は`DITHER_NO_MOTOR=0`（既定）でビルド・書き込みする。以下のコマンドをSerial Monitorから改行付きで送る。

```text
MODE MANUAL
AMP 8
FREQ 2
ZETA 0.9
FN 5
WAVE SQUARE
DURATION 20
DELAY 5
PLOT ALL
PLOT RATE 100
PLOT ON
STATUS
S
```

`S`の後、5秒の猶予中にSerial Plotterへ切り替える。中心平均1秒を経てディザが始まる。USB接続状態やDTRを開始・停止条件にしていない。MANUALではSD初期化・アクセスを行わないのでSDカード不要。電源投入・設定変更だけでディザは始まらない。待機時の通信確認は既存同様のゼロゲイン・公称ゼロFF。

初期表示は中心からの`q_ref_deg`、`q_fb_deg`、`tau_cmd_est_Nm`、`tau_fb_Nm`。位置と推定トルクの単位が異なるため表示スケールに注意する。

停止後、順番に以下を手動で選択して試験する。自動連続実験は実装していない。

```text
FN 8
S
```

問題を確認してから`FN 10`、`S`。周波数比較は停止中に`FREQ 1`、`FREQ 5`、`FREQ 10`を選び各回`S`。振幅比較は`AMP 6`、`AMP 4`、`AMP 2`を選び各回`S`。条件ごとに中心を取り直す。

緊急のソフトウェア停止は`X`または`ABORT`。USBが閉じていると送れないため、別の電源遮断手段も必要。終了後にSerial Monitorで`STATUS`を送ると設定と診断が見える。停止未確認なら再始動をロックし、`STOP_UNCONFIRMED`を表示する。

## コマンド一覧

| コマンド | 動作 |
|---|---|
| S / INIT | それぞれMANUAL / ACQUISITIONでのみ開始 |
| X / ABORT | 実験中も処理できる停止要求 |
| STATUS / HELP / SYNC | 設定・通信状態、説明、micros時刻応答 |
| AMP / FREQ / WAVE | 整数片振幅step、ディザHz、SQUAREまたはSINE |
| FN / ZETA | 極配置へ戻して再計算 |
| KP / KD | 直接指定モードへ切替 |
| DURATION / DELAY | ディザ時間秒、開始猶予秒（ms単位） |
| MODE MANUAL / MODE ACQUISITION | 停止時だけモード変更 |
| PLOT ON / OFF | 数値表示の有効・無効 |
| PLOT ALL / TORQUE / CURRENT / POSITION / RAW | 表示列の選択 |
| PLOT RATE 50 / 100 / 200 / 500 / 1000 / 2000 | 表示Hz。制御は常に2 kHz |

設定変更は停止中のみ。MANUAL実験中はPlotterへ診断文字列を混ぜないため、`X`／`ABORT`以外の通常コマンドを出力せず無視する。設定は停止後に送る。ACQUISITION中はPlotter完全無効。Python内部では`POLE <fn> <zeta>`による極配置パラメータの一括設定と、`TOKEN <日時ID>`によるログ照合も使う。

入力は96 byte固定バッファ、loopあたり最大64 byte。過長行は改行まで破棄する。割込み内にSerial、文字列化、SD、動的確保、待機処理はない。

## リングと出力先

SPSCリングはRAM2上の4096×64=262,144 byte（256 KiB）、2.048秒分。producerは2 kHz制御割込みのみ、consumerはloopのみ。head／tail単独所有とARM dmbを維持し、満杯でも待たず、失敗したsample indexも増やして欠落を記録する。ホストテストだけメモリバリアを置き換える。

| モード | consumer | 保存／表示 |
|---|---|---|
| MANUAL | Plotter処理 | PLOT OFFでも全レコードを消費。1 loop最大64件、既定20件に1件表示 |
| ACQUISITION | SD writer | 128件×64=8192 byteずつ、1 loop最大1バッチ。停止後に残りを排出 |

表示の意図的な間引きは`PLOT_DECIMATED`、送信できない表示は`PLOT_DROPPED`に分離。100 msを超えるバックログ表示を破棄する。

Teensy core 1.60の`usb_serial_write()`にはホスト待機があり、`availableForWrite()`は現在の送信headを数えない。そこでPlotterは192 byte固定DMAステージと単一transfer descriptorを使い、coreのCDC endpoint schedulerへ直接投入する。前のdescriptorがbusyなら表示を捨て、USB空き待ちをしない。control ISRからは呼ばない。実機USB停止・抜き差しでの評価は別途必要。通常のSTATUSや停止後診断、既存CRC転送は従来Serial APIを使う。

SDは`.tmp`へヘッダ・メタデータ・固定長レコードを記録し、制御終了→モータ停止→リング排出→フッタ→sync→close→`.bin`リネーム→通知の順。エラーは正常完了にしない。失敗した`.tmp`はカード上に残し、後続の実験で上書きしない。カード故障や不完全フッタのファイルは既存FETCHの正常ログ対象にならないため、必要ならカードから手動回収する。

## Python GUIによる同期計測

```powershell
cd C:\0Telepalpation_control\AK80-Leptrino_exp_sync
python -m pip install -r requirements.txt
python experiment_gui_Dither_test.py
```

1. ACQUISITIONではTeensyへSDカードを装着する。Arduino Serial Monitor／Plotterは閉じる。
2. COMポートと条件を選ぶ。MotorはAK80-8 / ID2固定。入力変更だけではモータは動かない。
3. **Connect**。Teensyのfirmware/schema/IDを確認し、既存Leptrino取得処理へ接続する。
4. **Zero Calibration**でセンサのゼロ校正を行う。
5. **Initiate Experiment**。設定コマンド後のSTATUSを要求値・rawゲイン・実現周波数と照合し、不一致なら開始しない。
6. 前100回SYNC後、SD準備済みのINIT応答からファイル名・開始時刻・実験トークンを保存する。開始猶予と平均の後、選択した1条件を指定秒数実行する。
7. 実行中は時間・周期数・CAN状態を低頻度STATUSで表示する。大量サンプルのUSB配信やリアルタイム波形GUIはない。
8. SD確定・完了通知後に後100回SYNC、Leptrino停止、CRC付き回収、変換・時刻同期を行う。回収にはExpectedFirmware／ExpectedSchema／ExpectedFileを指定し、ヘッダ開始時刻、トークン、実験条件も照合する。
9. **Abort**でも前後同期と部分ログ保存を試みる。欠落や中断データは完全計測として扱わない。SD／通信エラーはフォルダ内に記録する。
10. **Disconnect**で接続を閉じる。次の実験はConnect後に開始する。

`data/YYYYMMDD_HHMMSS_ffffff/`を毎回新規作成する。出力は同期CSV、`experiment_parameters.json`、`teensy_raw.bin`、`teensy_raw.csv`、`teensy_raw_metadata.txt`、`leptrino_raw.csv`、`sync_pre.csv`、`sync_post.csv`、`sync_info.json`、`sync_diagnostics.csv`、`dither_diagnostics.json`、`fetch_log.txt`。失敗段階によって未生成ファイルはある。生データを削除しない。

再同期は機器へ接続せず、生データを変更しない：

```powershell
python experiment_Dither_test.py --resync "data\<実験フォルダ>"
```

同期出力は`teensy_tau_cmd_est_nm`を使用し、実測指令トルクと紛らわしい`input_torque_nm`を生成しない。推定値の定義をメタデータに残す。3 msを超えるTeensy区間や時刻の括りがないLeptrino行は強制補間せず、診断へ記録して除外する。

## バイナリ形式と検証

`DITHER_000001.tmp → DITHER_000001.bin`。ヘッダmagic=`DITHSD01`、フッタmagic=`ENDDITH1`、schema=`DITHER1`、version=1。ヘッダ36 byte、レコード64 byte（`<8I10H3f`）、フッタ28 byte。ヘッダ`startTimestampUs`はファイル準備時刻であり、最初のディザサンプル時刻ではない。同期には各レコードの`timestampUs`を使う。

flagsはbit0=正半周期、bit1=TX成功、bit2=前サンプルからフィードバックsequence更新、bit3=正弦波。温度・ドライバエラー検出などの保護は既存受信処理に従う。

converterはmagic、firmware/schema、バージョン、レコード長、メタデータ、ファイルサイズ、完了フッタ、単調index、先頭・中間・末尾を含む欠落とフッタの一致、32 bit時刻ラップ、フィードバックage、raw範囲、固定中心、ゼロ公称速度／FF、位相・波形・指令の整合性を検証する。不正データはCSV確定前に拒否し、元バイナリは残す。正常フッタがあっても中断・欠落・期待数不足は`complete=false`。

```powershell
python convert_Dither_test_sd.py "data\<実験フォルダ>\teensy_raw.bin" -o "data\<実験フォルダ>\teensy_raw.csv"
```

## ビルドと自動検証

結果の詳細は`dither_compile.log`、`dither_verification.log`を参照する。Teensy 4.1通常版とNO_MOTOR_TEST版を別のビルド先へ作成した。既存FlexCAN_T4内部の`strncpy`警告は残る。

| 最終ビルド | FLASH code [byte] | RAM1 variables [byte] | RAM2 variables [byte] | RAM2空き [byte] |
|---|---:|---:|---:|---:|
| 通常実機版 | 97,668 | 34,272 | 274,752 | 249,536 |
| NO_MOTOR_TEST | 92,676 | 33,216 | 274,752 | 249,536 |

RAM2の274,752 byteには256 KiBリングとUSB等の領域を含む。SD書込み用8192 byteバッファはRAM1にある。RAM1のローカル変数用空きは通常版391,712 byte、NO_MOTOR_TEST版392,768 byte。

最終ソフトウェア検証：Pythonディザ用18件、既存MIT_test回帰4件、C++単体3本、実inoのNO_MOTOR統合実行と通常停止経路のCAN代替実行がPASS。C++検証は`-UNDEBUG`でassertを明示的に有効化した。MANUALの40,000サンプル、PLOT OFF消費、設定・モード排他、SD 128件バッチと200サンプルのPython変換、欠落時の不完全判定、SD失敗、Abort、USBバックプレッシャー、停止失敗時の原因保持と再始動ロックを確認した。GUIは非表示で生成し、設定編集で接続・実験開始しないことも確認した。実機接続と画面の目視確認は別途必要。


NO_MOTOR_TESTは`DITHER_NO_MOTOR=1`。CAN初期化・受信・送信をせず、合成rawフィードバックで同じ状態遷移・リング・Plotter・SD経路を使う。STATUSとSDメタデータの`no_motor_test`で識別する。通常実機版と混同しない。

Teensy 1.60は`build.extra_flags`をコンパイルレシピで参照しない。CLIで切り替えるときは既存defsを保持して指定する：

```powershell
arduino-cli compile --fqbn teensy:avr:teensy41 `
  --build-path C:\0Telepalpation_control\build\dither_no_motor `
  --build-property "build.flags.defs=-D__IMXRT1062__ -DTEENSYDUINO=160 -DDITHER_NO_MOTOR=1" `
  firmware\AK80_Leptrino_Dither_test
```

通常版は末尾を`-DDITHER_NO_MOTOR=0`とし、build先を`build\dither`へ分ける。コンパイルやホストテストはアップロードしない。

```powershell
python -m unittest discover -s tests -p test_Dither_test_logging_sync.py -v
python -m unittest discover -s tests -p test_MIT_test_logging_sync.py -v
python verification\verify_dither_host.py
```

C++単体テスト3本はC++17ホストコンパイラで実行する。ホスト統合検証はrepo内Zigを使用し、`build/dither_host/`へSDK代替とテスト出力を作る。Teensy実測の代替ではない。

## 実機タイミング評価（未実施）

| 条件 | 制御 | Plotter | SD |
|---|---|---|---|
| A | ON | OFF | OFF |
| B | ON | 100 Hz | OFF |
| C | ON | 200 Hz | OFF |
| D | ON | 500 Hz | OFF |
| E | ON | OFF | 2 kHz |

A〜DはMANUAL、EはACQUISITIONで同条件を個別実行する。開始ごとに診断をリセットする。CONTROL_COUNT／MEAN_US／MAX_US、CONTROL_PERIOD_MEAN／MIN／MAX_US、COMM_ISR_MAX_US、RX_POLL_MAX_US、PERIOD_OVERRUNS、RX_VALID／REJECTED／BUDGET_HITS／AGE_MAX_US、TX_FAILURES／QUEUE_MAX、ACK_ERRORS、RING_ATTEMPTED／HIGH_WATERMARK／DROPPED、PLOT_SENT／DROPPED／WRITE_ERRORS、SD_RECORDED／DROPPED／WRITE_ERRORS／WRITE_MAX_USを記録する。

本計測ではリング欠落ゼロ・SD書込みエラーゼロを必要条件とし、制御周期超過ゼロを目標とする。表示欠落は許容し、意図的間引きとは分ける。デフォルト100 Hz表示で制御とCANが悪化しないこと、USBホスト停止・切断・再接続、SDの長い書込み遅延、通信喪失、ユーザー停止、停止未確認時の再始動禁止を実機で確認する。CAN受信ポーリングと制御の正確な実周期は外部測定も併用する。

ホストの擬似時間、コンパイル成功、単体テスト成功から、実機リアルタイム性能や機械系の安全を確認済みとは判断しない。
