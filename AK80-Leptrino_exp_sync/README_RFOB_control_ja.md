# LuGre-RFOB v2 Q2 制御実験

## 起動と書き込み

プロジェクトは `C:\0Telepalpation_control\AK80-Leptrino_exp_sync`。
Arduino IDEで `firmware/AK80_Leptrino_RFOB_control_v2/AK80_Leptrino_RFOB_control_v2.ino`
を開き、Teensy 4.1を選択する。モータ選択 `MOTOR_SELECT`、安全定数、CAN配線と
機械的可動範囲を確認してから利用者が書き込む。本実装作業では書き込み・駆動を実行していない。
学習パラメータは train_v2、Q2、best trial 8356、SHA256
`9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323`。
既存v2推定器と係数を利用する。制御版では旧推定版のimplementation_idを流用しない。

```powershell
cd C:\0Telepalpation_control\AK80-Leptrino_exp_sync
python experiment_gui_RFOB_control.py
```

既定ポートはTeensy COM4、Leptrino COM10。依存ライブラリは既存のrequirements.txtを使う。
Serial MonitorとGUIは同時に開かない。

## Serial MonitorでのMANUAL

115200 baud、改行付きで以下を順に送る。PythonおよびLeptrinoは不要。MANUALではSDを必須にしない。

```text
STATUS
ACQ_CONFIG
ACQ_KR 0.1
ACQ_RFOB 1
MANUAL_START
STOP
```

`RFOB_OFF`または`ABORT`でも停止する。設定はIDLEでのみ変更できる。
MANUAL開始にも毎回KRとFeedbackの両設定が必要。終了後はFeedback OFF、KR=0.1へ戻り、
設定済みフラグは消える。MANUALはUSB状態喪失または30秒で独立停止する。
USB検知はSerialの状態を使い、計測実験にはDTRを生存条件として使わない。

## GUI操作

既存の接続状態、Leptrino 6軸波形、受信率、経過時間、保存先、ログ表示を維持する。
Control SettingsのモデルとTorque Limitは読み取り専用。
Feedback初期値OFF、KR初期値0.1、有限な0〜1だけを受理する。
Zero Calibration後、条件を選びInitiate Experimentを押す。
実験中および開始・終了作業中は通常設定を変更できない。
End & Saveで通常終了、Abort ExperimentまたはEmergency OFF / Stopで異常停止する。
緊急停止はbusy中でも即時ABORT送信を試み、通常作業とは独立に働く。
KR=0、またはFeedback OFFでベースラインを測定できる。

開始前にライブLeptrino、モータ通信、IDLE、ファームウェアID、モデル、SHA256、
スキーマ、安全定数を確認する。ACQ_RFOB 0 → ACQ_KR → ACQ_RFOBのACKを確認し、
ACQ_CONFIGで読み戻す。フォルダ作成、Leptrino raw記録、100回の事前SYNCの後に
INIT_ACQUISITIONを送信する。SDを開いた後にのみ制御を開始する。
開始応答喪失でもABORTを送り、開始要求済みの場合は終了結果とraw回収を試みる。

## 通信仕様と安全条件

|要求|応答・意味|
|---|---|
|ACQ_KR value|ACK,ACQ_KR / ERROR,INVALID_KR / ERROR,NOT_IDLE|
|ACQ_RFOB 0 または 1|ACK,ACQ_RFOB / ERROR,NOT_IDLE|
|ACQ_CONFIG|ACQ_CONFIG,key,value,...（下記項目）|
|KEEPALIVE|ACK,KEEPALIVE|
|INIT_ACQUISITION|ACQUISITION_ACCEPTED / ERROR,...|
|END_ACQUISITION|既存ACQUISITION_RESULT（停止・SD確定後）|
|ABORT|EXPERIMENT_ABORTED、続いてACQUISITION_RESULT|
|SYNC / STATUS|既存形式を維持|

ACQ_CONFIGはfirmware、model_id、parameter_sha256、schema、kr、feedback、torque_limit_nm、
slew_nm_s、ramp_ms、velocity_limit_rad_s、position_limit_rad、keepalive_ms、manual_limit_ms、
feedback_timeout_us、control_gap_us、period_us、kp、kd、modeを返す。
modeはIDLE / ACQUISITION / MANUAL。制御IDは`AK80_Leptrino_RFOB_control_v2`、モデルは`v2_Q2`。
不一致・欠落時は開始を拒否する。

初期のファームウェア安全定数：要求トルク±1 Nm、変化率2 Nm/s、ランプ1000 ms、
速度5 rad/s、絶対位置±6 rad、KEEPALIVE期限2000 ms、MANUAL期限30000 ms。
CANフィードバック期限20000 us、制御間隔上限2000 us、制御周期500 us、MIT Kp=Kd=0。
位置上限はエンコーダの絶対値であり、開始位置を中心とした範囲ではない。
変更はファームウェア定数を編集して再コンパイルする。GUIは上限を変更できない。

指令は `+実効KR × 外力推定値`。KRは実験開始時刻から線形ランプする。
推定器は実測CANトルク推定値を入力とし、生成した指令を入力として代用しない。
飽和と変化率制限を適用し、MITエンコーダへ渡した要求値を保存する。
MIT量子化は[-32,32] Nmを12 bit unsignedへ切り捨て変換する。
ゼロ要求も量子化後は厳密な0ではない。量子化後指令は実発生トルクではない。

PCは最大200 ms周期でKEEPALIVEのACKを確認する。GUI poll、Leptrinoサンプルが
1秒以上途絶えるか、シリアル・センサエラーの場合にABORTを送る。
PC自身が停止してもTeensy ISRが期限を監視する。停止結果受信後はKEEPALIVEを停止して回収へ進む。
異常後に自動で制御を再有効化しない。安全停止はMITゼロ送信・既存停止確認処理を使う。
モータ内蔵タイムアウトの実機値は不明のままであり、推測値を記載しない。

## RFOB002バイナリ仕様

全数値はlittle endian。ヘッダ`<8s7I`は36 byte：magic=`RFOBSD02`、version=1、
headerBytes、recordBytes=84、metadataBytes、controlPeriodUs=500、startTimestampUs、startEpoch。
ヘッダにUTF-8の`# key=value`メタデータが続く。
フッター`<8s5I`は28 byte：magic=`ENDRF002`、recorded、dropped、attempted、endTimestampUs、stopReason。
attempted=recorded+dropped、全ファイル長、サンプル番号の欠損とdropped、単調時刻を照合する。

|オフセット(byte)|型|値・単位|
|---|---|---|
|0,4,8|uint32×3|ISR入口時刻 us、sample index、chirp index|
|12,16,20,24|uint32×4|CAN処理時刻 us、sequence、age us、raw|
|28,32,36,40|float32×4|位置 rad、速度 rad/s、制限後要求トルク Nm、CAN出力トルク推定 Nm|
|44|uint8|phase|
|45–47|3 byte|予約パディング（ゼロ）|
|48,52,56|float32×3|外力推定 Nm、速度推定 rad/s、摩擦推定 Nm|
|60,64|uint32×2|推定器実行時間 us、推定器異常フラグ|
|68,72,76|float32×3|実効KR、制限前要求 Nm、MIT量子化後指令 Nm|
|80,81,82|uint8×3|Feedback有効、飽和、変化率制限（各0/1）|
|83|1 byte|予約パディング（ゼロ）|

先頭68 byteはRFOB001と同一。Python structは`<7I4fB3x3f2I3f3B1x`。
C++ static_assertで84 byteと実効KRのオフセット68を検証する。
各ISRでCANスナップショット取得 → 推定器更新 → ランプ・指令生成 → 制限 → MIT送信 →
同じ入力・推定値・指令を1レコードへ保存する。sample indexはロガーのpush時に付く。
推定器異常時は診断レコードの非有限推定値を許容するが、指令は有限のゼロが必要。
RFOB001の非ゼロ指令拒否は維持する。BACKDRV1は変更しない。

## 保存・再同期・回収

`data/<timestamp>/`にteensy_raw.bin/csv、teensy_raw_metadata.txt、leptrino_raw.csv、
sync_pre.csv、sync_post.csv、sync_info.json、sync_diagnostics.csv、fetch_log.txtを保存する。
正常同期CSVは`AK80_Leptrino_RFOB_control_v2_Q2_<timestamp>.csv`。
失敗前に取得できたrawとSYNC試行は保持する。回収自体が失敗した場合、未取得の
teensy_raw.bin/csvは作らず、Teensy SDとfetch_log.txtから原因を確認する。

sync_info.jsonのrfob_modelとrfob_controlを分離する。rfob_controlにはGUI requestedと
Teensy accepted、安全条件、符号、量子化、正本を保存する。終了結果と異常は既存の
teensy_stop_result、execution_result、recovery_errors、control_fault等へ記録する。
SDメタデータとacceptedの識別情報・設定値を照合し、不一致は正常完了としない。
前後100回SYNC、アフィン時刻変換、Leptrino時刻推定は共通処理を利用する。
Leptrino物理遅延の推測補正は行わない。

2 kHzのteensy_raw.csvが制御データの正本。同期CSVは最も近いTeensyレコードから
全制御値と推定器入出力を選ぶ。フラグは補間せず、同一周期の対応を保つ。
補間区間情報も従来どおり残す。CLIでのオフライン再同期：

```powershell
python experiment_RFOB_control.py --help
python experiment_RFOB_control.py --resync data/<timestamp>
```

SD保存確定（sd_ok=1、確定sd_file）前には回収用シリアル再接続をしない。
fetch_log.ps1にExpectedFile/ExpectedFirmware/ExpectedSchemaを渡し、FILEヘッダ段階で
今回の確定ファイルとの不一致を拒否する。既存のブロックCRC32、全体CRC32、サイズ検証を維持する。

## 変更ファイルと検証

新規：experiment_RFOB_control.py、experiment_gui_RFOB_control.py、本README、
firmware/AK80_Leptrino_RFOB_control_v2の4ファイル、tests/test_RFOB_control.py。
共通拡張：experiment_backdrive_power-off.py、convert_backdrive_sd.py、rfob_model_metadata.py、
共有backdrive_sd_logger.h、../SDlog/fetch_log.ps1。
既存GUIのソース、Leptrino通信、MIT_test、チャープのソースは変更しない。

実機なしの検証：Pythonテスト15件（既存4件を含む）、構文検証、
新旧Tkinter GUI生成・初期値、ゲイン検証、設定読み戻し不一致・異なる識別情報の拒否、
開始キャンセル、開始応答タイムアウト時の回収要求とraw保持、KEEPALIVE失敗時停止、
途中SYNC試行保持、3スキーマ人工バイナリ、非ゼロ指令・フラグ保存、異常値拒否、
RFOB002オフライン再同期と同一周期保持、PowerShell構文、CRC32既知ベクトル。
制御版、RFOB_test_v2、RFOB_test、backdrive_power-offの4スケッチはTeensy 4.1向けコンパイル成功（既存ライブラリのstrncpy警告あり）。結果はプロジェクト親のbuild/compile_<sketch>.logに保存する。

未実施：実機書き込み、モータ駆動、閉ループ安定性、実時間負荷・ジッタ、
USB切断時の実停止、実機SD転送・CRC破損の再送、Leptrino実通信、機械可動範囲の妥当性。
コンパイル成功はこれらの実機確認を代替しない。
