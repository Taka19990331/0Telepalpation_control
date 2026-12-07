# LuGre-RFOB v2 Q2 制御実験

## 起動と書き込み

プロジェクトは `C:\0Telepalpation_control\AK80-Leptrino_exp_sync`。
Arduino IDEで `firmware/AK80_Leptrino_RFOB_control_v2/AK80_Leptrino_RFOB_control_v2.ino`
を開き、Teensy 4.1を選択する。モータ選択 `MOTOR_SELECT`、安全定数、CAN配線と
機械的可動範囲を確認してから利用者が書き込む。本実装作業では書き込み・駆動を実行していない。
学習パラメータは train_v2、Q2、best trial 8356、SHA256
`9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323`。
既存v2推定器と係数を利用する。SDメタデータでは推定器の出典implementation_id、
制御ファームウェアID、`trans_controller_manual_v2`を分けて記録する。

```powershell
cd C:\0Telepalpation_control\AK80-Leptrino_exp_sync
python experiment_gui_RFOB_control.py
```

既定ポートはTeensy COM4、Leptrino COM10。依存ライブラリは既存のrequirements.txtを使う。
Serial MonitorとGUIは同時に開かない。

## Serial MonitorでのMANUAL

115200 baud、改行付きで以下を順に送る。PythonおよびLeptrinoは不要。MANUALではSDを必須にしない。
コマンドは大文字・小文字を区別しない。改行なし設定でも入力後150 msの無入力で送信扱いにする。

```text
S
KR 0.5
ON
KR 0.7
OFF
ON
KR 0.75
OFF
STATUS
X
```

`S`だけでMANUALを開始でき、Feedbackは必ずOFFから始まる。MANUALではSDカードと
Leptrinoを使わず、計測用ACQ_KR/ACQ_RFOBを事前送信する必要もない。`ON`/`OFF`は
セッションを維持したまま切替え、OFF中も推定器更新を続ける。`KR <value>`は任意の有限値を
MANUAL実行中にも変更できる。変更は現在の実効ゲインから1秒で連続ランプする。
`X`は通常の安全停止要求、`ABORT`はどのRunStateでも受け付ける安全停止要求で、
受理通知と`MANUAL_STOPPED`の停止完了通知は別に出る。

MANUALに固定実験時間の上限はなく、ユーザーが`X`または`ABORT`を送るまで継続する。
USB切断も停止条件だが、PCの正常性を保証するものではない。異常停止後に
自動で再有効化しない。物理非常停止と実機での停止確認を別途用意する。

## GUI操作

既存の接続状態、Leptrino 6軸波形、受信率、経過時間、保存先、ログ表示を維持する。
Control SettingsのモデルとTorque Limitは読み取り専用。
Feedback初期値OFF、KR初期値0.5、有限なKR値を受理する。
Zero Calibration後、条件を選びInitiate Experimentを押す。
実験中はKRとFeedbackの設定を変更し、Apply Live Settingsで制御へ反映できる。
実行時間に固定上限はなく、End & Saveで終了する。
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
|ACQ_KR value|開始前設定と実行中のKR変更 / ACK,ACQ_KR|
|ACQ_RFOB 0 または 1|開始前設定と実行中のON/OFF / ACK,ACQ_RFOB|
|ON / OFF / KR value|MANUALとACQUISITIONの実行中に透明化制御を切替え・変更|
|ACQ_CONFIG|ACQ_CONFIG,key,value,...（下記項目）|
|KEEPALIVE|ACK,KEEPALIVE|
|INIT_ACQUISITION|ACQUISITION_ACCEPTED / ERROR,...|
|END_ACQUISITION|既存ACQUISITION_RESULT（停止・SD確定後）|
|ABORT|ABORT_ACCEPTED、続いてACQUISITION_RESULT|
|SYNC / STATUS|既存形式を維持|

ACQ_CONFIGはfirmware、model_id、parameter_sha256、schema、kr、feedback、torque_limit_nm、
slew_nm_s、ramp_ms、velocity_limit_rad_s、position_limit_rad、keepalive_ms、manual_limit_ms、
feedback_timeout_us、control_gap_us、period_us、kp、kd、modeを返す。
modeはIDLE / ACQUISITION / MANUAL。制御IDは`AK80_Leptrino_RFOB_control_v2`、モデルは`v2_Q2`。
不一致・欠落時は開始を拒否する。
`velocity_limit_rad_s=0`と`position_limit_rad=0`は、実験用の停止上限なしを示す。
`slew_nm_s=0`はトルク変化率制限なしを示す。KRは任意の有限値で、正負の範囲制限を設けない。

初期のファームウェア設定：初期KR 0.5、有限値以外のKR制限なし、指令トルク±7.5 Nm、
トルク変化率制限なし、KRランプ1000 ms、制御周波数2000 Hz。実験用の速度・角度停止上限は設けず、
角度エンコーダのラップは連続角度へ展開して推定器へ渡す。KEEPALIVE期限2000 msは通信安全監視として維持する。
CANフィードバック期限20000 us、制御間隔上限2000 us、制御周期500 us、MIT Kp=Kd=0。
エンコーダの符号化範囲はCAN値のデコードにのみ使い、角度端点や位置ジャンプでは停止しない。
KEEPALIVE、CAN受信、制御周期、非有限値、SD書き込みの異常停止は維持する。

指令は `+実効KR × 外力推定値`。ON時と実行中KR変更時に実効KRを連続ランプする。
推定器は実測CANトルク推定値を入力とし、生成した指令を入力として代用しない。
トルク飽和を適用し、制御トルク上限内に保った12-bit量子化値をCANへ送信・記録する。
MITの[-32,32] Nm表現へ切り捨て量子化した後も、コードを制限し制御上限±7.5 Nmを超えない。
ゼロ要求も量子化後は厳密な0ではない。量子化後指令は実発生トルクではない。

ACQUISITIONはGUI終了操作まで制御とSD記録を続ける。SD容量不足、書き込み失敗、
バッファ欠落時は記録完全性を守るため異常停止する。PCは最大200 ms周期でKEEPALIVEのACKを確認する。GUI poll、Leptrinoサンプルが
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
firmware/AK80_Leptrino_RFOB_control_v2の`trans_controller.h`、tests/test_RFOB_control.py、
tests/test_trans_controller.cpp。
共通拡張：experiment_backdrive_power-off.py、convert_backdrive_sd.py、rfob_model_metadata.py、
共有backdrive_sd_logger.h。`convert_backdrive_sd.py`と`../SDlog/fetch_log.ps1`は今回変更していない。
既存GUIのソース、Leptrino通信、MIT_test、チャープのソースは変更しない。

今回の変更確認：Python構文コンパイル成功、制御スケッチはTeensy 4.1向け
コンパイル成功。WindowsでPCH生成を無効化してビルドした。FlexCANとSdFat由来の既存strncpy警告あり。
自動テストと実機動作確認は今回実施していない。

未実施：C++制御則のPC実行型単体テストと実際のMANUALシリアル状態遷移試験、GUI実表示テスト、
実機書き込み、モータ駆動、閉ループ安定性、実時間負荷・ジッタ、USB切断時の実停止、
実機SD転送・CRC破損の再送、Leptrino実通信、機械可動範囲の妥当性。
`tests/test_trans_controller.cpp`は追加しTeensy ARMコンパイラで構文コンパイルしたが、PC上での
実行はホストC++コンパイラがないため未実施。
コンパイル成功はこれらの実機確認を代替しない。
