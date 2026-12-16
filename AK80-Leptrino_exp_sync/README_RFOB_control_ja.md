# AK80 RFOBモデル比較制御実験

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
Control SettingsのRFOB Modelは読み取り専用コンボボックスから選択する。
Optimized LuGre / Legacy Stribeckを選べる（起動時LuGre）。
Verified model IDはTeensyから読み返したモデルであり、選択欄とは区別する。Torque Limitは読み取り専用。
選択だけでは通信設定・モータ駆動・Feedback有効化を行わない。準備・実験・停止・回収中は選択不可。
Feedback初期値OFF、KR初期値0.5。KRは正負・大小による範囲制限のない任意の有限値とし、NaN・Infを拒否する。
Zero Calibration後、条件を選びInitiate Experimentを押す。
実験中はKRとFeedbackの設定を変更し、Apply Live Settingsで制御へ反映できる。
実行時間に固定上限はなく、End & Saveで終了する。
End & Saveで通常終了、Abort ExperimentまたはEmergency OFF / Stopで異常停止する。
緊急停止はbusy中でも即時ABORT送信を試み、通常作業とは独立に働く。
KR=0、またはFeedback OFFでベースラインを測定できる。

開始前にライブLeptrino、モータ通信、IDLE、ファームウェアID、モデル、SHA256、
スキーマ、安全定数を確認する。ACQ_RFOB 0 → ACQ_MODEL → ACQ_KR → ACQ_RFOBのACKを確認し、
ACQ_CONFIGで読み戻す。フォルダ作成、Leptrino raw記録、100回の事前SYNCの後に
INIT_ACQUISITIONを送信する。SDを開いた後にのみ制御を開始する。
開始応答喪失でもABORTを送り、開始要求済みの場合は終了結果とraw回収を試みる。

## 通信仕様と安全条件

|要求|応答・意味|
|---|---|
|ACQ_KR value|開始前設定と実行中のKR変更 / ACK,ACQ_KR|
|ACQ_RFOB 0 または 1|開始前設定と実行中のON/OFF / ACK,ACQ_RFOB|
|ON / OFF / KR value|MANUALとACQUISITIONの実行中に透明化制御を切替え・変更|
|ACQ_MODEL LUGRE / LEGACY|IDLE時のみ選択 / ACK,ACQ_MODEL。起動時LuGre|
|S / MANUAL_START|共通のMANUAL開始処理。開始時Feedback OFF|
|X|MANUALの通常停止要求|
|STOP / RFOB_OFF|MANUALまたはACQUISITIONの停止要求（ログ上は中止扱い）|
|HELP|コマンド一覧|
|ACQ_CONFIG|ACQ_CONFIG,key,value,...（下記項目）|
|KEEPALIVE|ACK,KEEPALIVE|
|INIT_ACQUISITION|ACQUISITION_ACCEPTED / ERROR,...|
|END_ACQUISITION|既存ACQUISITION_RESULT（停止・SD確定後）|
|ABORT|ABORT_ACCEPTED、続いてACQUISITION_RESULT|
|SYNC / STATUS|既存形式を維持|

ACQ_CONFIGはfirmware、control_firmware_id、control_implementation_id、estimator_implementation_id、model_id、parameter_sha256、schema、kr、feedback、torque_limit_nm、
slew_nm_s、ramp_ms、velocity_limit_rad_s、position_limit_rad、keepalive_ms、manual_limit_ms、
feedback_timeout_us、control_gap_us、period_us、kp、kd、modeを返す。
modeはIDLE / ACQUISITION / MANUAL。制御IDは`AK80_Leptrino_RFOB_control_v2`、モデルは`v2_Q2`または`legacy_Stribeck_Q1`。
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
Teensy accepted、安全条件、符号、量子化、正本を保存する。
`start_requested`は開始時要求、`start_accepted`は照合済み開始設定、`control_history`はライブ変更の要求・受理値・PC時刻・成否、
`final_config`は停止結果に含まれるリセット前の最終KRと停止時Feedback OFFを表す。
開始設定はライブ変更・再接続で上書きしない。`requested`/`accepted`は開始設定を示す従来互換フィールド。
内部の`run_requested`/`run_config`は開始時コピー、`requested`/`accepted`は現在値。重複した`log_config`は廃止した。
SD回収の成功・失敗に関わらず`finally`でPython側の直前設定を復元する。復元時に実機へのONコマンドは送らない。終了結果と異常は既存の
teensy_stop_result、execution_result、recovery_errors、control_fault等へ記録する。
SDメタデータと開始時run_configの識別情報・設定値を照合し、不一致は正常完了としない。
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

## 旧Stribeck-RFOBの参照元と数式

参照元（プロジェクトルートからの相対パス）：

- `controller_implementation/trans_ctrl_RFOB_Gravity_Fric2/controller.h`
- `controller_implementation/trans_ctrl_RFOB_Gravity_Fric2/trans_ctrl_RFOB_Gravity_Fric2.ino`

指定名に一致するスケッチと同居するヘッダを採用した。`trans_ctrl_RFOB_Gravity_Fric2_SD/controller.h`には
Q_HZ=600の別版が存在するが、採用した参照元はQ_HZ=400の非SD版。
過去の各実験で実際に書き込まれた版まではソースだけでは確定できない。
元スケッチは新規CAN応答時に更新していたが、制御版の呼び出し周期は500 µs固定で、
応答のない周期は直近の完全なCAN入力を保持する。数値一致検証は同じ入力列・更新回数で実施した。

Motor ID2（配列index=1）、CAN2、80Bのパラメータのみを移植した。
速度フィルタなし（CANのrad/sを直接使用）、不感帯なし、速度が厳密に0のとき摩擦0。
位置は未使用。重力補償、角度変換、tanh摩擦FF、他軸、ゲイン、ノッチは移植しない。
元コードの任意のトルクバイアス校正コマンドは移植せず、推定器の既定バイアス0 Nmを使用する。

| パラメータ | 正方向 v>0 | 負方向 v<0 | 単位 |
|---|---:|---:|---|
| tc | 0.459212 | 0.410719 | Nm |
| ts | 0.526341 | 0.527041 | Nm |
| vs | 0.474762 | 0.473325 | rad/s |
| b | 0.00218903 | 0.00341074 | Nm s/rad |

共通：J=0.0116806 kg m²、dt=0.0005 s、Q一次、fc=400 Hz。
g=2πfc=約2513.274 rad/s。Hzの400を角周波数gとして直接用いない。
float32、`expf`、演算順序は旧コードに合わせる。

```text
F(v) = sign(v) * [tc + (ts-tc)*exp(-(v/vs)^2)] + b*v   (v != 0)
F(0) = 0
Q(s) = g/(s+g)
alpha = 1-exp(-g*dt)
u[k] = tau_motor[k] - F(v[k]) + J*g*v[k]
初回: x[0] = J*g*v[0]                         （初回の入力uは状態へ加えない）
以後: x[k] = x[k-1] + alpha*(u[k]-x[k-1])      （旧コードのZOH実装）
tau_ext[k] = J*g*v[k] - x[k]
tau_cmd = effectiveKr * tau_ext
```

外力符号は旧コードと現行制御則が一致し、符号反転は不要。
切替時・実験開始時に両推定器をリセットし、ISRは選択中の推定器だけを実行する。
両推定器の出力はEstimatorOutputへ変換し、同一のTransControllerへ渡す。
セッション状態はoperationModeだけを基準とし、MANUALとACQUISITIONの開始はbeginControlSessionへ集約する。
有限性異常は既存安全停止へ接続する。LuGreのMixed Precisionと係数は変更していない。

## モデルの選択と識別

GUI起動方法は冒頭のとおり。モデル、Feedback、KRを選択しInitiate Experimentを押す。
STATUS確認→ACQ_RFOB 0→ACQ_MODEL→ACQ_KR→ACQ_RFOB→ACQ_CONFIG照合→同期→INIT_ACQUISITION
の順に進む。同期後の開始直前にも通信・設定を再検証する。安全設定の不変性チェックは維持する。

Serial MonitorではIDLE時に`ACQ_MODEL LEGACY`または`ACQ_MODEL LUGRE`を送る。
成功は`ACK,ACQ_MODEL`、不明指定は`ERROR,INVALID_MODEL`、開始待ち・実験・停止・SD記録中は
`ERROR,NOT_IDLE`。モデル選択自体はモータ指令を送信せず、Feedbackを有効にしない。
起動時はLuGre。S/MANUAL_STARTにも同じ選択が適用される。
MANUAL_STARTはSと同じ開始処理を使い、事前にACQ_KRを指定した場合はそのKRを引き継ぐ。
どちらも開始時FeedbackはOFF。開始後にONを送る。STOP/RFOB_OFFも共通停止処理を使う。
同じファームウェアに両推定器が含まれ、実験ごとの再書き込みは不要。

| モデル | model_id | parameter_sha256 |
|---|---|---|
| Legacy | legacy_Stribeck_Q1 | edcd80e5536ee6f6e0558f5b2c54857d791cd70298f93c80dbfa7880020c43d3 |
| LuGre | v2_Q2 | 9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323 |

モデル情報は`rfob_models.h`からACQ_CONFIGとSDロガーへ供給する。
SDのモデル情報は実験開始時に確定し、実験中は選択変更を拒否する。
Python側は実験設定のコピーを保持し、回収時の再接続で読み返した設定に上書きされない。
SDと開始前設定の不一致はエラーにする。
旧モデルのメタデータには全摩擦パラメータ・慣性・Q周波数と単位・離散化・初期化・速度処理を保存し、
LuGreの学習データセット情報を混入させない。sync_info.jsonのrfob_modelにも引き継ぐ。

保存先は従来の`C:\0Telepalpation_control\AK80-Leptrino_exp_sync\data`。
同期CSV名はLegacyが`AK80_Leptrino_RFOB_control_v2_legacy_Stribeck_Q1_<timestamp>.csv`、
LuGreは従来どおり`AK80_Leptrino_RFOB_control_v2_Q2_<timestamp>.csv`。
バイナリのFirmware ID、RFOB002、84 bytes、2 kHz、ヘッダ・フッタ・CRCおよび列構造は不変。

## 旧パラメータとハッシュの変更手順

`firmware/AK80_Leptrino_RFOB_control_v2/stribeck_parameters.json`を編集する。
Q周波数は`q_cutoff_hz`（Hz）。その後、以下を実行する。

```powershell
python verification/generate_stribeck_parameters.py
python verification/verify_rfob_models.py
```

生成された`stribeck_parameters.h`を直接編集しない。
ハッシュはJSONを読み、`json.dumps(p, sort_keys=True, separators=(',', ':')).encode('utf-8')`の
SHA256とする。改行やキー順に依存しない。同ヘッダに定数・メタデータ・ハッシュを同時生成する。
Pythonは同じJSONから同じハッシュを求め、古いファームウェアや異なるモデルとの組合せを拒否する。
パラメータ変更後にはTeensyの再コンパイル・書き込みとPythonの再起動が必要。
モデル選択だけの変更には再書き込み不要。LuGreのハッシュは更新しない。
テストの参照一致は移植時の元パラメータに対する検証であり、意図的な再調整後は参照条件を再検討する。

## 過去のB系統での変更・追加ファイル（統合前の記録）

変更：experiment_RFOB_control.py、experiment_gui_RFOB_control.py、rfob_model_metadata.py、
本README、tests/test_RFOB_control.py、firmware/AK80_Leptrino_RFOB_control_v2/内の.inoとrfob_sd_logger.h、
firmware/AK80_Leptrino_backdrive_power-off/backdrive_sd_logger.h（RFOB002のメタデータ供給のみ）。
追加：同制御ファームウェア内のstribeck_rfob.h、stribeck_parameters.json、stribeck_parameters.h、rfob_models.h、
verification/generate_stribeck_parameters.py、verification/rfob_legacy_compare.cpp、verification/verify_rfob_models.py。
LuGre本体・パラメータ、変換器、Leptrino、同期本体、既存BACKDRV1 GUI、SDlogプロトコルは今回変更していない。

## 過去のB系統での検証結果（統合前の記録）

- LuGre-RFOBの回帰検証：推定器とパラメータはgit HEADと一致。既存v2推定器と30万サンプルの出力完全一致。
- 旧RFOBの検証：旧controller.hのindex=1、重力0、バイアス0と30万サンプルのトルク・速度・摩擦出力完全一致。
  正負回転・厳密な速度0・初回・リセット・異常ラッチを確認。
- モデル選択：実際のACQ_MODEL分岐をホスト用スタブで実行し、8種類の非IDLE条件、不正モデル、
  リセット、Feedback不変、ACQ_CONFIG/SDの共通ID・ハッシュを確認。実機上の操作は未実施。
- Python：22テスト成功。GUI初期値、設定順序、LuGre→Legacy→LuGre、両Feedback設定、KR=0、不正ハッシュ拒否、
  読み返し不一致の開始拒否、通信準備確認、旧スキーマ変換、同期をオフラインテスト。
- Teensy 4.1（teensy:avr:teensy41、core 1.60.0）コンパイル成功。
  FLASH code=94724 bytes、RAM1 variables=36768 bytes、RAM2 variables=356480 bytes。
  既存FlexCAN_T4/SDロガーのstrncpy警告あり。
  共有ロガーを使用するBACKDRV1とRFOB001のTeensy 4.1コンパイルも成功。
- 結果ログ：プロジェクト親のbuild/rfob_models_verification.log、build/rfob_model_select_compile.log。

実機書き込み・自動駆動は行っていない。
各モデルのRFOB_TIMING実測値、2 kHz周期および100 µs通信ISR制約の実機達成は未検証。
既存のRFOB_TIMING（推定器・通信ISRを含む制御周期の平均/最大・異常回数）と
100 µs超過時の停止判定を維持した。各モデルを実機で確認する際は平均だけでなく最大時間と
オーバーラン・停止状態を確認する。ホスト実行時間をTeensy演算時間として扱わない。
実機での閉ループ安定性、物理的符号、USB切断時停止、SD転送、CRC再送、Leptrino通信も未検証。


## 統合後の確定仕様（2026-12-16）

A（de6153db）の制御・操作仕様を基準に、B（c06eb775）のモデル選択・識別・検証を統合した。
コミット日時でファイルを全面採用していない。

|項目|統合後|
|---|---|
|初期KR|0.5|
|KR範囲|任意の有限値、NaN/Inf拒否|
|KRランプ|1.0秒|
|指令トルク上限|±7.5 Nm（MIT量子化後も上限内）|
|トルク変化率制限|0＝無効|
|固定実験時間・Feedback累積時間|上限なし|
|実験用位置・速度制限|なし。相対±6 rad、速度±5 rad/s、絶対±12.45 rad、位置ジャンプ停止は再導入しない|
|角度処理|Aのラップ展開・連続角度・開始位置オフセットを維持|
|異常停止|CAN異常、通信期限、非有限値、SD異常、緊急停止、周期異常を維持|
|モデル|起動時LuGre。IDLE時のみLUGRE/LEGACY変更可能|

GUIタイトルは `AK80 RFOB Control Experiment`。
モデル選択とTeensyから照合済みのモデルIDは別に表示する。
IDLEではモデル・KR・Feedbackを変更できる。実験中はモデル選択を無効化し、KR・FeedbackはApply Live Settingsで変更する。
準備・終了・異常処理・回収・ウィンドウ終了待ちでは競合する操作を無効化する。
close_pendingによる停止・回収完了待ちの終了処理を維持した。

### モデル実装とログ識別

LuGre v2 Q2のlugre_rfob.h、rfob_parameters.hの係数・Mixed Precision・離散化は変更していない。
Legacyのstribeck_rfob.h、JSONのMotor ID2用係数とQ=400 Hzも変更していない。
制御実装IDは `trans_controller_manual_v2`。
モデル別の推定器実装ID・モデルID・パラメータハッシュの組合せをPythonで照合する。
Legacy実装IDは移植済みstribeck_rfob.hをUTF-8・LF改行へ正規化したSHA256を固定したもの。LuGreの既存実装IDは維持する。
識別情報はrfob_control_identity.pyとrfob_models.h、生成メタデータで対応する。

SDには制御実装ID、推定器実装ID、モデル・パラメータハッシュに加え、両モデルの係数・慣性・Qフィルタ・離散化・初期化条件を保存する。
LuGreの追加説明メタデータはlugre_model_metadata.hへ生成し、学習済みヘッダ本体は変更しない。
生成は上記generate_stribeck_parameters.pyで両モデル分を行う。ハッシュ対象のJSONと係数はそのまま。
実験開始設定はSDヘッダとsync_info.json、ライブ変更履歴・終了時設定はsync_info.jsonへ記録する。
2 kHzの実効KR・Feedbackは従来どおり各バイナリレコードへ保存する。
RFOB002/RFOB001/BACKDRV1のレコード形式は変更していない。
過去ログのオフライン読込では新しい識別項目を必須にせず、取得できるメタデータを付加する。
新しい実験の開始・回収時の厳密な照合と、過去データの読込互換性は別に扱う。

### 今回の統合後に実施した検証

以下は上記の過去の開発記録とは別の、2026-12-16の実行結果。

- Python全45テスト成功。構文確認、両モデルID/ハッシュ/実装ID、不正組合せ拒否、開始・ライブ変更・履歴保存、回収成功/失敗の設定保持、GUI操作可否・ライブ操作・終了処理、過去3ログ形式を確認。
- test_trans_controller.cppをホストで実行成功。KR初期値・負値・大きな値、1秒ランプ、±7.5 Nm、変化率制限0/正値、異常ラッチ、MIT量子化を確認。
- verify_rfob_models.py成功。LuGreとStribeckはそれぞれ30万サンプルで参照実装と出力完全一致。
- 実ファームウェアのコマンド・開始・停止・停止完了・ループ・角度展開・推定器選択コードを抽出してホスト用ハードウェアスタブで実行。
  両モデルのリセット、選択中のみ実行、IDLE制限、大小文字・改行なし、エイリアス、ライブ設定、開始失敗時SD停止、停止タイムアウト後の再始動禁止を確認。
- Teensy 4.1 / core 1.60.0で制御版、RFOB_test_v2、RFOB_test、backdrive_power-offの4版すべてコンパイル成功。
  FlexCAN_T4と既存SDロガーのstrncpy警告あり。
- ログは `../build/integration_20261216/`。詳細は [INTEGRATION_REPORT_20261216.md](INTEGRATION_REPORT_20261216.md)。

再検証：プロジェクト親から `python -B -m unittest discover -s AK80-Leptrino_exp_sync/tests`、
プロジェクト内から `python -B verification/verify_rfob_models.py`。
後者はリポジトリ内のZigを使用する。ホストスタブ検証は実機検証を代替しない。

未検証：実機書き込み、モータ駆動、閉ループ安定性、USB切断時の実停止、実機SD回収、
Leptrino実通信、実測演算時間・周期ジッタ・100 µs通信ISR制約・2 kHz実時間達成。
今回、実機への書き込み・自動駆動・シリアル接続は行っていない。

## 過去のA系統での検証記録（統合前）

新規：experiment_RFOB_control.py、experiment_gui_RFOB_control.py、本README、
firmware/AK80_Leptrino_RFOB_control_v2の`trans_controller.h`、tests/test_RFOB_control.py、
tests/test_trans_controller.cpp。
共通拡張：experiment_backdrive_power-off.py、convert_backdrive_sd.py、rfob_model_metadata.py、
共有backdrive_sd_logger.h。`convert_backdrive_sd.py`と`../SDlog/fetch_log.ps1`は今回変更していない。
既存GUIのソース、Leptrino通信、MIT_test、チャープのソースは変更しない。

当時の変更確認：Python構文コンパイル成功、制御スケッチはTeensy 4.1向け
コンパイル成功。WindowsでPCH生成を無効化してビルドした。FlexCANとSdFat由来の既存strncpy警告あり。
自動テストと実機動作確認は当時実施していない。

未実施：C++制御則のPC実行型単体テストと実際のMANUALシリアル状態遷移試験、GUI実表示テスト、
実機書き込み、モータ駆動、閉ループ安定性、実時間負荷・ジッタ、USB切断時の実停止、
実機SD転送・CRC破損の再送、Leptrino実通信、機械可動範囲の妥当性。
`tests/test_trans_controller.cpp`は追加しTeensy ARMコンパイラで構文コンパイルしたが、PC上での
実行はホストC++コンパイラがないため未実施。
コンパイル成功はこれらの実機確認を代替しない。
