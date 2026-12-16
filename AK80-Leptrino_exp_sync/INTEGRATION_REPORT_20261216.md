# AK80 RFOB制御 統合報告（2026-12-16）

## 結果

A（de6153db）の制御・手動・ライブ操作仕様と、B（c06eb775）のLuGre/Stribeck選択・識別・検証を機能単位で統合した。
ソース上の競合6ファイル・16ブロックを解消。実機接続・書き込み・駆動は行っていない。

## 作業前の状態と保全

- HEAD: 78c1f6d8、ブランチmain。ローカルに記録されたorigin/mainと同一。ネットワークfetchは実施していない。
- 共通祖先: bc858ce729de8db32b22e8211435daf1bea8301c。
- 問題を導入したマージ: 8a571f0c。Gitの未解決インデックスは空で、マーカーが通常のソースとしてコミットされていた。
- 既存変更: RFOB_control_v2_all_programs.txtが変更状態、既存未追跡のZIPと同期CSVが各1件。これらは編集・削除していない。
- 元の競合6ファイルは ../build/integration_20261216/original_conflicts.zip に保全。
- reset、checkout、cleanによる巻き戻しは実施していない。検証の初回実行で更新された過去の追跡済みビルド成果物は、作業前がクリーンであることを確認済みのため元のGit内容に戻した。

## 16競合ブロックの解決方針

行番号は統合前の位置。A/Bの意味は上記コミット。

|番号|ファイル・元の開始行|採用・統合内容|
|---|---|---|
|1|experiment_RFOB_control.py:45|統合。Aのファームウェア・制御実装ID照合を維持し、Bのモデル別ID/ハッシュとモデル別推定器実装IDを照合。LuGre固定を廃止|
|2|同:94|統合。初期KRはAの0.5、Bのモデル指定・run_config/run_requestedを維持。final_configと履歴も分離|
|3|同:233|Bの開始時要求・受理設定のコピーを採用。Aのlog_configと重複しないようrun_configに一本化|
|4|同:286|統合。Aの実験条件・トルク上限・ライブ履歴とBのモデル別protocolを保存。開始・現在・最終設定を区別|
|5|同:308|Bのfinallyを維持。回収失敗時にも直前のPython設定を復元し、SDとの照合は凍結した開始設定で行う。実機へ再有効化命令は送らない|
|6|experiment_gui_RFOB_control.py:27|両方。Aのclose_pendingとBのモデル選択UIを維持|
|7|同:96|統合。実験中はKR/Feedback編集可能、モデル選択は禁止。準備・回収・終了・異常処理中は競合操作を無効化|
|8|rfob_model_metadata.py:6|両方。制御・推定器実装IDとモデル係数・Q・離散化・初期化項目を保持。過去ログでは新項目を必須にしない|
|9|制御.ino:277|両方。TransControllerとStribeck推定器を組み込み、共通EstimatorOutput経由で同じ制御器へ入力|
|10|制御.ino:877|AのbeginControlSession・コマンド解析・HELPを基準に、Bの選択モデルID/ハッシュを応答。両推定器をセッション開始時にリセット|
|11|制御.ino:961|AのoperationModeに統一し、BのACQ_MODELをIDLE限定で維持。独立したexperimentActive/manualModeは残さない|
|12|制御.ino:1081|Aの共通開始処理・開始失敗時SD停止を採用。Bの両推定器リセットを共通開始処理へ統合|
|13|README:37|Aの簡易操作を優先。BのMANUAL_START、STOP、RFOB_OFFを共通開始・停止処理へ接続して互換性を記載|
|14|README:64|初期KR0.5・任意有限値・ライブ操作はA、モデル選択と検証済みモデルの別表示はB|
|15|README:187|両方。旧モデルの数式・参照元・ハッシュ生成方法とAの変更情報を維持。過去A/Bの検証記録と今回の結果を分離|
|16|tests/test_RFOB_control.py:401|タイトルはAK80 RFOB Control Experiment、初期KR期待値は0.5に統一|

## 競合ブロック外の整合修正

- 自動マージ済み制御ISRのモデル分岐を維持し、選択中推定器のみを実行する。推定器異常はFeedback OFFでも停止処理へ接続する。
- operationModeからセッション有無を導出し、独立したexperimentActiveフラグを除去。低レベルのrunStateはISRの開始・停止段階を表すため維持。
- S/MANUAL_START、X/STOP/RFOB_OFF/ABORTの開始・停止処理を共通化。MANUAL_STARTは事前ACQ_KRがあれば引き継ぐが、Aの仕様どおりFeedbackは必ずOFFから開始。
- STATUS/ACQ_CONFIG/SDメタデータのLuGre固定表示・検証をモデル別に変更。
- TransControllerConfigに残っていた初期KR1.5を0.5へ訂正。古い0.1秒ランプ・0.3 Nm・有効な既定slewを前提とするテストを、確定仕様に対する動作テストへ更新。
- SDメタデータのcontrol_firmware_id重複出力を解消。新しい実験の回収時は重複キー・不一致を拒否する。
- LuGreの追加係数メタデータは別の生成ヘッダへ置き、凍結済みアルゴリズム・パラメータヘッダは変更しない。
- ライブ変更の要求、確認された受理値、PC時刻、成功/失敗を保存。部分変更失敗時は履歴を残してABORTを送る。
- 緊急停止後に保留中のFeedback ONを送らないよう、送信ロック内のキャンセル確認とライブ更新途中の確認を追加。
- ログ回収前の設定をfinallyで復元。復元はPythonレコードのみ。開始設定を上書きせず、ON送信もしない。
- ACQUISITION_RESULTへリセット前最終KR・停止時Feedback OFF・運転モードを追加し、sync_infoへ保存。バイナリレコードは不変。
- GUIのモデル情報とApply Live Settingsの行重複、およびライブ変更でのvalidate_gain関数参照先の不整合を修正。
- Leptrino通信、時刻同期本体、ログ変換器、SD回収スクリプトは変更していない。

## 統合後の仕様

|項目|値・動作|
|---|---|
|初期KR|0.5|
|KR許容|任意の有限値。正負・大小で範囲を制限しない。NaN/Inf拒否|
|KRランプ|現在の実効値から1.0秒|
|トルク上限|±7.5 Nm。MIT量子化後の指令も上限内|
|slew|0＝無効。正値を明示指定する既存機能は維持|
|時間制限|固定実験時間・Feedback累積時間の上限なし|
|位置・速度制限|実験用の相対±6 rad、±5 rad/s、絶対±12.45 rad、位置ジャンプ停止を再導入しない|
|角度|Aのラップ展開・連続角度・開始位置オフセットを維持|
|異常停止|CAN、通信期限、周期異常、非有限値、SD、緊急停止を維持|
|推定器|LuGre v2 Q2 / Legacy Stribeck ID2・400 Hz。起動時LuGre|
|モデル切替|IDLEのみ。変更時・セッション開始時に両推定器リセット。実行は選択中のみ|
|GUI|モデルはIDLEのみ。KR/Feedbackは実験中も変更可能。終了・準備・回収・異常処理中は操作制限|

KRを機器へ送る際は既存のfloat32表現を使う。表現できない入力や演算オーバーフローは非有限値として拒否・異常停止され、数値の大小による任意の上限は追加していない。

## 変更・追加ファイル

プロジェクトルートからの相対パス。

変更:

- README_RFOB_control_ja.md
- experiment_RFOB_control.py
- experiment_gui_RFOB_control.py
- rfob_model_metadata.py
- firmware/AK80_Leptrino_RFOB_control_v2/AK80_Leptrino_RFOB_control_v2.ino
- firmware/AK80_Leptrino_RFOB_control_v2/trans_controller.h
- firmware/AK80_Leptrino_RFOB_control_v2/rfob_models.h
- firmware/AK80_Leptrino_RFOB_control_v2/stribeck_parameters.h（識別メタデータのみ）
- firmware/AK80_Leptrino_backdrive_power-off/backdrive_sd_logger.h（重複メタデータ解消のみ）
- tests/test_RFOB_control.py
- tests/test_trans_controller.cpp
- verification/generate_stribeck_parameters.py
- verification/verify_rfob_models.py

追加:

- rfob_control_identity.py
- firmware/AK80_Leptrino_RFOB_control_v2/lugre_model_metadata.h（係数・離散化等の説明メタデータ）
- tests/test_RFOB_integration.py
- tests/rfob_firmware_host.cpp.in
- INTEGRATION_REPORT_20261216.md（本書）

未変更を確認した数値ソース:

- lugre_rfob.h: A/B両方と同一。
- rfob_parameters.h: 凍結係数・Mixed Precision・離散化係数はA/B両方と同一。最終的にヘッダ全体もHEADからの差分なし。
- stribeck_rfob.h、stribeck_parameters.json: Bと同一。

## 検証結果

|検証|結果|
|---|---|
|Python構文|対象プロジェクトのデータ外24ファイルをast.parseで確認、成功|
|全Python自動テスト|45件成功、失敗・スキップなし。既存28件と追加17件|
|制御器C++|成功。初期値、負/大ゲイン、1秒ランプ、±7.5飽和、slew無効/有効、非有限値、異常ラッチ、量子化|
|LuGre数値比較|既存v2推定器と30万サンプルでトルク・速度・摩擦・異常フラグが完全一致|
|Stribeck数値比較|旧controller.hのMotor ID2参照と30万サンプルでトルク・速度・摩擦が完全一致。初期化・リセット・異常ラッチも確認|
|実ファームウェアのホスト実行|コマンド、beginControlSession、共通停止、beginStop/serviceStop、停止完了報告、loop、角度展開、推定器選択を実ソースから抽出して実行成功|
|ホスト状態遷移|両モデル、リセット、選択中のみ更新、8種の非IDLE条件、不正モデル、大小文字、改行なし、エイリアス、ライブ変更、開始失敗時SD停止、正常計測終了、MANUAL終了、停止タイムアウト・再始動禁止を確認|
|Python追加回帰|両モデル実装ID検証、開始設定凍結、ライブ履歴/失敗保存、緊急停止途中のON抑止、回収成功/失敗の設定復元、最終設定、係数メタデータ、過去識別項目欠落ログ、GUI状態/ライブ操作/終了|
|バイナリ互換性|既存テストでBACKDRV1/RFOB001/RFOB002の人工ログ変換、不正データ拒否、同期時の同一周期対応を確認|
|Git|未解決インデックスなし、稼働ソースに競合マーカーなし、git diff --check成功|

### Teensy 4.1ビルド

core 1.60.0。WindowsでPCH生成を無効化。すべてcompileのみ。

|スケッチ|結果|FLASH code|RAM1 variables|RAM2 variables|
|---|---|---:|---:|---:|
|AK80_Leptrino_RFOB_control_v2|成功|98052|40992|356480|
|AK80_Leptrino_RFOB_test_v2|成功|85460|32672|290944|
|AK80_Leptrino_RFOB_test|成功|85204|32640|290944|
|AK80_Leptrino_backdrive_power-off|成功|86356|30016|209024|

FlexCAN_T4と既存SDロガーのstrncpy警告は残る。今回導入したコンパイルエラーはない。
サンドボックス内ではARMコンパイラのDLL再配置エラーとZigのキャッシュ書込エラーが発生したため、ビルドとホストC++検証は通常環境で再実行して成功した。

ログ・生成物: ../build/integration_20261216/。

- python_tests.log
- model_verification.log
- compile_AK80_Leptrino_RFOB_control_v2.log
- compile_AK80_Leptrino_RFOB_test_v2.log
- compile_AK80_Leptrino_RFOB_test.log
- compile_AK80_Leptrino_backdrive_power-off.log
- models/（ホスト実行ファイル・抽出した実コード）
- original_conflicts.zip

## 未検証・残存事項

- 実機への書き込み、シリアル接続、モータ駆動は未実施。
- 閉ループ安定性、機械的可動範囲、実際の外力符号、USB切断時の物理停止、モータ内蔵タイムアウト、実機SD回収、Leptrino実通信は未検証。
- 実測演算時間、周期ジッタ、通信ISRの100 µs制約、2 kHzの実時間動作は未検証。ホストテスト/コンパイル成功から達成を推定しない。
- GUIはTk生成・メソッド・状態をオフラインテストした。実機接続状態での目視操作確認は未実施。
- 数値比較は生成入力30万サンプルでの一致。実機記録の全履歴を再解析したものではない。
- 同期・回収・通信の実装本体は変更していない。実通信のエンドツーエンド試験は未実施。
- 過去に生成されたRFOB_control_v2_all_programs.txtおよびZIPは、既存のユーザー変更/成果物として保持した。今回統合したソースを配布用のプログラム集やZIPへ再梱包していない。

## 最終Git状態

main / HEAD 78c1f6d8を維持。今回の変更は未ステージ・未コミット。pushは行っていない。
未解決インデックスなし。新しいソース・テスト・報告書と検証出力は未追跡。
元から存在したユーザー変更・未追跡ZIP/CSVは保持。検証出力以外にプロジェクト外の意図しない内容差分はない。
