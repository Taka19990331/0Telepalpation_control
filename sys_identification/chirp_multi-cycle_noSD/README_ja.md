# chirp_multi-cycle_noSD

Teensy 4.1向けの15サイクル・チャープ試験用スケッチです。Arduino IDEではこのフォルダを開き、`chirp_multi-cycle_noSD.ino`を書き込みます。設定、CANプロトコル、制御コードはすべてこのinoファイル内にあります。

- `s`: 試験開始
- `x`: 試験中止
- 終了時はシリアルにステータスを表示します

SDへの保存、SDからの読み出し、ログ転送はありません。実験条件はino内の「Experiment conditions」付近で変更します。既定値は元プロジェクトから引き継いでいます。

送信失敗で停止した場合は、`TX_FAIL_POINT`と`TX_FAIL_DETAIL`も表示します。`TX_FAIL_POINT=5`はフィードバック取得後の制御周期指令（チャープ前のゼロトルク区間を含む）、`TX_FAIL_DETAIL=1`はFlexCAN書き込み未受理、`2`は送信キュー上限到達を示します。


CAN停止時はCAN_ERROR_SOURCEも表示します。1は受信overrun、2はbus-offです。ESR1はbus-off判定時のレジスタ値です。


START_TIMEOUTの場合はRX_SEEN/RX_VALID/RX_REJECTEDで受信状況を確認できます。CAN_FAULT_STATEはFlexCANのerror-active/passive/bus-off状態値です。


待機中は通信がofflineならCANを再初期化し、受信キューを最大256フレーム掃除してMIT ENTER（0xFC）を送る接続手順を繰り返します。有効なフィードバックを確認したらzero torqueを維持し、`communication online`を一度表示します。単発のACKエラーだけでは状態をofflineにせず、フィードバック途絶またはbus-offで`communication offline`を一度表示して再接続します。offline中に`s`を押した場合は接続後にチャープを開始します。通信タイマーは100 µs周期で受信をポーリングし、5回に1回（500 µs周期）にチャープ制御と指令送信を行います。

CAN送信異常時はCAN_ERROR_EVENTS、ACK_ERROR_EVENTS、TX_ERROR_COUNT、RX_ERROR_COUNTも終了時に出力します。

オンラインからofflineへ変わった場合は、原因を`COMM_OFFLINE_DIAG`に一度出力します。REASONは1=bus-off、2=受信フレーム異常、3=接続確認タイムアウト、4=接続確認中のゼロ指令送信失敗、5=フィードバック途絶、6=待機中のゼロ指令送信失敗、7=チャープ終了です。ESR1/ECRはCANレジスタ値、RX_AGE_USは最後の有効フィードバックからの経過時間です。



