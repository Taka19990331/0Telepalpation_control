# Teensy SDロギング共通実装仕様

この文書は、Teensy 4.1上の既存制御プログラムへSDロギングを追加するときの実装基準です。基準となる構成は、実機でSD記録とFetchを確認した`trans_ctrl_RFOB_Gravity_Fric2_SD`です。制御器固有の変数名・ゲイン・周期・異常条件を別プロジェクトへコピーせず、対象スケッチを調査して対応付けてください。

## 1. 基本方針

- オリジナルの制御プログラムは直接編集せず、フォルダ全体をコピーして別のスケッチとして開発します。
- 制御演算、CAN通信、既存ISR周期、停止条件、指令制限は維持します。ログのために制御周期や通信方式を変更しません。
- SD固有の状態・ファイル操作・リングバッファ・メタデータ生成・Fetch選択は、スケッチ内の新規`sd_logger.h`へ集約します。
- ISRは固定長レコードをRAMへコピーするProducerだけを担当します。SDアクセス、文字列生成、CRC、Serial出力、動的メモリ確保はISRで行いません。
- `SDlog/LogProtocol.h`、`SDlog/fetch_log.ps1`、`SDlog/convert_motion_log.py`は共通部品として再利用し、旧スキーマの形式や挙動を壊しません。
- SD初期化・書込み失敗はロギングの失敗として扱います。制御Faultへ結び付けません。

## 2. 開発コピーの作成

まず対象プロジェクトの全内容を新しいフォルダへコピーします。コピー先の`.ino`名もフォルダ名に合わせます。複数のヘッダーや設定ファイルを使う場合も、必要なファイルをまとめて複製します。

```text
controller_implementation/
├── original_controller/
│   ├── original_controller.ino
│   └── controller.h
└── original_controller_SD/
    ├── original_controller_SD.ino
    ├── controller.h           # コピー元とバイト単位で同一
    └── sd_logger.h            # 新規
```

実装前に作業ツリーの変更を確認し、既存の未コミット変更を上書き・巻き戻ししないでください。コピー後に`controller.h`など制御設定ファイルのハッシュを比較します。Firmware IDとスキーマIDはコピー先専用にし、他のロガーのログと混同しない値にします。

## 3. ロギングモジュールの構造

`sd_logger.h`は単一スケッチからインクルードするヘッダー専用モジュールです。SdFatの状態をここに置き、`.ino`からは初期化・準備・開始・記録・サービス・終了・Fetchの関数だけを呼びます。

```cpp
#pragma once
#include <Arduino.h>
#include <SdFat.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "C:/0Telepalpation_control/SDlog/LogProtocol.h"

namespace SDLogger {
constexpr char FIRMWARE_ID[] = "<コピー先Firmware ID>";
constexpr char SCHEMA_ID[] = "<コピー先Schema ID>";
constexpr uint32_t BUFFER_COUNT = 2048;
constexpr uint32_t BUFFER_MASK = BUFFER_COUNT - 1;
constexpr uint32_t WRITE_BATCH = 64;
static_assert((BUFFER_COUNT & BUFFER_MASK) == 0,
              "BUFFER_COUNT must be a power of two");
// この下に対象制御器に対応したレコード型とAPIを置く。
}
```

Arduinoのビルドはスケッチを一時ディレクトリへ統合するため、`../../SDlog/LogProtocol.h`のような相対パスが解決されないことがあります。共通プロトコルを使う既存スケッチのインクルード方式を確認し、そのリポジトリで実際にビルドできる方式を採用します。このリポジトリの共通プロトコル利用スケッチでは上記の絶対パス形式が使われています。

Teensy 4.1内蔵microSDはSdFatのSDIOを使います。

```cpp
static SdFs sd;
static bool sdReady = false;

inline bool begin() {
    sdReady = sd.begin(SdioConfig(FIFO_SDIO));
    Serial.println(sdReady ? "SD,READY" : "SD,INIT_ERROR");
    return sdReady;
}
```

`begin()`はできるだけ制御タイマー開始前に呼びます。失敗しても既存制御を開始できるようにし、ロガー内部の状態だけでエラーを扱います。

## 4. バイナリファイルの形式

各プロジェクトは固定長ヘッダー、UTF-8メタデータ、固定長レコード列、固定長フッターを使います。数値のバイト順、構造体パディング、列順はファームウェアとPython側で完全に一致させます。Teensy 4.1はlittle-endianです。

```text
[LogHeader]
[Metadata UTF-8: # key=value の行]
[LogRecord 0]
[LogRecord 1]
...
[LogFooter]
```

基準スキーマRFOBFR2のヘッダーは36 byte、フッターは28 byte、各レコードは132 byteです。これらのレコード値・列数・変数名はそのスキーマ固有です。別スキーマでは内容に応じて変え、両端のサイズ検査を追加します。

```cpp
struct LogHeader {
    char magic[8];
    uint32_t version;
    uint32_t headerBytes;       // sizeof(LogHeader) + metadataBytes
    uint32_t recordBytes;
    uint32_t metadataBytes;
    uint32_t controlPeriodUs;
    uint32_t startTimestampUs;
    uint32_t startEpoch;
};

struct LogFooter {
    char magic[8];
    uint32_t recordedSamples;
    uint32_t droppedSamples;
    uint32_t attemptedSamples;
    uint32_t endTimestampUs;
    uint32_t stopReason;
};
```

ヘッダーには開始時刻と形式の情報を記録します。ヘッダーを書き戻して件数を更新する方式にはせず、最終件数・欠損数・停止理由は終了時のフッターに記録します。`.bin`の既存ログ形式を更新するときは既存スキーマを変更せず、新しい形式には新しいSchema IDとmagicを割り当てます。

レコードに何を保存するか決めたら、ファームウェアの`LogSample`、Pythonの`struct.Struct`、CSV列名・単位を同じ順番で定義します。`static_assert(sizeof(LogSample) == <record bytes>)`を置き、Python側でも`struct.size`をassertします。

## 5. リングバッファとISR Producer

基準実装では2の累乗の2,048レコードをTeensy 4.1のRAM2へ置きます。レコードが132 byteなら270,336 byte、2,000 Hzで約1.024秒分です。バッファ数はレコードサイズと許容するSD書込み遅延に基づいて決め、2の累乗にします。

```cpp
DMAMEM static LogSample ringBuffer[BUFFER_COUNT];
static LogSample writeBuffer[WRITE_BATCH]; // 通常RAM。SdFatへの書込み元
static volatile uint32_t head = 0;          // ISRだけが更新
static volatile uint32_t tail = 0;          // loopだけが更新
static volatile uint32_t attemptedSamples = 0;
static volatile uint32_t droppedSamples = 0;
static volatile bool recording = false;

inline void memoryBarrier() {
    asm volatile("dmb" ::: "memory");
}

inline void push(LogSample sample) {
    if (!recording) return;
    sample.sampleIndex = attemptedSamples++;
    const uint32_t h = head;
    const uint32_t t = tail;
    if (uint32_t(h - t) >= BUFFER_COUNT) {
        ++droppedSamples;       // 古いレコードは上書きしない
        return;
    }
    ringBuffer[h & BUFFER_MASK] = sample;
    memoryBarrier();             // レコード全体の書込みを先に公開
    head = h + 1;
}
```

`sampleIndex`はSD書込み成功数でなく、その記録セッション中に`push()`を試みた周期番号です。リング満杯で落とした周期も番号を消費するため、CSVの番号の飛びとフッターの`droppedSamples`から欠損を確認できます。Producerは待たずに満杯を検出して新しいレコードを破棄します。

データ共有では、ISRが`head`、loopが`tail`だけを更新するSPSC規則を守ります。Producerはレコードをコピーしてからメモリバリアを置き、最後に`head`を公開します。Consumerは`head`を読んだ後にバリアを置いてレコードを通常RAMの`writeBuffer`へコピーし、そのコピーが終わってからバリアを置き`tail`を進めます。割込み禁止区間でSD書込みをしません。

制御ISRの既存周期が100 µsで、その中のdivider等で500 µsごとに制御演算・送信をする場合、ログ取得も同じ500 µs側のブロックへ1回だけ追加します。既存の演算と送信が終わった後に制御変数をレコードへコピーし、`SDLogger::push(sample)`を呼びます。記録変数と実際のC++型・単位を確認し、既存の飽和値や最終指令値など必要な意味を保って記録します。ログ追加は既存ISR時間計測の終了前に置き、既存の時間監視を維持します。

```cpp
// 既存の500 us制御ブロック内。CAN送信結果ok1/ok2も同じスコープに置く。
if (SDLogger::isRecording()) {
    SDLogger::LogSample sample{};
    sample.timestampUs = now;
    // 実プロジェクトから必要値を固定長レコードへコピーする。
    sample.enabled = runtime.enabled ? 1 : 0;
    sample.runState = uint8_t(state);
    sample.flags = 0;
    if (ok1) sample.flags |= 1u << 4;
    if (ok2) sample.flags |= 1u << 5;
    SDLogger::push(sample);
}
```

ここは形を示す例です。実際には`LogSample`の全フィールドを明示的に埋めます。ISR内では`write/sync/rename/open/close`、`snprintf`、文字列変換、CRC、Serial、`malloc`を呼びません。

## 6. loop Consumerとファイル書込み

一度の通常`service()`で最大1バッチを書きます。基準値は64レコードで、132 byte/レコードなら8,448 byteです。終了時の`service(true)`は残ったデータをすべて吐き出します。記録中に毎周期syncしません。

```cpp
inline void service(bool flushAll = false) {
    if (!fileActive || writeFailed || !headerReady) return;
    do {
        const uint32_t t = tail;
        const uint32_t available = head - t;
        if (available == 0) return;
        if (!flushAll && available < WRITE_BATCH) return;
        const uint32_t count = min(available, WRITE_BATCH);
        memoryBarrier();
        for (uint32_t i = 0; i < count; ++i)
            writeBuffer[i] = ringBuffer[(t + i) & BUFFER_MASK];
        memoryBarrier();
        tail = t + count;   // RAMコピー後にスロットを解放
        const size_t bytes = count * sizeof(LogSample);
        if (logFile.write(writeBuffer, bytes) != bytes) {
            writeFailed = true;
            recording = false; // 制御Faultにはしない
            Serial.println("SD,WRITE_ERROR");
            return;
        }
        recordedSamples += count;
    } while (flushAll);
}
```

実装時は使用中のSdFatバージョンで`FsFile::write()`の戻り値型と`min()`の型を確認します。DMA領域の`ringBuffer`をSdFatに直接渡さず、通常RAMの`writeBuffer`を使います。既存の`loop()`末尾では既存Fault処理を先に実行し、その後に`SDLogger::service()`を呼びます。

## 7. ファイル準備、開始、終了

### 7.1 ファイル準備

SdFatのSDIOを初期化した後、既存の開始コマンド（例：`S`）で空の一時ファイルだけを準備します。記録はまだ開始しません。名前はスキーマごとに衝突しないprefixと連番を用います。

```text
<SCHEMA>_000001.tmp  記録中
<SCHEMA>_000001.bin  正常終了済み
```

一時ファイルは`O_WRONLY | O_CREAT | O_EXCL`で作成し、既存ファイルを上書きしません。番号決定もカード内の既存名を調べ、必要ならディレクトリ列挙で最大番号を得て、その次の番号を排他的に作成します。

### 7.2 ONでの開始

開始を二段階に分けます。

1. RTC epoch取得など時間のかかる読出しを割込み禁止区間の外で行います。
2. 既存のON許可条件を変更せず評価します。許可時に従来通り`runtime.enabled`と開始時刻を更新します。
3. 最初の正常なONだけ、短いクリティカルセクション内でRAM状態初期化の`arm(timestampUs, epoch)`と、実行時ゲイン・バイアス等のスナップショットを行います。
4. 割込みを再有効化した後に、メタデータ文字列を生成してヘッダーと一緒にSDへ書きます。
5. ヘッダー書込み成功までは`service()`がデータを書かないよう`headerReady`でゲートします。

`OFF`はログを止めません。再ON時も`arm()`やヘッダー書込みを再実行せず、同じセッションの記録を続けます。記録セッションを持たない制御器では、その既存の開始イベントに同じ二段階処理を接続します。

Teensy 4.1のRTCには`Teensy3Clock.get()`を使えます。値が有効なUnix epochでなければ`startEpoch=0`、CSVの`start_datetime=unknown`とします。`LOG,1,SYNC`は既存`LogProtocol.h`が応答する`micros()`値の取得に使い、RTCを設定・同期するコマンドとして扱いません。

### 7.3 停止と確定

手動停止または既存Fault停止では、既存のモータ停止処理を先に完了し、その後ログを確定します。停止処理開始時に`micros()`を保持し、フッターの終了時刻に渡します。

```cpp
const uint32_t endTimestampUs = micros();
state = IDLE;
runtime.enabled = false;
stopTimer();
issueStopFrames();             // 元の停止処理を維持
SDLogger::stop(stopReason, endTimestampUs);
```

`stop()`は記録フラグを下げ、`service(true)`、フッター書込み、`sync()`、closeを行います。全て成功した場合だけ`.tmp`を`.bin`へrenameします。SD処理でモータ停止を遅らせません。ONが一度もなければ空の準備ファイルを削除または閉じるだけで、有効な`.bin`にしません。書込み失敗ファイルは`.tmp`のまま残し、有効ログとして列挙しません。

## 8. メタデータ

制御器固有設定を`sd_logger.h`へ直接参照させず、`.ino`側で`LogMetadata`へ実値を詰めて渡します。記録開始時点の実効値を保存します。最低限、以下を対象にします。

- Firmware ID、Schema ID、形式version、開始日時、開始時刻µs
- 制御周期、RXポーリング周期、記録周波数
- 実行時に変更可能なゲイン・バイアス
- モデル定数、角度変換、ランプ時間、摩擦等の制御設定値
- トルク制限、通信baud、モータID、CANバス
- レコードサイズ、リング容量

数値は`snprintf()`で固定長バッファへ生成し、floatは原則`%.9g`を使います。バッファ長を超えた場合はヘッダーを書かず、ログだけ失敗させます。

```text
# firmware=<Firmware ID>
# schema=<Schema ID>
# format_version=1
# start_datetime=<ISO 8601またはunknown>
# start_timestamp_us=<micros値>
# control_period_us=<us>
# rx_poll_period_us=<us>
# sample_frequency_hz=<Hz>
# record_bytes=<byte>
# buffer_count=<record>
```

CSV変換時、出力側が生成するfirmware/schema/start_datetime等のキーを入力メタデータから重ねて出さないようにします。変数の物理的意味が混同されないよう、モデル推定値と最終指令値など異なる段階の量には別の名前を使います。

## 9. FetchとLATEST/PREVIOUS

`.bin`だけを候補にし、`.tmp`は候補にしません。実在するディレクトリエントリだけを`FsFile::openNext()`で列挙します。**ファイルが見つかるまで`1..999999`の連番に対して`sd.exists()`を繰り返す方式は禁止です。** その方式はファイルの少ないカードでも多数の不存在確認を行い、IDENTIFY後のファイルヘッダー応答が遅れてPC側Fetchがタイムアウトします。

```cpp
FsFile root, entry;
if (!root.open("/", O_RDONLY)) {
    Serial.println("LOG,1,ERROR,OPEN_ROOT");
    return;
}

char latest[64] = {}, prior[64] = {};
uint32_t latestNumber = 0, priorNumber = 0;
while (entry.openNext(&root, O_RDONLY)) {
    char name[64] = {};
    const bool isFile = !entry.isDir();
    entry.getName(name, sizeof(name));
    entry.close();
    if (!isFile || strlen(name) != 18) continue;
    if (strncmp(name, "RFOBFR2_", 8) != 0) continue; // 実装時は対象prefixに置換
    if (strcmp(name + 14, ".bin") != 0) continue;

    uint32_t number = 0;
    bool validNumber = true;
    for (int i = 8; i < 14; ++i) {
        if (name[i] < '0' || name[i] > '9') { validNumber = false; break; }
        number = number * 10 + uint32_t(name[i] - '0');
    }
    if (!validNumber || number == 0) continue;
    LogHeader candidateHeader{};
    if (!validFile(name, candidateHeader)) continue; // 完了footerとサイズも検証

    if (number > latestNumber) {
        priorNumber = latestNumber;
        strcpy(prior, latest);
        latestNumber = number;
        strcpy(latest, name);
    } else if (number > priorNumber) {
        priorNumber = number;
        strcpy(prior, name);
    }
}
root.close();

const char* chosen = previous ? prior : latest;
if (!chosen[0]) {
    Serial.println(previous ? "LOG,1,ERROR,NO_PREVIOUS_FILE"
                            : "LOG,1,ERROR,NO_FILE");
    return;
}
LogHeader selectedHeader{};
if (!validFile(chosen, selectedHeader)) {
    Serial.println("LOG,1,ERROR,INVALID_FILE");
    return;
}
FsFile file;
if (!file.open(chosen, O_RDONLY)) {
    Serial.println("LOG,1,ERROR,OPEN");
    return;
}
SDlog::sendFile(file, FIRMWARE_ID, SCHEMA_ID, chosen,
                selectedHeader.startEpoch);
file.close();
```

上の`RFOBFR2_`と桁位置は例のファイル名形式に対応しています。prefixまたは連番桁数を変えるなら、名前長・prefix長・拡張子位置・数字範囲の全てを一緒に変更します。最大番号はディレクトリの列挙順ではなく数値比較で決めます。Fetch対象選択後に`validFile()`でヘッダーと完了フッターを確認し、`startEpoch`を`SDlog::sendFile()`へ渡します。

## 10. LogProtocol.hとSerial入力

共通`SDlog/LogProtocol.h`はIDENTIFY、SYNC、FETCHの行コマンド、CRC32、4096 byteブロック転送、ACK/NACK再送、END応答を担当します。スケッチ独自の転送処理を追加しません。

行単位Serialパーサーがある場合、コマンド文字を既存パーサーに加える前に、入力行が未開始のとき`SDlog::consumeCommandByte()`へ渡します。共通LOGコマンドを従来コマンドへ混入させないよう、消費されたbyteは既存パーサーへ進めません。

```cpp
if (used == 0 && !overflow &&
    SDlog::consumeCommandByte(c, SDLogger::FIRMWARE_ID,
                              SDLogger::SCHEMA_ID, fetchFromSD)) {
    continue;
}
// 続いて既存コマンドパーサー
```

Fetch callbackは制御状態を確認し、セッション中なら`LOG,1,ERROR,SESSION_ACTIVE`を返して終わります。Idleなら`SDLogger::fetch(previous)`を呼びます。`LOG,1,SYNC`は記録中でも受け付けられ、共通部品がコマンド認識時の`micros()`を応答します。転送処理中は既存プロトコルのACK/NACK処理に入力を委ねます。

## 11. PC側スキーマ登録とCSV変換

### 11.1 `fetch_log.ps1`

既存の`switch ($schema)`に新しいSchema IDのcaseを追加します。既存変数、出力先、Python実行ファイル指定、CRC・一時ファイル・再送・ファイル名重複回避を変えません。既存スキーマのcaseは変更しません。

```powershell
'<SCHEMA_ID>' {
  $converter = Join-Path $root 'SDlog\convert_motion_log.py'
  & $PythonExe $converter $payloadPath -o $outputPath
  if ($LASTEXITCODE -ne 0 -or
      -not (Test-Path -LiteralPath $outputPath)) {
    throw "<SCHEMA_ID> conversion failed with exit code $LASTEXITCODE"
  }
}
```

RFOBFR2はこの形で`convert_motion_log.py`へ接続されています。実プロジェクトの既存スクリプトでPython指定方法が異なる場合はその方式に合わせます。

### 11.2 `convert_motion_log.py`

既存の`HEADERS`、旧スキーマの変換、CLI引数は保持します。新スキーマのmagic・header/row/footer struct・assert・列名・専用変換関数を追加し、`convert()`の先頭でmagicを読んで専用関数へ分岐します。

```python
NEW_MAGIC = b'<8-byte magic>'
NEW_HEADER = struct.Struct('<...')
NEW_ROW = struct.Struct('<...')
NEW_FOOTER = struct.Struct('<...')
assert NEW_HEADER.size == <header bytes>
assert NEW_ROW.size == <C++ sizeof(LogSample)>
assert NEW_FOOTER.size == <footer bytes>

def convert(source, destination):
    source = Path(source)
    with source.open('rb') as f:
        magic = f.read(8)
    if magic == NEW_MAGIC:
        return convert_new_schema(source, destination)
    # ここから既存convert()の残りを維持する。
```

専用変換関数では、ヘッダーversion/サイズ、metadataBytes、ファイル長、footer magic、記録件数、レコードサイズを検証します。メタデータをUTF-8で読み、CSV先頭に`# key=value`として出力し、その後に一意な36列などのスキーマ列名を出します。rowごとに`struct.unpack()`して列順通りに書きます。異常終了時は`.partial`を残さず削除します。schema固有の既存形式を改変して一本化しません。

RFOBFR2では`<8s7I`（36 byte）、`<II11fII11fII4f4B`（132 byte）、`<8s5I`（28 byte）のPython structを使います。36データ列はtimestamp/sample index、各モータ13列ずつ、4ゲイン、enabled/run state/fault/flagsです。別の制御器ではこの定義や単位を転用せず、C++レコードから再構成します。

## 12. 実装手順と確認

1. コピー元の`.ino`、ヘッダー、設定、状態遷移、制御周期、既存停止関数、Serial parser、SD利用状況を読む。
2. 作業ツリーを確認し、元プロジェクトを複製して`.ino`を改名する。制御設定ファイルの同一性を確認する。
3. ログ対象のC++変数、物理量、単位、更新時点を対応表にする。意味が曖昧な値は名前から推測せずコード定義を追う。
4. Firmware ID、Schema ID、magic、ファイルprefixを決め、独立したsd_logger.hと一致するバイナリABIを定義する。
5. SD初期化、ファイル準備、最初の正常開始、ISR Producer、loop Consumer、停止・rename、Fetchの順に接続する。
6. LogProtocolの共通コマンド受付とPC側schema case、CSV専用分岐、README表を追加する。
7. Teensy 4.1向けにコンパイルする。例：

```powershell
arduino-cli compile --fqbn teensy:avr:teensy41 `
  --libraries "$env:USERPROFILE\Documents\Arduino\libraries" `
  "C:\0Telepalpation_control\controller_implementation\<copy>"
```

8. 実機を使わない場合は、合成バイナリでheader/row/footerの整合、36列などの列数、既存形式の変換継続を確認します。PowerShell scriptの構文も確認します。
9. 実機評価は操作者が制御機構を監視できる場合に限ります。実施していない実機記録・Fetch・CRC確認を成功と報告しません。

確認項目：オリジナル無変更、コピー設定ファイル一致、100 µs等の既存ポーリング周期維持、既存制御周期維持、S単独では未記録、初回開始で記録、OFF区間も継続、終了時フッターとrename、Fault後の確定、LATEST/PREVIOUS、LOG SYNC、CSVメタデータと列ABI、欠損index、既存スキーマ後方互換性。

## 13. 共通部分と可変部分

**共通化する部分**：SDIO/SdFat初期化、RAM SPSCバッファ、ISR/loopの責務分離、メモリバリア、二段階開始、まとめ書き、stop後のfooter/sync/rename、`.tmp`と`.bin`の区別、openNextによるFetch列挙、共通LogProtocol、PC側転送機構、converterのmagic分岐と旧スキーマ維持。

**プロジェクトごとに変える部分**：元/コピー先の名前、Firmware ID、Schema ID/magic/prefix、記録対象変数・単位・列順・レコードABI、制御周期から記録周期を決める条件、開始/停止/継続条件、メタデータ項目、停止理由の表現、Python structとCSV列名。

共通化のために既存の制御処理を抽象化したり、ログと無関係な通信・安全・監視機能を追加したりしません。
