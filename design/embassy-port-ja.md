# Embassy 版のポート

[English](embassy-port.md) | 日本語

このリポジトリーのファームウェアは、同じファームウェアを Zephyr・NuttX・Pico SDK + FreeRTOS・Pico SDK + ThreadX の 4 つの OS の上で
それぞれビルドしたもの（Zephyr 版・NuttX 版・FreeRTOS 版・ThreadX 版。以下まとめて「RTOS のファームウェア」）と、同じファームウェアを
Rust で書き直し、Embassy（embassy-rs。Rust の async のタスクを動かす実行器と、RP2040 のドライバー群 embassy-rp）の上でビルドしたもの
（Embassy 版、`embassy/`）があります。この文書は Embassy 版の内部の説明です。使い方は [`embassy/README_ja.md`](../embassy/README_ja.md) にあります。
細部は各ファイルの先頭のコメント（モジュールのドキュメント）にあり、そこに対応する `common/` の C のファイルも書いてあります。

## 目的と方針

目的は、RTOS のファームウェアと同じ機能・同じバス上の動きで、性能（`cpu_active`、RAM、イメージの大きさ、欠落）を比べることです。
「同じ機能」は、コマンドの構文と出力、定数・間隔・順序、KV の場所と形式、MQTT のトピックとペイロード、PC 側の `imu-host` と
`script/kv_transfer.py` が（USB の名前の検出を除いて）そのまま使えることです。

ユーザーが決めた方針:

- **全部 Rust で書く。** `common/` の C のコアは待ちがブロックする作りなので、FFI では使いません。`common/` は読むだけの手本で、
  プロトコル・定数・間隔・順序・コマンドの構文と出力を同じにします。C と同じであることは、ホストの差分テスト（下の「差分テスト」）で確かめます。
- **RP2040 の周辺は embassy-rp と embassy-usb をそのまま使う。** バス上の動きが RTOS のファームウェアと変わる所（I2C、64 バイト未満の SPI、
  中継モードの UART）だけ、同じ転送の形になるように自分で書きます（下の「ドライバー」）。embassy-rp にはパッチを当てません。
- **実行器は 3 段**（下の「実行器と割り込みの優先度」）。
- **取得するのは rustup のツールチェーンと crates.io のクレートのソースだけ。** 既製のバイナリーは入れません。バージョンは
  `embassy/rust-toolchain.toml`（rustc 1.100.1）と `embassy/Cargo.lock` で固定します。

| クレート | バージョン | 使う機能 |
|---|---|---|
| embassy-executor | 0.10.0 | `platform-cortex-m`、`executor-interrupt`、`trace` |
| embassy-rp | 0.10.0 | `rp2040`、`time-driver`、`critical-section-impl`、`boot2-w25q080`、`intrinsics`、`rom-func-cache` |
| embassy-time / embassy-sync / embassy-usb / embassy-futures | 0.5.1 / 0.8.0 / 0.6.0 / 0.1.2 | |
| rp-pac | 7.0.0 | `rp2040`、`rt`（embassy-rp と同じバージョン） |
| cortex-m / cortex-m-rt | 0.7.10 / 0.7.7 | |
| portable-atomic | 1.15.0 | `critical-section`（Cortex-M0+ に比較交換の命令が無いため） |

ファームウェアは release でビルドします: `opt-level = "s"`（RTOS のファームウェアの `-Os` に当たる）、fat LTO、`codegen-units = 1`、
`panic = "abort"`、ELF にデバッグ情報を残します。

Embassy 版は `common/` をビルドしないので、[`os-boundary-ja.md`](os-boundary-ja.md) の境界（互換層。Zephyr の API を Zephyr と同じ名前で
提供する層）の外にあります。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `embassy/Cargo.toml` | ワークスペース（`app/usb-console`、`crates/*`、`tools/*`）と依存のバージョン、release の設定。`cargo build` の既定はファームウェア |
| `embassy/.cargo/config.toml` | target `thumbv6m-none-eabi` と、リンカースクリプト（cortex-m-rt の `link.x`、embassy-rp の `link-rp.x`） |
| `embassy/app/usb-console/` | ファームウェア。`memory.x`（フラッシュ、RAM、KV の領域、スタック、`ASSERT`）、`ram_code.x`（RAM に置くコードの一覧）、`hot_path.txt`（リンクのあとの検査の、よく通る経路とスタックの段の記述）、`build.rs`（リンカースクリプトの置き場所、`version` のバージョン）、`src/` |
| `embassy/crates/` | ライブラリー。下の表のとおり `common/` の部品に対応し、ホストでもテストする |
| `embassy/tools/` | ホスト用の道具（`elf2uf2`: ELF → UF2 と text・data・bss、`ram-check`: リンクのあとの検査）と、差分テストのクレート（`*-ref`） |
| `embassy/script/` | `build.sh`、`flash.sh`（`script/flash_uf2.sh --target embassy`）、`host_tests.sh`、`format.sh` |

`embassy/build/`（cargo の出力 `build/target` と、成果物 `build/usb-console/usb-console.{elf,uf2}`）は Git 管理外です。

`src/` の主なファイル（`src/` は `embassy/app/usb-console/src/`）:

| ファイル | 内容 | 対応する C |
|---|---|---|
| `main.rs` | 起動（下の「起動」）と起動のタスク | `common/app/port/pico_sdk/usb_console.c`、`common/app/app_main.c` |
| `irq.rs` | 割り込みの優先度、割り込みの実行器 2 つ、共有の `DMA_IRQ_1` | Pico SDK の既定の優先度 |
| `idle.rs` | 通常の実行器のループ、アイドルの待ちと `cpu_load_get()` | `common/compat/port/pico_sdk/idle.c` |
| `ps_trace.rs` | `ps` と異常停止の記録のためのタスクの表 | `common/shell/kernel/port/freertos/kernel_shell_pico_sdk_os.c` |
| `ram_code.rs`、`stack.rs` | RAM に置くコードのコピー、ベクターテーブル、スタックを塗る・最大の使用量 | `common/app/port/pico_sdk/ram_code.cmake`、`irq_stack.c` |
| `fault.rs`、`restart.rs` | 異常停止の出口と記録、再起動と BOOTSEL | `common/compat/port/pico_sdk/fault.c` |
| `usb.rs`、`console.rs`、`telnet.rs` | USB の CDC ACM、USB のシェルのセッション、Telnet のシェル | `pico_stdio_usb`、`shell_serial.c`、`shell_telnet.c` |
| `flash_kv.rs`、`kv_store.rs` | KV のフラッシュの操作と共有のストア | `rp2040_flash_kv.c`、`common/services/kv` |
| `lsm6dsox.rs`、`lsm6dso_sensor/` | ボードの LSM6DSOX（I2C0 と INT1）、sensor API と `sensor stream` | `common/drivers/lsm6dso/port/` |
| `imu/` | 取得のタスク、MQTT の送信、校正値 | `common/services/imu` |
| `net/`、`wifi_cred.rs`、`wifi_profile.rs` | ネットワークのインターフェースとイベント、資格情報、自動接続 | `common/compat/net_offload`、`nina_net.c`、`wifi_profile.c` |
| `time_sync.rs`、`zperf.rs`、`nina_passthrough.rs` | 時刻同期、`zperf` の OS の部分、中継モード | `common/services/time_sync`、`zperf_iperf3.c`、`nina_passthrough_os.c` |
| `shell/` | コマンド（`common/shell/<コマンド>/` と同じ名前のモジュール）とルートの表 | `common/app/port/pico_sdk/commands.c` |

### クレートと `common/`

| クレート | 内容 | 手本の C |
|---|---|---|
| `shell` | 行編集、引数の分割、コマンドの木、`help`、Tab 補完、履歴、getopt、Telnet のバイトの扱い | `common/compat/shell_engine`、`shell_cmd/zshell.c`、`lib/utils/getopt` |
| `kv` | Zephyr の NVS と settings、`kv_store_*` | `common/compat/subsys`、`common/services/kv`、`zephyr_flash_kv.c` |
| `log-ram` | RAM ログのリングと行、`log_err!` などのマクロ | `common/compat/log` |
| `fault-record` | 異常停止の記録の形式と行 | `common/compat/log/fault_record.c` |
| `cpu-load` | CPU 負荷、アイドルの LED の点滅、`ps` の割合の計算 | `cpu_load.h`、`idle.c` |
| `fair-mutex` | 待ち手が順に並ぶ非同期の mutex（embassy-sync の `FairSemaphore` を許可 1 で使う）。複数の実行器のタスクが待つ値のため | RTOS のファームウェアの `k_mutex` |
| `i2c-dw` | DesignWare の I2C のコア、I2C0 の DMA 読み出し、Zephyr の I2C の API。feature `rp2040` でボードの部分 | `common/drivers/i2c_dw` |
| `lsm6dso` | FIFO word、校正、バイアスの追従、ST のレジスターの関数、コア、FIFO のストリーム | `common/drivers/lsm6dso`、ST の `lsm6dso_reg.c` |
| `imu` | バッチ、ペイロード、キュー、tick の時計、status・info の JSON、`mqtt_min`（async） | `common/services/imu` |
| `time-sync` | SNTP のパケット、`time_offset` | `common/services/time_sync` |
| `nina` | NINA-W102 のプロトコル、Wi-Fi、ソケット、名前の解決、中継モード。feature `rp2040` でボードの部分 | `common/drivers/nina` |
| `wifi-credentials` | 保存する資格情報（224 バイトの項目） | `common/compat` の `wifi_credentials*.c` |
| `sensor` | `sensor` コマンドと sensor API の一部 | `common/shell/sensor`、`sensor_shell_stream.c` |
| `zperf` | `zperf` の iperf3 と、コマンドの解析と出力 | `common/compat/zperf_iperf3.c`、`common/shell/zperf` |

クレートは `no_std` でヒープを使いません。ハードウェアに触れる部分はクレートの境界（trait）の向こうにあり、ファームウェアが embassy-rp の上で
実装し、ホストテストは偽物かシミュレーターで実装します（C の `port/` の境界に当たる）。

### 差分テスト（`tools/*-ref`）

差分テストは、同じ入力を `common/` の C と Rust に与えて、結果を比べるホストテストです。C は `common/` のファイルを（多くは変更せずに）
ホストの C コンパイラーでビルドし（各クレートの `build.rs`）、ハードウェアと OS の部分をハーネス（`c/harness.c` など）で置き換えます。
C は状態を static に持つので、片方ずつ順に動かします。「同じ」の意味はクレートごとに次のとおりです（時刻はどれもシミュレーションの時計）。

| クレート | 比べるもの |
|---|---|
| `shell-ref` | 同じキーの列に対して端末に書くバイト列（行編集、履歴、Tab、`help`、エラー、ワイルドカード、乱数のキー） |
| `getopt-ref` | 呼び出しごとの結果、並べ替えたあとの引数、ログの行 |
| `telnet-ref` | クライアントからの読み出しに対して実行する行と書き込み、送信・ログ・接続の状態 |
| `fault-record-ref` | CRC、封をしたバイト列、検査、scratch の語、表示の行 |
| `kv-ref` | 各操作の結果、8 KiB のイメージ、フラッシュの操作の列、ログの行（乱数の操作、GC、すべての位置での電源断、失敗、壊れた領域、互いのイメージ） |
| `log-ram-ref` | リングの中身、時刻、行、`dmesg` の出力 |
| `i2c-dw-ref` | 同じシミュレーターの I2C0 と DMA の上での、全レジスターのアクセスの順と時刻、バス上の動き、結果、DMA のカウンター、隔離、ログの行 |
| `lsm6dso-ref` | 値の計算と、偽のチップの上でのバスのトランザクション・待ち・結果・バッチ（各転送の位置での失敗を含む） |
| `imu-ref`、`imu-mqtt-ref`、`time-sync-ref` | 値とバイト列。MQTT のクライアントは同じ偽のソケットの上でのソケットの呼び出し・送ったバイト・イベント・状態 |
| `nina-ref` | 同じシミュレーターのモジュールの上での、SPI の全バイトと転送の分け方、線の操作、待ちと時刻、結果、Wi-Fi のコールバック。中継モードは境界の呼び出しの順と時刻 |
| `wifi-credentials-ref` | 結果、出力、ログの行、フラッシュの領域（C は RP2040 と同じ配置の 32 ビットのプログラム） |
| `sensor-ref` | 偽のセンサーの上での出力と結果（C は 32 ビットのプログラム） |
| `zperf-ref` | JSON、コマンドの出力と結果、シミュレーターのネットワークの上でのソケットの呼び出し・バイト・時刻 |

差分テストの限り: 比べるのはホスト（x86_64）の上で、thumbv6m の上ではありません（計算だけのクレート `lsm6dso`・`imu`・`time-sync` も、
RP2040 の上で C と比べたことはありません）。シミュレーターはハードウェアのモデルで、実際のチップのタイミングではありません。

## 起動

`src/main.rs` の `main()` は RTOS のファームウェアの起動（`usb_console.c`）と同じ順に進めます。

1. `ram_code_init()`: よく通るコードを RAM にコピーし、ベクターテーブルを RAM に移し、スタックの下の空きを塗る（下の「RAM に置くコード」）。
2. `embassy_rp::init()`: クロック（12 MHz の水晶、clk_sys と clk_peri 125 MHz、clk_usb 48 MHz）と TIMER（1 MHz、embassy-time の時計）。
3. RAM ログ（再起動をまたいで残る）、中継モードの要求の確認（あれば、ここから先の代わりに中継モードを動かす）、前回の異常停止の記録。
4. フラッシュ（固有 ID、KV の領域の境界。フラッシュには触れない）、USB、I2C0（失敗しても起動は続く）、NINA の SPI1 と線（最初の要求まで触れない）。
5. 割り込みの優先度と割り込みの実行器 2 つ、通常の実行器。タスク "main"（起動のタスク）、"usb"、"console" を通常の実行器に置く。
6. LED（GPIO6）を用意し、通常の実行器のループ（`idle::run()`）に入る。

起動のタスク "main" は、RTOS のファームウェアのスレッド "main" と同じ順に、LSM6DSOX、取得のタスク、ネットワークのインターフェース（NINA の
最初の命令でモジュールをリセットする）、資格情報、Telnet、Wi-Fi・自動接続・時刻同期・MQTT のタスク、`zperf` のサーバーのタスクを始め、
`USB console started` を出し、KV、校正値、自動接続（約 4 秒後）を始めて終わります。

## 実行器と割り込みの優先度

実行器（executor）は、async のタスク（Rust の future）を poll して進めるものです。タスクは待つところで実行器に戻り、起こされると次の poll で
続きを進めます。1 つの実行器の中のタスクは協調して順に動き、互いに横取りしません。

Embassy 版は実行器を 3 つ持ちます。

- **通常の実行器**: 割り込みハンドラーの外、`main()` のループで動きます。この状態を Cortex-M の CPU の用語で Thread mode
  （スレッドモード）と呼びますが、OS のスレッドではありません。ここに置くのは USB と Telnet のシェルのセッション、起動のタスク、USB、
  `zperf` のサーバーです。
- **割り込みの実行器（上の段・中の段）**: ほかに使っていないソフトウェア割り込み（`SWI_IRQ_0`・`SWI_IRQ_1`）のハンドラーの中でタスクを
  poll します（embassy-executor の `InterruptExecutor`）。下の段のタスクを横取りします。上の段は取得と NINA の IRQ の線の見張り、
  中の段はネットワークのサービス（Wi-Fi、ネットワークのイベント、自動接続、時刻同期、MQTT の送信、Telnet の受け付け）です。

これで、RTOS のファームウェアの優先度の順「取得（FIFO の読み出しとバッチ）> ネットワーク（MQTT、時刻同期、Wi-Fi）> シェル」と、
「デバイスの割り込みはすべてのスレッドより上」を保ちます。シェルの長いコマンドや KV の呼び出しが通常の実行器を占めていても、
取得と送信は進みます。

Cortex-M0+ の優先度は 4 段（P0 が最も高い）です（`src/irq.rs` の表）。

| 割り込み | 段 | 設定 | 理由 |
|---|---|---|---|
| `TIMER_IRQ_0` | P0 | リセット値（embassy-rp が有効にする） | embassy-time のアラーム。すべての実行器のタイマー（ストリームのポーリング、I2C の期限、sleep）を終わらせる。短い |
| `USBCTRL_IRQ` | P0 | リセット値 | USB のデバイス。ハンドラーはイベントを止めて USB のタスクを起こすだけ |
| `I2C0_IRQ` | P0 | `DEVICE_IRQ_PRIORITY`（`i2c0_initialize()`） | I2C0 の転送のバイトを出し入れし、各メッセージを終える。取得の転送はこれを待つ |
| `DMA_IRQ_1` | P0 | 同上 | I2C0 の DMA 読み出し（FIFO のバースト）の終わり。RTOS のファームウェアと同じく共有の線で、各自が自分のチャネルだけ見る |
| `DMA_IRQ_0` | P0 | `irq::init()`（embassy-rp は P3 にする） | embassy-rp の SPI1 の DMA（NINA の 64 バイト以上の転送）。P3 だと両方の実行器のあとになる |
| `IO_IRQ_BANK0` | P0 | `irq::init()`（embassy-rp は P3 にする） | GPIO24（LSM6DSOX の INT1。取得を起こす）、GPIO10・GPIO2（NINA の READY と IRQ の線） |
| `SWI_IRQ_0` | P1 | `irq::init()` | 上の段の実行器: 取得 |
| `SWI_IRQ_1` | P2 | `irq::init()` | 中の段の実行器: ネットワークのサービス、時刻同期、MQTT の送信 |
| `SWI_IRQ_2` | 許可しない | — | 保留のビットが、通常の実行器の「処理あり」の印 |
| 割り込みの外 | 最も低い | — | 通常の実行器とアイドルの待ち |

デバイスの割り込みは、RTOS のファームウェアが Pico SDK の既定の 1 つの高さに置くのと同じく、すべて同じ段です（互いに割り込まない）。
どのハンドラーもデータを動かしてタスクを起こすだけです。

通常の実行器の印: 通常の実行器も embassy-executor の割り込みの実行器用の pender（タスクが起こされたことを実行器に通知する関数。`NVIC::pend`）を使い、
その相手を一度も許可しない `SWI_IRQ_2` にしています。ループは poll の前にこの保留のビットを消し、アイドルの待ちの前に見ます。

実行器をまたいで共有するものは、クリティカルセクション（embassy-rp の実装: PRIMASK と SIO のスピンロック 31）か、embassy-sync の
`CriticalSectionRawMutex` の上の部品で守ります（RAM ログ、KV のストア、資格情報、I2C のバス、LSM6DSOX の 3 つのロック、IMU の状態と
送信のキュー、時刻同期の状態、NINA・Wi-Fi・ソケットの表のロック、ネットワークのインターフェースとイベント、USB の端末、Telnet の出力）。
複数の実行器のタスクが待つロックには待ち手の列があります（許可 1、先着順、待ち手 8 つまで）。I2C のバスと NINA・Wi-Fi・ソケットの表のロックは
embassy-sync の `FairSemaphore`、USB の端末・Telnet の出力（`OUT`）・KV のストア・資格情報は `crates/fair-mutex`（`FairSemaphore` の後ろに値を
置いたもの）です。これらに embassy-sync の `Mutex` は使いません。waker を 1 つしか持たないので、2 つの割り込みの実行器の待ち手が交互に
起こし合い、ロックを持っているかもしれない下の段が動かなくなります。LSM6DSOX の `fifo_lock` と `zero_lock` は embassy-sync の
`Mutex` のままです（列にすると 6667 Hz の経路の RAM のコードが約 2.7 kB 増えます）。割り込みの実行器のタスクでこれらを待つのは取得のタスク
だけなので、通常の実行器より上の待ち手は多くても 1 つです。ロックが持たれているあいだ待ち手どうしが交互に起こし合い、その間は通常の実行器が
休みませんが、poll のたびに列の次のタスクが動くので、ロックを持つタスクは進みます。優先度の継承はありません。

コマンドの表示（`shell_print!` など）は、そのセッションの出力（USB の端末か Telnet の出力）を表示の終わりまで 1 回だけ取ります。RTOS の
ファームウェアのコンソールが `printf` ごとにロックを 1 回取るのと同じで、ほかのタスクの表示がその途中に入ることはありません。

### タスク

| タスク | 実行器（`ps` の PRIO） | 内容 | RTOS のファームウェアのスレッド |
|---|---|---|---|
| `imu_stream_tid` | 上（2） | 取得: INT1 → FIFO の状態とバースト → 語の復号・番号・時刻 → 送信のキュー。取得していないあいだは `sensor stream` も処理する | `imu_fifo_worker`・`imu_stream_tid`・`sensor_shell_tid` |
| `nina_irq` | 上（2） | NINA の IRQ の線の見張り（下の「GPIO の待ち」） | NINA の `IO_IRQ_BANK0` のハンドラー |
| `net_mgmt` | 中（1） | ネットワークのイベント（待ち行列 5、空きを 10 ms 待つ）とコールバック | `net_mgmt` |
| `nina_wifi_tid` | 中（1） | Wi-Fi のスキャン・接続・監視 | `nina_wifi_tid` |
| `wifi_reconnect_tid` | 中（1） | 自動接続（要求の 4 秒後、アドレスが無いあいだ 32 秒ごと） | `wifi_reconnect_tid` |
| `time_sync_tid` | 中（1） | NTP（2 秒ごと） | `time_sync_tid` |
| `imu_raw_mqtt_tid` | 中（1） | MQTT の送信 | `imu_raw_mqtt_tid` |
| `telnet_service` | 中（1） | Telnet の受け付け、読み出し、溜まった出力の送信 | `telnet_service` |
| `main` | 通常（0） | 起動のタスク。終わると `ps` に出ない | `main` |
| `usb` | 通常（0） | embassy-usb のデバイス | TinyUSB |
| `console` | 通常（0） | USB のシェルのセッション | `console` |
| `shell_telnet` | 通常（0） | Telnet のシェルのセッション | `shell_telnet` |
| `zperf_server_tid` | 通常（0） | `zperf tcp download` のサーバー | `zperf_server_tid` |

取得のタスク 1 つが、RTOS のファームウェアの FIFO のワーカーとストリームのスレッドを兼ねます。各ステップのバッチを渡し終えてから次の
ステップで FIFO を読むので、「受けた側がバッファーを返してから次の読み出し」は構造で成り立ちます（RTOS のファームウェアは優先度の順で保つ）。

## ドライバー: 自分で書いたものと embassy-rp

### I2C（`crates/i2c-dw`）

embassy-rp 0.10 の `i2c::I2c` は、RTOS のファームウェアと同じバス上の動きにできません。

- 1 MHz を超える設定を断ります。1 MHz では HCNT 50・LCNT 75・SPKLEN 4（1 周期 137 クロック）で、RTOS のファームウェアの 31・31・1
  （71 クロック、約 1.4 MHz）の約 2 倍の周期です。
- DMA を使いません。非同期の読み出しは TX FIFO の空き（最大 16）だけ READ のコマンドを積み、受けたあとタスクが次を積むので、16 バイトごとに
  SCL が止まります。
- 期限がありません（STOP_DET が来なければ待ち続ける）。非同期の書き込みに長さ 0 を渡すと、何も送らずに待ち続けます。
- `IC_CON` を書きません（`TX_EMPTY_CTRL`・`BUS_CLEAR`・DMA の読み出しに要るビットが無い）。

そこで、`common/drivers/i2c_dw/i2c_dw.c` を移したコアを rp-pac のレジスターの上で書いています。同じレジスターの書き込みを同じ順に行い、
HCNT・LCNT 31・SPKLEN 1、バイトの出し入れは `I2C0_IRQ` のハンドラー、32〜3584 バイトの最後の読み出しは DMA の 2 チャネル（CH0 が TX の
コマンドの語、CH1 が RX）と自分の `DMA_IRQ_1` のハンドラー、失敗の後始末（abort、CHAN_ABORT、RP2040-E13、隔離）、期限 1 s、長さ 0 の
メッセージは `-ENOTSUP`、エラーの値も C と同じです。DMA のコマンドの語の配列（7168 バイト）と受けのバッファー（3587 バイト、4 バイト境界）は
C と同じく static です。RX のチャネルは、呼び出し元のバッファーの番地の下位 2 ビットと同じだけ（0〜3 バイト）ずらして受けのバッファーに書き、
終わってから ROM の `memcpy()`（embassy-rp の `intrinsics`。番地の下位 2 ビットが同じときだけワード単位）で呼び出し元へコピーします。DMA の 2 チャネルは起動から持ち続けます。転送の future が途中で捨てられたときは、
Drop でコントローラーを止め（abort、割り込みのマスク 0、DMA の CHAN_ABORT）、待ちの要る残りの後始末は次の転送か設定の最初に行います。
バスのロックは `FairSemaphore` です。呼び出し元のバッファーを受け取る関数（`i2c_dw_transfer()`、`i2c_transfer()`、`i2c_write()`、
`i2c_read()`、`i2c_write_read()`、`i2c_burst_read()`）は `unsafe fn` です。future が待っているあいだ割り込みハンドラーと DMA がバッファーに
触れるので、呼び出し元は future が終わるか捨てられるまでバッファーを有効に保ちます（途中の future を forget しない）。`i2c0_initialize()` も
`unsafe` で、優先度は I2C0 で転送するすべての実行器より高くなければなりません（`main()` は P0 を渡す）。C の `-DI2C_DW_I2C1=ON` に当たる I2C1 は
ビルドしません。

### NINA への SPI（`crates/nina` の `port/rp2040.rs`）

embassy-rp の `spi::Spi` の分周とモード（CR0 0x707、CPSR 2、7.8125 MHz、モード 0、8 ビット）はレジスターの値まで RTOS のファームウェアと
同じなので、64 バイト以上の転送には embassy-rp の非同期の `Spi::transfer()`（読み書き）と `Spi::write()`（送るだけ）を使います（DMA の CH2 が TX、
CH3 が RX、`DMA_IRQ_0`）。期限は (3 + 長さ/256) ms で、オーバーランも C と同じく見ます。SSPDMACR はその転送のあいだだけ立てます。

embassy-rp の非同期の転送は長さに関係なく DMA を使い、ブロックする転送は 1 バイトずつなので、64 バイト未満は Pico SDK の
`spi_write_read_blocking()`・`spi_write_blocking()` と同じループ（最大 8 バイトを流す）を rp-pac の SPI1 のレジスターで書いています。
ピンのパッドは、`Spi::new()` のあとに Pico SDK と同じ値（プルなし、4 mA、遅いスルー、シュミットなし、入力は RX だけ）に書き直します。

NINA の要求（`nina_proto_request()`）とソケットの呼び出しは、モジュールとのやり取りを始めたら終わりまで poll します。ロックを待っているあいだや
2 つのパスのあいだで捨てられたときは、表は矛盾せず、ロックも残りません（送信の呼び出しは送信の順番を返す）。やり取りの途中で捨てられると、CS は
非アクティブになりロックも解放されますが、モジュールには読んでいない応答が残るか、ソケットがパスの 2 つのコマンドのあいだのままになります。
ファームウェアはこれらを捨てません（ソケットの呼び出しをタイムアウトやほかの future と競わせず、タスクを取り消さない）。

### GPIO の待ち

embassy-rp は `IO_IRQ_BANK0` のハンドラーを自分で持ち（30 ピンをすべて調べる）、待ち手は 1 ピンに 1 つです。エッジの待ちは待ちの最初に
エッジのラッチを消すので、2 つの待ちのあいだのエッジを失います。そのため、どの線もレベルで待ちます。

- INT1（GPIO24）: `wait_for_high()`。INT1 がステップのあいだずっと立ったまま（バーストの間に FIFO がまた watermark まで溜まった）のときは、
  RTOS のファームウェアが次のエッジか 20 ms のポーリングを待つところを、すぐ次のステップに進みます。
- READY（GPIO10）: すでに READY なら待たず、そうでなければ `wait_for_low()` を残りの時間だけ待ちます。
- IRQ の線（GPIO2）: 上の段の見張りのタスク `nina_irq` が、線が高くなるのを待ち、数を 1 進めて待っているループをすべて起こし、低くなるのを
  待つ、を繰り返します。線が下がるのは、見張りより下の段のタスクが次の命令を送ったときだけなので、そのあいだに見張りは待ちに戻っています。
  見張りが高い期間を見逃すと、待ち手は C と同じ「最長 100 ms で聞き直す」に落ちます。

### 中継モードの UART1

embassy-rp の UART は break・オーバーラン・フレーミングのエラーの数を取れず、割り込みとリングを自分で持つので、UART1 は rp-pac の
レジスターで直接扱います。`UART1_IRQ`（最も高い段。USB の割り込みはその 1 つ下の P1 にする）が受信の FIFO を 16 KiB のバッファーへ移します。
バッファーは static の終わりとスタックの確保のあいだの RAM の残りから取ります（C の `malloc()` と同じ領域）。中継モードは実行器もタスクも使わず、1 つのループが USB の
デバイスとコアを回します（`src/nina_passthrough.rs`）。

### embassy-rp と embassy-usb をそのまま使うもの

クロックと TIMER（embassy-time の時計とアラーム）、USB のデバイス（CDC ACM 1 つ。記述子は Pico SDK の `stdio_usb` と同じ VID・PID・製造者で、
製品名は "Embassy USB Console"、シリアル番号はフラッシュの固有 ID）、フラッシュの書き込みと消去、GPIO の出力と待ち、SPI1 の DMA の転送、
クリティカルセクション、ハードウェアの除算器（`intrinsics`）、ブート ROM の `memcpy`・`memset`（`rom-func-cache`）、boot2（`boot2-w25q080`。
FreeRTOS 版の 256 バイトとバイト単位で同じ。`tools/elf2uf2` のテストが比べる）、`reset_to_usb_boot()`。

embassy-usb 0.6.0 には回線の設定の通知が無いので、`embassy_usb::Handler`（`src/usb.rs`）が SET_LINE_CODING を見て、1200 bps なら
BOOTSEL で再起動します（Pico SDK の `PICO_ENABLE_USB_RESET_VIA_BAUD_RATE` と同じ）。

## アイドルと `cpu_active`

`src/idle.rs` は、`common/compat/port/pico_sdk/idle.c` と同じ順で待ちます: 割り込みを止める（PRIMASK）→ 通常の実行器に処理が無いことを
確かめる → 区間を開く（TIMER を読む。LED を 500 ms ごとに切り替える）→ `dsb; wfi` → 区間を閉じる → 割り込みを許可する。計算は
`crates/cpu-load`（`cpu_load.h` と同じ）です。

- 確かめと `wfi` のあいだに起床を失いません。通常の実行器の印を立てるのは、poll 中の通常の実行器のタスク（確かめで見える）か、割り込みの
  ハンドラーと割り込みの実行器（PRIMASK のあいだは動けない）です。そのあいだに来た割り込みは保留になり、ARMv6-M の WFI は PRIMASK で
  止めていても保留の割り込みで戻ります。
- 待ちを起こした割り込みのハンドラーと、それが保留にした割り込みの実行器は、区間を閉じたあとに動くので負荷に入ります（RTOS のファームウェアが
  割り込みハンドラーを数えるのと同じ）。
- 区間は 2 つ: `cpu_load_get()` の区間（`imu start` で始め、`imu status` の `cpu_active` に出る）と `ps` の区間（`ps` のたびに始める）。
- Embassy には周期の tick がありません。CPU は次の割り込み（embassy-time のアラームかデバイス）まで眠ります。FreeRTOS 版・ThreadX 版は
  1 ms ごとに SysTick で起き、その時間が負荷に入ります。代わりに Embassy 版では、待っているタイマーの数だけ `TIMER_IRQ_0` が入ります。
- `ps` のタスクごとの実行時間（feature `ps-cpu`、既定で有効）は poll の前後で TIMER を読むので、その分も負荷に入ります。RTOS のファームウェアも
  実行時間の記録を有効にしているので、比べるときは `ps-cpu` を有効にしたイメージを使います。

## RAM に置くコード、ROM の関数、リンクのあとの検査

### RAM に置くコード

フラッシュは 16 KiB の XIP キャッシュを通して実行され、6667 Hz の経路と送信の経路のコードはほかのコードと一緒にそこに収まりません。
RTOS のファームウェア（`common/app/port/pico_sdk/ram_code.cmake`）と同じ部分を RAM に置きます。

- `ram_code.x`（`memory.x` が読み込む）が出力のセクション `.ram_text` を作ります。実行の番地は RAM の先頭（`.data` の前）、中身はフラッシュの
  ベクターテーブルの直後です。cortex-m-rt の `.text` より前に `INSERT BEFORE .text` で入るので、入力のセクションのパターンが先に当たります。
  fat LTO でも関数ごとのセクション（`.text.<記号>`）が残るので、パターンは記号の名前で選びます。`.text` はその後ろから始めます（`_stext`）。
- 名前は Rust の v0 の mangling（`_R...`）です。クレートは `_<長さ><名前>`、モジュールと項目は `<長さ><名前>` で現れます（例: `*_6i2c_dw*`、
  `*_11usb_console3imu*`）。クレートのパターンは、その型を名前に含むジェネリックな関数の実体（別の所で poll するそのクレートの future など）にも
  当たります。async の関数は、その関数のパスの `{closure#0}` です。
- 一覧: 取得の割り込みハンドラー、実行器の poll と waker、取得のタスクと MQTT の送信のタスクの poll、trace のコールバック、embassy-sync・
  embassy-time・embassy-futures、クリティカルセクション、除算とメモリーの関数、`i2c-dw`・`lsm6dso`・`imu` の全体、時刻同期の変換、
  NINA のソケット・待ち・プロトコル・ボードの部分と embassy-rp の SPI・DMA・GPIO の待ち、`DMA_IRQ_0`、中継モードの `UART1_IRQ`、
  `main()` のループ（`src/idle.rs`）。
- フラッシュに残すもの: 起動、通常の実行器のタスク（USB、コンソールとシェル、起動のタスク）、KV、RAM ログと `core::fmt`（エラーの経路）、
  panic の経路、USB の割り込み、読み出しだけのデータ（RTOS のファームウェアも定数はフラッシュ）。
- コピー: cortex-m-rt のリセットのハンドラーは `.data` しかコピーせず、`pre_init` のフックは embassy-rp が使うので、`main()` の最初の呼び出し
  `ram_code_init()`（`src/ram_code.rs`。フラッシュにあり、何も呼ばない）がアセンブリーのループで `.ram_text` をコピーし、ベクターテーブルを RAM に
  コピーして VTOR を向け、スタックの下の空きを塗ります（コンパイルしたループは RAM にある `memcpy`・`memset` の呼び出しになりうるため）。
  リセットのハンドラーと embassy-rp の `pre_init` は RAM のコードに届かず、割り込みもまだ許可されていません。
- RAM とフラッシュのあいだの呼び出しは、lld が呼ぶ側のセクションに足す長い分岐の中継（thunk）を通ります。

### ROM の関数と除算器

- 32 ビットの整数の割り算は embassy-rp の `intrinsics`（SIO のハードウェアの除算器）です。入口で DIRTY を見て、途中の割り算を退避・復元するので、
  割り込みと割り込みの実行器の入れ子でも安全です。64 ビットの割り算はその上の compiler-builtins です。
- `memcpy`・`memset`（と `__aeabi_memcpy*`・`__aeabi_memset*`・`__aeabi_memclr*`）はブート ROM のルーチンを呼ぶ embassy-rp の関数で、
  `rom-func-cache` が ROM の表を引いた結果を持ちます（RTOS のファームウェアの `pico_mem_ops` と同じルーチン）。`memmove` と `memcmp` は
  compiler-builtins のものです。これらのラッパーは RAM に置きます。

### リンクのあとの検査（`tools/ram-check`）

`build.sh` が毎回、ELF を直接読んで（objdump を使わない）次を確かめ、反していれば UF2 を作らずに失敗します。

1. **RAM の一覧**: `ram_code.x` の各パターンが 1 つ以上の関数に当たり、当たった関数がすべて RAM にあること（名前の変わったクレートや関数で
   パターンが外れると止まる）。
2. **よく通る経路**: `hot_path.txt` の入口（`root`: 取得の割り込み、上の段の取得のタスクの poll、中の段の MQTT のタスクの poll、`DMA_IRQ_0`、
   `main()` のループ、`UART1_IRQ`）から、呼び出し・末尾の呼び出し・thunk・リテラルの番地・それが指す vtable をたどって届く関数が、`cold`
   （エラーか毎秒 1 回しか通らず、フラッシュに残してよい関数。panic の経路、RAM ログと `core::fmt`、インターフェースのアドレスの読み出し、
   `sensor stream` など）で止まるまで、すべて RAM にあること。間接の呼び出しが届く先は `indirect` の行で絞ります（waker の vtable、`core::fmt`、ROM）。
   コピーより前に RAM のコードが動かないこと（`copy`: リセットのハンドラー、embassy-rp の `pre_init`、`ram_code_init()` 自身）。除算とメモリーの関数が
   ハードウェアの除算器と ROM のものであること（`alias`、`rom-wrapper`）。
3. **RAM の残りとスタック**: `.bss`・`.uninit` の終わりからスタックの確保までの残りが `__ram_left_min`（18 KiB）以上で、スタックの静的な
   見積もりがスタックの確保（`__stack_size`、28 KiB）に収まること（下の「スタック」）。よく通る経路とコピーの前に届く間接の呼び出しには、
   すべて `indirect` の行が要ります。
4. **boot2 と KV**: boot2 が embassy-rp の W25Q080 のもので、読み込む中身が KV の領域に届かないこと。

検査が示さないこと: タイミングや XIP の外れの数そのもの（実機で測る）、読み出しだけのデータの置き場所（フラッシュに残る）、`hot_path.txt` の
記述の正しさ。`indirect` の行の届く先、`tasks` の行（`tasks` に無いタスクの poll はスタックの見積もりに入らない）、`recursion` の回数、
`exit` と `frame` の行は書いたとおりに前提にします（`recursion`・`exit`・`frame` の行には、根拠を書いたコメントが要る）。ほかに前提にして
いること: ROM の関数の呼び出しのスタックは 128 バイト（メモリーの関数は ROM のソースから読んだ 12 バイト）、イメージの外のコードのフレーム、
アドレスを取られた関数をすべて見つけていること（計算で作るアドレスは見つからない）、ジャンプテーブルを全部読んでいること。

## RAM

今のイメージ（2026-12-01）の RAM（264 KiB）の使い方です。ELF の記号から取った値で、`free` が同じ内訳を表示します。

| 部分 | バイト |
|---|---|
| RAM に置くコード（`.ram_text`） | 97,776 |
| `.data` | 2,840 |
| `.bss` | 80,760 |
| `.uninit`（RAM ログ、異常停止の記録） | 4,312 |
| RAM の残り（static の終わりからスタックの確保まで） | 55,728 |
| スタックの確保 | 28,672（静的な見積もりは 25,716） |

タスクの状態（13 タスクの future）は static で、合わせて 23,880 バイトです。最も大きいのは USB のシェルのセッション（6,160 バイト）と
Telnet のシェルのセッション（5,016 バイト）です。ヒープはありません。

## スタック

スタックは 1 つ（MSP）で、RAM の最上部にあります。`main()` のループと通常の実行器のタスクがその上で動き、割り込みハンドラーと割り込みの
実行器のタスクは入れ子でその上に積みます。タスクごとのスタックはありません（async のタスクの状態は static の future の中にある）。

- 確保: `memory.x` の `__stack_size` = 28 KiB（`__stack_limit` から RAM の終わりまで）。static の終わり（`_stack_end`）から `__stack_limit` までが
  RAM の残りで、`__ram_left_min` = 18 KiB 以上を `ASSERT` で求めます（中継モードの 16 KiB のバッファーと、見積もりを超えたときの余裕）。
- 静的な見積もり（`tools/ram-check`）: 各関数のフレームは、その制御の流れ（基本ブロックとジャンプテーブルを通るすべての経路の SP のずれと、
  各呼び出しでのずれ）から求めます。段（`hot_path.txt` の `level`: 割り込みの外、P3、P2、P1、P0、HardFault）ごとに最も深い呼び出しの連なりを、
  例外のフレーム（36 バイト）を挟んで全部重ねた深さです。異常停止の段は全部を数え、ほかの段では panic のハンドラー（`exit` の行: 最初の呼び出しで
  割り込みを止め、戻らない）は最初の呼び出しまでを数え、その全体の深さが 1 つの段で足す最大を加えます。次のときは見積もりが失敗し、ビルドが
  止まります: 間接の呼び出しに `indirect` の行が無く、アドレスを取られたどの関数にも届きうる。呼び出しの循環を抑える `recursion` の行が無い
  （シェルの `fnmatchx()` は 65 段まで、`core::fmt::write()` は 4 段まで、など）。関数のフレームが求められず、抑える `frame` の行も無い
  （HardFault の入口。その `MOV SP` は解析で追えない）。今のイメージ（2026-12-01）では 25,716 バイトです: 割り込みの外 10,408（コマンドの
  ワイルドカードの照合、`fnmatchx()` が 65 段）、P2 6,048 と P1 5,736（ログの行か panic の文の `core::fmt`）、P0 3,472、P3 44、HardFault 2,752。
  確保の 28 KiB はこの見積もりから決めています（すべての段が同時に最も深くなる、保守的な数え方）。
- 最大の使用量: 起動の `ram_code_init()` が static の終わりから今の SP の少し下までを `0xcccccccc` で塗り、`stack::high_water()` が塗ったままでない
  最も低い語を探します（読むのに約 1 ms）。`free` と `ps` の `(stack)` の行が表示します。
- 実行中のあふれは検出しません（Cortex-M0+ にはスタックの限界のレジスターが無い）。確保を超えると RAM の残りへ伸びます。SP が確保の外に
  あるときの HardFault は、確保の最上部へ移って続けます。

## KV と RAM ログ

- KV（`crates/kv`）: Zephyr の NVS と settings を、RTOS のファームウェアとバイト単位で同じ形式でフラッシュの末尾 8 KiB（`0xffe000`〜、4 KiB の
  セクター 2 つ）に置きます。フラッシュの操作は `src/flash_kv.rs` が embassy-rp のブロックするドライバーで行い、1 回の呼び出しで 1 ページの書き込みか
  1 セクターの消去です。embassy-rp の `in_ram()` が、割り込みを止め、フラッシュを読む DMA と XIP のストリームを待ち、RAM の関数で操作し、boot2 の
  RAM のコピーで XIP を戻します。要求は 3 回（クレート、`flash_kv.rs`、割り込みを止めた中）領域の中かを確かめます。境界はリンカースクリプトの
  `__kv_start`・`__kv_end`・`__kv_image_end` から取り、合うまで書き込みと消去を断ります。読み出しはキャッシュを使わない XIP の別名（`0x13000000`）です。
- ストアは 1 つで、async の Mutex（`src/kv_store.rs`）で共有します。1 回の呼び出し（読み出し、マウント、GC を含む書き込み）は同期の処理なので、
  そのあいだ通常の実行器のほかのタスクは動きません。割り込みの実行器のタスクは、割り込みを止めているフラッシュの操作のあいだを除いて動きます。
- RAM ログ（`crates/log-ram`）: 4096 バイトのリングを、起動のコードが触れない RAM（`.uninit`）に置きます。watchdog の再起動と RESET では残り、電源を
  入れたあと（ヘッダーが壊れている）は空にします。別の OS のファームウェアからの書き換えでは番地が違うので空になります。行は呼んだ文脈で
  すぐ整形し（1 行 192 バイトまで、時刻は TIMER）、ロックはクリティカルセクションなので割り込みハンドラーからも使えます。レベルはコンパイル時に
  絞ります（既定は `inf`）。

## 送信の経路

1. INT1（GPIO24）が立つと、`IO_IRQ_BANK0`（P0）が上の段の取得のタスク `imu_stream_tid` を起こします（`SWI_IRQ_0` を保留にし、P1 で poll）。
2. タスクは I2C0 で FIFO の状態（2 バイト）を読み、続けてバースト（`語数 × 7` バイト）を読みます。バイトは `I2C0_IRQ`（P0）が出し入れし、32 バイト以上の
   読み出しは DMA（CH0・CH1、`DMA_IRQ_1`）で static のバッファーに受けてからコピーします。
3. 同じタスクが語を復号し（`crates/lsm6dso`）、校正とバイアスの追従、番号・バッチ・ペイロード（`crates/imu`）、時刻同期の推定での時刻の変換を
   行い、送信のキュー（8 バッチ）に置きます。キューの置き方は 2 段階です: 番号の部分（クリティカルセクションの中、数十命令）でスロットを予約し、
   ペイロード（約 2.4 KiB）を外でコピーし、確定します。置く側は上の段で `await` を挟まないので、そのあいだにほかの利用者は動きません。
   取得は送信を待ちません。
4. 中の段の `imu_raw_mqtt_tid`（P2）が最も古いスロットを取り出し始め、送る項目へコピーし、離します（取り出しのあいだにも置く側は別のスロットに書ける）。
   status は毎秒、info は QoS 1 で retain、受信と生存の確認は 100 ms ごと、空なら 5 ms 眠ります。
5. PUBLISH は、`mqtt_min` が 512 バイトの送信のバッファーに固定ヘッダーとトピックを作り、ペイロードと 2 つのベクターにして 1 回の `sendmsg()` にします。
   NINA のソケットの層がそれを送信のバッファーにまとめ（2 回目のコピー。C と同じく 4 バイト境界の 3,587 バイトで、ペイロードを自分の番地の
   下位 2 ビットのまま置き、ROM の `memcpy()` がワード単位でコピーするようにする）、NINA の送信の命令 1 つにします。
6. NINA のプロトコルが CS・READY（GPIO10 のレベルの待ち）を挟んで SPI1 で送ります。64 バイト以上は embassy-rp の DMA（CH2、`DMA_IRQ_0`、P0）です。
   NINA のロックはこのあいだ持ちます。
7. 上の段の `nina_irq` が IRQ の線を数え、ソケットの待ちを起こします。中の段の `time_sync_tid` が 2 秒ごとに NTP で問い合わせ、推定を丸ごと
   公開します（取得のタスクはクリティカルセクションの中でそれを読むだけ）。

## `ps`・`free`・`fault`

- `ps`: RTOS のファームウェアはカーネルからスレッドの一覧を読みますが、Embassy 版には一覧がありません。タスクは生成のときに名前（同じ処理をする
  RTOS のファームウェアのスレッドの名前）と実行器の段を表に登録し（`ps_trace::spawn()`・`spawn_send()`）、embassy-executor の feature `trace` の
  コールバック（`_embassy_trace_*`。各 poll の前後と起床で呼ばれる）が状態と「いま動いているタスク」を持ちます。
  - STATE: X（poll 中）、R（起こされて poll を待つ）、B（待ち）。終わったタスク（起動のタスク "main"）は出しません。登録していないタスクが動いた時間は `(other)` の行です。
  - PRIO: 実行器の段（2 上、1 中、0 通常。`src/ps_trace.rs` の `LEVEL_UPPER`・`LEVEL_MIDDLE`・`LEVEL_THREAD`）。出力の説明の行は、通常の実行器を、
    それが動く CPU の状態（Thread mode。上の「実行器と割り込みの優先度」）の名前で `0 thread mode` と書きます。
  - CPU（`ps-cpu`）: 「いま動いているタスク」が変わるたびに、前の変化からの TIMER の差をそのタスクに足します。上の段の poll は下の段のタスクを退避して
    終わりで戻すので、入れ子もたどります。デバイスの割り込みの時間は、割り込まれたタスクに入ります（RTOS のファームウェアと同じ）。
    `main()` のループの poll の外（実行器自身とアイドルの待ち）は `IDLE` の行です。割合は区間全体に対するもので、行を足すと約 100 % です。
  - STACK FREE: タスクごとには `-`。最後の `(stack)` の行が、1 つのスタックの確保から最大の使用量を引いた空きです。
  - 最後に、同じ区間の `cpu_active`（アイドルの区間から測る負荷）を出します。
  - 表は割り込みを止めて（数 µs まで）変え、コールバックは RAM で動きます（6667 Hz の経路で、poll ごとに 2 回、起床ごとに 1 回）。
- `free`: ヒープが無いので、static の内訳（RAM のコード、`.data`、`.bss`、`.uninit`）、RAM の残り、スタックの確保、最大の使用量を表示します。
- `fault`: panic と HardFault のハンドラーが 1 つの出口に入り、割り込みを止め、watchdog を仕掛け（100 ms。出口の中で異常停止しても
  再起動する。HardFault の入口はスタックを使う前にこれを行い、SP が確保の外ならスタックの確保の最上部へ移る）、記録（理由、PC、LR、SP、HardFault の例外のフレーム、動いていた
  タスク、時刻、文）を `.uninit` に、理由・PC・LR を watchdog の scratch レジスター 0〜3 に残し、watchdog ですぐ再起動します（コンソールには
  書かない）。記録の形式と行は `crates/fault-record`（`fault_record.c` と同じ）です。次の起動で記録を RAM ログに書き、`fault` と USB の
  セッションのバナー（ポートを開いたとき、起動後 1 回）で表示します。
  - panic の文は `<ファイル>:<行>: <メッセージ>`（ファイルはベースの名前、95 バイトまで）。C の `__assert_func()` の形です。
  - タスク: 最も内側で poll していたタスク（デバイスの割り込みの中の異常停止なら、割り込まれたタスク）、ループの poll の外なら `IDLE`、ループの前なら
    「Before the scheduler started」。例外の番号は、上の段の実行器が 42（`SWI_IRQ_0`）、中の段が 43（`SWI_IRQ_1`）です。
  - Rust には assert・スタックのあふれ・`_exit()` に当たる別の入口が無いので、入口は panic と HardFault の 2 つです。
  - 中継モードの要求も同じ scratch レジスターを別の印で使い、`main()` は先に中継モードの要求を確かめます。

## RTOS のファームウェアとの違い

コマンドの構文と出力の形は FreeRTOS 版と同じです。違いは次のとおりです（比べる相手は、ことわりが無ければ FreeRTOS 版）。

| 点 | FreeRTOS 版 | Embassy 版 |
|---|---|---|
| プロンプト、USB の製品名 | `freertos:~$ `、"FreeRTOS USB Console" | `embassy:~$ `、"Embassy USB Console" |
| `version` | `FreeRTOS kernel <バージョン>, Pico SDK <バージョン>, GCC <バージョン>` | `Embassy executor <バージョン>, embassy-rp <バージョン>, rustc <バージョン>` |
| `uptime` の tick | FreeRTOS の 1 ms の tick | embassy-time の 1 MHz の 64 ビットの tick |
| `ps` | スレッド、優先度、スレッドごとのスタックの空き、`(interrupts)` の行 | タスク、実行器の段、タスクごとのスタックは `-`、`(stack)` の行（上の「`ps`・`free`・`fault`」） |
| `free` | `malloc()` の使用量と、まだ取れる量 | static の内訳、RAM の残り、スタック |
| 異常停止の入口 | HardFault、`panic()`、アサーション、スタックのあふれ、`_exit()` | HardFault と panic |
| 周期の tick | 1 ms の SysTick（負荷に入る） | 無い |
| 待ちの時間 | tick の刻み（切り上げ + 1 tick） | µs の刻みでちょうど（I2C の期限は 1000 ms ちょうど、NINA の待ちは ms ちょうど、NTP の応答のポーリングは 1 ms ごと。FreeRTOS 版は約 2 ms） |
| ロック | 優先度の順と優先度の継承 | 先着順（`FairSemaphore`、`crates/fair-mutex`）、継承なし |
| KV の 1 回の呼び出しのあいだ | フラッシュの操作の外ではほかのスレッドが動く | 通常の実行器のほかのタスクは動かない（割り込みの実行器のタスクは動く） |
| INT1 | エッジの割り込みと、ストリームの開始のときのレベル | レベルの待ち（INT1 が立ったままなら、次のエッジや 20 ms のポーリングを待たずに次のステップ） |
| 送信のキューのコピー | ミューテックスの中で 2,448 バイトをコピー | 予約と確定の 2 段階で、コピーはロックの外 |
| RTIO | 完了の待ち行列とメモリープール | 無い（受けたものを直接渡す。`dropped_completions`・`bufferless_completions` は 0 のまま） |
| I2C の DMA のチャネル | 読み出しごとに空きを取って返す | CH0・CH1 を持ち続ける |
| I2C1（`-DI2C_DW_I2C1=ON`） | ビルドできる | 無い |
| NINA の SPI の DMA の割り込み | RX のチャネルの完了の 1 回まで眠る | 読み書きは TX・RX の 2 回。送るだけの転送は TX の 1 回のあと BSY を回って待つ（約 8 µs） |
| NINA の SPI の DMA のバスエラー | `-EIO` | embassy-rp のハンドラーが panic（再起動） |
| NINA の IRQ の線 | ハンドラーがエッジを数える | 上の段の見張りのタスクがレベルで数える |
| フラッシュのドライバーのエラーの文言 | Pico SDK の上の部分のもの | `src/flash_kv.rs` のもの |
| USB の出力 | 出力の区切りは SDK の `stdio_usb` | 受け取った 1 パケットごとにまとめて送る。長い出力も切れない。ホストが読まないときの捨て方はパケット単位 |
| Telnet | ログの行の番号はファイル記述子 | ログの行の番号は NINA のソケットの番号（0〜9） |
| `zperf` のバッファー | 使うあいだ `malloc()`（無ければ -12） | static（クライアント 2093 バイト、サーバー 2529 バイト）。`-ENOMEM` は無い |
| `sensor get` | 端末が詰まると諦める | 諦めない |
| 除算とメモリーの関数のラッパー | フラッシュ | RAM |
| クロック | Pico SDK（USB の PLL の VCO 1200 MHz、ROSC を止める） | embassy-rp（USB の PLL の VCO 1440 MHz、ROSC を止めない）。clk_sys・clk_peri・clk_usb は同じ |
| USB のリセットのインターフェース（picotool 用） | ある | 無い（1200 bps の BOOTSEL はある） |
| スタック | スレッドごと + 割り込み用（MSP 2048 バイト） | 1 つ（MSP、28 KiB の確保） |

## クレートの内部に頼っているところ

公開の、安定した API に無いものや、クレートの作りに頼っているものは次のとおりです。クレートやツールチェーンのバージョンを上げるときは、
これらが変わっていないことを確かめます（`tools/ram-check` が検出するものもある）。

| 頼っているもの | 場所 | 理由 |
|---|---|---|
| embassy-executor の feature `trace` のコールバック（`_embassy_trace_poll_start`・`_executor_idle`・`_task_new`・`_task_end`・`_task_ready_begin`・`_task_exec_begin`・`_task_exec_end`）の名前・引数・呼ばれる時 | `src/ps_trace.rs` | `ps` の状態と実行時間、異常停止の記録のタスク |
| embassy-executor の `raw::Executor` と、`platform-cortex-m` の pender が文脈を割り込みの番号として `NVIC::pend` すること | `src/main.rs`、`src/idle.rs` | 通常の実行器のループを自分で持ち、`SWI_IRQ_2` の保留のビットを印にする |
| `InterruptExecutor::start()`・`on_interrupt()` | `src/irq.rs` | 割り込みの実行器 |
| embassy-rp の `flash::blocking_write()`・`blocking_erase()` が `in_ram()` で割り込みを止め、DMA と XIP を待ち、RAM の関数で操作すること | `src/flash_kv.rs` | 1 回の呼び出しで 1 ページか 1 セクター。割り込みを止める区間 |
| embassy-rp の `Spi::transfer()`・`write()` の DMA の順と、BSY の待ち。NINA のバスの関数に展開されること | `crates/nina/src/port/rp2040.rs`、`ram_code.x` の `*_10embassy_rp3spi*`・`*_10embassy_rp3dma*` | 64 バイト以上の転送。RAM の一覧のパターン |
| embassy-rp の `Spi::new()` が SSPDMACR を立てること | `crates/nina/src/port/rp2040.rs` | 構築のあと 0 に戻し、転送のあいだだけ立てる |
| embassy-rp の `gpio::InputFuture`（展開されない待ちの future）と、`IO_IRQ_BANK0` のハンドラー（全ピンを調べ、1 ピン 1 待ち、エッジのラッチを最初に消す） | `ram_code.x` の `*_10embassy_rp4gpio*11InputFuture*`、`src/lsm6dsox.rs`、`crates/nina/src/port/rp2040.rs` | レベルの待ち。INT1 の割り込みを止めるときは、embassy-rp のハンドラーと同じく `PROC0_INTE` の消去の別名に書く |
| embassy-rp の `init()` が `DMA_IRQ_0`・`IO_IRQ_BANK0` を P3 にし、`TIMER_IRQ_0`・`USBCTRL_IRQ` をリセット値のままにすること | `src/irq.rs` | 優先度の表 |
| embassy-rp の DMA の割り込みハンドラーがバスエラーで panic すること | `src/irq.rs` | 違いの表 |
| embassy-rp の `critical_section_impl`、`intrinsics` の `_erphal_*`、`rom_data` の ROM の関数 | `ram_code.x`、`hot_path.txt` の `alias`・`rom-wrapper` | RAM の一覧と検査 |
| embassy-rp の `boot2-w25q080` が FreeRTOS 版と同じ 256 バイトであること | `tools/elf2uf2` のテスト | boot2 の分周 2 |
| embassy-rp が `pre_init` を使い、cortex-m-rt の `link.x` が `_stext` を `PROVIDE` で決めること | `ram_code.x`、`src/ram_code.rs` | `.ram_text` の配置とコピー |
| embassy-usb 0.6.0 に回線の設定の通知が無いこと | `src/usb.rs`、`src/nina_passthrough.rs` | 1200 bps と中継モードの回線を `Handler` で見る |
| rustc の v0 の mangling の名前の形（クレート、モジュール、`TaskStorage`、`{closure#0}`、`drop_glue`） | `ram_code.x`、`hot_path.txt` | パターン。外れると `tools/ram-check` が止める |
| rp-pac のレジスターを embassy-rp の隣で直接使うこと（rp-pac は embassy-rp と同じ 7.0.0） | `crates/i2c-dw/src/port/rp2040.rs`（I2C0、DMA、RESETS）、`crates/nina/src/port/rp2040.rs`（SPI1 のループ、SSPDMACR、パッド）、`crates/nina/src/port/nina_passthrough_bus_rp2040.rs`（UART1）、`src/fault.rs`（WATCHDOG の scratch・LOAD・CTRL、PSM の WDSEL。HardFault の入口はアドレスで書く）、`src/ps_trace.rs`（TIMER）、`src/lsm6dsox.rs`（IO_BANK0） | embassy-rp が持たない、または同じ動きにできないところ |

## 足し方

### コマンド

1. `src/shell/<コマンド>.rs`（`common/shell/<コマンド>/` と同じ名前）に、ハンドラーの `Id`、ルートの `Entry`（`Entry::cmd()`・`cmd_arg()`、
   サブコマンドは `Subcmds`）、`run(id, sh, argv)` を書きます。出力は `shell_print!`・`shell_error!` で `sh` に書きます。
2. `src/shell/mod.rs` の `root_table!` に `Variant => module::ENTRY` を 1 行足します。`Cmd` の variant、実行の `match` の腕、表の位置ができます。
   表は名前順で、順序は const の assert が確かめます。
3. コマンドは機能（ドライバー、サービス）を呼ぶだけにし、機能の側はコマンドを持ちません。C に同じコマンドがあれば、出力を
   差分テストで比べます（`tools/shell-ref` や各 `*-ref`）。

### タスク

1. `#[embassy_executor::task]` の関数を書き、`ps_trace::spawn()`（通常の実行器）か `ps_trace::spawn_send()`（割り込みの実行器。段を渡す）で
   名前を付けて生成します。名前は同じ処理をする RTOS のファームウェアのスレッドの名前にします。
2. 段は RTOS のファームウェアの優先度の順に合わせます（取得 = 上、ネットワーク = 中、シェル = 通常）。別の実行器と共有するものは
   クリティカルセクションか `CriticalSectionRawMutex` の部品で守ります。
3. `hot_path.txt` の `tasks <段> <パターン>` にそのタスクの poll を足します（足さないとスタックの見積もりに入りません）。よく通るタスクなら
   `ram_code.x` にパターンを、`hot_path.txt` に `root` を足します。
4. タスクの数は `ps` の表の大きさ（`PS_TASKS_MAX` = 24）までです。

### クレートと差分テスト

1. `embassy/crates/<名前>/` に `no_std` のクレートを作り、`embassy/Cargo.toml` の `members` と `[workspace.dependencies]` に足します。
   ハードウェアと OS の部分は trait にして、ファームウェアの実装を feature（例: `rp2040`）の後ろか `src/` に置きます。
2. `embassy/tools/<名前>-ref/` に、手本の C を `build.rs` でホストの C コンパイラーでビルドし（`cc` クレートか `cc` コマンド）、同じ入力を両方に
   与えて比べるテストを書きます。C は状態を static に持つので、片方ずつ動かします（グローバルなロック）。C の構造体の配置が要るときは
   `-m32` で 32 ビットのプログラムにします。`members` に足すと `host_tests.sh` が走らせます（`usb-console` 以外のワークスペース全体）。
3. よく通るコードなら、`ram_code.x` にクレートのパターンを足します。
4. `script/host_tests.sh` の先頭のコメント（項目の一覧）と、この文書の「ホストテスト」を直します。

## ホストテスト

`embassy/script/host_tests.sh` は、ST の LSM6DSO のレジスタードライバーを `cmake -P`（`common/drivers/lsm6dso/lsm6dso_STdC.cmake`）で取得し、
ホストの target で `cargo test --workspace --exclude usb-console` を走らせます。ファームウェア（`app/usb-console`）は RP2040 向けにしかビルドせず、
ホストテストはありません。ホストの C コンパイラーは 32 ビットのプログラムもビルドします（`gcc-multilib`）。

| 対象 | 内容 |
|---|---|
| `crates/shell`、`tools/shell-ref`、`tools/getopt-ref`、`tools/telnet-ref` | シェルの部品と、C のシェルのエンジン・getopt・Telnet との差分 |
| `crates/fault-record`、`tools/fault-record-ref` | 異常停止の記録（`common/tests/fault_record.c` と同じ確認）と C との差分 |
| `crates/kv`、`tools/kv-ref` | KV の部品と、C の NVS・settings・ストアとの差分 |
| `crates/wifi-credentials`、`tools/wifi-credentials-ref` | 資格情報と C との差分 |
| `crates/log-ram`、`tools/log-ram-ref` | RAM ログと C との差分 |
| `crates/i2c-dw`、`tools/i2c-dw-ref` | I2C のコアの定義と、C のコアとの差分（転送、障害、乱数のシナリオ、Rust だけの取り消し、DMA の部分のレジスターの書き込み） |
| `crates/nina`、`tools/nina-ref` | NINA のコア（プロトコル、待ち、Wi-Fi、ソケット、名前の解決、中継モード）と C との差分 |
| `crates/cpu-load` | CPU 負荷、LED の点滅、`ps` の割合（`common/tests/cpu_load.c`・`idle_blink.c`・`ps_interval.c` と同じ確認） |
| `crates/fair-mutex` | 共有のロックの待ち手: 列に並び、1 回ずつ、順に起こされること |
| `crates/lsm6dso`・`imu`・`time-sync`、`tools/lsm6dso-ref`・`imu-ref`・`imu-mqtt-ref`・`time-sync-ref` | 送信の経路の計算と、LSM6DSO のデバイスの部分（偽のチップの上のバスの転送） |
| `crates/sensor`、`tools/sensor-ref` | `sensor` コマンドと C との差分 |
| `crates/zperf`、`tools/zperf-ref` | `zperf` と C との差分 |
| `tools/elf2uf2` | UF2 のブロック、大きさ、boot2 が FreeRTOS 版のものと同じこと（`freertos/build/usb-console` が無ければ飛ばす） |
| `tools/ram-check` | 小さな合成のイメージでの検査（Thumb の解読、一覧の形式、通るイメージと各違反） |

## 確かめていないこと

重要な順:

1. 中継モード（`nina passthrough confirm`）を通した `esptool` での NINA のフラッシュの読み書き。モードへの出入り、ポートの名前、通常の起動への
   戻りは確かめています。
2. `sensor stream`（`sensor get`・`attr_get` は確かめています）。
3. panic の記録（実機で panic を起こしていない。HardFault の記録は `devmem 30000000` で確かめています）。
4. AP 側を落としたときの切断の検出と再接続（`wifi disconnect` と `wifi cred auto_connect` での切断と再接続は確かめています）。
5. 長時間の運転（確かめたのは 70 秒の送信）。
6. ホストテストの不安定の報告 2 つ: `tools/i2c-dw-ref` の 3 本がそれぞれ 1 回失敗した報告と、`tools/imu-mqtt-ref` の差分テストが 1 回 20 分以上
   止まった報告（どちらも再現していない）。

ほかに確かめていないこと: Telnet の 2 本目の接続の拒否と切断後の出力の行き先、去ったクライアントから始めた `sensor stream` が止まること、
`ps-cpu` を外したイメージの `cpu_active`、受信側の `--drop-at`・`--stall-at`、送信中の XIP キャッシュの外れ、I2C の実際の SCL の周波数・期限切れ・取り消しの経路、`kv wipe confirm` と `script/kv_transfer.py restore`、
計算だけのクレート（`lsm6dso`・`imu`・`time-sync`）を thumbv6m の上で C と比べること。
