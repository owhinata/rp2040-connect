# Pico SDK + Contiki-NG 版

[English](README.md) | 日本語

Arduino Nano RP2040 Connect 向けに、Raspberry Pi Pico SDK と Contiki-NG のカーネルでファームウェアを
ビルドする環境です。`freertos/`、`threadx/` と同じく、必要なものを `contiki/` の下に取得します。

いまあるのは、Contiki-NG のプラットフォーム（時計、rtimer、割り込みの停止、アイドル、メインループの上の 2 つの段）と、USB のシェル（汎用のコマンドと RAM ログ）、
KV、異常停止の記録、I2C0（`i2c`、`i2c_dma`）、LSM6DSOX と IMU の取得（`imu`）、NINA-W102 と Wi-Fi（`nina`、`wifi`、`ifconfig`）、時刻同期（`ntp`）、MQTT の送信、センサー（`sensor`）、`ps`、Telnet のシェル、TCP の速度測定（`zperf`）です。作りは [`design/contiki-port-ja.md`](../design/contiki-port-ja.md) にあります。

| 項目 | 内容 |
|---|---|
| Pico SDK | 2.3.1（ボードは `arduino_nano_rp2040_connect`） |
| Contiki-NG | release/v5.2 のカーネルだけ（`os/contiki-main.c`、`os/sys` のプロセスとタイマー。ネットワークは null の部品で切ってある） |
| コンパイラー | Arm GNU Toolchain 15.2.Rel1（GCC 15.2） |

## 必要なもの

[FreeRTOS 版](../freertos/README_ja.md)と同じです（Linux の PC、`git`、`python3`、`cmake`、`ninja`、`gcc` など）。
整形には `uncrustify` が要ります（`PATH` の上のもの。例: `sudo apt install uncrustify`）。

## 環境構築

要りません。ビルドの構成のときに、足りないものを CMake が `contiki/` の下に取得します: Pico SDK と Arm GNU Toolchain
（`contiki/pico-sdk.cmake`）、Contiki-NG（`contiki/contiki-ng.cmake`）。`picotool` は最初のビルドで取得します。バージョンはそれぞれの
ファイルの中で固定しています。取得したものは Git の管理外です。環境変数は要りません。

## ビルド

```bash
cd contiki
cmake --preset usb-console
cmake --build --preset usb-console
```

結果は `contiki/build/usb-console/usb-console.uf2` です。ビルドの最後にイメージの大きさと UF2 のパスを表示します。
`cmake --workflow --preset usb-console` は 2 つの手順をまとめて行います。プリセットは `contiki/CMakePresets.json` にあります。

- オプション: `cmake --preset usb-console -DNAME=VALUE`。`--fresh` するまでビルドのディレクトリーに残ります。
- 最初から: 先に `contiki/build/usb-console` を消します（または `cmake --preset usb-console --fresh` のあと
  `cmake --build --preset usb-console --clean-first`）。
- `cmake --build --preset usb-console -v` でコマンドを表示します。
- イメージにはビルドした日付が入ります（Pico SDK の binary info）。日付によらないイメージにするには
  `SOURCE_DATE_EPOCH=<秒> cmake --build --preset usb-console`。
- 整形（対象の一覧は `contiki/format.cmake`）は Contiki-NG のコーディングスタイルです（取得した Contiki-NG の
  `tools/code-style/uncrustify.cfg` で `uncrustify`）。`cmake --build --preset usb-console --target format-check` が違うファイルを
  表示し、`--target format` が書き直します。ビルドのディレクトリーが無くても `cmake -DFORMAT=check -P contiki/format.cmake`
  で検査できます（`-DFORMAT=check` を付けなければ書き直し）。Contiki-NG を取得してあること（`cmake -P contiki/contiki-ng.cmake`）。

## ホストテスト

```bash
cd contiki
cmake --workflow --preset host-tests
```

プリセット `host-tests` は、ホストの `cc` で `contiki/build/host-tests` を構成し（Pico SDK と Arm のツールチェーンは使いません）、
テストのプログラムをビルドして `ctest` で走らせます（3 つの手順を 1 つずつ行うなら `cmake --preset host-tests`、
`cmake --build --preset host-tests`、`ctest --preset host-tests`。`-V` でテストの出力を表示し、`-R 名前` で一部だけ走らせます）。
テストの定義は `contiki/tests/host_tests.cmake` にあります。Contiki-NG のカーネルとプラットフォーム（時計、イベントタイマーの起こし方、アイドル、rtimer、段とそのタイマーとロック）、KV（ほかの OS のファームウェアが
残した領域の読み書き）、シェル（USB のセッション、コマンド、待つコマンド、Zephyr の API を共有のソースに提供する互換層のうち
使う部分、異常停止の記録のこのビルドの部分、`imu`）、Wi-Fi（偽のモジュールの上で FreeRTOS 版と同じ入力と出力になること）、I2C0（模擬のチップの上で C のドライバーと同じレジスターの読み書きになること）、LSM6DSOX（模擬のチップの上で C のドライバーと同じバスのやり取りになること）、NINA-W102（模擬のモジュールの上で C のドライバーと同じ SPI のやり取りになること、ボードの DMA と線の割り込み）、ソケット・時刻同期・MQTT の送信・Telnet・`zperf`（模擬のモジュールやネットワーク、クライアントの上で C と同じ呼び出しとやり取りになること。シェルのテストでは偽のブローカーと NTP サーバーの上で `imu start`・`imu stop`・`ntp status`・`date`）を、Pico SDK とフラッシュの偽物の上でホストの `cc` でビルドして走らせます（約 15 秒）。ボードは要りません。

## 書き込み

```bash
cd contiki
cmake --build --preset usb-console --target flash
```

このターゲットは UF2 を先にビルドし、それを渡して `script/flash_uf2.sh --target contiki` を実行します（ほかの OS のファームウェアと共通。
手で実行すると `--wait 秒`・`--dry-run`・別の UF2 も指定できます）。`RPI-RP2` ドライブがあれば UF2 をコピーし、無ければ、
動いているファームウェアの USB のシェルに `bootsel` を送ってドライブを待ちます（コンソールを別のプログラムで開いているときは
送りません）。コピーのあと、USB コンソール（`/dev/serial/by-id/usb-*Contiki-NG_USB_Console*`）のパスを表示します。

**書き込む前に**: 書き込むと、ほかの OS のファームウェアは消えます。フラッシュの末尾 8 KB（KV。ほかの OS のファームウェアと共用）は
書き換えません。

## コンソール

USB の CDC ACM ポートがコンソールです。端末を開くとプロンプト `contiki:~$ ` が出ます。Telnet（ポート 23）でも同じシェルが使えます。

| コマンド | 内容 |
|---|---|
| `help` | コマンドの一覧 |
| `version` | Contiki-NG、Pico SDK、コンパイラーのバージョン |
| `id` | ボードの固有 ID（16 桁の 16 進数） |
| `uptime` | 起動からの時間と tick の数 |
| `sleep <ms>` | ms ミリ秒眠る |
| `date` | 日付と時刻（UTC。NuttX 版と同じ形式。時刻同期の前は 1970 年から数える） |
| `devmem <address> [<width> [<value>]]` | メモリーの読み書き。アドレスと値は 16 進、幅は 8・16・32 ビット（省略時 32）。値を付けると書き込み |
| `dmesg` | RAM ログ（4 KB。再起動をまたいで残る） |
| `free` | `malloc()` の使用量とまだ取れる量、スタックの大きさと最大の使用量 |
| `kv set <key> <value>`、`kv sethex <key> <hex>`、`kv get <key>`、`kv delete <key>` | KV（設定と校正値）の読み書き。`get` は 16 進で表示 |
| `kv wipe confirm` | KV の領域全体（Wi-Fi の資格情報も）を消す |
| `i2c_dma mode [on\|off]`、`i2c_dma stats` | I2C0 の DMA 読み出しの切り替えと表示、回数の表示 |
| `i2c read_byte i2c@40044000 6a 0f`、`i2c read`、`i2c write_byte`、`i2c scan`、`i2c speed i2c@40044000 <1〜3>` など | Zephyr の `i2c` コマンド。`speed` はセンサーのバスの速さを変える（1 = 100 kHz、2 = 400 kHz、3 = 1 MHz） |
| `wifi scan`、`wifi connect -s <SSID> -k 1 -p <パスフレーズ>`（`-k 0` で鍵なし）、`wifi disconnect`、`wifi status` | Wi-Fi のスキャン、接続、切断、状態（Zephyr の `wifi` コマンドと同じ構文と出力） |
| `wifi cred add -s <SSID> -k 1 -p <パスフレーズ>`、`wifi cred delete <SSID>`、`wifi cred list`、`wifi cred auto_connect` | Wi-Fi の資格情報を KV に保存・削除・一覧（`list` はパスフレーズも表示する）、保存したもので接続。保存してあれば起動の 4 秒後に自動で接続し、切れるとつなぎ直す |
| `ifconfig [wlan0]` | インターフェースの MAC アドレス、状態、IPv4 アドレス、デフォルトゲートウェイ、ネットマスク |
| `nina version` | NINA-W102 のファームウェアのバージョンと能力のビット |
| `nina passthrough confirm` | NINA の中継モードで再起動（USB のシリアル ⇄ NINA の UART。`esptool` で NINA のファームウェアを読み書きする）。抜けるにはポートを 300 bps にして閉じるか RESET |
| `sensor get <デバイス> [チャネル...]`、`sensor attr_set`、`sensor attr_get`、`sensor stream` | センサーの値・属性の読み書きと、ストリームの表示（FreeRTOS 版と同じ構文と出力）。デバイス名は `lsm6dsox@6a` |
| `ps` | 段のタスクとメインループのプロセスの一覧（状態、段、前回の `ps` からの CPU 時間の割合）、`IDLE`、スタックの空き（`(stack)` の行）、前回の `ps` からの CPU 負荷。見たい区間の最初と終わりに 1 回ずつ打ちます |
| `imu start`、`imu stop`、`imu status`、`imu cal [reload\|zero]` | IMU の取得の開始・停止、カウンターの表示、校正値の表示と読み直し（Zephyr 版と同じ） |
| `ntp status` | 時刻同期の状態（Zephyr 版と同じ出力） |
| `zperf tcp upload <IP> [port] [秒] [サイズ]`、`zperf tcp download [port]`、`zperf tcp download stop` | TCP の速度測定。PC 側は `iperf3 -s` / `iperf3 -c <ボード>`。UDP は無い |
| `fault` | 前回の実行を止めた異常停止の記録 |
| `reboot` | 再起動 |
| `bootsel` | BOOTSEL（`RPI-RP2` ドライブ）で再起動 |

- 行の編集、Tab 補完、履歴は、ほかの OS のファームウェアのシェルと同じです（←→、Home・End、Delete、上下の矢印、Tab、
  Ctrl-A・Ctrl-E・Ctrl-K・Ctrl-U・Ctrl-W など）。Ctrl-C は行を捨てます。コマンド（`sleep`、`i2c`、`imu start`）の実行中に打った Ctrl-C は、
  FreeRTOS 版と同じく、コマンドが終わってから効きます。`wifi` を 2 つのセッションで同時に打つと、順に走ります。
- 異常停止（HardFault、`panic()`、アサート、スタックのあふれ）が起こると、記録を残して自動で再起動します。記録は、次に端末を
  つないだときの表示、`fault`、`dmesg` で見られます。記録の「In task」は、止まったときに走っていた Contiki-NG のプロセスの名前
  （プロセスの外なら `main`）です。スタックのあふれは、アイドルに入るたびにスタックの底を確かめて見つけます。
- KV はフラッシュの末尾 8 KB にあり、形式はほかの OS のファームウェアと同じです。別の OS のファームウェアに書き換えても残り、
  ほかの OS のファームウェアが書いた値（校正値、`imu.port` など）をそのまま読みます。領域に別のデータがあると `kv` は `-138` で
  失敗し、`dmesg` に案内が出ます。消すのは `kv wipe confirm` です。
- `imu start` は、ほかの OS のファームウェアと同じく KV の設定（`imu.host`、`imu.port`、`imu.device`、`imu.odr`、`imu.watermark`）を
  読み、6667 Hz で取得して、`imu.host`（無ければ既定のゲートウェイ）の `imu.port` へ MQTT で送ります。トピックとメッセージはほかの OS の
  ファームウェアと同じで、PC 側の `imu-host` がそのまま受けられます。受信側がいなければ、約 3 秒待ってから取得だけを続け、バッチは破棄として数えます。
- Wi-Fi が繋がると、既定のゲートウェイ（PC）の NTP（UDP 123 番）に 2 秒ごとに問い合わせて時刻を合わせます。
- `sensor get` は、起動直後は先にサンプリング周波数を設定してから使います
  （例: `sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 104 gyro_xyz sampling_frequency 104`）。ストリームは
  `sensor stream lsm6dsox@6a on fifo_wm incl` と `off` です。動いている間の `on` は断られます（`A stream is already running`）。
  計測中（`imu start`）は `sensor` の読み出しは使えません（-16）。
- NINA のファームウェアの読み書きは、`nina passthrough confirm` のあと、FreeRTOS 版と同じく PC の `esptool` をこのボードのシリアルポートに対して使います。
- Telnet（ポート 23）でも同じシェルが使えます。同時に 1 接続で、認証と暗号化はありません。接続しただけでは何も
  出ません（Enter でプロンプト）。エコーと行の編集はクライアント側です。2 本目の接続はすぐ閉じられます。
  ほかの OS のファームウェアと同じく、切断しても実行中のコマンドは最後まで走り、次の接続の行はそのあとに実行されます。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `app/usb-console/` | アプリ: ビルド（`CMakeLists.txt`）、Contiki-NG のアプリの設定（`project-conf.h`）、USB のコンソールのプロセスとコマンドの表（`src/`） |
| `lib/compat/` | Zephyr 互換層（`common/compat`）のうち、このビルドが使う部分と、スレッドを持たない OS のためのプリミティブ、異常停止の記録の Contiki-NG の部分 |
| `lib/shell/` | シェルのセッション、待つコマンド（protothread）、このビルドの `sleep` と `free` |
| `lib/fair-mutex/` | 段をまたぐ来た順のロック |
| `lib/i2c-dw/` | I2C0（共有のコアの protothread のポート）と `i2c` コマンド |
| `lib/lsm6dso/` | LSM6DSOX（共有のコアと、待つ部分の protothread） |
| `lib/nina/` | NINA-W102（共有のコアの protothread のポート、SPI1 の DMA と線の割り込み）と `nina` コマンド |
| `lib/wifi/` | Wi-Fi（インターフェース、イベント、要求、保存した資格情報での接続、自動の接続）と `wifi` コマンド |
| `lib/sock/` | NINA のソケット（共有のソケットの offload の protothread のポート） |
| `lib/time-sync/` | 時刻同期（中の段のタスク） |
| `lib/mqtt/` | MQTT の送信（中の段のタスク） |
| `lib/imu/` | IMU の取得（上の段のタスク）と `imu` コマンド |
| `lib/sensor/` | センサーの API と `sensor` コマンド（ストリームは上の段のタスクとメインループのプロセス） |
| `lib/telnet/` | Telnet のシェル（中の段のタスクとメインループのプロセス） |
| `lib/zperf/` | iperf3 のクライアントとサーバー（protothread）と `zperf` コマンド |
| `platform/` | Pico SDK の上の RP2040 で Contiki-NG を動かす部分: カーネルのビルド（`contiki_ng.cmake`）、設定（`contiki-conf.h`）、起動の段階とアイドル、割り込みの優先度、段（割り込みの executor）とそのタイマー、時計、rtimer、割り込みの停止、watchdog |
| `contiki-ng.cmake` | Contiki-NG の取得（バージョンとハッシュ）と、`patches/contiki-ng/` のパッチの適用 |
| `pico-sdk.cmake` | Pico SDK と Arm GNU Toolchain の取得（バージョンとハッシュ） |
| `patches/contiki-ng/` | Contiki-NG へのローカルのパッチ（`ps` のためのプロセスの呼び出しのフック） |
| `tests/` | ホストテスト（`host_tests.cmake`）と、Pico SDK の偽物 |
| `CMakeLists.txt`、`CMakePresets.json` | ビルドの最上位（Pico SDK、続いて `app/APP`。またはホストテスト）とそのプリセット |
| `format.cmake` | ターゲット `format`・`format-check` が対象にするソース |
