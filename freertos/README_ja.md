# Pico SDK + FreeRTOS 版

[English](README.md) | 日本語

Arduino Nano RP2040 Connect 向けに、Raspberry Pi Pico SDK と FreeRTOS カーネルでファームウェアを
ビルドする環境です。`zephyr/`、`nuttx/`、`openmv/` と同じく、必要なものを `freertos/` の下に取得します。

Zephyr 版・NuttX 版と同じく、LSM6DSOX の RAW データを 6667 Hz で取得し、Wi-Fi 経由の MQTT で PC へ送ります。
ソースの大半は 4 つの OS のファームウェアで共有する `common/` にあります。

| 項目 | 内容 |
|---|---|
| Pico SDK | 2.3.1（ボードは `arduino_nano_rp2040_connect`） |
| FreeRTOS カーネル | V11.3.3（RP2040 ポートは `portable/ThirdParty/GCC/RP2040`、1 コアで使用） |
| コンパイラー | Arm GNU Toolchain 15.2.Rel1（GCC 15.2） |

## 必要なもの

- Linux の PC（x86_64）。sudo は要りません。
- `git`、`python3`（`venv` モジュールを含む。Ubuntu では `python3-venv`）、`cmake`（3.25 以降）、`ninja`、`gcc`、`g++`（Pico SDK がホスト用の `picotool` をビルドするため）
- ディスクの空き 約 1.5 GB（ツールチェーンが 1.1 GB）

## 取得するもの

環境構築の手順はありません。ビルドの構成のときに、足りないものを CMake が `freertos/` の下に取得します。そろっていれば
ネットワークは要りません。環境変数も要りません。

| 置き場所 | 内容 | バージョン |
|---|---|---|
| `freertos/pico-sdk` | Raspberry Pi Pico SDK と、そのサブモジュールのうち TinyUSB（USB コンソール用） | タグ `2.3.1`（shallow clone） |
| `freertos/FreeRTOS-Kernel` | FreeRTOS カーネル | タグ `V11.3.3`（shallow clone） |
| `freertos/toolchain/` | Arm GNU Toolchain（arm-none-eabi、x86_64 Linux 用） | 15.2.Rel1（SHA-256 を検証） |
| `freertos/.venv` | Python の venv（整形に使う `clang-format`。ターゲット `format`・`format-check` が作る） | clang-format 18.1.3（PyPI） |

バージョンとハッシュは `freertos/pico-sdk.cmake`（Pico SDK、ツールチェーン、`clang-format`）と `freertos/FreeRTOS-Kernel.cmake`
（カーネル）で固定しています。取得したものは Git の管理外です。

## ビルド

```bash
cd freertos
cmake --preset usb-console
cmake --build --preset usb-console
```

結果は `freertos/build/usb-console/usb-console.uf2` です。ビルドの最後に、イメージの大きさと UF2 のパスを表示します。
`cmake --workflow --preset usb-console` は 2 つの手順をまとめて行います。プリセットは `freertos/CMakePresets.json` にあります。

- オプション: `cmake --preset usb-console -DNAME=VALUE`。`--fresh` するまでビルドのディレクトリーに残ります。
- 最初からビルドし直す: 先に `freertos/build/usb-console` を消します（または `cmake --preset usb-console --fresh` のあと
  `cmake --build --preset usb-console --clean-first`）。
- `cmake --build --preset usb-console -v` でコマンドを表示します。
- イメージにはビルドした日付が入ります（Pico SDK の binary info）。日付によらないイメージにするには
  `SOURCE_DATE_EPOCH=<秒> cmake --build --preset usb-console`。

最初のビルドでは、Pico SDK が `picotool` のソースを GitHub から取得してホスト用にビルドします
（ネットワークが必要です）。

| オプション | 既定 | 内容 |
|---|---|---|
| `-DI2C_DW_I2C1=ON` | OFF | I2C1（SDA は GPIO18 = D6、SCL は GPIO19 = D7、内蔵プルアップ）を I2C0 と同じドライバーで使えるようにする。実際のデバイスをつないだ確認はしていない。 |

## ホストテスト

```bash
cd freertos
cmake --workflow --preset host-tests
```

共有ソースのテストと、FreeRTOS 版の各部分のテストをホストで走らせます（約 1.5 分）。ボードは要りません。ホストの `cc` で
`freertos/build/host-tests` を構成し（Pico SDK と Arm のツールチェーンは使いません）、テストをビルドして `ctest` で 4 つずつ
並行に走らせます。`ctest --preset host-tests -V` で出力を表示し、`-R 名前` で一部だけ走らせます。カーネルは、無ければ構成の
ときに取得します。一部は `python3`、`iperf3`、`host/.venv` を使い、無ければ skip と表示します。項目の一覧は
[`design/freertos-port-ja.md`](../design/freertos-port-ja.md#ホストテスト) にあります。

## 書き込み

```bash
cd freertos
cmake --build --preset usb-console --target flash
```

このターゲットは UF2 を先にビルドし、それを渡して `script/flash_uf2.sh --target freertos` を実行します。

1. `RPI-RP2` ドライブ（BOOTSEL モードの RP2040）があれば、そこへ UF2 をコピーします。
2. 無くて、4 つの OS のファームウェアと Embassy 版（Zephyr 版、NuttX 版、FreeRTOS 版、ThreadX 版、Embassy 版）のどれかの USB コンソールがあれば、`bootsel` コマンドを送ってドライブを
   待ちます。操作は要りません（コンソールを別のプログラムで開いているときは送りません）。
3. どちらも無いか、シェルが応答しなければ、BOOTSEL への入り方を表示してドライブを待ちます。

`script/flash_uf2.sh --target freertos [--build] [--wait 秒] [--dry-run] [UF2]` を直接実行すると、オプションを指定できます
（`--dry-run` は、何をするかを表示するだけ）。このスクリプトは、ほかの OS のファームウェアと共通です。

コピーのあと、USB コンソール（`/dev/serial/by-id/usb-*FreeRTOS_USB_Console*`）のパスを表示します。

BOOTSEL への入り方:

- このファームウェアが動いているとき: `bootsel` コマンド。
- Zephyr 版・NuttX 版が動いているとき: そのシェルの `bootsel` コマンド（ターゲット `flash` が自動で送ります）。2026-11-18 より前のイメージでは、RESET ボタンを
  素早く 2 回押します。効かなければ、REC を GND につないで RESET を押します。
- OpenMV 版が動いているとき: REPL で `import machine; machine.bootloader()` を実行します。

**書き込む前に**: 書き込むと Zephyr 版・NuttX 版・OpenMV 版のファームウェアは消えます。フラッシュの
末尾 8 KB（KV。Zephyr 版・NuttX 版と共用）は書き換えません。

## コンソール

USB の CDC ACM ポートがコンソールです（UART0 は使いません）。端末を開くとプロンプト `freertos:~$ ` が
出ます。

| コマンド | 内容 |
|---|---|
| `help` | コマンドの一覧 |
| `version` | FreeRTOS カーネル、Pico SDK、コンパイラーのバージョン |
| `id` | ボードの固有 ID（16 桁の 16 進数） |
| `uptime` | 起動からの時間と tick の数 |
| `sensor get <デバイス> [チャネル...]`、`sensor attr_set`、`sensor attr_get`、`sensor stream` | センサーの値・属性の読み書きと、ストリームの表示（Zephyr 版と同じ構文と出力）。デバイス名は `lsm6dsox@6a` |
| `sleep <ms>` | ms ミリ秒眠る |
| `date` | 日付と時刻（UTC。NuttX 版と同じ形式。時刻同期の前は 1970 年から数える） |
| `devmem <address> [<width> [<value>]]` | メモリーの読み書き。アドレスと値は 16 進、幅は 8・16・32 ビット（省略時 32）。値を付けると書き込み |
| `ps` | タスクの一覧（状態、優先度、スタックの空きの最小値、前回の `ps` からの CPU 時間の割合）、割り込み用スタックの空き（`(interrupts)` の行）、前回の `ps` からの CPU 負荷。見たい区間の最初と終わりに 1 回ずつ打ちます |
| `imu start`、`imu stop`、`imu status`、`imu cal [reload\|zero]` | IMU の取得の開始・停止、カウンターの表示、校正値の表示と読み直し（Zephyr 版と同じ） |
| `wifi connect`、`wifi disconnect`、`wifi scan`、`wifi status` | Wi-Fi の接続（`connect -s <SSID> -k 1 -p <パスフレーズ>`。`-k 0` は暗号化なし）・切断・スキャン・状態。Zephyr 版の `wifi` のうち、このボードで使えるものだけ |
| `wifi cred add`、`wifi cred delete`、`wifi cred list`、`wifi cred auto_connect` | 保存する資格情報の登録・削除・一覧と、保存済みの網への接続。`list` はパスフレーズも表示する |
| `zperf tcp upload <IP> [port] [秒] [サイズ]`、`zperf tcp download [port]`、`zperf tcp download stop` | TCP の速度測定。PC 側は `iperf3 -s` / `iperf3 -c <ボード>`。UDP は無い |
| `ntp status` | 時刻同期の状態（Zephyr 版と同じ出力） |
| `ifconfig` | MAC アドレス、接続の状態、IP アドレス、ゲートウェイ、マスク（NuttX 版と同じ形式） |
| `dmesg` | RAM ログ（4 KB。再起動をまたいで残る） |
| `kv set <key> <value>`、`kv sethex <key> <hex>`、`kv get <key>`、`kv delete <key>` | KV（設定と校正値）の読み書き。`get` は 16 進で表示 |
| `kv wipe confirm` | KV の領域全体（Wi-Fi の資格情報も）を消す |
| `nina version` | NINA-W102 のファームウェアのバージョンと、対応機能（2 行目。`in use` がこのファームウェアの使う機能） |
| `nina passthrough confirm` | NINA の中継モードで再起動（USB のシリアル ⇄ NINA の UART。`esptool` で NINA のファームウェアを読み書きする）。抜けるにはポートを 300 bps にして閉じるか RESET |
| `i2c_dma mode [on\|off]`、`i2c_dma stats` | I2C0 の DMA 読み出しの切り替えと表示、回数の表示 |
| `i2c read_byte i2c@40044000 6a 0f`、`i2c read`、`i2c write_byte`、`i2c speed i2c@40044000 <1〜3>` など | Zephyr の `i2c` コマンド。`speed` はセンサーのバスの速さを変える（1 = 100 kHz、2 = 400 kHz、3 = 1 MHz） |
| `fault` | 前回の実行を止めた異常停止の記録 |
| `free` | `malloc()` の使用量と、まだ取れる量 |
| `reboot` | 再起動 |
| `bootsel` | BOOTSEL（`RPI-RP2` ドライブ）で再起動 |

- USB のシェルの行の編集と Tab 補完は、Zephyr 版のシェルと同じです。←→、Home・End、Delete、行の途中の
  挿入と削除、上下の矢印（履歴）、Tab（コマンド・サブコマンド・デバイス名などを補う）、Ctrl-A・Ctrl-E・
  Ctrl-K・Ctrl-U・Ctrl-W などを使えます。Ctrl-C は行を捨てます。端末の幅は 80 桁とみなします。引用符と
  `\` の扱いも Zephyr 版のシェルと同じです。
- 異常停止（HardFault、`panic()`、アサート、スタックのあふれ）が起こると、記録を残して自動で
  再起動します。記録は、次に端末をつないだときの表示、`fault`、`dmesg` で見られます。
- KV はフラッシュの末尾 8 KB にあり、形式は Zephyr 版・NuttX 版と同じです。別の OS のファームウェアに書き換えても残ります。領域に
  別のデータがあると `kv` は `-138` で失敗し、`dmesg` に案内が出ます。消すのは `kv wipe confirm` です。
- `imu start` は、KV の `imu.host`（無ければ既定のゲートウェイ）の `imu.port` へ MQTT で送ります。トピックとメッセージは
  Zephyr 版・NuttX 版と同じで、PC 側の `imu-host` がそのまま受けられます。受信側がいなければ、約 3 秒待ってから取得だけを
  続け、バッチは破棄として数えます。
- Wi-Fi が繋がると、既定のゲートウェイ（PC）の NTP（UDP 123 番）に 2 秒ごとに問い合わせて時刻を合わせます。
  PC 側は chrony などで応答させます。
- 起動の約 4 秒後に、保存済みの網へ自動で接続します。切れたら自動で再接続します。`wifi disconnect` で切ると、
  次に接続するまで自動の再接続は止まります。資格情報は KV にあり、Zephyr 版・NuttX 版と共通です。
- Telnet（ポート 23）でも同じシェルが使えます。同時に 1 接続で、認証と暗号化はありません。接続しただけでは何も
  出ません（Enter でプロンプト）。エコーと行の編集はクライアント側です。2 本目の接続はすぐ閉じられます。
- `sensor get` は、起動直後は先にサンプリング周波数を設定してから使います
  （例: `sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 104 gyro_xyz sampling_frequency 104`）。ストリームは
  `sensor stream lsm6dsox@6a on fifo_wm incl` と `off` です。動いている間の `on` は断られ（`A stream is already running`）、
  動いているストリームはそのまま続きます（先に `off` で止めます）。計測中（`imu start`）は `sensor` の読み出しは使えません（-16）。
- `devmem` で存在しないアドレスを読むと異常停止します（例: `devmem 30000000`）。

- 接続中の `wifi scan` は接続を切りません（NINA のファームウェアが対応している場合。`nina version` の 2 行目で分かります）。スキャンの
  間は無線が AP のチャネルを離れるので、通信は遅くなります。
- NINA のファームウェアの読み書き: `nina passthrough confirm` のあと、PC の `esptool` をこのボードのシリアルポートに対して使います。
  `esptool` には、`[esptool]` と `custom_reset_sequence = R0|D1|W0.2|R1|W0.6` の 2 行を書いた設定ファイルを `ESPTOOL_CFGFILE` で渡し、
  `--before default-reset --after no-reset` を付けます（例: `read-flash 0 0x200000 <ファイル>`、`write-flash 0 NINA_W102.bin`）。
  中継モードはフラッシュ（KV を含む）に何も書きません。読み出したファイルには Wi-Fi の資格情報が含まれうるので、公開しないでください。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `app/usb-console/` | アプリの FreeRTOS の部分: 入口の `main()`（`src/main.c`）、カーネルの設定（`FreeRTOSConfig.h`） |
| `port/` | カーネルのビルド（`freertos_kernel.cmake`）、tick のフック（`tick.c`）、`ps` の実行時間の時計（`run_time.[ch]`）、アイドルと異常停止の FreeRTOS の部分（`idle_os.h`・`fault_os.c`） |
| `../common/compat/port/freertos/`、`../common/shell/kernel/port/freertos/` | Zephyr 互換層（カーネルの基本の操作、優先度）とカーネルのコマンド（`ps` は `kernel_shell_pico_sdk_os.c`）の FreeRTOS の部分 |
| `../common/` の各部品の `port/pico_sdk/` | Pico SDK の上の OS で共有する部分: コンソールの USB シリアルと標準出力、KV のフラッシュ、GPIO、ドライバーの SPI・DMA・ピン、ビルドに入れる cmake。`main()` が呼ぶ起動の各段階とコマンドの表は `../common/app/port/pico_sdk/`、アイドル・異常停止・割り込みスタックは `../common/compat/port/pico_sdk/` |
| `../common/drivers/<ドライバー>/port/freertos/` | ドライバーの待ちとロック |
| `tests/` | ホストテスト（一覧は `host_tests.cmake`） |
| `format.cmake` | ターゲット `format`・`format-check` が対象にするソース |
| `CMakeLists.txt`、`CMakePresets.json` | ビルドの最上位（Pico SDK、続いて `app/APP`）とそのプリセット |
| `pico-sdk.cmake`、`FreeRTOS-Kernel.cmake` | 取得するもののバージョンとハッシュ（Pico SDK、ツールチェーン、`clang-format`。カーネル） |

内部の説明（タスクの一覧、Zephyr 版・NuttX 版との違い）は [`design/freertos-port-ja.md`](../design/freertos-port-ja.md)、互換層は [`common/compat/README_ja.md`](../common/compat/README_ja.md) にあります。
KV の退避と書き戻しは、ルートの `script/kv_transfer.py`（`backup --usb`、`restore --usb`）でできます。

ソースの整形は `cmake --build --preset usb-console --target format`（`--target format-check` で検査だけ。ビルドの
ディレクトリーが無ければ `cmake -DFORMAT=check -P freertos/format.cmake`）です。
