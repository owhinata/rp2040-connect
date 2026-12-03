# Pico SDK + ThreadX 版

[English](README.md) | 日本語

Arduino Nano RP2040 Connect 向けに、Raspberry Pi Pico SDK と ThreadX のカーネルでファームウェアを
ビルドする環境です。`zephyr/`、`nuttx/`、`freertos/` と同じく、必要なものを `threadx/` の下に取得します。

Zephyr 版・NuttX 版・FreeRTOS 版と同じく、LSM6DSOX の RAW データを 6667 Hz で取得し、Wi-Fi 経由の MQTT で PC へ送ります。
ソースの大半は 4 つの OS のファームウェアで共有する `common/` にあり、Pico SDK の上の部分（起動、コンソール、KV、
ドライバーのボードの部分）は FreeRTOS 版と同じファイルです。

| 項目 | 内容 |
|---|---|
| Pico SDK | 2.3.1（ボードは `arduino_nano_rp2040_connect`） |
| ThreadX | Eclipse ThreadX v6.5.2.202603b のカーネルだけ（ポートは `ports/cortex_m0/gnu`。USBX・NetX Duo・FileX は使わない） |
| コンパイラー | Arm GNU Toolchain 15.2.Rel1（GCC 15.2） |

## 必要なもの

[FreeRTOS 版](../freertos/README_ja.md)と同じです（Linux の PC、`git`、`python3`、`cmake`、`ninja`、`gcc` など。ディスクの空き 約 1.5 GB）。

## 取得するもの

環境構築の手順はありません。ビルドの構成のときに、足りないものを CMake が `threadx/` の下に取得します: Pico SDK と
Arm GNU Toolchain（`threadx/pico-sdk.cmake`）、ThreadX（`threadx/threadx.cmake`）、ST の LSM6DSO のレジスター定義。`picotool` は
最初のビルドで、`clang-format` はターゲット `format`・`format-check` が取得します。バージョンとハッシュはそれぞれのファイルで固定しています。取得したものは
Git の管理外で、環境変数は要りません。

## ビルド

```bash
cd threadx
cmake --preset usb-console
cmake --build --preset usb-console
```

結果は `threadx/build/usb-console/usb-console.uf2` です。ビルドの最後に、イメージの大きさと UF2 のパスを表示します。
`cmake --workflow --preset usb-console` は 2 つの手順をまとめて行います。プリセットは `threadx/CMakePresets.json` にあります。

- オプション: `cmake --preset usb-console -DNAME=VALUE`。`--fresh` するまでビルドのディレクトリーに残ります。
- 最初からビルドし直す: 先に `threadx/build/usb-console` を消します（または `cmake --preset usb-console --fresh` のあと
  `cmake --build --preset usb-console --clean-first`）。
- `cmake --build --preset usb-console -v` でコマンドを表示します。
- イメージにはビルドした日付が入ります（Pico SDK の binary info）。日付によらないイメージにするには
  `SOURCE_DATE_EPOCH=<秒> cmake --build --preset usb-console`。
- `cmake --preset board_kernel`・`cmake --build --preset board_kernel` で、実機の試験用のファームウェア
  （`threadx/build/board_kernel/board_kernel.uf2`）をビルドします。

| オプション | 既定 | 内容 |
|---|---|---|
| `-DI2C_DW_I2C1=ON` | OFF | I2C1（SDA は GPIO18 = D6、SCL は GPIO19 = D7）を I2C0 と同じドライバーで使えるようにする。実機では確かめていない。 |

## ホストテスト

```bash
cd threadx
cmake --workflow --preset host-tests
```

共有ソースのテストと、ThreadX の部分（互換層のカーネルの部分、I2C と NINA の待ち）のテストを、ThreadX の Linux 用のポートの上で、
ホストの `cc` と `ctest` で走らせます（約 25 秒。ビルドのディレクトリーは `threadx/build/host-tests`）。Linux 用のポートの上の
テストは 1 つずつ走り、負荷の高いホストではまれに落ちます（もう一度走らせると分かります）。ボードは要りません。項目は
[`design/threadx-port-ja.md`](../design/threadx-port-ja.md#ホストテスト) にあります。

## 書き込み

```bash
cd threadx
cmake --build --preset usb-console --target flash
```

このターゲットは UF2 を先にビルドし、それを渡して `script/flash_uf2.sh --target threadx` を実行します（ほかの OS の
ファームウェアと共通。直接実行すると `--build`・`--wait 秒`・`--dry-run`・別の UF2 も指定できます）。`RPI-RP2` ドライブがあれば UF2 をコピーし、無ければ、
動いているファームウェアの USB のシェルに `bootsel` を送ってドライブを待ちます（コンソールを別のプログラムで開いているときは
送りません）。コピーのあと、USB コンソール（`/dev/serial/by-id/usb-*ThreadX_USB_Console*`）のパスを表示します。

**書き込む前に**: 書き込むと、ほかの OS のファームウェアは消えます。フラッシュの末尾 8 KB（KV。4 つの OS のファームウェアと Embassy 版で共用）は
書き換えません。

## コンソール

USB の CDC ACM ポートがコンソールです。端末を開くとプロンプト `threadx:~$ ` が出ます。コマンドは
[FreeRTOS 版](../freertos/README_ja.md)と同じです（「コンソール」の表）。違いは次のとおりです。

- `version` は ThreadX のバージョンを表示します。
- `ps` の PRIO は ThreadX の数（0 が最も急ぐ。Zephyr の優先度 + 16）です。何も動いていない時間は `(idle)` の行に出ます。
  終わったスレッドは出ません。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `app/usb-console/` | アプリの ThreadX の部分: 入口の `main()`（`src/main.c`）、カーネルの設定（`tx_user.h`） |
| `port/` | Pico SDK の上の RP2040 で ThreadX を動かす部分: カーネルのビルド（`threadx_kernel.cmake`）、SysTick、tick、Pico SDK のロックと待ちを ThreadX のスレッドにつなぐ部分、アイドル・異常停止・`ps` の実行時間の ThreadX の部分（`idle_os.h`・`fault_os.c`・`run_time.[ch]`） |
| `../common/compat/port/threadx/`、`../common/shell/kernel/port/threadx/` | Zephyr 互換層（カーネルの基本の操作、優先度と時分割）とカーネルのコマンド（`ps` は `kernel_shell_pico_sdk_os.c`）の ThreadX の部分 |
| `../common/` の各部品の `port/pico_sdk/` | Pico SDK の上の OS で共有する部分（FreeRTOS 版と同じ） |
| `../common/drivers/<ドライバー>/port/threadx/` | ドライバーの待ちとロック |
| `tests/` | ホストテストと、実機の試験用のファームウェア `board_kernel`（[`design/threadx-port-ja.md`](../design/threadx-port-ja.md)） |
| `format.cmake` | ターゲット `format`・`format-check` が対象にするソース |
| `CMakeLists.txt`、`CMakePresets.json` | ビルドの最上位（Pico SDK、続いて `app/APP`）とそのプリセット |
| `pico-sdk.cmake`、`threadx.cmake` | 取得するもののバージョンとハッシュ（Pico SDK、ツールチェーン、`clang-format`。カーネル） |
