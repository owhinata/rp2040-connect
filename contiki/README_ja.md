# Pico SDK + Contiki-NG 版

[English](README.md) | 日本語

Arduino Nano RP2040 Connect 向けに、Raspberry Pi Pico SDK と Contiki-NG のカーネルでファームウェアを
ビルドする環境です。`freertos/`、`threadx/` と同じく、必要なものを `contiki/` の下に取得します。

いまは土台だけです: Contiki-NG のプラットフォーム（時計、rtimer、割り込みの停止、アイドル）、USB のコンソールと最小のプロンプト、
`bootsel`・`reboot`・`version`。シェル、KV、センサーの取得、Wi-Fi と MQTT の送信はまだありません。

| 項目 | 内容 |
|---|---|
| Pico SDK | 2.3.1（ボードは `arduino_nano_rp2040_connect`） |
| Contiki-NG | release/v5.2 のカーネルだけ（`os/contiki-main.c`、`os/sys` のプロセスとタイマー。ネットワークは null の部品で切ってある） |
| コンパイラー | Arm GNU Toolchain 15.2.Rel1（GCC 15.2） |

## 必要なもの

[FreeRTOS 版](../freertos/README_ja.md)と同じです（Linux の PC、`git`、`python3`、`cmake`、`make`、`gcc` など）。

## 環境構築

リポジトリのルートで読み込みます。足りないものだけを取得するので、何度読み込んでもかまいません。

```bash
source contiki/script/setup.sh
```

`contiki/` の下に、Pico SDK、Arm GNU Toolchain、`clang-format` を取得します。Contiki-NG（`contiki/contiki-ng`）は最初のビルドの
構成のときに CMake が取得します（`contiki/contiki-ng.cmake`）。`picotool` も最初のビルドで取得します。バージョンはそれぞれの
ファイルの中で固定しています。取得したものは Git の管理外です。

## ビルド

```bash
contiki/script/build.sh [--clean] [-j N] [-v] [-DNAME=VALUE ...] [APP]
```

`contiki/app/APP`（既定は `usb-console`）を `contiki/build/APP/` にビルドします。結果は
`contiki/build/usb-console/usb-console.uf2` です。

## ホストテスト

```bash
contiki/script/host_tests.sh [-v]
```

Contiki-NG のカーネルとプラットフォーム（時計、イベントタイマーの起こし方、アイドル、rtimer）と、コンソールのプロセス（プロンプト、
行の処理、コマンド）を、Pico SDK の偽物の上でホストの `cc` でビルドして走らせます（数秒）。ボードは要りません。

## 書き込み

```bash
contiki/script/flash.sh [--build] [--wait 秒] [--dry-run] [UF2]
```

ほかの OS のファームウェアと共通の `script/flash_uf2.sh` です。`RPI-RP2` ドライブがあれば UF2 をコピーし、無ければ、
動いているファームウェアの USB のシェルに `bootsel` を送ってドライブを待ちます（コンソールを別のプログラムで開いているときは
送りません）。コピーのあと、USB コンソール（`/dev/serial/by-id/usb-*Contiki-NG_USB_Console*`）のパスを表示します。

**書き込む前に**: 書き込むと、ほかの OS のファームウェアは消えます。フラッシュの末尾 8 KB（KV。ほかの OS のファームウェアと共用）は
書き換えません。

## コンソール

USB の CDC ACM ポートがコンソールです。端末を開くとプロンプト `contiki:~$ ` が出ます。いま使えるコマンドは次の 3 つです。
行の編集は Backspace と Ctrl-C（行を捨てる）だけです。

| コマンド | 内容 |
|---|---|
| `bootsel` | USB のブートローダー（`RPI-RP2` ドライブ）で再起動する |
| `reboot` | 再起動する |
| `version` | Contiki-NG、Pico SDK、GCC のバージョンを表示する |

ほかの OS のファームウェアのコマンド（`help`、`kv`、`imu`、`wifi` など）は、まだありません。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `app/usb-console/` | アプリ: ビルド（`CMakeLists.txt`）、Contiki-NG のアプリの設定（`project-conf.h`）、コンソールのプロセスとコマンド（`src/`） |
| `platform/` | Pico SDK の上の RP2040 で Contiki-NG を動かす部分: カーネルのビルド（`contiki_ng.cmake`）、設定（`contiki-conf.h`）、起動の段階とアイドル、時計、rtimer、割り込みの停止、watchdog |
| `contiki-ng.cmake` | Contiki-NG の取得（バージョンとハッシュ） |
| `tests/` | ホストテストと、Pico SDK の偽物 |
| `script/` | `setup.sh`、`build.sh`、`flash.sh`、`format.sh`、`host_tests.sh` |
