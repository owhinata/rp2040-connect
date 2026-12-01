# Embassy 版（Rust）

[English](README.md) | 日本語

Arduino Nano RP2040 Connect 向けに、同じファームウェアを Rust で書き直し、Embassy（embassy-rs。Rust の async のタスクを
動かす実行器と RP2040 のドライバー群）の上でビルドする環境です。4 つの OS のファームウェアと同じく、LSM6DSOX の RAW データを
6667 Hz で取得し、Wi-Fi 経由の MQTT で PC へ送ります。`common/` の C は使わず、コマンドの構文と出力、定数、KV の形式は 4 つの OS の
ファームウェアと同じです。

| 項目 | 内容 |
|---|---|
| Rust | 1.100.1（`embassy/rust-toolchain.toml` で固定）、target `thumbv6m-none-eabi` |
| Embassy | embassy-executor 0.10.0、embassy-rp 0.10.0、embassy-time 0.5.1、embassy-sync 0.8.0、embassy-usb 0.6.0（`embassy/Cargo.lock` で固定） |

## 必要なもの

- Linux の PC（x86_64）。sudo は要りません。
- rustup。`embassy/` の下では `rust-toolchain.toml` のツールチェーン（1.100.1、target `thumbv6m-none-eabi`、`rustfmt`・`clippy` など）を使います。
  入っていなければ、次で入れます。

  ```bash
  rustup toolchain install 1.100.1 --profile minimal --target thumbv6m-none-eabi --component rustfmt --component clippy
  ```

- 最初のビルドでは、crates.io からクレートのソースを取得します（ネットワークが必要です）。
- ホストテストには、ホストの C コンパイラー（`cc`。32 ビットのプログラムもビルドするので、Ubuntu では `gcc-multilib`）と `cmake` を使います。
- Pico SDK、Arm GNU Toolchain、picotool は使いません。ELF から UF2 への変換は、ワークスペースの中のホスト用の道具（`embassy/tools/elf2uf2`）です。

## ビルド

```bash
embassy/script/build.sh [--clean] [-j N] [-v]
```

どこから実行してもかまいません。結果は `embassy/build/usb-console/usb-console.uf2`（と `.elf`）です。cargo の出力は
`embassy/build/target` にあり、`--clean` は `embassy/build` を消してから始めます。どちらも Git の管理外です。

リンクのあとに、`embassy/tools/ram-check` がイメージを検査します（よく通るコードが RAM にあること、RAM の残り、スタックの見積もり、
boot2、KV の領域）。どれかに反すると、UF2 を作らずにビルドが失敗します。最後に text・data・bss と UF2 の大きさを表示します。
ビルドのオプションはありません。

## ホストテスト

```bash
embassy/script/host_tests.sh
```

各クレートのテストと、同じ入力を `common/` の C と Rust に与えて結果を比べるテスト（以下「差分テスト」）を、PC 上で走らせます。
ボードは要りません。C はホストの C コンパイラーでビルドします。最初に、ST の LSM6DSO のレジスタードライバーを `cmake -P` で取得します
（4 つの OS のホストテストと同じ場所）。項目は [`design/embassy-port-ja.md`](../design/embassy-port-ja.md#ホストテスト) にあります。

ソースの整形は `embassy/script/format.sh` です。`--check` は整形の検査に加えて、ファームウェアとホスト用のクレートに clippy を
`-D warnings` で走らせます。

## 書き込み

```bash
embassy/script/flash.sh [--build] [--wait 秒] [--dry-run] [UF2]
```

ほかの OS と共通の `script/flash_uf2.sh` を `--target embassy` で呼びます（`script/flash_uf2.sh --target embassy` と同じです）。
`RPI-RP2` ドライブがあれば UF2 をコピーし、無ければ、動いているファームウェア（4 つの OS のファームウェアと Embassy 版のどれでも）の
USB のシェルに `bootsel` を送ってドライブを待ちます（コンソールを別のプログラムで開いているときは送りません）。コピーのあと、
USB コンソールのパスを表示します。

BOOTSEL への入り方:

- このファームウェアが動いているとき: `bootsel` コマンド。または、USB のポートを 1200 bps で開く（Pico SDK の上の OS のファームウェアと同じ）。
- ほかの OS のファームウェアが動いているとき: そのシェルの `bootsel`（`flash.sh` が自動で送ります）。シェルが応答しなければ、RESET を素早く 2 回押します。

**書き込む前に**: 書き込むと、ほかの OS のファームウェアは消えます。フラッシュの末尾 8 KB（KV）は書き換えません。

## コンソール

USB の CDC ACM ポートがコンソールです。`/dev/serial/by-id/usb-Raspberry_Pi_Embassy_USB_Console_<シリアル番号>` として現れます
（シリアル番号はフラッシュの固有 ID で、`id` の表示と同じ）。端末を開くとプロンプト `embassy:~$ ` が出ます。前回の実行が異常停止で
終わっていれば、その前に記録を表示します。

コマンドは [FreeRTOS 版](../freertos/README_ja.md)と同じ 23 個で、構文と出力も同じです。違うものは「FreeRTOS 版との違い」の列に書きます。

| コマンド | 内容 | FreeRTOS 版との違い |
|---|---|---|
| `help` | コマンドの一覧 | |
| `version` | 実行器、embassy-rp、コンパイラーのバージョン | `Embassy executor <ver>, embassy-rp <ver>, rustc <ver>` |
| `id` | ボードの固有 ID（16 桁の 16 進数） | |
| `uptime` | 起動からの時間と tick の数 | tick は embassy-time の 1/1000000 s |
| `date` | 日付と時刻（UTC） | |
| `sleep <ms>` | ms ミリ秒眠る | |
| `devmem <address> [<width> [<value>]]` | メモリーの読み書き | |
| `ps` | タスクの一覧（状態、実行器の段、前回の `ps` からの CPU 時間の割合）と CPU 負荷 | スレッドではなくタスク。PRIO は実行器の段（2 上、1 中、0 通常。出力の説明の行では、通常の実行器を CPU の Thread mode の名前で `0 thread mode` と書く）。タスクごとのスタックは無く（`-`）、1 つのスタックの空きを `(stack)` の行に出す。何も動いていない時間は `IDLE` の行 |
| `free` | RAM の使い方 | ヒープが無いので、静的な領域の内訳、残り、スタックの確保と最大の使用量 |
| `fault` | 前回の実行を止めた異常停止の記録 | 記録するのは HardFault と panic |
| `dmesg` | RAM ログ（4 KB。再起動をまたいで残る） | |
| `kv set`・`sethex`・`get`・`delete`、`kv wipe confirm` | KV の読み書き、領域全体（Wi-Fi の資格情報も）の消去 | |
| `imu start`・`stop`・`status`、`imu cal [reload\|zero]` | IMU の取得と送信、校正値 | |
| `ntp status` | 時刻同期の状態 | |
| `wifi connect`・`disconnect`・`scan`・`status` | Wi-Fi の接続・切断・スキャン・状態 | |
| `wifi cred add`・`delete`・`list`・`auto_connect` | 保存する資格情報。`list` はパスフレーズも表示する | |
| `ifconfig` | MAC アドレス、接続の状態、IP アドレス、ゲートウェイ、マスク | |
| `nina version`、`nina passthrough confirm` | NINA-W102 のファームウェアのバージョンと機能、中継モードでの再起動 | |
| `zperf tcp upload`・`download`・`download stop` | TCP の速度測定（PC 側は `iperf3`） | |
| `sensor get`・`attr_set`・`attr_get`・`stream` | センサーの値・属性・ストリーム（デバイス名は `lsm6dsox@6a`） | |
| `i2c ...`、`i2c_dma mode`・`stats` | I2C0 の読み書きと速さ、DMA 読み出しの切り替えと回数 | |
| `reboot` | 再起動 | |
| `bootsel` | BOOTSEL（`RPI-RP2` ドライブ）で再起動 | |

- 行の編集、Tab 補完、履歴、Ctrl-C は FreeRTOS 版と同じです。
- 異常停止（HardFault、panic）が起こると、記録を残して自動で再起動します。記録は、次に端末を開いたときの表示、`fault`、`dmesg` で見られます。
  `devmem` で存在しないアドレスを読むと異常停止します（例: `devmem 30000000`）。
- KV はフラッシュの末尾 8 KB にあり、場所と形式は 4 つの OS のファームウェアと同じです。別の OS のファームウェアに書き換えても残ります。
  退避と書き戻しはルートの `script/kv_transfer.py`（`backup --usb`、`restore --usb`）です。
- `wifi cred list` はパスフレーズを表示します。
- `imu start`、時刻同期、起動の約 4 秒後の自動接続、`sensor` の使い方は FreeRTOS 版と同じです（[FreeRTOS 版の README](../freertos/README_ja.md) の「コンソール」の注意）。
- Telnet（ポート 23）でも同じシェルが使えます。同時に 1 接続で、認証と暗号化はありません。接続しただけでは何も出ず（Enter でプロンプト）、
  エコーと行の編集はクライアント側です。
- NINA のファームウェアの読み書き: `nina passthrough confirm` で再起動すると、同じ名前の USB のポートが NINA の UART に繋がります。PC の
  `esptool` の使い方はルートの [`README_ja.md`](../README_ja.md) の「NINA のファームウェアの読み書き」と同じで、ポートを 300 bps にして閉じると
  通常の起動に戻ります。Embassy 版での `esptool` の読み書きは未確認です。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `app/usb-console/` | ファームウェア: `src/`（起動、実行器と割り込み、アイドル、コンソール、コマンド、各サービス）、リンカースクリプト（`memory.x`、RAM に置くコードの一覧 `ram_code.x`）、リンクのあとの検査のよく通る経路の記述（`hot_path.txt`） |
| `crates/` | ライブラリー（ドライバー、シェル、KV、RAM ログ、IMU のサービスの計算など）。`common/` の部品に対応し、ホストでもテストする |
| `tools/` | ホスト用の道具（`elf2uf2`、`ram-check`）と、`common/` の C と比べる差分テストのクレート（`*-ref`） |
| `script/` | `build.sh`、`flash.sh`、`host_tests.sh`、`format.sh` |

内部の説明（実行器と割り込みの優先度、自分で書いたドライバー、RAM に置くコード、4 つの OS のファームウェアとの違い）は
[`design/embassy-port-ja.md`](../design/embassy-port-ja.md) にあります。
