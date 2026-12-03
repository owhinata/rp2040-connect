# Zephyr 版のポートの内部

[English](zephyr-port.md) | 日本語

このリポジトリーのファームウェアは、同じ機能を Zephyr・NuttX・Pico SDK + FreeRTOS・Pico SDK + ThreadX の 4 つの OS の上で
それぞれビルドしたもので、それぞれを Zephyr 版・NuttX 版・FreeRTOS 版・ThreadX 版と呼びます。この文書は Zephyr 版
（`zephyr/app/usb-console`）のポートの内部、つまり 4 つの OS で共有するソース（`common/`）の外で Zephyr 版だけが持つものの説明です。
共有のドライバーの中身はそれぞれのドライバーの説明にあり、ここには書きません。使い方はルートの [README](../README_ja.md)、
4 つの OS のファームウェアが共有するソースと OS の境界は[設計書](imu-raw-mqtt-design-ja.md)の §9 と
[OS の境界](os-boundary-ja.md)にあります。

## ドライバー

`zephyr/app/usb-console` は、Zephyr のドライバーの一部を Zephyr のツリーへのローカルのパッチで変えて使います。IMU の FIFO を
高いレートで読み出すための変更と、NuttX 版・FreeRTOS 版・ThreadX 版と共有する LSM6DSOX と NINA-W102 のドライバーがあります。

| ドライバー | 内容 | 元 | 説明 |
|---|---|---|---|
| LSM6DSO（`lsm6dso`） | FIFO ストリーム、校正値を使う変換、静止時の角速度のバイアス | `common/drivers/lsm6dso/`（Zephyr の `drivers/sensor/st/lsm6dso` の代わり） | [LSM6DSO のドライバー](../common/drivers/lsm6dso/README_ja.md) |
| sensor シェル（`drivers/sensor/sensor_shell.c`） | 修正と LSM6DSO の FIFO の属性 | Zephyr v4.5.0 に `zephyr/0006-sensor-shell-fifo-attributes.patch`（`attr_set` の値は `0021` も） | [LSM6DSO のドライバー](../common/drivers/lsm6dso/README_ja.md) |
| DesignWare I²C（`drivers/i2c/i2c_dw.c`） | RP2040 の FIFO の段数、I2C0 の DMA 読み出し | Zephyr v4.5.0 に `zephyr/0003-i2c-dw-rp2040-fifo-and-dma.patch`（`i2c` コマンドは `0004`・`0024`） | [DesignWare I2C のコア](../common/drivers/i2c_dw/README_ja.md) |
| NINA-W102（`nina`） | SPI 経由の Wi-Fi とソケット | `common/drivers/nina/` | [NINA-W102 のドライバー](../common/drivers/nina/README_ja.md) |
| PL022 SPI（`drivers/spi/spi_pl022.c`） | DMA のモードのしきい値（NINA の SPI1 のため） | Zephyr v4.5.0 に `zephyr/0007-spi-pl022-dma-min-len.patch` | 下の「PL022 の SPI の DMA のモード」 |

Zephyr v4.5.0 はコミット `41d10b59730406bbab4ca9f1fbbe9e96aafb4966` です。各パッチは、そのドライバーに要るものを
すべて Zephyr のツリーの中に持ちます（下の「Zephyr へのローカルのパッチ」）。アプリの `CMakeLists.txt` はパッチを当てた
ドライバーのライブラリーにソースもインクルードパスも足しません。

Zephyr の API で書いたもの（シェル、ソケット、カーネル）は Zephyr のものをそのまま使うので、Zephyr 版は互換層
（ほかの OS の上で Zephyr の API を提供する層。`common/compat/`）を使いません。使うのは、そのうち OS に依存しない RAM ログだけです（下の「RAM ログ」）。

## アプリのディレクトリー

| ファイル | 内容 |
|---|---|
| `CMakeLists.txt` | 部品の Zephyr のモジュールを `ZEPHYR_EXTRA_MODULES` に並べ（下の「部品の Zephyr のモジュール」）、`src/main.c` をビルドし、ソースを足すだけの部品（RAM ログの `common/compat/port/zephyr/log_ram.cmake`。下の「RAM ログ」。KV のストアの `common/services/kv/port/zephyr/kv_store.cmake`。シェルのコマンドの `common/shell/<コマンド>/port/zephyr/*.cmake`: `i2c_dma`・`dmesg`・`nina`・`kv`）と `ram_code.cmake` を読む |
| `prj.conf` | 構成（1 つだけ）。パッチの記号（`CONFIG_RP2040_ROM_MEM_OPS`・`CONFIG_I2C_DW_RP2040_DMA`・`CONFIG_SPI_PL022_DMA_MIN_LEN`）、`CONFIG_CODE_DATA_RELOCATION`、`CONFIG_LSM6DSO=n` と `CONFIG_LSM6DSO_LOCAL=y`、`CONFIG_USBD_CDC_ACM_WORKQUEUE`（下の「CDC ACM の専用のワークキュー」）、`CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP`（下の「RAM ログ」） |
| `app.overlay` | devicetree の追加（下の「devicetree」） |
| `ram_code.cmake`・`ram_code_check.py` | RAM に置くコードの一覧と、リンクのあとの検査（下の「RAM に置くコード」） |
| `src/main.c` | 入口の `main()`（共有の起動 `common/app/app_main.c` の `app_main()` を呼ぶ）、`kernel ps`、`bootsel` |
| `tests/` | Zephyr 版だけのホストテストの偽物とテスト（下の「テスト」） |

アプリは自分の `Kconfig` を持ちません。オプションはどれも部品のモジュールのものです。

### 部品の Zephyr のモジュール

Zephyr 版がリンクする `common/` の部品のうち、自分のオプションか devicetree binding を持つものは、部品の隣の Zephyr のモジュール
（部品の `port/zephyr/` の `zephyr/module.yml`・`CMakeLists.txt`・`Kconfig`）です。Zephyr は各モジュールの `Kconfig` をそのモジュールの
メニューの中で読み、`CMakeLists.txt` を別のライブラリーとしてビルドし、Zephyr のライブラリーと同じく丸ごとリンクします。アプリはディレクトリーを
並べるだけです。

| モジュール（ライブラリー） | ディレクトリー | ソース | オプション |
|---|---|---|---|
| `rp2040`（`rp2040_divider`） | `common/chip/rp2040/port/zephyr/` | hal_rpi_pico の `divider_hardware.S` とリンクの `--wrap`（下の「除算器」） | `CONFIG_RP2040_PICO_DIVIDER` |
| `wifi_nina_local`（`wifi_nina_local`） | `common/drivers/nina/port/zephyr/` | NINA のコアと Zephyr 向けのグルーコード（コアを Zephyr の API につなぐ部分）、中継モード。devicetree binding の `arduino,nina-spi`（`dts/bindings/`。`module.yml` の `dts_root`） | `CONFIG_WIFI_NINA_LOCAL`・`CONFIG_NINA_TCP_MAX_IO`・`CONFIG_NINA_SEND_RETRY_MS`・`CONFIG_NINA_PASSTHROUGH` |
| `lsm6dso_local`（`lsm6dso_local`） | `common/drivers/lsm6dso/port/zephyr/` | LSM6DSO のコアと Zephyr 向けのグルーコード（[LSM6DSO のドライバー](../common/drivers/lsm6dso/README_ja.md)） | `CONFIG_LSM6DSO_LOCAL` |
| `usb_console_app`（`usb_console_app`。アプリ `usb-console` から取った名前。Zephyr 自身のアプリのライブラリーが `app`） | `common/app/port/zephyr/` | `common/app/` のアプリの起動（`app_main.c`）と、アプリが持つサービスのオプション（KV のストア、IMU の取得サービス、時刻同期、Wi-Fi のプロファイルとそのコマンドは下の cmake のファイルで、オプションはここ） | `CONFIG_KV_STORE`・`CONFIG_APP_IMU`・`CONFIG_TIME_SYNC`・`CONFIG_WIFI_PROFILE`・`CONFIG_NINA_NTP_SERVER`・`CONFIG_NINA_NTP_PORT`・`CONFIG_NINA_NTP_INTERVAL_MS` |

アプリにソースを足すだけの部品は、アプリが読む cmake のファイルです: `common/compat/port/zephyr/log_ram.cmake`、KV のストアの
`common/services/kv/port/zephyr/kv_store.cmake`（Zephyr の settings の上の `common/services/kv/kv_store.c` と、`kv_store_wipe()` の
`kv_store_wipe.c`。`CONFIG_KV_STORE` のとき。`kv_store_wipe.c` は settings の区画を NVS のバックエンドと同じ式で選んで flash map で消し、
Zephyr の内部の settings の非公開のヘッダー `subsys/settings/src/settings_priv.h` のロック（`settings_lock_take()`・`_release()`）と
`settings_init.c` の `settings_subsys_initialized` を使って settings を始め直す。Zephyr を新しいバージョンにするときは、これらの名前と意味、
`settings_subsys_init()` をもう一度呼べること（`settings_init()` が一覧を空にし、NVS をマウントし直す）を確かめる）、IMU の取得サービスの `common/services/imu/port/zephyr/imu.cmake`（`imu_stream.c`、バッチ、校正、
Zephyr の MQTT ライブラリーの上の MQTT の送信。`CONFIG_APP_IMU` のとき）、時刻同期の `common/services/time_sync/port/zephyr/time_sync.cmake`（`time_sync.c` と推定の
`internal/time_offset.c`。`CONFIG_TIME_SYNC` のとき）、Wi-Fi のプロファイルの `common/services/wifi_profile/port/zephyr/wifi_profile.cmake`
（`wifi_profile.c`。`CONFIG_WIFI_PROFILE` のとき。Zephyr 版の `wifi_profile_os.h` もそこ）と、シェルのコマンドのビルドの定義（それぞれ `common/shell` のコマンドのディレクトリーの `port/zephyr/`）の `i2c_dma/port/zephyr/i2c_dma_shell.cmake`（`i2c_dma` コマンド。
`CONFIG_I2C_DW_RP2040_DMA` と `CONFIG_SHELL` のとき）、`dmesg/port/zephyr/dmesg_shell.cmake`（`dmesg`。RAM ログと同じ `-iquote` のディレクトリー）、
`nina/port/zephyr/nina_shell.cmake`（`nina version`・`nina passthrough`。`CONFIG_WIFI_NINA_LOCAL` と `CONFIG_SHELL` のとき。NINA のドライバーの
`include/` の上）、`kv/port/zephyr/kv_shell.cmake`（`kv set`・`sethex`・`get`・`delete`・`wipe`。`CONFIG_KV_STORE` と `CONFIG_SHELL` のとき。KV のストアの
`include/` の上）、`imu/port/zephyr/imu_shell.cmake`（`imu start`・`stop`・`status`・`cal`。
`CONFIG_APP_IMU` と `CONFIG_SHELL` のとき。サービスの `include/` の上）、`ntp/port/zephyr/ntp_shell.cmake`（`ntp status`。`CONFIG_TIME_SYNC` と
`CONFIG_SHELL` のとき。時刻同期の `include/` の上）。`common/shell` のほかのコマンド（`wifi`・`zperf`・カーネルのコマンド・`ifconfig`・`sensor`・`i2c`）は
ほかの OS のファームウェアだけがビルドし、Zephyr 版は Zephyr 自身のもの（パッチを当てたツリーの `sensor_shell.c`・`i2c_shell.c` は同じファイル）を使います。各ライブラリーの include パスは、そのソースが
読むものだけです。NINA のソケットのソースと `nina_net.c` には `port/zephyr/posix/` も、ソケットのソースには `NINA_OS_DNS_OFFLOAD` も付きます。
`main.c` は `common/app/app_main.h` と NINA のドライバーの `include/` の `nina_passthrough.h` を読むので、アプリが自分の include パスに足します。

モジュールの `SYS_INIT()` の関数は、同じレベル・同じ優先度の中ではリンクの順に走り、リンクはモジュールのライブラリーを Zephyr のものの後ろに
置きます。中継モードの `pt_check()`（`POST_KERNEL` の 0）はログと RTIO の同じ優先度の関数のあと、`pt_start()`（`POST_KERNEL` の 99）は
`sensor_decoders_init()` のあとです。どちらもそれらには依存しません。

### devicetree

`app.overlay` は次を足します。

- コンソールとシェルは USB の CDC ACM（`cdc_acm_uart0`、受信の FIFO 2048 バイト）です。
- `dma` を有効にします。
- I2C0 を起動時から 1 MHz にします（ボードのファイルは 100 kHz）。
- `spi1` の `dmas` に DMA のチャネル 10（TX）と 11（RX）（下の「PL022 の SPI の DMA のモード」）を入れます。
- LSM6DSOX のレンジ（加速度 8 g、角速度 2000 dps）を設定します。
- NINA-W102 のノードを `arduino,nina-spi`（NINA のグルーコードの binding）にします。
- フラッシュの最後の 2 つの消去単位（0xffe000 から 8 KiB）を KV の領域 `storage_partition` にし、イメージの領域から外します。

## PL022 の SPI の DMA のモード

NINA の SPI1 の PL022 のドライバーは DMA のモードで動かします（`prj.conf` の `CONFIG_SPI_PL022_DMA`、`app.overlay` の `spi1` の `dmas` で
チャネル 10 と 11）。ローカルのパッチ `zephyr/0007` の `CONFIG_SPI_PL022_DMA_MIN_LEN`（`prj.conf` で 64）より短い転送はポーリングの
経路を通ります（NuttX 版・FreeRTOS 版・ThreadX 版も同じ境目）。転送の流れ、バスのロック、DMA のエラーと時間切れの扱いは
[NINA-W102 のドライバー](../common/drivers/nina/README_ja.md)の「Zephyr」にあります。

## CDC ACM の専用のワークキュー

`prj.conf` の `CONFIG_USBD_CDC_ACM_WORKQUEUE=y` で、CDC ACM（USB のシェルの送信完了）をシステムのワークキューから専用の
ワークキューへ移しています。Zephyr 4.5.0 の zperf の iperf3 サーバーは、`zperf tcp download stop` で `srv_lock` を持ったまま
シェルに印字し、同じシステムのワークキューの `idle_work_handler()` が `srv_lock` を待つので、この設定が無いとシェル
（`shell_uart`）とシステムのワークキューが互いを待って止まります（どちらも優先度 -1 で pending）。

## RAM ログ

ログは 4 つの OS で共有する RAM ログに保存します。リングは `common/compat/log/log_ring.c`、その上の部分は
`common/compat/log/log_ram.c`、`dmesg` コマンドは `common/shell/dmesg/dmesg_shell.c`（ビルドは同じ `-iquote` のディレクトリーで
`common/shell/dmesg/port/zephyr/dmesg_shell.cmake`）です。Zephyr の部分は
`common/compat/port/zephyr/` にあり、そこの `log_ram.cmake` がビルドします。

| ファイル | 内容 |
|---|---|
| `log_ram_backend.c` | Zephyr のログのバックエンド（`LOG_BACKEND_DEFINE`。このビルドで唯一）。各メッセージを Zephyr の `log_output_msg_process()` が整形し（時刻、レベル、LF の改行。printk の文字列はそのまま、`CONFIG_LOG_PRINTK`）、`log_ram_store()` で保存する。init で時刻の時計（1 MHz）と Zephyr のカスタムのタイムスタンプを設定し、`log_ram_initialize()` を呼ぶ |
| `log_ram_os_impl.h` | RAM ログの OS の部分（`common/compat/port/log_ram_os.h`）: リングは `__noinit`、ロックは `irq_lock()`、時計はサイクルカウンターをマイクロ秒にしたもの、接続するものはなし |
| `app_log_os.h` | リングの大きさ 4096 バイト |
| `log_ram.cmake` | 3 つのソース。互換層のディレクトリーは `""` の include だけに使う（`-iquote`）。互換層の Zephyr のヘッダーの代わり（`common/compat/include/zephyr/`）が Zephyr のヘッダーを置き換えないようにするため |

時刻はほかの OS と同じ `[HH:MM:SS.uuuuuu]`（`log_ring_timestamp()`）で、`CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP` で
Zephyr の `[HH:MM:SS.mmm,uuu]` の代わりに log_output に渡します。この設定はビルドのすべての log_output に効きますが、
RAM ログのバックエンドが唯一なので（`CONFIG_SHELL_LOG_BACKEND=n`、`CONFIG_LOG_BACKEND_UART=n`）、時刻が出るのは `dmesg` だけです。

`log_ram.c` はほかの OS の `LOG_*()` マクロ（`app_log.h`）の関数も定義しますが、Zephyr 版の `LOG_*()` は Zephyr のもので、
これらの関数はどこからも呼ばれず、リンカーが外します。

異常停止のときは、Zephyr の `k_sys_fatal_error_handler()` が `LOG_PANIC()` を呼び、ログのコアが待っているメッセージと
それ以降のメッセージを、異常の起きたコンテキストでバックエンドを通して処理します。リングのロックは割り込みを止めるだけなので、
割り込まれたスレッドが何を持っていても報告は保存されます。そのあとボードは再起動し（`CONFIG_RESET_ON_FATAL_ERROR=y`）、
`.noinit` のリングは残ります。電源を切ると消えます。別の OS のファームウェアを書いたあとは、Zephyr 版のリングは読まれません。
ヘッダーは FreeRTOS 版・ThreadX 版の 4096 バイトのリングと同じですが、Zephyr のリンカーが別のアドレスに置くので（NuttX 版のリングは
8192 バイト）、起動時の検査で正しいヘッダーが見つからず、空にします。

## RAM に置くコード

フラッシュは RP2040 の 16 KiB の XIP キャッシュを通して実行され、センサーの 6667 Hz の経路と送信の経路のコードはそこに
収まりません。`app/usb-console/ram_code.cmake` に並べたソースのコード（`.text.*`。定数はフラッシュに残す）は RAM で動きます。

- ドライバーとアプリが待ち・通知に使うカーネルのオブジェクト（`kernel/sem.c`・`mutex.c`・`poll.c`・`work.c`・`timeout.c`・
  `queue.c`・`mem_slab.c`）、アトミック操作（`lib/os/atomic_c.c`。Cortex-M0+ では関数）、FIFO のバッファのメモリーブロックと
  そのビット配列、RTIO の実行器とワークキュー、センサーの時計、`gpio0` のドライバーと hal_rpi_pico の `hardware_gpio`
- I2C0（パッチ 0003 の DMA の部分を含む `drivers/i2c/i2c_dw.c`）と DMA のドライバー（`dma_rpi_pico.c`）
- LSM6DSOX のドライバー（コアの `lsm6dso.c`・`lsm6dso_stream.c`・`lsm6dso_fifo.c`・`lsm6dso_cal.c` と、グルーコードの
  `lsm6dso_sensor.c`・`lsm6dso_rtio.c`・`lsm6dso_rtio_stream.c`・`lsm6dso_os.c`）と stmemsc の I²C のグルーコード。設定にだけ使う
  ST の `lsm6dso_reg.c` とデコーダーは除く
- IMU のサービスのストリーム、バッチ、キュー、時刻付け（NTP のやり取りと校正は除く）
- 送信: `imu_raw_mqtt.c`・`imu_raw_packet.c` と Zephyr の MQTT のライブラリー、ソケットの振り分け（`sockets.c`・
  `socket_offload.c`、`zvfs` のファイル記述子の表と `poll()`）、NINA のソケット・プロトコル・待ちと Zephyr 向けのグルーコード
  （`nina_socket.c`・`nina_os.c`・`nina_bus.c`）、PL022 の SPI のドライバー

スケジューラー（`kernel/sched.c`）、スレッドの切り替え（`swap_helper.S`）、割り込みの入口と出口、SysTick のドライバー、
アイドルのループはフラッシュに残ります。ほかの OS のファームウェアの一覧も同じ役割を並べています
（`common/app/port/pico_sdk/ram_code.cmake`。この一覧が Zephyr のカーネルのオブジェクトを移すところで、互換層のカーネルの
部分を移します。[FreeRTOS 版のポート](freertos-port-ja.md)の「RAM に置くコード」）。配置を確かめるときは、送信中にキャッシュのカウンターをクリアし
（`devmem 0x1400000c 32 0`、`devmem 0x14000010 32 0`。飽和するので必ずクリアする）、15 秒ほどあとに読みます（当たりとアクセスの数）。

- **仕組み**: Zephyr のコードの再配置です。`CONFIG_CODE_DATA_RELOCATION`（`prj.conf`）と
  `zephyr_code_relocate(FILES ... LOCATION RAM_TEXT NOKEEP)`。その生成器（`scripts/build/gen_relocate_app.py`）が、
  オブジェクトの `.text.*` のセクションを出力セクション `.ram_text_reloc` に並べ、Cortex-M のリンカースクリプトはそれを
  フラッシュの `.text` より前に置きます（RAM の先頭。中身はフラッシュから読む）。`z_prep_c()` の `arch_data_copy()` が、
  割り込みの設定とカーネルの起動の前に `.data` と一緒にコピーします。その前に走るもの（`z_arm_reset`・`relocate_vector_table()`・
  `arch_bss_zero()`、`arch_early_memcpy()` によるコピー）は一覧にありません。`NOKEEP` なので、どこからも呼ばれない関数は
  これまでどおり捨てられます。パッチ 0008 は、生成器が NINA と LSM6DSO のモジュールのディレクトリーのソースの
  オブジェクト（ディレクトリーの名前を含まないライブラリー `wifi_nina_local`・`lsm6dso_local`）を見つけられるようにします。
  一覧はビルドのすべてのライブラリーについて 1 か所です。
- **費用**: RAM 57,936 バイト（`.ram_text_reloc`）。51 のオブジェクトのコード 56,172 バイトと、RAM からフラッシュへの長い分岐の中継 105 個
  （1 個 16 バイト）です。フラッシュの `.text` には RAM への中継が 130 個（うち 4 個はフラッシュの書き込みのルーチンへのもの）
  あります。RAM はイメージの後ろ（`_image_ram_end` から）の残りから取ります。そこは picolibc の `malloc()` の領域
  （`CONFIG_COMMON_LIBC_MALLOC_ARENA_SIZE=-1`）で、使うのは NINA の中継モードの 16 KiB のバッファだけです（中継モードの
  ときだけ確保。スタックとほかのバッファは静的）。残りは 63,928 バイトです。
- **検査**: 並べたソースが無ければ `ram_code.cmake` が構成の段階で止めます。リンクのあと、`ram_code_check.py`（ターゲット
  `ram_code_check`。`compile_commands.json`、オブジェクト、マップを読む）が、並べたオブジェクトのコードが RAM に無いか一部が
  フラッシュにあるとき（ビルドされなくなったソースや、生成器が見つけられなかったソース）、並べていないオブジェクトのコードが
  RAM にあるとき、RAM の残りが 18,432 バイト（中継モードのバッファ 16 KiB + `malloc()` の分 2 KiB）より少ないときにビルドを止めます。
  通ったときは RAM にあるものの大きさを表示します。
- **フラッシュに残るもの**: ベクターテーブルと割り込みの入口 `_isr_wrapper`（ソフトウェアの割り込みの表を通して RAM の
  ハンドラー `i2c_dw_isr()`・`dma_rpi_pico_isr()`・`gpio_rpi_isr()` を呼ぶ）、起動のコード、KV のフラッシュの部分（フラッシュの
  書き込みと消去は hal_rpi_pico の `.time_critical` の関数で、`.data` にある。XIP が止まっている間は割り込みを止めて
  それだけが動く）、NINA の中継の UART の割り込み、異常停止の経路（`fault.c`、カーネルの `fatal.c`、ログのコア）です。
  異常停止の経路は移したコードを呼びます: アトミック操作はいつも、`k_sem_give()`・`k_sem_take()`・タイムアウト・`k_work` は
  ログのコアが要るときに。

## Zephyr へのローカルのパッチ

Zephyr 本体とモジュールの一部の変更は、Zephyr の `west patch` のローカルのパッチにしています。パッチの一覧は
`zephyr/manifest/zephyr/patches.yml`、ファイルは `zephyr/manifest/zephyr/patches/<モジュール>/` です。

| パッチ | 対象 | 内容 |
|---|---|---|
| `hal_rpi_pico/0001-boot2-at25sf128a-clkdiv-2.patch` | hal_rpi_pico | ボードの boot2（`boot2_at25sf128a.S`）のフラッシュのクロックを clk_sys の 1/4（31.25 MHz）から 1/2（62.5 MHz）に。hal_rpi_pico には値を渡す口が無いので既定値を変える |
| `zephyr/0001-arm-cortex-m-rp2040-divider-save.patch` | zephyr | `CONFIG_ARM_RP2040_DIVIDER_SAVE`: スレッドの切り替え（PendSV、`swap_helper.S`）で SIO の除算器を退避・復元する |
| `zephyr/0002-soc-rp2040-rom-mem-ops.patch` | zephyr | `CONFIG_RP2040_ROM_MEM_OPS`: `memcpy`・`memset` をブート ROM のルーチンにする |
| `zephyr/0003-i2c-dw-rp2040-fifo-and-dma.patch` | zephyr | DesignWare I²C ドライバー（`drivers/i2c/i2c_dw.c`）: RP2040 の FIFO の深さと RX のしきい値、`CONFIG_I2C_DW_RP2040_DMA` の I²C0 の DMA 読み出し（[DesignWare I2C のコア](../common/drivers/i2c_dw/README_ja.md)）。定数は新しいファイル `drivers/i2c/i2c_dw_rp2040.h` に、DMA の塊と読み出しのコマンド語は `i2c_dw_rp2040_dma_priv.h` に、`i2c_dma` コマンドの関数の宣言は `include/zephyr/drivers/i2c/i2c_dw_rp2040_dma.h` に置き、上流のファイルに入るのは 20 か所（`i2c_dw.c` 18、`i2c_dw.h` 1、`Kconfig.dw` 1）。どのコントローラーでも、0 バイトのメッセージを断り（`-ENOTSUP`）、`i2c_recover_bus()` はラッパーのコールバックが無ければ `-ENOTSUP` を返す。RP2040 のコントローラーは、ドライバーが転送を abort したあとと SCL か SDA が固まったあと、次の転送の前にリセットし、ピンでバスをクリアする。`i2c_recover_bus()` はそれをすぐに行う |
| `zephyr/0004-i2c-shell-scan-read-probe.patch` | zephyr | シェルの `i2c scan`（`drivers/i2c/i2c_shell.c`）: 確かめの書き込み（0 バイト）が `-ENOTSUP` を返したら、どこも `--` で「0 devices found」とする代わりに、そのアドレスと残りを 1 バイトの読み出しで確かめ、表のあとにそのことを 1 行表示する。確かめのエラーはどれも `--` |
| `zephyr/0006-sensor-shell-fifo-attributes.patch` | zephyr | sensor シェル（`drivers/sensor/sensor_shell.c`）: LSM6DSO の FIFO の属性と修正（[LSM6DSO のドライバー](../common/drivers/lsm6dso/README_ja.md)）、`drivers/sensor/sensor_shell_os.h`。`common/drivers/lsm6dso/` の LSM6DSO のドライバー（その `<zephyr/drivers/sensor/lsm6dso.h>`）が要る |
| `zephyr/0007-spi-pl022-dma-min-len.patch` | zephyr | PL022 の SPI のドライバー（`drivers/spi/spi_pl022.c`・`Kconfig.pl022`）: `CONFIG_SPI_PL022_DMA_MIN_LEN`（既定 0 で上流と同じ）。DMA のモードで、そのバイト数より短い転送はポーリングの経路を通る（0 バイトの転送はコンテキストのロックを取って何も送らない）。DMA の転送のあとは SSPDMACR の要求を戻し、失敗か時間切れの転送のあとはそのチャネルを止める（「PL022 の SPI の DMA のモード」） |
| `zephyr/0008-code-relocation-module-objects.patch` | zephyr | コードの再配置の生成器（`scripts/build/gen_relocate_app.py`）: ソースのオブジェクトを探す 2 つの方法で見つからないとき、その名前のオブジェクトがほかに無ければそれを使う。名前がディレクトリーの名前を含まないライブラリー（NINA と LSM6DSO のモジュールの `wifi_nina_local`・`lsm6dso_local`）は、そのディレクトリーのソースのオブジェクトを `<ライブラリー>.dir/<名前>.obj` とするので、このパッチが無いと見つからず、そのソースは何も表示されずにフラッシュに残る（「RAM に置くコード」） |
| `zephyr/0009-wifi-credentials-entry-checks.patch` | zephyr | 保存した Wi-Fi の資格情報（`subsys/net/lib/wifi_credentials/`）: SSID のキャッシュを読み込むとき、キーの番号が負の項目と SSID が 32 バイトより長い項目を（ログに書いて）飛ばす（キャッシュの外に書くため）。読み出した長さが配列より大きい項目を壊れたものとして断り（`-EPROTO`）、呼び出し側のバッファーより長いパスワードを `-ENOBUFS` で断る。`common/compat` のコピーも同じ検査をする |
| `zephyr/0010-zperf-iperf3-client-timeouts.patch` | zephyr | zperf の iperf3 のクライアント（`subsys/net/lib/zperf/zperf_iperf3_client.c`）: 試験の時間が過ぎたときに送っている途中の TCP のブロックは送り終えずに打ち切る（送ったバイトは数え、ブロックは数えない）。ソケットの層が諦めた送信（`EAGAIN`。NINA では 10 秒進まないとき）は試験を `-ETIMEDOUT` で終える。制御の接続のサーバーからのメッセージは、部分的に読むたびに時間切れを数え直す代わりに、メッセージ全体が 10 秒以内に届くことを求める。`common/compat/zperf_iperf3.c` も同じ |
| `zephyr/0011-zvfs-sockets-lock-before-lookup.patch` | zephyr | fd の表とソケットの層（`lib/os/zvfs/zvfs_fdtable.c`・`zvfs_poll.c`・`include/zephyr/sys/fdtable.h`・`subsys/net/lib/sockets/sockets.c`）: 呼び出し（ソケットの呼び出し、`shutdown`・`fcntl`・`ioctl`・`poll`・`close`）は fd のロックを取ってから fd を引き（`zvfs_lock_fd_obj_and_vtable()`）、ほかのスレッドの close に先を越された呼び出しは、同じ番号とオブジェクトを新しいソケットが取っていても `EBADF` になる（各項目が開いた回数を数える）。close はロックを持ったまま項目を解放する。項目のロックと条件変数は、確保のたびではなく `PRE_KERNEL_1` で一度だけ初期化する。`common/compat/net_offload` のコピーは同じ文（`zephyr_copies` が確かめる） |
| `zephyr/0012-settings-nvs-name-id-range.patch` | zephyr | NVS の上の settings（`subsys/settings/src/settings_nvs.c`）: 保存された「使っている最大の名前の ID」が 2 バイトでない・名前の ID の範囲に無いときは使わず（全部の名前の ID を読む）、読み込みはカウンターをループのあとで 1 回だけ書く |
| `zephyr/0013-getopt-wifi-unknown-option-name-only.patch` | zephyr | 知らない長いオプションを、`=` のあとの値を除いた名前で示す: `sys_getopt_long()` のログ（`lib/utils/getopt/getopt_long.c`）と、`wifi connect`・`wifi scan`（`subsys/net/l2/wifi/wifi_shell.c`。`wifi scan` は長いオプションの表の番号で選んだ語を表示していた）・`wifi cred add`（`subsys/net/lib/wifi_credentials/wifi_credentials_shell.c`）の「Invalid option」。綴りを誤ったオプションのあとに打った値がログと端末に残らない。`common/compat/lib/utils/getopt/getopt_long.c` と `common/shell/wifi/wifi_credentials_shell.c` はパッチを当てたファイル（`zephyr_wifi_shell_patched` が確かめる） |
| `zephyr/0014-wifi-credentials-shell-field-lengths.patch` | zephyr | `wifi cred add`（`wifi_credentials_shell.c`）: 匿名の ID（`-a`）と鍵のパスワード（`-K`）の長さを、Wi-Fi の管理の API の上限（64、128）ではなく保存する項目の 16 バイトの配列で確かめる（上限のままだと後ろの欄、PSK まで書いていた）。オプションとヘルプにある `-t/--timeout` で項目の timeout（秒。0〜`INT32_MAX`。それ以外は「Invalid timeout」と `-EINVAL`）を設定する |
| `zephyr/0015-wifi-shell-printable-ssid.patch` | zephyr | SSID を文字として表示する: 表示できる ASCII（0x20〜0x7e）はそのまま、`\` とほかのバイトは `\xNN`。`wifi scan`・`wifi status`・`wifi ap status`（`wifi_shell.c`。SSID の長さで表示するので NUL も見える）と `wifi cred list`・`wifi cred delete`（`wifi_credentials_shell.c`）。近くのアクセスポイントの SSID が端末に制御のシーケンスを送れない。スキャンの表は、表示できる文字の SSID なら 32 桁のまま。`common/shell/wifi/wifi_shell.c` も同じ関数を持つ |
| `zephyr/0016-zperf-iperf3-server-listen-failure.patch` | zephyr | zperf の iperf3 のサーバー（`subsys/net/lib/zperf/zperf_iperf3_server.c`）: 最後の待ち受けのソケットが失敗したらサーバーを止める（テストを終え、`enabled` を消す）。次の `zperf tcp download` が新しいソケットを開く |
| `zephyr/0017-zperf-shell-attached-option-values.patch` | zephyr | `zperf ... upload`・`upload2`（`subsys/net/lib/zperf/zperf_shell.c`）: オプションが実際に使ったワードの数を数えるので、値を付けた形（`-S5`）でも位置引数がずれない |
| `zephyr/0018-sensor-shell-stream-running-request.patch` | zephyr | `sensor stream`（`drivers/sensor/sensor_shell_stream.c`）: 既存のストリームの確認から提出までを 1 つのコマンドだけが行うので、保存された handle とセッションは動いている要求のもの。ストリームが動いている間（handle が確保されたままの submission を指す間）の `on` は、動いているストリームに触れず `A stream is already running`（`-EBUSY`）で失敗する。`off` のあとと、エラーでストリームが終わったあとの `on` は始まる |
| `zephyr/0019-shell-telnet-sensor-stream-client.patch` | zephyr | Telnet のシェルから始めたストリームは、そのクライアントが去ると止まる: Telnet のバックエンドがクライアントを数え（`shell_telnet_terminal()`）、ストリームの処理が完了のたびに番号を比べる |
| `zephyr/0020-sensor-shell-stream-on-argument-count.patch` | zephyr | トリガーと操作の無い `sensor stream <デバイス> on` は、最後のワードのあとのヌルポインターをトリガーの名前と比べずに、`Wrong number of arguments (3)`（`-EINVAL`）で失敗する。`common/compat/sensor_shell_stream.c` も同じ |
| `zephyr/0021-sensor-shell-value-range.patch` | zephyr | `sensor attr_set` の値（`drivers/sensor/sensor_shell.c` の `parse_sensor_value()`）: 整数部が 32 ビットの `long` の範囲の外（`strtol()` の `ERANGE`）なら、`LONG_MAX`・`LONG_MIN` とせずに無効（`Sensor value '...' invalid`）にする |
| `zephyr/0022-shell-completion-insert-fit.patch` | zephyr | Tab 補完（`subsys/shell/shell.c`・`shell_ops.[ch]`）: 候補が 1 つでその名前の残りがコマンドのバッファーに入らないときは、残りもそのあとの空白も入れない。シェルのエンジンの行の編集（`common/compat/shell_engine/cli.c`）も同じ |
| `zephyr/0023-wifi-shell-passphrase-warning-last-type.patch` | zephyr | `wifi connect`（`wifi_shell.c`）と `wifi cred add`（`wifi_credentials_shell.c`）は、オプションを読み終えたときの種類で `Passphrase provided without security configuration` を出すかを決める（`-k 1 -k 0` でも出る）。`common/shell/wifi/wifi_shell.c` も同じ |
| `zephyr/0024-i2c-shell-read-count-check.patch` | zephyr | `i2c read` と `i2c direct_read`（`drivers/i2c/i2c_shell.c`。0004 のあと）は、バイト数が 1 より小さいときと数でないときに断る（`Invalid number of bytes: <バイト数>`、`-EINVAL`）。負の数の `uint8_t` の長さを 64 バイトのバッファーに読むことはない。`common/shell/i2c/i2c_shell.c` がパッチを当てたファイル |

- **当て方**: `source script/setup.sh` が `west patch apply` で各モジュールの作業ツリーに当てます（commit は作りません。
  `git -C zephyr/zephyr status` には変更として出ます）。当てたものは飛ばすので、何度読み込んでも同じです。当てた集合のコピーを
  `zephyr/.west/local-patches/` に持ち、`patches.yml` かパッチが変わっていれば、コピーの集合を先に戻してから今の集合を当てます
  （一覧から消したパッチがツリーに残らない）。当てるのに失敗したときは、当てた分を戻して止まります。
- **パッチを直したとき**: `patches.yml` の `sha256sum` を `sha256sum <ファイル>` の値に直してから、`source script/setup.sh` を
  読み込み直します。
- **戻し方**: `zephyr/` で `west patch reverse` を実行し、`zephyr/.west/local-patches/` を消します。戻せないときは、
  `setup.sh` の表示のとおり各ツリーを `git -C <ツリー> checkout -- .` で戻してからコピーを消し、読み込み直します。
  戻したツリーでは、このアプリはビルドできません（`prj.conf` がパッチの `CONFIG_RP2040_ROM_MEM_OPS`・`CONFIG_I2C_DW_RP2040_DMA`・`CONFIG_SPI_PL022_DMA_MIN_LEN` を使い、
  `CONFIG_RP2040_PICO_DIVIDER` は `CONFIG_ARM_RP2040_DIVIDER_SAVE` が無いと CMake で止まり、0008 が無いと RAM に置くコードの検査がビルドを止める）。
- **Zephyr を上げるとき**: 先に上の手順でパッチを戻し、`manifest/west.yml` の Zephyr のバージョンを変えて `west update` します。新しいツリーで
  各パッチを作り直して `patches/` に置き、`sha256sum` を直し、`source script/setup.sh` で当ててからビルドします。
  0003 を作り直したら `script/host_tests.sh` を実行し、`i2c_dw_sync` が示す上流の変更を共有のコア（`common/drivers/i2c_dw/`）に
  入れるか、入れない理由を `i2c_dw.c` の冒頭の一覧に書いてから、`common/tests/i2c_dw_sync.py ... --update` で期待する差分を
  書き直します（[DesignWare I2C のコア](../common/drivers/i2c_dw/README_ja.md)のテスト）。0006 は `common/shell/sensor/sensor_shell.c` から作ります
  （先に新しいツリーの上流のファイルの変更をそこへ入れる）。そうすると `zephyr_sensor_shell_patched` が通ります。

### boot2 の分周 2

boot2 が使う読み出し（EBh）の最高周波数は、AT25SF128A のデータシートで 108 MHz 以上です。clk_sys 125 MHz では分周は偶数なので、
62.5 MHz が上限です（FreeRTOS 版・ThreadX 版の Pico SDK の boot2 と同じ分周）。実機では `devmem 0x18000014`（SSI の BAUDR）が 2 になります。

### 除算器（`CONFIG_RP2040_PICO_DIVIDER`）

RP2040 の部品のモジュール（`common/chip/rp2040/port/zephyr/`）の `CONFIG_RP2040_PICO_DIVIDER`（既定で有効）が、hal_rpi_pico の Pico SDK の `divider_hardware.S` をビルドし、
`__aeabi_idiv`・`__aeabi_idivmod`・`__aeabi_uidiv`・`__aeabi_uidivmod`・`__aeabi_ldivmod`・`__aeabi_uldivmod` をリンカーの `--wrap` で
そこへ回します（モジュールの `CMakeLists.txt`）。無効にすると libgcc のシフトと減算のループです。

- ルーチンは割り込みを止めません（`PICO_DIVIDER_DISABLE_INTERRUPTS=0`）。割り込みハンドラーが割り算の途中に入った場合は、
  ルーチン自身が DIRTY を見て退避します。スレッドが割り算の途中で切り替わる場合は、パッチの `CONFIG_ARM_RP2040_DIVIDER_SAVE`
  （`CONFIG_RP2040_PICO_DIVIDER` が select する）が PendSV で退避します。退避は DIRTY のときだけ 4 つのレジスターを
  `struct _thread_arch` の 20 バイトに置き、割り算の途中でなかったスレッドは DIRTY が落ちた状態で戻ります（FreeRTOS 版の
  Pico SDK のポートは、切り替えのたびに 4 語を退避する。ThreadX 版の ThreadX の Cortex-M0 のポートは、切り替えで退避しない）。
- 0 での割り算は Pico SDK のルーチンの結果です（4 つの OS のファームウェアで同じ）。32 ビットは飽和した商（0 / 0 は 0）と余り 0、64 ビットは
  libgcc と同じです。

### ブート ROM の `memcpy`・`memset`（`CONFIG_RP2040_ROM_MEM_OPS`）

パッチの `CONFIG_RP2040_ROM_MEM_OPS`（`prj.conf` で有効）で、SoC の CMake が `memcpy`・`memset`・`__aeabi_memcpy*`・
`__aeabi_memset*` をリンカーの `--wrap` で RP2040 のブート ROM のルーチンへ回します（Pico SDK の `pico_mem_ops` と同じ使い分け）。
picolibc の中からの呼び出しと、GCC が構造体のコピーやループに出す呼び出しも含みます。無効にすると picolibc のバイト単位の
ループです。ROM のルーチンは初回の呼び出しで ROM の関数表から引いて `.bss` に置くので、`.bss` のゼロ化と `.data` のコピーを
行う `arch_early_memset`・`arch_early_memcpy` は picolibc のものを呼びます。NuttX 版は同じ仕組みを NuttX へのパッチ
（`nuttx/patches/nuttx/0010`。[NuttX 版の設計](nuttx-porting-ja.md)の「C ライブラリの `memcpy`・`memset`」）で持ちます。

## テスト

`zephyr/script/host_tests.sh` は、まず NuttX 版・FreeRTOS 版・ThreadX 版と共有するテスト（`common/tests/`、`common/tests/run.sh` が実行）を
走らせます。共有のテストの中身は、それぞれのドライバーの説明（[NINA-W102](../common/drivers/nina/README_ja.md)、
[DesignWare I2C](../common/drivers/i2c_dw/README_ja.md)、[LSM6DSO](../common/drivers/lsm6dso/README_ja.md)、
[互換層](../common/compat/README_ja.md)）のテストの節にあります。そのあと、偽の Zephyr ヘッダーを使って NINA の Zephyr 向けのグルーコード（`nina_boundary`・
`nina_boundary_passthrough`・`nina_boundary_spi_dma`・`nina_bus_spi_dma_threshold`・`passthrough`・`nina_socket`・`nina_net`。
偽物は `zephyr/app/usb-console/tests/`）を PC 上でテストします。その中身は [NINA-W102 のドライバー](../common/drivers/nina/README_ja.md)の
テストの節にあります。最後に次を確かめます。

| テスト | 対象 |
|---|---|
| `log_ram_backend` | RAM ログの Zephyr の部分（`common/compat/port/zephyr/`）を、共有のリング・その上の部分・`dmesg` と一緒に、偽の Zephyr ヘッダー（`tests/log_fakes`。偽の `log_output_msg_process()` は Zephyr と同じように、カスタムのタイムスタンプで行を書く）の上で: init（時計、カスタムのタイムスタンプ、リングの検査、`No logs.`）、`[HH:MM:SS.uuuuuu]` の行、printk の文字列、出力のバッファーより長い行、割り込みを止めた状態での異常停止のメッセージ、再起動をまたいでリングが残ること |
| `log_ram_zephyr_headers` | RAM ログの 3 つのソースと `dmesg` を `log_ram.cmake`・`dmesg_shell.cmake` と同じ形でコンパイルしたとき、互換層の RAM ログ以外のヘッダーと、Zephyr のヘッダーの代わりを読まないこと |
| local patches | `patches.yml` がパッチのファイルをちょうど 1 回ずつ並べ、各項目の `sha256sum` がそのファイルの値であること（違うと `west patch` がパッチを断る） |
| `host/imu_host`（syntax） | PC 側の `host/imu_host/*.py` が Python として読めること |
