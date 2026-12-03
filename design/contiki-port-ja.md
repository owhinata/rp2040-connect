# Contiki-NG のポート

[English](contiki-port.md) | 日本語

このリポジトリーのファームウェアは、同じファームウェアをいくつかの OS の上でそれぞれビルドしたものです（Zephyr、NuttX、
Pico SDK + FreeRTOS、Pico SDK + ThreadX と、Rust で書き直して Embassy の上でビルドしたもの）。この文書は、Pico SDK と
Contiki-NG の上でビルドするもの（`contiki/`）の内部を説明します。使い方は [`contiki/README_ja.md`](../contiki/README_ja.md)、
細部は各ファイルの冒頭のコメントにあります。

Contiki-NG は release/v5.2 のカーネルだけを使います: `os/contiki-main.c` をそのままと、`os/sys` のプロセスとタイマー。ネットワークは
Contiki-NG の null の部品（nullnet、nullmac、nullrouting）で切ってあります。起動、クロック、USB は Pico SDK 2.3.1 のものです。いまあるのは
USB のシェル（汎用のコマンドと RAM ログ）、KV、異常停止の記録、メインループの上の 2 つの段（割り込みの executor）、I2C0（`i2c`、`i2c_dma`）、LSM6DSOX と、IMU の取得と `imu`、
NINA-W102 のドライバーと Wi-Fi（`nina`、`wifi`、`ifconfig`、保存した資格情報と自動の接続）と NINA の中継モード、NINA のソケット、時刻同期（`ntp`）、MQTT の送信、
`ps`、センサーの API と `sensor`、Telnet のシェル、`zperf`（iperf3 のクライアントとサーバー）です。`common/` の共有のソースは Zephyr の API で書いてあり、Pico SDK の上のほかの OS の
ファームウェアは、その API を Zephyr の名前で提供する層（「互換層」、`common/compat`）の上でそれを動かします。Contiki-NG には
スレッドが無いので、このビルドは互換層のうち自分のスレッドを要らない部分だけを使い、シェルのセッションは自分で書きます。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `contiki/CMakeLists.txt`、`contiki/CMakePresets.json` | ビルドの最上位とそのプリセット `usb-console`、ターゲット `flash`・`format`・`format-check`。FreeRTOS 版と同じ（[`freertos-port-ja.md`](freertos-port-ja.md) の「ビルド」） |
| `contiki/app/usb-console/` | ファームウェアのビルド（`CMakeLists.txt`）、RAM に置くコードの一覧（`ram_code.cmake`）、Contiki-NG のアプリの設定（`project-conf.h`）、`src/`: プロセス "console"（`console.c`: USB のセッション）、コマンドの表（`commands.c`）、プロンプト（`console.h`） |
| `contiki/platform/` | Pico SDK の上の RP2040 で Contiki-NG を動かす部分: カーネルのビルド（`contiki_ng.cmake`）、設定（`contiki-conf.h`）、起動の段階とアイドル（`platform.c`、`idle-arch.h`、`idle_os.h`）、割り込みの優先度の表（`irq-priorities.h`）、割り込みの executor と waker（`executor.c`、`executor.h`、`waker.h`）、マイクロ秒のタイマー（`wtimer.c`）、時計（`clock.c`）、rtimer（`rtimer-arch.c`）、割り込みの停止（`int-master.c`）、watchdog（`watchdog.c`） |
| `contiki/lib/compat/` | このビルドが使う互換層の部分（`compat.cmake`。`common/` の部品を共有の cmake の関数で足す `contiki_common()` を含む）、互換層の汎用のカーネル部分のための、スレッドを持たない OS のプリミティブ（`zephyr_kernel_os_impl.h`、`zephyr_kernel_os.c`、`priorities_os.h`）、異常停止の Contiki-NG の部分（`fault_os.c`、`fault_os_stack.h`） |
| `contiki/lib/shell/` | シェル（`shell.cmake`）: セッションと待つコマンド（`shell_session.c`、`include/shell_session.h`、`include/shell_pt.h`）、このビルドの `sleep`・`free`・`reboot`・`bootsel`（`contiki_kernel_shell.c`。再起動の呼び出しは Contiki-NG の `dev/watchdog.h` と Pico SDK の宣言がぶつかるので `kernel_shell_restart.c`）、汎用のコマンドの OS の部分（`kernel_shell_os_impl.h`、`kernel_shell_pico_sdk_os.c`） |
| `contiki/lib/fair-mutex/` | 段をまたぐ FIFO のロック（`fair_mutex.c`、`fair_mutex.h`） |
| `contiki/lib/i2c-dw/` | I2C0（`i2c_dw.cmake`）: 共有のコアの OS の境界（`i2c_dw_os_impl.h`）、protothread の転送とインスタンス（`i2c_dw_instance.h`、`include/i2c_dw_contiki.h`）、リセットとピン（`i2c_dw_board.c`）、`i2c` コマンド（`shell/i2c_shell.c`） |
| `contiki/lib/lsm6dso/` | LSM6DSOX（`lsm6dso.cmake`）: 共有のコアの OS の境界（`lsm6dso_os_impl.h`、`lsm6dso_stream_req_impl.h`）、ST の関数を再実行するバス（`lsm6dso_bus.c`）、待つ部分の protothread のコピー（`lsm6dso_pt.c`、`lsm6dso_fifo_pt.c`、`lsm6dso_stream_pt.c`、`lsm6dso_pt.h`）、インスタンスと起動と INT1（`lsm6dso_board.c`、`include/lsm6dso_contiki.h`） |
| `contiki/lib/nina/` | NINA-W102（`nina.cmake`）: 共有のコアの待つ部分の protothread のコピー（`nina_proto_pt.c`、`nina_wait_pt.c`、`nina_wifi_pt.c`、`nina_cmd.c`、`include/nina_contiki.h`）、カーネルの機能（`nina_os_contiki.c`、`nina_os_contiki.h`）、ボードの部分（`nina_bus_board.c`: DMA、READY と IRQ の線の割り込み。`nina_bus_contiki.h`）、`nina`（`shell/nina_shell.c`） |
| `contiki/lib/wifi/` | Wi-Fi（`wifi.cmake`）: ネットワークのイベントのプロセス（`net_mgmt.c`）、NINA のインターフェースと段のタスク（`nina_net.c`）、要求の protothread と保存した資格情報での接続（`wifi_mgmt.c`、`include/wifi_contiki.h`）、自動の接続（`wifi_profile.c`）、`wifi`（`shell/wifi_shell.c`） |
| `contiki/lib/sock/` | NINA のソケット（`sock.cmake`）: ソケットの呼び出しの protothread（`nina_socket_pt.c`）、名前の解決（`nina_dns_pt.c`）、API（`include/nina_socket_contiki.h`） |
| `contiki/lib/time-sync/` | 時刻同期（`time_sync.cmake`）: 中の段のタスク（`time_sync.c`）、Wi-Fi のイベントとゲートウェイ（`time_sync_net.c`、`time_sync_net.h`）、API（`include/time_sync_contiki.h`） |
| `contiki/lib/mqtt/` | MQTT の送信（`mqtt.cmake`）: 中の段のタスク（`imu_raw_mqtt.c`）、`mqtt_min.c` のソケットの層と再実行（`mqtt_min_contiki.c`）、API（`include/imu_raw_mqtt_contiki.h`、`include/mqtt_min_contiki.h`） |
| `contiki/lib/imu/` | IMU のサービス（`imu.cmake`）: 取得のタスク（`imu_stream.c`）、校正（`imu_cal.c`）、`imu`（`shell/imu_shell.c`）、API（`include/imu_contiki.h`） |
| `contiki/lib/sensor/` | センサーの API と `sensor`（`sensor.cmake`）: LSM6DSOX のバインディングとデバイス（`lsm6dso_sensor_contiki.c`）、単発の読み出し（`sensor_read_contiki.c`）、API（`include/sensor_contiki.h`）、`sensor`（`shell/sensor_shell.c`）と `sensor stream`（`shell/sensor_shell_stream.c`）、その設定（`shell/sensor_shell_os.h`） |
| `contiki/lib/telnet/` | Telnet のシェル（`telnet.cmake`）: 中の段のタスクとプロセス（`telnet.c`。`common/compat/include/shell_telnet.h` の `shell_telnet_init()`） |
| `contiki/lib/zperf/` | `zperf`（`zperf.cmake`）: iperf3 のクライアントとサーバーの protothread（`zperf_iperf3_pt.c`）、API（`include/zperf_contiki.h`）、`zperf`（`shell/zperf_shell.c`） |
| `contiki/patches/contiki-ng/` | Contiki-NG へのローカルのパッチ（「Contiki-NG へのパッチ」の節） |
| `contiki/tests/` | ホストテスト（CTest のテストの定義 `host_tests.cmake`、`platform/`、`executor/`、`kv/`、`console/`、`wifi/`、`i2c_dw/`、`lsm6dso/`、`nina/`、`sock/`、`time_sync/`、`mqtt/`、`telnet/`、`zperf/`）と Pico SDK とフラッシュの偽物（`pico_fake/`） |
| `contiki/format.cmake` | ターゲット `format`・`format-check` が対象にするソース（`app/`・`lib/`・`platform/`・`tests/`。Contiki-NG と Pico SDK のものは対象外）。Contiki-NG のコーディングスタイル（下） |

`contiki/contiki-ng`（構成のときに `contiki/contiki-ng.cmake` が取得し、`contiki/patches/contiki-ng/` のパッチを当てる）、`contiki/pico-sdk` と
`contiki/toolchain`（`contiki/CMakeLists.txt` が `project()` より前に読み込む `contiki/pico-sdk.cmake` が構成のときに取得し、`PICO_SDK_PATH` と `PICO_TOOLCHAIN_PATH` も決める）、
`contiki/picotool` は Git の管理外です。取得の処理は FreeRTOS 版・ThreadX 版と共有し（`common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake`）、
バージョンはこのビルドのものです。

`contiki/` の下の C のソース（`app/`・`lib/`・`platform/`・`tests/`。`common/` の待つ関数の protothread のコピーも）はすべて Contiki-NG の
コーディングスタイル（Contiki-NG の `doc/project/Code-style.md`）に従います。`contiki/format.cmake` が、取得したツリーの
`tools/code-style/uncrustify.cfg` でホストの `uncrustify` を実行します（Contiki-NG の `uncrustify-fix-style.sh`・`uncrustify-check-style.sh`
と同じ形。ファイルを集めるのは共有の `common/app/port/pico_sdk/pico_sdk_format.cmake`。FreeRTOS 版と ThreadX 版は clang-format と Zephyr
プロジェクトのスタイル）。その文書のとおり、関数のあとには区切りの行（`/*---…---*/`）を置きます。ただし節の見出し（`/* 名前 ---…*/`）が
続くところには置きません。uncrustify は `PT_THREAD()` の括弧の中で、知らない型へのポインター（`uint8_t *buf`、`socklen_t *addrlen`）を
掛け算と取るので、その宣言は `/* *INDENT-OFF* */` と `/* *INDENT-ON* */` の間に置きます。

## Contiki-NG へのパッチ

`contiki/contiki-ng.cmake` が、取得のあとに `contiki/patches/contiki-ng/*.patch` を名前の順に当てます（NuttX 版の `nuttx/patches` と同じ形）。
当てたパッチの名前と sha256 をツリーの `.git/local-patches/applied` に記録し、組が変わったときだけ、記録したものを逆の順に戻してから当て直します。
記録が無いのにツリーが変わっていれば止まります。

| パッチ | 内容 |
|---|---|
| `0001-process-call-hooks.patch` | `os/sys/process.c` の `call_process()` と `exit_process()` で、プロセスの protothread を呼ぶ前後に `process_call_begin()`・`process_call_end()` を呼ぶ（`PROCESS_CONF_CALL_HOOKS` が 1 のとき。`contiki-conf.h` が 1 にする）。`ps` のプロセスごとの時間のため。Contiki-NG の energest と `PROCESS_CONF_STATS` はプロセスごとの時間を持たない |

## プラットフォーム

- 時計は TIMER のミリ秒（`CLOCK_SECOND` 1000）です。イベントタイマーは TIMER のアラームの 1 つで起こし、rtimer は別のアラームを使います。
- アイドル（`platform_idle()`）は割り込みを止めたまま WFI します。メインループの確認と WFI の間に割り込みから来た poll を失わないためです。
  WFI の前後で `common/compat/port/pico_sdk/idle.c` の `idle_os_enter()`・`idle_os_exit()` を呼び、FreeRTOS 版と同じ計算で
  アイドルの時間を数えます（`cpu_load_get()`、`ps` のための `idle_ps_window()`、アイドルの LED）。段のハンドラーの時間は WFI の外なので、使用中に数えます。
- 起動（`platform_init_stage_one()`）は、最初に RAM ログ（`log_ram_initialize()`。Pico SDK の初期化しない RAM にあり、再起動をまたいで残る）を
  始め、NINA の中継モードの要求を確かめ（`nina_passthrough_check()`。「NINA-W102」の節）、前回の実行を止めた異常停止の記録を取り出します
  （`fault_boot()`）。Pico SDK の上のほかの OS の `main()` の始めと同じ順です。要求があれば、ここで中継だけを走らせます（戻らない）。
  stdio は 2 つめの段階で始めます。
- スタックは 1 つ（プロセスと割り込みハンドラー）で、scratch RAM の上端の 8 KiB です（`PICO_STACK_SIZE` 0x2000、SCRATCH_Y は 0x20040000 から）。
  Contiki-NG のスタックの検査（`os/sys/stack-check.c`）が起動時に決まった値で埋めます。`_stack` と `_stack_origin` は Pico SDK の `__StackBottom` と
  `__StackTop` です（`contiki_ng.cmake` の `--defsym`）。周期の検査のプロセスは止めてあり（`STACK_CHECK_CONF_PERIODIC_CHECKS 0`）、結果は `free` が読みます。
  アイドルと段のハンドラーの出口がスタックの底を確かめます（「異常停止」の節）。割り込みはすべてこのスタックに重なります: メインループ（シェルの
  コマンド。KV の書き込みと printf の経路で約 2.4 KiB）の上に、0xc0（`tud_task()`、約 0.3 KiB）、0x80、0x40、0x00 のハンドラーが 1 つずつ入れ子になりえます。
  段のタスクは同じ段の中では順に走るので、中の段で積まれるのは 1 つのタスクの protothread の連なりだけです（GCC の `-fstack-usage` での見積もり:
  中の段は MQTT の送信 → ソケット → NINA の命令の経路で約 1.1 KiB、上の段は I2C の経路で約 0.9 KiB、デバイスのハンドラーは約 0.3 KiB、どれもエラーのログを書くと
  さらに約 0.4 KiB、例外フレームは 1 つ 32 バイト。全部が同時にログを書いても約 6.9 KiB）。Telnet と `zperf` はこれを深くしません: Telnet のセッションの
  プロセスと `zperf` のサーバーのプロセスはメインループの別のプロセスで（USB のセッションと同時には積まれない）、コマンドの経路は USB のセッションと同じか
  それより浅く（`zperf tcp upload` の経路で約 1.4 KiB）、中の段のタスク `telnet_service` は約 1.2 KiB です。
- RAM に置くコード: ほかの OS と同じ仕組み（`common/app/port/pico_sdk/ram_code.cmake`。リンクのあとに検査）を、このビルドの一覧
  （`contiki/app/usb-console/ram_code.cmake`: 段、段のタイマー、ロック、Pico SDK の割り込みの保留とアラーム、I2C0 と DMA、GPIO の割り込み、
  スタックの検査（`fault_os.c`）、互換層の時計・待ち・`k_mutex`（`zephyr_kernel_os.c`、`zephyr_kernel.c`、`zephyr_mutex.c`）、
  LSM6DSOX のストリームの 1 ステップと FIFO の読み出しとコアの FIFO の部分、取得のタスクとバッチとその時刻（`time_offset.c` と、`time_sync.c` のうち
  `__not_in_flash_func()` を付けた読み出し）、送信（`imu_raw_mqtt.c`、`mqtt_min_contiki.c`、`imu_raw_packet.c`、`mqtt_min.c`）、ソケット（`nina_socket_pt.c`）、
  NINA の命令と要求と転送（`nina_cmd.c`、`nina_proto_pt.c`、`nina_wait_pt.c`、`nina_os_contiki.c`、`nina_bus_board.c`、`nina_bus_rp2040.c`、Pico SDK の `spi.c`）。
  設定だけに使う ST のレジスターの関数とその protothread、時刻同期のタスク、名前の解決は入れない）で使います。

## スレッド 1 つの上の互換層

Contiki-NG のプロセスは protothread で、メインループが 1 つのスタックの上で順に走らせます。走っているプロセスは、戻るまでほかへ移れません。
互換層から見ると、プロセスをすべて含むメインループがただ 1 つのスレッドで、割り込みハンドラーが ISR です。プリミティブ
（`contiki/lib/compat/zephyr_kernel_os_impl.h`）:

| プリミティブ | ここでは |
|---|---|
| スレッドと優先度 | ハンドル 1 つ（`z_os_contiki_main`、名前 "main"）、優先度 0 |
| `z_os_thread_start()`、`z_os_thread_exit()` | `-ENOSYS`、`panic()` |
| `z_os_task_lock()`、`z_os_isr_lock()` | PRIMASK（`save_and_disable_interrupts()`）。前者は入れ子の数を持つ |
| 起床フラグ、`z_os_wait()`、`z_os_sleep()` | フラグ 1 つ。立つか時刻が来るまで、割り込みを止めて確かめてから WFI（`idle_arch_wait()`、`platform.c`。時刻は段のタイマーで起こす）。WFI の時間はアイドルに数える。その間、割り込みハンドラーと段は動き、ほかのプロセスは動かない |
| `z_os_wake_from_isr()` | フラグを立てる（WFI は割り込みで覚める） |
| スレッドローカルの記憶域 | ポインター 1 つ。セッションが走る間、そのコンソールを入れる |
| `k_mutex` | 入れ子の数。ほかの持ち主はありえないので、待たない |
| 時計 | TIMER（`rp2040_timer_us()`）。tick は 1 ms |
| `Z_OS_ASSERT()` | 異常停止の `app_assert_failed()`（ファイルと行）。FreeRTOS 版の `configASSERT()` と同じ |

`common/` からは、自分のスレッドを要らないファイルを、変えずに足します（`contiki/lib/compat/compat.cmake`、`contiki/lib/shell/shell.cmake`）:

| 足したもの | 足さないもの（理由） |
|---|---|
| `compat/kernel_generic/zephyr_kernel.c`、`zephyr_mutex.c` | `compat/zephyr_init.c`（その `k_uptime_get()` は `contiki/lib/compat/zephyr_kernel_os.c` にある）、`zephyr_work.c`、`zephyr_rtio_workq.c`（ワークキューのスレッド） |
| `compat/port/pico_sdk/zephyr_sys_clock.c`、`zephyr_hwinfo.c`、`shell_stdio.c`、`stdio_wrap.c`、`fault.c`、`idle.c`（アイドルの時間と LED）、`compat/log/fault_record.c` | `irq_stack.c`（FreeRTOS 版の `ps` の割り込みスタック。このビルドのスタック 1 つは stack-check が見る） |
| `compat/shell_engine/cli.c`、`getopt_state.c`、`shell_console.c`、`shell_engine.c`、`shell_argv.c` | `compat/shell_engine/shell_serial.c`（セッションのスレッド。`contiki/lib/shell` で置き換える）、`shell_telnet.c`（2 つのスレッド。`contiki/lib/telnet` のコピーで置き換える） |
| `compat/shell_cmd/zshell.c`、`subcmd.c`、`fnmatch.c`、`getopt.c`、`getopt_long.c` | `compat/sensor_shell_stream.c`（スレッド。`contiki/lib/sensor` のコピーで置き換える） |
| `compat/zperf_iperf3.c`（JSON の部分だけを使う。そのクライアントとサーバーはだれも呼ばず、リンカーが捨てる（`--gc-sections`。map で確かめた）） | `shell/zperf/zperf_shell.c`（ハンドラーの中で待つ。`contiki/lib/zperf` のコピーで置き換える） |
| `compat/log/log_ram.c`、`log_ring.c` | |
| `shell/kernel/kernel_shell.c`（その `sleep`・`free`・`reboot`・`bootsel` は表に入れない）、`shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c`（`ps` と `version`。`ps` の OS の部分は `contiki/lib/shell/kernel_shell_pico_sdk_os.c`）、`shell/dmesg/dmesg_shell.c` | |
| センサー（`contiki/lib/sensor/sensor.cmake`）: `compat/zephyr_device.c`（デバイス `i2c0`、`lsm6dsox`）、`compat/sensor_default_rtio.c`（既定のデコーダー。iodev と fallback は参照されず、リンカーが捨てる）、`compat/zephyr_sensor_clock.c`、`drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c` | `shell/sensor/sensor_shell.c`、`port/generic/sensor_shell_os.c`（ハンドラーの中で待つ。`contiki/lib/sensor` のコピーで置き換える）、`drivers/lsm6dso/port/zephyr/lsm6dso_sensor.c`、`lsm6dso_rtio.c`、`lsm6dso_rtio_stream.c`（待つ。同じ） |
| `app/app_main.c`（最初のログの行、KV のマウント、校正の lookup（`CONFIG_APP_IMU`）、時刻同期の初期化、自動の接続（`CONFIG_WIFI_PROFILE`）。そこから始めるほかのモジュールはビルドしない） | `app/app_init.c`（スレッドを始める。その Wi-Fi の資格情報と `wifi` の初期化は `console.c` が同じ順で呼ぶ） |
| KV: `compat/port/pico_sdk/kv.cmake`（`zephyr_flash_kv.c`、Zephyr の settings・NVS・CRC-8 のコピー、`chip/rp2040/rp2040_flash_kv.c`、`chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c`、リンカースクリプトの部分）、`services/kv/port/pico_sdk/kv_store.cmake`（`kv_store.c`、`port/generic/kv_store_wipe.c`）、`shell/kv/port/pico_sdk/kv_shell.cmake`（`kv_shell.c`、`compat/lib/utils/hex.c`）の関数で足す | |
| Wi-Fi（`contiki/lib/wifi/wifi.cmake`。ほかのビルドの `compat/port/pico_sdk/wifi.cmake` と `shell/wifi/port/pico_sdk/wifi_shell.cmake` と同じオプション）: `compat/net_offload/zephyr_net_if.c`、`compat/zephyr_wifi_utils.c`、`compat/wifi_credentials.c`、`wifi_credentials_backend_settings.c`、`shell/wifi/wifi_credentials_shell.c`（`wifi cred`）、`shell/net/ifconfig_shell.c` | `compat/zephyr_net_mgmt.c`、`zephyr_wifi_mgmt.c`、`net_offload/zephyr_net_init.c`、`drivers/nina/port/zephyr/nina_net.c`、`services/wifi_profile/wifi_profile.c`、`shell/wifi/wifi_shell.c`（スレッドか、ハンドラーの中で待つ。`contiki/lib/wifi` のコピーで置き換える） |

セッションは `common/compat/internal/cli.h`（行の編集）を `contiki/lib/shell/include/shell_session.h` から読みます。

## 段（メインループの上の割り込みの executor）

ほかの OS のファームウェアと同じ順（取得 > ネットワーク > シェル、デバイスの割り込みはそのすべての上）を、スレッドなしで作ります。
Embassy 版の `InterruptExecutor` と同じ形です（`embassy/app/usb-console/src/irq.rs`）。取得（上の段）とネットワーク（中の段）は、
RP2040 の空いている割り込みのハンドラーの中で protothread を走らせ、シェルはメインループのプロセスで走ります。

割り込みと優先度（`contiki/platform/irq-priorities.h`。Cortex-M0+ は 4 段、0x00 が最も高い）:

| 割り込み | 優先度 | 内容 |
|---|---|---|
| `TIMER_IRQ_0` | 0x00 | アラーム 0: イベントタイマーの起こし（`clock.c`） |
| `TIMER_IRQ_1` | 0x00 | アラーム 1: rtimer |
| `TIMER_IRQ_2` | 0x00 | アラーム 2: 段のタイマー（`wtimer.c`） |
| `TIMER_IRQ_3` | 0x00 | アラーム 3: Pico SDK のアラームプール |
| `USBCTRL_IRQ` | 0x00 | TinyUSB のハンドラー（イベントを取って下の stdio_usb の割り込みを保留にするだけ） |
| `I2C0_IRQ` | 0x00 | I2C0 の転送のバイトを動かす |
| `DMA_IRQ_1` | 0x00 | I2C0 の DMA 読み出しの終わり、SPI1（NINA）の DMA の受信の終わり（共有のハンドラー） |
| `IO_IRQ_BANK0` | 0x00 | GPIO の端: LSM6DSOX の INT1（GPIO24）、NINA の READY（GPIO10）と IRQ の線（GPIO2） |
| 26（`SPARE_IRQ_0`） | 0x40 | 上の段の executor |
| 27（`SPARE_IRQ_1`） | 0x80 | 中の段の executor |
| 31（`SPARE_IRQ_5`） | 0xc0 | stdio_usb の worker（TinyUSB の `tud_task()`。`PICO_STDIO_USB_LOW_PRIORITY_IRQ=31`、`platform_init_stage_two()` が 0xc0 にする） |
| スレッドモード | その下 | Contiki-NG のメインループとアイドル |

デバイスの割り込みはすべて 0x00 です（`PICO_DEFAULT_IRQ_PRIORITY=0x00`）。RTOS のビルドと同じく 1 段にそろえ、互いに割り込まず、どれもデータを動かして
起こすだけです。

タスクとプロセス（ほかの OS のファームウェアのスレッドとの対応）:

| 段 | 名前 | 内容 | ほかの OS |
|---|---|---|---|
| 上（0x40） | `imu_stream` | IMU の取得（`contiki/lib/imu/imu_stream.c`） | ストリームのスレッドと FIFO の worker |
| 上（0x40） | `sensor_stream` | `sensor stream` の要求とステップ（`contiki/lib/sensor/shell/sensor_shell_stream.c`） | FIFO の worker |
| 中（0x80） | `nina_wifi` | NINA の起動、そのあと Wi-Fi のタスク（接続の要求、スキャン、2 s ごとのリンクの見張り）（`contiki/lib/wifi/nina_net.c`） | `nina_wifi_tid` と `iface_init()` |
| 中（0x80） | `imu_raw_mqtt` | MQTT の送信（`contiki/lib/mqtt/imu_raw_mqtt.c`） | `imu_raw_mqtt` のスレッド |
| 中（0x80） | `time_sync` | 時刻同期（`contiki/lib/time-sync/time_sync.c`） | `time_sync` のスレッド |
| 中（0x80） | `telnet_service` | Telnet の待ち受け、クライアントの受け付けと拒否と読み出し、接続の終わり（`contiki/lib/telnet/telnet.c`） | `telnet_service` のスレッド |
| メインループ | `console` | USB のセッション、起動（`console.c`） | シェルのスレッド、スレッド "main" |
| メインループ | `net_mgmt` | ネットワークのイベントのコールバックを呼ぶ（`contiki/lib/wifi/net_mgmt.c`） | `net_mgmt` |
| メインループ | `wifi_stored` | 保存した資格情報での接続（`wifi cred auto_connect`、自動の接続）（`contiki/lib/wifi/wifi_mgmt.c`） | 呼んだスレッドの中 |
| メインループ | `wifi_reconnect` | 自動の接続（`contiki/lib/wifi/wifi_profile.c`） | `wifi_reconnect_tid` |
| メインループ | `sensor_shell` | `sensor stream` のバッチの表示（`contiki/lib/sensor/shell/sensor_shell_stream.c`） | `sensor_shell_tid` |
| メインループ | `shell_telnet` | Telnet のセッション（`contiki/lib/telnet/telnet.c`） | `shell_telnet` のスレッド |
| メインループ | `zperf_server` | `zperf tcp download` の iperf3 のサーバー（`contiki/lib/zperf/zperf_iperf3_pt.c`） | `zperf_server_tid` |

### executor（`contiki/platform/executor.h`）

- 段ごとに静的なタスクの表（`EXECUTOR_TASKS_MAX` 8）。タスクは protothread 1 つと、表の中の 1 ビットの起床フラグです。
- 起こす（`executor_task_wake()`）: フラグを立て、その段の割り込みを保留にします。どこからでも呼べます（デバイスのハンドラー、ほかの段、メインループ）。
- ハンドラー（`executor_run()`）: 割り込みを止めて起床の語を取り出して 0 にし、表の順にフラグの立ったタスクを走らせ、起床が無くなるまで繰り返します。
  走っている間の起床（自分、前のタスク、上の段から）も次の回で走るので、失われません。TSCH の `tsch-slot-operation.c`（割り込みの中の protothread）と
  Embassy の `InterruptExecutor` と同じ考えです。
- 終わったタスク（`PT_ENDED`）は、`executor_task_start()` でもう一度始めるまで走りません。`executor_current()` は走っているいちばん内側のタスク（メインループでは NULL）。
- ハンドラーの出口でもスタックの底の 32 バイトを確かめます（`fault_os_stack_check()`。アイドルと同じ）。
- `executor_lock()` と `executor_unlock(key)`（key で入れ子にできる）は、段のタスクと共有するメインループの短い区間のあいだ、段を止めます: フラグが
  立っている間、段のハンドラーはタスクを走らせず、その間の起床は残って、解除のときに起床のある段の割り込みを保留にして走ります。デバイスの割り込みは
  止めません。IMU の数、送信のキュー、センサーのコアの状態に使います。NVIC の許可のビットは使いません: Pico SDK の `irq_set_enabled()` は許可する
  ときに保留を消すので、起床を失います。

### waker（`contiki/platform/waker.h`）

待っているものを 1 つの形で表します。`waker_current()` は、段のタスクの中ならそのタスク、プロセスの中ならそのプロセスを返し、
`waker_wake()` はタスクを起こすか（フラグと保留）、プロセスを poll します（`process_poll()`。割り込みから呼べる）。I2C のセマフォ、
段のタイマー、ロックは、どれも待つ側の waker を覚えて起こします。そのため、同じ protothread をどの段からでもメインループからでも待てます。
プロセスの外（プロセスを呼ぶ合間のメインループ、プロセスが走る前の起動）では、だれでもない waker を返します。Contiki-NG はプロセスが戻ったあとも
`PROCESS_CURRENT()` に最後のプロセスを残すので、`ps` の数え方の今の文脈（プロセスの外は `IDLE`）で区別します。そこで待つものはありません。

### 段のタイマー（`contiki/platform/wtimer.h`）

TIMER のアラーム 2 の上のマイクロ秒のタイマーです。イベントタイマー（ミリ秒、プロセスへのイベント）と違い、段のタスクも待てます。

- `wtimer_set(t, at_us)`: 今の waker に、時刻 `at_us` に起こします。`wtimer_set_waker()` は waker を指定します。`wtimer_stop()` で外します。
- 期限順のリスト 1 つとアラーム 1 つ。アラームのハンドラーが期限の来たものに印を付けて起こし、次のアラームを置きます。置く時刻がもう過ぎていれば、
  その場で繰り返します。設定の時点で期限が来ているものは、起こさずに期限切れにします。
- 待つ側は `PT_WAIT_UNTIL(pt, done || wtimer_expired(&t))`。

### ロック（`contiki/lib/fair-mutex/fair_mutex.h`）

段をまたいで 1 つのドライバー（I2C0 など）を使うときの、来た順のロックです。持ち主にはなれず（優先度の継承もない）、待つ側が自分の
`struct fair_mutex_waiter` を列に入れます（侵入型のリスト）。

- `FAIR_MUTEX_LOCK(pt, m, w)`: 空いていれば取り、空いていなければ列の末尾に入って、渡されるまで待ちます。
- `fair_mutex_unlock(m)`: 列の先頭に渡し（`owner` を立てる）、その waker を起こします。上の段が後から来ても、先に並んだものより前には取りません。
- `fair_mutex_try_lock(m)`。
- 待つ数に上限はありません（待つ側が自分の要素を持つ）。割り込みの段のタスクは、列が満ちたときに回って待つことができない（段を回し続けて下を止める）ためです。

呼ぶ側がドライバーの protothread を自分で走らせ（`PT_SPAWN()`）、排他はこのロックで行います。ドライバーのためのスレッドや段は作りません。

### 実行時間（`ps`）

`ps` は Embassy 版と同じ形で、FreeRTOS 版の列（NAME、STATE、PRIO、STACK FREE、CPU）を出します。行は上の段のタスク、中の段のタスク、
メインループのプロセス（最初に呼ばれた順）、`IDLE`、スタック 1 つの `(stack)`（`free` の stack の行と同じ値。ほかの行の STACK FREE は `-`）です。
PRIO は段（2 上の段、1 中の段、0 メインループ）、STATE は X（`ps` を呼んだもの）、R（起床か poll がある）、B（待っている）。そのあと STATE と PRIO の説明と、
FreeRTOS 版と同じ `cpu_active` の行です。

- 時間は `executor.c` が数えます: いまの文脈（タスク、プロセス、またはどちらでもないメインループ）を 1 つ持ち、切り替わるたびに前回からの TIMER の
  マイクロ秒をそれまでの文脈に足します。段のハンドラーはタスクを走らせる前後で、プロセスは Contiki-NG へのパッチのフック（`process_call_begin()`・
  `process_call_end()`）で切り替えます。割り込んだ側（上の段が中の段に、段がメインループに）は自分の時間を数えてから、割り込まれた文脈に戻すので、
  割り込まれた側の時間には入りません（FreeRTOS の実行時間の数え方と同じ）。デバイスの割り込みハンドラーの時間は、割り込まれた文脈に入ります
  （FreeRTOS 版、Embassy 版と同じ）。プロセスの外のメインループ（カーネルの処理とアイドルの WFI）は `IDLE` です。
- `executor_ps_list()` は数を取り出して 0 にするので、各行は前回の `ps` からの時間です（最初は起動から）。すべての行を割り込みを止めて一度に取り出し、
  その合計を CPU の割合の分母にします（FreeRTOS 版、ThreadX 版の実行時間の合計と同じ）。プロセスは 16 個まで別に数え、それを超えたものと、
  前回から終わったタスクとプロセスの時間は `(other)` の行になります（0 なら出さない）。行の CPU を足すと、切り捨ての分を除いて 100 % になります。
- 常に数えます（FreeRTOS 版、Embassy 版と同じ）。切り替えは 1 回ごとに TIMER の読み出しと足し算を割り込みを止めて行い、`executor.c` 全体を RAM に置きます。
  見積もり（未測定）: 1 回の切り替えは 1 µs 未満で、段のタスクの 1 回の実行とプロセスの 1 回の呼び出しに 2 回ずつ（プロセスはさらに 16 個までの表を探す）。

## I2C0

`contiki/lib/i2c-dw`。I2C0 は GPIO12/13（プルなし）、既定は Fast-mode Plus（約 1.4 MHz）、読み出しは DMA（`DMA_IRQ_1`）です。
共有のコア（`common/drivers/i2c_dw/i2c_dw.c`）をそのままビルドし、待つ部分だけを protothread にしたコピーにします。

| `common/` からそのまま使うもの | このビルドで新しく書いたもの |
|---|---|
| `drivers/i2c_dw/i2c_dw.c`（コア: タイミングの値、メッセージの組み立て、STOP と RESTART、エラーと abort、回復、0 バイトのメッセージ、DMA のしきい値、速さ。`i2c_dw_os.h` の境界の上で）、`internal/`、`include/` | `i2c_dw_os_impl.h`（境界: セマフォは waker を覚えるカウント、時刻はマイクロ秒。待つプリミティブは使えばビルドが止まる） |
| `drivers/i2c_dw/port/pico_sdk/i2c_dw_dma_os_rp2040.c`（DMA の境界） | `i2c_dw_instance.h`（I2C0 のインスタンス、コアの待つ関数 `transfer`・DMA 読み出し・DMA の停止の protothread のコピー、転送と設定の入口） |
| `shell/i2c_dma/i2c_dma_shell.c`（`i2c_dma`。待たない） | `include/i2c_dw_contiki.h`（API）、`i2c_dw_board.c`（リセットとピン） |
| | `shell/i2c_shell.c`（`common/shell/i2c/i2c_shell.c` の protothread のコピー） |

- 転送: `PT_SPAWN(pt, &xfer->pt, i2c_dw_i2c0_transfer(xfer, msgs, num, addr))`。`struct i2c_dw_xfer`（104 バイト）は呼ぶ側が待ちをまたいで持ちます。
  入口の確認（NULL、0 個、最後のメッセージに STOP、準備、アドレス、10 ビット、長さがあって buffer が無い）は C と同じ順です。
  結果は `xfer->ret`。設定は `i2c_dw_i2c0_configure()`。
- 待ち: 転送の完了は 1,000,000 µs、abort は 1000 µs、DMA 読み出しの期限は 1 s、DMA の停止と abort の見張りは 1 ms ずつ 100 ms まで。
  Embassy 版と同じく、tick ではなくマイクロ秒の正確な時刻です。
- 排他は `fair_mutex`（コアの `bus_lock` の代わり）。転送は上の段、中の段、メインループのどこからでも呼べます。
- C の I2C の振る舞い（レジスターの読み書きの順と値、結果、読んだバイト、DMA の数、隔離）は、ホストテストで C と同じであることを確かめます（「ホストテスト」）。
- コマンド: `i2c`（scan、read、read_byte、direct_read、write、write_byte、recover、speed）と `i2c_dma`（mode、stats）。構文と出力は FreeRTOS 版と同じです。
  待つ部分は protothread で、状態はセッションの `SHELL_PT_STATE`（240 バイト。`SHELL_PT_STATE_SIZE` は 256）です。

## LSM6DSOX

`contiki/lib/lsm6dso`。センサーは I2C0 の 0x6a、INT1 は GPIO24（立ち上がり、`IO_IRQ_BANK0`）。値はボードの devicetree のもの（8 g、2000 dps、
高性能のモード、開始までは両方止める）です。共有のコアはそのままビルドし、待つ関数だけを protothread にコピーします。

| `common/` からそのまま | このビルドで書いたもの |
|---|---|
| `drivers/lsm6dso/lsm6dso.c`（コア: レートと感度の表、使っている校正、FIFO の状態と数、ジャイロのバイアスの追従。待たない関数だけを呼ぶ）、`lsm6dso_fifo.c`（FIFO word）、`lsm6dso_cal.c`、`lsm6dso_stream.c`（要求、停止の要求、ウォーターマーク、INT1 のハンドラー。`lsm6dso_stream_run()` は使わない）、`internal/`、`include/`、`port/` | `lsm6dso_os_impl.h`（境界: コアの mutex は `executor_lock()`、spinlock は PRIMASK、work item はフラグと起こすタスク。コア自身の待ちは使うとリンクで止まる）、`lsm6dso_stream_req_impl.h`（要求は利用側の `struct lsm6dso_stream_live`: バッファーと 1 ステップの結果） |
| ST の `lsm6dso_reg.c`（`lsm6dso_STdC.cmake` が取得。ほかの OS と同じく `-w`） | `lsm6dso_bus.c`（再実行するバスの上の ST の `read_reg` と `write_reg`） |
| `compat/port/pico_sdk/gpio_os_rp2040.c`（GPIO の割り込み） | `lsm6dso_pt.c`（起動、レート、レンジ、単発の読み出し、静止時のジャイロのバイアス、FIFO の開始・一時停止・停止、INT1 の経路）、`lsm6dso_fifo_pt.c`（FIFO の状態と読み出し、タイムスタンプの読み出し。RAM に置く）、`lsm6dso_stream_pt.c`（`lsm6dso_stream_run()` を 1 ステップとして） |
| | `lsm6dso_board.c`（インスタンス、起動、INT1）、`include/lsm6dso_contiki.h`（API） |

- ST の関数は、再実行するバスの上で動かします: 関数（たとえば `lsm6dso_xl_data_rate_set()`。読んで、変えて、書く）を呼び、まだしていない最初の転送を
  呼び出し側の protothread が I2C0 で行い、関数を最初から呼び直します。済んだ転送は記録（32 個、書き込みはほかの OS のバスと同じく 15 バイトまで）
  から返し、新しい転送を求めなくなるまで繰り返します。ST の関数は引数と読んだバイトだけで決まるので、毎回同じ判断をします。n 回転送する関数は
  n + 1 回走ります。使うのは設定だけです（FIFO の読み出しは I2C0 を直接使う）。Embassy 版は ST の関数を書き直しましたが、ここでは `lsm6dso_reg.c` を
  そのまま使います。
- 1 つの操作の転送のあいだはデバイスのロック（`fair_mutex`）を持ちます（C は呼び出しのあいだ `fifo_lock` を持つ）。コアの状態は `executor_lock()` の
  中で変えるので、それを読む共有の関数（`lsm6dso_get_fifo_stats()` など）は変更をまとめて見ます。静止時のジャイロのバイアスの読み取りは、バイアスの
  ロックを変更のときだけ取り、眠る間は持ちません（C は測定の間ずっと持つので、`imu cal reload` は測定のあとまで待つ）。その間に校正を読み直すと、
  追従の数が読み直したもののから数え直されるので、測定の中で更新か拒否が 1 回でもあったかを別に覚えて、C と同じ結果（成功、`-ERANGE`、`-EAGAIN`）にします。
- 眠るのは段のタイマーです（マイクロ秒の単位で正確）。
- 起動（`lsm6dso_contiki_initialize()`）はプロセス "console" の中で I2C0 のあと、`app_main()` の前に走ります。`dmesg` にはほかの OS と同じく
  「Initialize device lsm6dsox@6a」と「chip id 0x6c」が出ます。プロセスはこれを待ちます（実機で約 1 ms）。失敗はログに残し（「failed to initialize
  chip」）、デバイスは使えないままにします。そのとき `imu` はそう表示します。
- INT1 の立ち上がりは `lsm6dso_stream_int1()` を呼び、ストリームの処理を保留にして、要求を出したタスクを起こします。

## IMU の取得

`contiki/lib/imu`。コマンドは `imu`（`start`、`stop`、`status`、`cal [reload|zero]`）。

| `common/` からそのまま | このビルドで書いたもの |
|---|---|
| `services/imu`: `internal/imu_raw_batch.c`、`internal/imu_raw_packet.c`、`imu_raw_time.c`、`internal/imu_tick_clock.c`、`internal/imu_raw_queue.c`、`imu_cal_codec.c`。`compat/libc_net/inet.c`（`inet_pton()`、`inet_ntop()`） | `imu_stream.c`（`services/imu/imu_stream.c` のコピー: 定数、設定、数、検査、順序は同じで、待ちを protothread に）、`imu_cal.c`（`imu_cal.c` をこのビルドのデバイスの上で）、`shell/imu_shell.c`（`shell/imu/imu_shell.c` のコピー。`start` と `cal zero` は protothread）、`include/imu_contiki.h` |

- 上の段の 1 つのタスクが、ほかの OS のストリームのスレッドと FIFO の worker の処理をします（Embassy 版と同じ）: ストリームの処理（INT1、要求）、
  ストリームの poll（終わらなかった 1 ステップの 20 ms あと）、停止、次の報告・時刻の点・flush のうち先に来たものを待ち、ストリームの 1 ステップを自分で走らせ、
  そのバッチをすぐに処理します。そのため完了のキューは無く（`dropped_completions` と `bufferless_completions` は 0 のまま）、バッファーは 1 つ
  （FIFO 1 杯分、3.6 KiB）です。
- 開始（`imu_stream_start_pt()`）はシェルのプロセスで走ります: KV の設定、センサーのレートとウォーターマーク、セッションの数の書き戻し、送信の開始。
  そのあとフラグと起床でタスクに渡します。タスクは KV を呼びません。数はメインループが `executor_lock()` の中でコピーします。`cpu_active` は
  Pico SDK の上のほかの OS と同じく `cpu_load_get()` です。
- 停止: 停止を要求し、ストリームの poll ごとに 1 ステップ（バッチの一時停止、残りの読み出し、終わり）を走らせます。C の worker が自分を予約し直すのと
  同じ間隔で、長くて 2 s。それまでに終わらないストリームは取り消し、再起動まで開始を受け付けません。
- オーバーランか I2C のエラーはストリームを終わらせ、タスクは新しい epoch で始め直します（`recoveries`）。ほかの OS と同じです。
- バッチは、タスクの中で `imu_raw_batch.c` が呼ぶ `imu_raw_mqtt_submit()` で送信のキューに入ります（「MQTT の送信」の節）。タスクは FIFO を始める前に、
  送信の接続を 20 ms ごとに見て 3 s まで待ちます（C と同じ）。送信の停止（`imu_raw_mqtt_stop_pt()`）は、タスクの終わりと、取り消した開始で `PT_SPAWN()` で待ちます。
  その状態はタスクと開始の状態の構造体にあります。
- 計測の間も KV に書けます（FreeRTOS 版、Embassy 版と同じ）。セクターの消去は割り込みを 34〜40 ms 止め、FIFO（512 word。6667 Hz で毎秒約
  13,300 word）は約 38 ms で満ちるので、消去でオーバーランが起きえます。そのときは新しい epoch で続けます。

## NINA-W102

`contiki/lib/nina`。SPI1（SCK GPIO14、TX GPIO11、RX GPIO8、8 MHz、モード 0）、CS GPIO9、READY GPIO10（入力、プルアップ、0 で準備）、
RESET GPIO3、IRQ の線 GPIO2（モジュールのイベントの立ち上がり）。共有のコア（`common/drivers/nina`）のヘッダーと、待たない部分と、ボードの
部分（`port/pico_sdk/nina_bus_rp2040.c`: SPI1 とピン）をそのまま使い、待つ関数を protothread にコピーします。

| `common/` からそのまま | このビルドで書いたもの |
|---|---|
| `drivers/nina/include/`、`internal/`（`nina_proto.h`、`nina_wait.h`、`nina_wifi.h`、`nina_sock.h` の型と定数）、`port/nina_bus.h`、`port/pico_sdk/nina_bus_rp2040.c`（SPI1、CS、READY、RESET、IRQ の線）、`port/pico_sdk/nina_board_rp2040.h`、`nina_bus_dma_rp2040.h` | `nina_proto_pt.c`（コマンドと応答、READY の待ち、最初の要求でのリセット、能力の問い合わせ）、`nina_wait_pt.c`、`nina_wifi_pt.c`（Wi-Fi の操作と Wi-Fi のタスク）、`nina_cmd.c`（ソケットと名前解決のコマンド）、`include/nina_contiki.h`（API） |
| | `nina_os_contiki.c`（カーネルの機能: 待ちを始めると終わりの 2 つに分け、どの段の protothread でも待てる。眠りはマイクロ秒の段のタイマー） |
| | `nina_bus_board.c`（`nina_bus_dma_rp2040.h` の実装: SPI1 の DMA、`DMA_IRQ_1` の共有のハンドラー。READY と IRQ の線の `IO_IRQ_BANK0` の割り込み） |
| | `shell/nina_shell.c`（`common/shell/nina/nina_shell.c` のコピー。`nina version` は protothread） |

- 要求は、呼ぶ側の状態（`struct nina_request`、`struct nina_wifi_call`）の上の protothread で、どの段からでもメインループからでも
  `PT_SPAWN()` で走らせます。モジュールのコマンドは NINA のロック（`fair_mutex`）で来た順に並びます。
- 転送: 64 バイトより短いものは CPU で読み書きし、64 バイトからは DMA で送受信して、受信のチャンネルの終わり（`DMA_IRQ_1`）で待つ側を起こします。
  期限は送信の開始から（3 + 長さ / 256）ms で（開始の前に上の段が走っても転送の時間は短くならない）、過ぎればチャンネルを止めて `-EIO` にします（ログに「SPI1 DMA did not end in N ms」）。DMA のチャンネルが取れないか止まらないときは、
  以後すべて CPU で読み書きします。チャンネルは I2C0 のあとに取ります。
- READY の待ち: 望む向きの端（準備は立ち下がり、busy は立ち上がり）の割り込みを、待つ前に許可します（それまでに残っていた端は捨てる）。
  端か期限で待つ側を起こし、待ちのあとで止めます。IRQ の線の立ち上がりは数え、イベントを待つ全員を起こします（ソケットのイベントのため）。
- 起動は中の段のタスク `nina_wifi` が行います（最初の要求でモジュールをリセットして約 760 ms、MAC アドレス、能力の問い合わせ）。
  プロセス "console" はこれを待たずに起動を続けます。モジュールが応答しないと、その要求が失敗するだけで、ログには何も出ません
  （ほかの OS と同じ。MAC アドレスは 00:00:00:00:00:00 のまま）。
- `nina version` と `nina passthrough` は FreeRTOS 版と同じ構文と出力です。
- 中継モード（`common/drivers/nina/include/nina_passthrough.h`）: `nina passthrough confirm` は 2 行を表示し、100 ms 待って（protothread の
  イベントタイマー。最後の行を USB の割り込みが送る）、`nina_passthrough_request()` で要求を watchdog の scratch レジスターに残して再起動します。
  次の起動の `platform_init_stage_one()` が要求を見つけると（`nina_passthrough_check()`）、`fault_boot()` のあとで `nina_passthrough_run()` を
  走らせ、カーネル、プロセス、段、ほかのデバイスを始めません。中継はほかの Pico SDK の上の OS と同じ共有のファイル（`nina_passthrough.c`、
  `port/pico_sdk/nina_passthrough_os.c`、`nina_passthrough_bus_rp2040.c`）を変えずに使います。`nina_passthrough_os.c` の TinyUSB の
  コールバック `tud_cdc_line_state_cb()` は、`nina.cmake` が `nina_passthrough_os_line_state_cb` の名前でコンパイルし、`console.c` の
  `tud_cdc_line_state_cb()` が最初に呼びます（中継モードの外では何もしない）。`tinyusb_device` はリンクしません（stdio_usb の TinyUSB を使う。
  リンクすると stdio_usb の `tusb_config.h` が外れる）。

## Wi-Fi

`contiki/lib/wifi`。コマンドは `wifi`（`scan`、`connect`、`disconnect`、`status`、`cred add|delete|list|auto_connect`）と `ifconfig` で、
構文と出力は FreeRTOS 版と同じです。ほかの OS は Zephyr の net_mgmt と Wi-Fi の管理（互換層のスレッドとハンドラーの中の待ち）を使いますが、
ここでは同じ確認と結果の順を protothread で書きます。

- インターフェースは互換層のもの（`zephyr_net_if.c`。割り込みのロックの下なので、どの段からでも変えられる）で、起動時に MTU 1500、dormant で登録します。
  コアの操作（アドレス、dormant、接続の結果、切断）は Zephyr のバインディング（`drivers/nina/port/zephyr/nina_net.c`）と同じに、インターフェースを変え、イベントを上げます。
- 要求（`wifi_mgmt_scan_pt()`、`_connect_pt()`、`_disconnect_pt()`、`_iface_status_pt()`）: 互換層のハンドラーの確認、`nina_net.c` の確認、
  コアの protothread を、C と同じ順と結果で行います（違いは、インターフェースが NULL のときだけ `-ENOTSUP`）。
- イベント: プロセス `net_mgmt` が、どこからでも入れられる 5 個のキューからコールバックを呼びます。キューが満ちていると、そのイベントを捨てます
  （C は 10 ms 待ってから捨てる）。
- 保存した資格情報: KV の `wifi_cred/<n>`（Zephyr 版の形式。`wifi_credentials.c` とその settings のバックエンドをそのまま）。起動の順は FreeRTOS 版と
  同じで、`wifi_credentials_init()` が KV をマウントするので、`dmesg` の `fs_nvs` の行は「USB console started」の前に出ます。`kv wipe confirm` は
  資格情報のキャッシュも消します（`CONFIG_WIFI_CREDENTIALS`）。KV を呼ぶのはプロセスだけです（段のタスクは呼ばない）。
- `wifi cred auto_connect`（`NET_REQUEST_WIFI_CONNECT_STORED`）: 共有の `wifi_credentials_shell.c` がハンドラーの中で呼ぶので、要求をプロセス
  `wifi_stored` に渡して 0 を返します（C もこの要求の結果に関わらず 0）。プロセスは保存した順に、受け付けられるまで接続を要求します。資格情報は
  使ったあとに消します。保存した一覧は、C は要求の時に読みますが、ここではプロセスが 1 件ずつ要求する時に読みます（一覧のコピーを持たないため）。
  要求のすぐあとに `wifi cred add|delete` をすると、変えたあとの一覧で接続します。
- 自動の接続（`wifi_profile.c`。`common/services/wifi_profile/wifi_profile.c` のコピー）: `app_main()` が始めます。再接続の要求（起動のとき、ドライバーが切断を検出したとき、`wifi cred auto_connect`）のあと、4 s 待って
  保存した資格情報で接続し、アドレスが無い間は 32 s ごとに（1 s ごとに確かめて）繰り返します。`wifi disconnect` は、次の接続の要求まで止めます。
  C のセマフォー（上限 1）は、中段の Wi-Fi のタスクが立てるフラグで、プロセスは割り込みを止めて読むと同時に下ろします（読んでから下ろすまでの間の要求を失わない）。
- 接続のあとに始めるもの（時刻同期、自動の接続）は、`NET_EVENT_WIFI_CONNECT_RESULT` のコールバックを `net_mgmt` に足します。コールバックは
  Zephyr と同じく前に足され、あとで足したものから呼ばれます（時刻同期は `app_main()` の中で自動の接続より前に足すので、自動の接続の次に呼ばれる。
  FreeRTOS 版と同じ順）。MQTT の送信はイベントを使わず、接続のたびにゲートウェイを読みます。
- `wifi` の待つ部分は protothread です。要求の状態（約 290 バイト）はセッションの状態（256 バイト）に入らないので、1 つを静的に置き、
  `fair_mutex` で順に使います（2 つのセッションの `wifi` は順に走る）。

## ソケット

`contiki/lib/sock`。ほかの OS のソケットの offload（`common/drivers/nina/nina_sock.c` の表と 1 回のパス、`port/zephyr/nina_socket.c` の
ループと待ち、`nina_dns.c`）を 1 つの層の protothread にしたもので、呼ぶ側の `struct nina_socket_call` の上でどの段からでもメインループからでも
`PT_SPAWN()` で走らせます（`include/nina_socket_contiki.h`）。モジュールの命令は `contiki/lib/nina` の `nina_cmd_*_pt()` です。命令、引数、確認、
順序、定数、期限、時計の読み方、エラーは C と同じです。

- ソケットはモジュールの表（`g_nina_sockets`、10 個）の添字で、descriptor の表はありません。閉じたソケットへの呼び出しは、`zsock_*()` が offload の前に
  返すのと同じく `EBADF` です。
- 表のロック（`contiki/lib/fair-mutex`）は 1 回のパスの間だけ持ち、待ちをまたぎません。ロックの順は「表 → NINA」です。各パスはロックの下で、
  呼び出しがソケットを見つけてから閉じられていないか（世代）を確かめます: 最初の待ちの前なら `EBADF`、あとなら `EINTR`。別のタスクの close は
  待ちを早めません。送信の順番もロックの下で見て取ります。
- `sendmsg` は C と同じく iovec を 1 つのバッファー（`NINA_TCP_MAX_IO` + 3 バイト、4 バイト境界）につなぎ、1 回の送信の命令にします。
  つなげる位置は 0〜3 バイトずらし、いちばん長い iovec が自分の番地の下位 2 ビットのまま入るようにします。ROM の `memcpy()` は、番地の下位
  2 ビットが同じときだけワード単位でコピーするためです。
- Wi-Fi の切断はこの層では見ません（C と同じく、モジュールの命令の結果で分かる）。名前の解決（`nina_dns_getaddrinfo_pt()`）の結果は呼ぶ側の構造体に入ります。

## 時刻同期

`contiki/lib/time-sync`。コマンドは `ntp status` と `date`（どちらも `common/shell` のまま）。`common/services/time_sync/time_sync.c` のスレッドを
中の段のタスク `time_sync` にしたコピーです。定数、順序、確認、結果は C と同じです。

| `common/` からそのまま | このビルドで書いたもの |
|---|---|
| `services/time_sync/internal/time_offset.c`、`shell/ntp/ntp_shell.c`（`pico_sdk_ntp_shell()` を `contiki_common()` で） | `time_sync.c`（`time_sync.c` のコピー）、`time_sync_net.c`・`time_sync_net.h`（Wi-Fi の接続と切断の結果、デフォルトゲートウェイ）、`include/time_sync_contiki.h`（タスクの開始） |

- タスクは要求のフラグ（C の `sync_request`）を待ちます。Wi-Fi の接続の結果（`net_mgmt` のコールバック）が立てます。接続の間は、サーバー
  （デフォルトゲートウェイか、`CONFIG_NINA_NTP_SERVER` をモジュールで解決したもの）、UDP のソケット、新しい推定のあと、`CONFIG_NINA_NTP_INTERVAL_MS`（2 s）ごとに
  1 回のやり取りを、接続の世代が変わるまで続けます。エラーはソケットを閉じ、5 s 後か次のイベントでやり直します。
- やり取り: 要求を送り、応答を待たずに読む（`MSG_DONTWAIT`）ことを 1 ms ごとに、合うまで、uptime で 250 ms まで繰り返します。待ちは段のタイマーです
  （マイクロ秒で正確。C の `k_sleep()` は 1 tick 長い）。送信が要求の全部に満たないときは `-EIO` です（Embassy 版と同じ）。
- ロック（C の `sync_lock`）は `executor_lock()` です。書くのはタスクだけで、読むのは上の段の取得のタスクとメインループ（`ntp status`）です。
  ロックの間はどちらの段もタスクを走らせないので、上の段の読み出しは途中の更新を見ず、待ちません。取得がバッチと時刻の点ごとに呼ぶ読み出し
  （`time_sync_mono_us()`、`time_sync_unix_us()`、`time_sync_estimate_us()`）は RAM に置きます。
- 起動: `app_main()` が `time_sync_init()`（コールバックの登録）を呼び、そのあとプロセス "console" がタスクを始めます。`net_mgmt` はプロセス "console" が
  戻ってからイベントを配り、要求はフラグに残るので、取りこぼしません。

## MQTT の送信

`contiki/lib/mqtt`。`common/services/imu/imu_raw_mqtt.c` を protothread にしたコピーで、送信のスレッドは中の段のタスク `imu_raw_mqtt` です。
定数、トピック、パケット、順序、数、ログの行は C と同じです。

| `common/` からそのまま | このビルドで書いたもの |
|---|---|
| `services/imu/internal/mqtt_min.c`（MQTT のクライアント）、`imu_raw_status.c`（JSON） | `imu_raw_mqtt.c`（`imu_raw_mqtt.c` のコピー）、`mqtt_min_contiki.c`（`mqtt_min.c` のソケットの層と、API の呼び出しの再実行）、`include/imu_raw_mqtt_contiki.h`、`include/mqtt_min_contiki.h` |

- タスクは開始を待ち、接続し（`imu.host` のアドレスか、試すたびに読み直すデフォルトゲートウェイ。無ければ `-ENETUNREACH`）、そのあと繰り返します:
  保留の info、1 s ごとか状態が変わったときの status、キューから 1 バッチ、100 ms ごとのブローカーからの入力と keep-alive、キューが空なら 5 ms 眠る。
  失敗は接続を捨てて数え、同じ種類が続く間は 1 回だけログに書き、1 s 後に次を試します。待ちは段のタイマーで正確です（C の `k_sleep()` は 1 tick 長い）。
- `mqtt_min.c` は変えずに使います。そのソケットの層は同期の呼び出し（`socket`、`connect`、`send`、`sendmsg`、`recv`、`close`）なので、
  `mqtt_min_contiki.c` が API の呼び出し（接続、publish、入力、keep-alive、中断）を protothread にし、呼び出しを最初から再実行します: まだ結果の無い
  ソケットの呼び出しに来たら、その呼び出しを記録して戻り、ソケットの protothread（`contiki/lib/sock`）で済ませて結果を記録し、もう一度走らせます。
  記録した呼び出しには記録した結果を返します。1 回の API の呼び出しは、ソケットの呼び出しが要らなくなるまでこれを繰り返します。記録は close のほかに
  24 個で、それより多くに分けて受け取られる送信は、ソケットに届かず `-ENOBUFS` で失敗します（失敗した送信として、クライアントが閉じて接続し直す）。
- ロック: キュー、取得の報告、publish の数は、取得のタスク（上の段: `imu_raw_mqtt_submit()`、報告、停止）、送信（中の段）、メインループ（開始、数）が
  使い、どれも `executor_lock()` です。C と同じく put と take はその中でバッチ（2.4 KiB）をコピーします。
- 開始（`imu_raw_mqtt_start()`）には、`imu start` がメインループで KV の `imu.host`・`imu.port` を読んで渡します。取得のタスクは接続を 3 s まで待ちます
  （FreeRTOS 版と同じ）。停止は `imu_raw_mqtt_stop_pt()` で、残りのキューと状態 "stopped" を送るのを 10 ms ごとに見て 500 ms まで待ち、接続を閉じます。
- 1 バッチの publish は、`mqtt_min.c` の `sendmsg`（ヘッダーとペイロードの 2 つの iovec）がソケットの層で 1 つにつながり、NINA の送信の命令 1 回
  （要求と応答の 2 回の SPI のやり取り。ペイロードは DMA）になります。C と同じ回数です（ソケットと NINA の差分テストが SPI のバイトと転送の分け方まで比べる）。

## KV

KV はほかの OS のファームウェアと同じものです。フラッシュの末尾 8 KiB に Zephyr 版の形式（NVS の上の settings の項目）で置き、
共有の cmake の関数でそのまま足します。ほかの OS のファームウェアが書いた値（校正値、`imu.port`、`imu.session`、Wi-Fi の資格情報）は
そのまま読め、残ります。イメージは KV の領域にかかりません（`kv.cmake` が足す `common/chip/rp2040/port/pico_sdk/ld` の部分で確かめる）。

- 起動: プロセス "console" が、リンカースクリプトから領域の境界を確かめ（`flash_kv_os_initialize()`。フラッシュには触れない）、
  そのあと `app_main()` が KV をマウントします（`kv_store_init()`）。ほかの OS のファームウェアのスレッド "main" と同じです。
  領域に NVS でも消去済みでもないデータがあると、使わず、触れません。`dmesg` の `flash_kv` の行に出て、`kv wipe confirm` までの
  呼び出しはすべて `-EILSEQ`（-138）で失敗します。
- 書き込みと消去は、Pico SDK の `flash_safe_execute()` の中で、このコアの割り込みを止めて行います（`PICO_FLASH_ASSUME_CORE1_SAFE=1`。
  コア 1 は動かさず、`pico_multicore` もリンクしない）。1 回に 256 バイトのページ 1 つ（約 0.4〜0.5 ms）か 4 KiB のセクター 1 つ（34〜40 ms）で、
  FreeRTOS 版と同じです。その間、割り込み（USB、TIMER のアラーム）は保留され、あとで走ります。時計は TIMER なので時間は失われず、
  期限の来たイベントタイマーはそのとき起きます。Pico SDK の `flash_range_program()`・`flash_range_erase()` は RAM にあります。
- KV、NVS、settings のロックは `k_mutex` で、ここでは入れ子の数です。呼ぶのはプロセス（シェルのコマンド、起動）だけで、
  割り込みハンドラーからは呼ばず、protothread の待ちもまたぎません。

## 異常停止

出口は Pico SDK の上のほかの OS のファームウェアと同じもの（`common/compat/port/pico_sdk/fault.c`）です。HardFault、`panic()`、
互換層のアサート、`assert()`、`_exit()` が記録を作り、起動が触れない RAM と watchdog の scratch レジスターに残し、watchdog で
再起動します。次の起動がそれを取り出し（`fault_boot()`）、RAM ログに書き、端末をつないだ最初の 1 回と `fault` で表示します。
HardFault のハンドラーは crt0 のものを、`panic()` は Pico SDK のものを置き換えます（`PICO_PANIC_FUNCTION` を空にする）。
Contiki-NG の watchdog の関数は空のままで、RP2040 の watchdog はほかに使いません。

Contiki-NG の部分（`contiki/lib/compat/fault_os.c`）:

- 記録の名前（「In task」）は、走っているプロセスです。`process_current` の状態が「呼ばれている」間だけその名前にします
  （`os/sys/process.c` は、プロセスが戻ったあとも `process_current` を残す）。割り込みハンドラーで止まったときは、割り込まれた
  プロセスの名前で、割り込みは記録の例外番号で分かります。プロセスの外では `main`（メインループ。互換層のただ 1 つのスレッド）、
  プロセスが始まる前は空（「Before the scheduler started」）です。プロセスとその名前は、RAM とフラッシュの中だけ読みます。
- スタックのあふれ: スタック 1 つの下には、触れると止まるものがありません（底の下はヒープの上端）。アイドル（`platform_idle()`）が
  最初に、底の 32 バイトがまだ stack-check の塗りのままかを確かめ（`fault_os_stack_check()`）、違えば「stack overflow」で出口に
  入ります。段のハンドラーも出口で同じことを確かめます。FreeRTOS がタスクの切り替えのたびにスタックの端を確かめるのと同じ考えです。
  あふれは、それでファームウェアが先に止まらなければ、次のアイドルか段のハンドラーの出口で見つかります。RP2040 の MPU（Pico SDK の
  `PICO_USE_STACK_GUARDS`）は使いません。Cortex-M0+ では、ガードへの書き込みで HardFault に入るときの例外フレームもガードに
  かかってコアがロックアップし、再起動するものがないためです。

## センサー（`sensor`）

`contiki/lib/sensor`。コマンドは `sensor`（`get`、`attr_set`、`attr_get`、`trig`、`stream`）で、構文、help、Tab 補完、出力、エラーは FreeRTOS 版と
同じです（`sensor info` は無い）。

| `common/` からそのまま | このビルドで書いたもの |
|---|---|
| `compat/zephyr_device.c`（デバイス `i2c@40044000` と `lsm6dsox@6a`。`CONFIG_LSM6DSO_STREAM` は無いので `gpio0` は無い）、`compat/sensor_default_rtio.c`（既定のデコーダー）、`compat/zephyr_sensor_clock.c`（センサーの時計）、`drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c`（LSM6DSO のデコーダーとバッチのヘッダーの読み取り `lsm6dso_fifo_buffer_words()`） | `lsm6dso_sensor_contiki.c`（`port/zephyr/lsm6dso_sensor.c` のコピー: 待たない呼び出し（`attr_get`、`channel_get`、`get_decoder`）はデバイスの API、待つもの（fetch、`attr_set`）は `lsm6dso_pt.c` の上の protothread。確認、結果、ログの行は同じ順。`trigger_set` は無い（ほかの OS と同じく `-ENOSYS`）） |
| | `sensor_read_contiki.c`（単発の読み出し: `lsm6dso_rtio.c` の fallback（Zephyr の `default_rtio_sensor.c`）のコピー。同じ手順、フレーム、ログの行で、fetch は protothread、フレームは `malloc()`） |
| | `shell/sensor_shell.c`（`shell/sensor/sensor_shell.c` のコピー。`get` と `attr_set` は protothread）、`shell/sensor_shell_stream.c`（`compat/sensor_shell_stream.c` のコピーと、そのタスクとプロセス）、`shell/sensor_shell_os.h`（Zephyr 版の設定の値） |

- `sensor get`: ハンドラーがデバイスとチャンネルを確かめてチャンネルをコピーし（`malloc()`）、protothread が読んで、処理のコールバック
  （`sensor_shell_processing_callback()`）で表示してからプロンプトに戻ります（FreeRTOS 版の 2 s までの待ちと同じ見え方）。ストリームが FIFO を持つ間は
  `Read failed: -16` です。
- `sensor attr_set`: ハンドラーが語をコピーし（ハンドラーが戻ると語は解放される）、protothread が属性を 1 つずつ、前の設定を待ってから次を解析して
  設定します（C のループと同じ順）。
- `sensor stream`: 上の段のタスク `sensor_stream` が要求を出し（ドライバーの submit と同じトリガーの確認: `fifo_wm incl` 以外は `-ENOTSUP`）、INT1 か
  前のステップの 20 ms あとにストリームの 1 ステップ（`lsm6dso_stream_step_run()`）を走らせます。バッチか終わりはメインループのプロセス `sensor_shell` に渡し、
  プロセスが表示してからタスクに返します（バッファーは 1 つ、ストリームの間だけ `malloc()` の 3.6 KiB）。割り込みの段では表示しません。
  終わりは読み出しのエラーとして表示し（`Read failed: -75` など）、取り消し（`off`、端末の喪失）の終わりは表示しません。
  `on` はハンドラーで C と同じ確認（動いているストリーム、トリガー、操作）をしてから protothread で submit を待つので、submit の拒否（IMU の取得が FIFO を
  持つ: `Read failed: -16`）はプロンプトの前に出ます。`imu start` とは排他です（ドライバーが 1 つの要求だけを受ける）。始めたセッションの端末が無くなる
  （Telnet のクライアントが切断されるか、別のクライアントが来る。コンソールの端末の番号 `shell_console_terminal()` が変わる）と、次のバッチがストリームを
  取り消し、表示しません。

## Telnet

`contiki/lib/telnet`（`telnet.c`）。ほかの OS のファームウェアの Telnet のシェル（`common/compat/shell_engine/shell_telnet.c`。Zephyr 版の Telnet のバックエンドの
振る舞い）の 2 つのスレッドを、中の段のタスクとメインループのプロセスにしたものです。定数（ポート 23、行のバッファー 80 バイト、100 ms、入力 512 バイト、
いちばん長い行 511 文字、1 行あたり 10 ms ごとに 10 s まで空きを待つ、1 s ごとの再起動）、確認、順序、結果、ログの行は C と同じで、関数は C の名前のままです。
起動は `shell_telnet_init()`（`common/compat/include/shell_telnet.h`）で、`wifi_shell_init()` のあとに呼びます。失敗しても起動は続けます。

- 中の段のタスク `telnet_service`（C のスレッド `telnet_service`）: 待ち受けのソケット（任意のアドレス、ポート 23、backlog 1）を開き、それとクライアントを
  NINA の poll で 20 ms ごとに見て、クライアントを受け付け・拒否し（2 本目はすぐ閉じる）、読み、Telnet のコマンド（IAC ...。どれにも答えず、IAC SB で
  接続を終える）を取り除き、接続を終えてサーバーを再起動します（C の `service_main()`）。読んだものは入力のバッファーに入れ、プロセスを poll します。
  待ち受けのソケットは NINA の起動のあとでタスクが開くので、`Telnet shell backend initialized` は RAM ログで起動の行のあとに出ます。
- プロセス `shell_telnet`（C のスレッド `shell_telnet`）がセッションです。入力を 64 バイトずつ取り、C の `session_take()` と同じにエコーなしで行を集め
  （CR、LF、CR LF、LF CR、CR NUL が行の終わり。印字できる文字を集め、ほかは捨てる）、行を `shell_session_execute()` で実行し、待つコマンドの protothread を
  `shell_session_command_step()` で終わるまで走らせてから、プロンプトを書きます。次の行はコマンドを待ち、その間も USB のセッションのプロセスは動きます。
- 出力: セッションのコンソールに書いたものは出力のキュー（`dmesg` の 4 KiB と行の終わりが入る大きさ。`dmesg` は始めたときのログの終わりで止まるので、その間に記録された行で増えない）に入り、プロセスが順に送ります: 80 バイトの行の
  バッファーを行の終わりか満ちたときに送る。セッション自身のテキストは 1 行あたり 10 s まで空きを待ち（10 ms ごと。だめなら
  `Failed to send 11, shutting down` で接続を終える）、ほかのプロセスのテキストは 1 回だけ試す。キューは、セッションが書いた行の終わり、ハンドラー、
  protothread の各実行、プロンプトのあとに送るので、送信は C と同じ順と時刻になります。行の途中は、入力を全部取ったときか、最初のバイトの 100 ms あとに
  送ります。段のタスクが書いたものは捨てます。
- 切断: ほかの OS のファームウェアと同じく、クライアントが切断してもコマンドは最後まで走ります。そのテキストは、その間に来た次のクライアントに送られ
  （行のバッファーは送るときに繋がっているクライアントのもの）、そのあとプロンプトは出ません。切断されたクライアントが送った残りの入力は捨てます。
  コンソールの端末の番号（`shell_console_terminal()`）は、C と同じく受け付けたときと接続が終わったときに増えるので、切断されたクライアントの
  `sensor stream` は止まります。

## zperf

`contiki/lib/zperf`。ほかの OS のファームウェアの小さな iperf3（`common/compat/zperf_iperf3.c`）の待ちを protothread にしたもの（`zperf_iperf3_pt.c`）と、
`zperf` のコマンド（`shell/zperf_shell.c`。`common/shell/zperf/zperf_shell.c` のコピー）です。プロトコル、メッセージとそのバイトと順序、制限、タイムアウト、
結果、サブコマンド、help、構文、出力、エラーは C と同じです。パラメーターと結果の JSON は `zperf_iperf3.c` をそのままビルドして使います（そのクライアントと
サーバーはだれも呼ばず、リンカーが捨てる）。

- `zperf tcp upload`: クライアントは、ハンドラーが語を確かめて `Starting...` などを書いたあと、セッションのプロセスの中でコマンドの protothread が spawn します。
  同時に 1 つで（`-EBUSY`）、ブロックごとに譲ります（C の `k_sleep(K_NO_WAIT)`）。モジュールが待たずに受け取っても、長い試験の間にほかのプロセスが動きます。
- `zperf tcp download [port]`、`download stop`: サーバーはメインループのプロセス `zperf_server`（C のスレッド `zperf_server_tid`）で動き、開始と停止は
  コマンドの protothread がサーバーのロック（`fair_mutex`）を取って行います。各試験の報告は、始めたセッションにサーバーのプロセスから書きます。
  C のセマフォー `srv_stopped` は、答えた停止の数です。停止は要求した時の数と比べるので、前の停止の答えを取らず、自分の答えをあとの停止に上書きされません。
- バッファーとソケットの呼び出しの状態は静的です（Embassy 版と同じ。C は使う間だけ `malloc()` する）。`-ENOMEM` は出ません。
- 呼ぶ側が試験を取り消す道（`shell_pt_cancelled()`）がありますが、どの端末もセッションのコマンドを取り消さないので、ファームウェアでは使われません。

## シェル

エンジンはほかの OS のファームウェアと同じもの（`common/compat/shell_engine`: 行の編集、コマンドの表とその実行、コンソール）です。
セッションは `contiki/lib/shell` のもので、ほかの OS のファームウェアのシリアルのセッション（`shell_serial.c`）と同じに振る舞います。

- セッション（`struct shell_session`）は、行の編集、コンソール、protothread（`shell_session_input()`）からなります。プロセスが読み込みのたびに
  この protothread を spawn します。protothread は文字を、セッションのコンソールに束ねた行の編集に渡し、コマンドが protothread を始めたら
  それを走らせます。プロセスごとにセッションを 1 つ持てます。USB のセッションはプロセス "console"（`src/console.c`）です。行の編集を使わない
  端末（Telnet）は、行を自分で集めて `shell_session_execute()` で実行し、コマンドの protothread を `shell_session_command_step()` で走らせます
  （`shell_session_input()` も同じ 2 つを使う）。
- プロセス "console" は poll を待ちます。stdio_usb のコールバック（文字の到着、DTR の変化）が poll します。端末がポートを開くと、
  ほかの OS のファームウェアのセッションと同じく 50 ms 後に `"\r\n"`、プロンプト、それまでに打った行を書きます。
- セッションのコンソールが既定のコンソールです。プロセスが `printf()` で書いたものは USB に出ます。

### 待つコマンド

待つコマンド（`sleep`、`i2c`、`imu start`、`wifi`、`nina version`、`sensor get`、`zperf` など）は、ハンドラーの中で止まれません（メインループ全体が止まる）。ハンドラーは引数を確かめ、残りに要るものを
セッションの状態に入れ、protothread を始めます（`shell_pt_start()`、`contiki/lib/shell/include/shell_pt.h`）:

```c
struct sleep_state {
	struct etimer timer;
	clock_time_t ticks;
};

static PT_THREAD(sleep_thread(struct pt *pt, const struct shell *sh))
{
	struct sleep_state *st = SHELL_PT_STATE(sh, struct sleep_state);

	PT_BEGIN(pt);
	etimer_set(&st->timer, st->ticks);
	PT_WAIT_UNTIL(pt, etimer_expired(&st->timer) || shell_pt_cancelled(sh));
	etimer_stop(&st->timer);
	PT_END(pt);
}
```

コマンドはほかと同じに登録します（`SHELL_CMD_ARG()`）。語の照合、引数の数の確認、help、Tab 補完はエンジンのものです。ハンドラーが戻ると
行の編集はすぐにプロンプトを書きます（`cli.c`）。セッションは、protothread が始まっている間はそれを捨て、protothread が終わるまで
自分のプロセスで走らせてから、プロンプトを書いて次の文字を取ります。FreeRTOS 版と同じく、その間に打った文字（Ctrl-C を含む）は USB の
バッファーで待ち、コマンドのあとで効きます。その間もほかのセッションのプロセスは動きます。`reboot` と `bootsel` は待つコマンドで、行を書いてから
段のタイマーで 100 ms 待って再起動するので、Telnet のセッションにも最後の行が届きます（C と同じ順）。セッションの外では、ハンドラーの中で 100 ms 待ちます。

コマンドの protothread の決まり:

1. **待ちをまたいで使うものは状態に置く。** `SHELL_PT_STATE(sh, type)`（セッションごとに `SHELL_PT_STATE_SIZE` バイト。コンパイル時に確かめる）。
   ローカル変数に置かない。ハンドラーが埋める。
2. **argv は残らない。** コマンドの処理は、ハンドラーが戻ると語のコピーを解放する。ハンドラーが解析して、要るものをコピーする。
3. **どの待ちの条件にも `shell_pt_cancelled(sh)` を入れる。** 待ちのあと、始めたもの（`etimer_stop()`）を止めて終わる。
   `shell_session_cancel()` がセッションのコマンドを取り消す。いまはどの端末も呼ばない（ほかの OS のファームウェアと同じく、USB の端末を閉じても、
   Telnet のクライアントが切断しても、コマンドは最後まで走る）。切断で止めるかどうかを 1 か所で切り替えられるよう、使われない関数として残している。
4. **`shell_print(sh, ...)`（か `printf()`）で書く。** protothread が走る間、セッションがコンソールを束ねている。
5. **待ちをまたいで `k_mutex` やロックを持たない。** 中で互換層の待ち（`k_sleep()`、`k_sem_take()`）を使わない。メインループが止まる。
6. **1 回の実行を短くする。** 長いループは数百 µs ごとに譲る（`PT_YIELD()`）。ほかのプロセスとセッションを走らせるため。
7. **入れ子の待ちは子の protothread にする**（`PT_SPAWN()`。その `struct pt` は状態に置く）。`switch` の中で待ってよい。Contiki-NG の protothread は
   GCC のラベルのアドレスを使う（`contiki-conf.h` の `LC_CONF_INCLUDE`）。それが使われるよう、`sys/pt.h` より先に `contiki.h` を読む。
8. **名前**は protothread を `<コマンド>_thread`、状態を `struct <コマンド>_state` にし、ハンドラーの隣に置く。
9. セッションの外で走ったハンドラー（`shell_pt_state()` が NULL。`shell_engine_execute()` を自分で呼ぶもの）は、残りを自分でするか失敗する。
   `sleep` はそこで `k_sleep()` で待つ。`i2c` は失敗する（`-EINVAL`）。
10. **段の protothread も 1・5・6・7 に従う。** 加えて、段のタスクが待つのは、だれかが起こす条件（I2C のセマフォ、`wtimer`、ロック）だけにする。
   `PT_YIELD()` で戻ったタスクは、起こされるまで二度と走らない（段は起床のあるタスクだけを走らせる）。段の中では互換層の待ち、`etimer`、
   `process_post()` を使わない（割り込みから呼べるプロセスの API は `process_poll()` だけ）。
11. **ドライバーの protothread の状態は呼ぶ側が持つ**（`struct i2c_dw_xfer`）。同じ状態を 2 つの段から同時に使わない。ロックを持ったまま
   取り消さない（取り消しはドライバーの protothread が終わってから見る）。
12. **待つコマンドのハンドラーは、protothread を始めたら 0 を返す。** あとで分かった失敗は protothread がメッセージで表示する（C のハンドラーは失敗の値を返すが、
    このシェルはハンドラーの戻り値を表示にも次のコマンドにも使わないので、見える動きは同じ）。

## FreeRTOS 版との違い

コマンドの構文と出力の形は FreeRTOS 版と同じです。違うところ:

| 項目 | FreeRTOS 版 | Contiki-NG 版 |
|---|---|---|
| プロンプト、USB の製品名 | `freertos:~$ `、"FreeRTOS USB Console" | `contiki:~$ `、"Contiki-NG USB Console" |
| `version` | `FreeRTOS kernel <version>, …` | `Contiki-NG release/v5.2, …` |
| `free` | 1 行（malloc） | malloc の行と `stack: reserve 8192 bytes, used at most N`（Embassy 版と同じく、スタックが 1 つ） |
| `ps` | FreeRTOS のタスク（PRIO はタスクの優先度、STACK FREE はタスクごと、`(interrupts)` の行） | 段のタスクとメインループのプロセスと `IDLE`（PRIO は段、STACK FREE は `-` で、スタック 1 つの `(stack)` の行。STATE と PRIO の説明の行）。Embassy 版と同じ形 |
| `sensor get`、`sensor attr_set` のセッションの外 | ハンドラーの中で待つ | `-EINVAL`（`i2c` と同じ） |
| `sensor stream` の表示 | 処理のスレッド `sensor_shell_tid`（RTIO の完了） | プロセス `sensor_shell`（上の段のタスク `sensor_stream` が渡す）。バッファーは 1 つで、表示が終わるまで次のステップを走らせない |
| `sensor stream ... off` の直後の `on` | 前のストリームが終わる前に submit し、ドライバーが拒否しうる | 前のストリームが終わるまで待ってから submit する |
| `nina passthrough confirm` の 100 ms | `k_msleep()` | イベントタイマーの protothread |
| セッションの外の `i2c` | ハンドラーの中で待つ | `-EINVAL`（メインループで待つと、WFI の前の起床を失いうる） |
| `fault` | 「In task」はタスク | 「In task」は Contiki-NG のプロセス（プロセスの間は `main`）。スタックのあふれは次のアイドルで見つかり、名前は `main` |
| `sleep` | セッションのタスクが `k_sleep()` で待つ | イベントタイマーの上の protothread。待つ長さは同じ（ms から ms + 1） |
| DTR からプロンプトまでの待ち | セッションのスレッドが 50 ms ごとに見る | 50 ms のイベントタイマー |
| センサーの起動 | スレッド "main" の中。その間コンソールのスレッドが動きうる | プロセス "console" の中で、これを待つ（約 1 ms） |
| セッションの外の `imu start`、`imu cal zero` | ハンドラーの中で待つ | `i2c` と同じく `-EINVAL` |
| 取得 | ストリームのスレッド、ワークキューの FIFO の worker、完了のキュー | Embassy 版と同じく上の段のタスク 1 つ（`dropped_completions`、`bufferless_completions` は常に 0） |
| NINA の起動 | スレッド "main" の中で待つ（約 760 ms） | 中の段のタスク `nina_wifi` の中。起動は待たない |
| `wifi cred auto_connect` | ハンドラーの中で保存した順に要求する | プロセス `wifi_stored` に渡してすぐ戻る（表示は同じ） |
| ネットワークのイベントのキュー（5 個）が満ちたとき | 10 ms 待ってから捨てる | すぐに捨てる |
| SPI1 の DMA の期限 | （3 + 長さ / 256）tick | （3 + 長さ / 256）ms |
| 2 つのセッションの `wifi` | 同時に走る | 順に走る（要求の状態が 1 つ） |
| 時刻同期と MQTT の送信の待ち（応答の 1 ms、keep-alive の間の 5 ms、再接続の 1 s など） | `k_sleep()`（1 tick 長い） | 段のタイマーで正確（Embassy 版と同じ） |
| NTP の要求の送信が全部に満たないとき | `-errno` | `-EIO`（Embassy 版と同じ） |
| Telnet の出力 | 書くたびに書いたスレッドが送る | セッションの出力のキューに入れ、セッションのプロセスが送る。待てないハンドラーの出力はまとめてハンドラーのあとに送る（キューに入らない分は捨てる）。ほかのプロセスのテキストはキューで 100 ms 待つと捨てる（C のほかのスレッドがコンソールを 100 ms 待ってあきらめるのと同じ） |
| Telnet の待ち受けのソケット | 起動のスレッドがモジュールの起動のあとで開く | 中の段のタスクが NINA の起動のあとで開く（RAM ログの行は起動の行のあと） |
| `zperf` のバッファー | 使う間だけ `malloc()` | 静的（Embassy 版と同じ。`-ENOMEM` は出ない） |
| セッションの外の `zperf tcp upload`・`download`・`download stop` | ハンドラーの中で待つ | 先に書く表示のあと `-EINVAL`（`i2c` と同じ） |

## ホストテスト

`contiki/` で `cmake --workflow --preset host-tests` を実行すると（プリセットの 3 つの手順: ホストの `cc` で `contiki/build/host-tests` を構成、ビルド、`ctest`。
`contiki/CMakeLists.txt` は Pico SDK とそのツールチェーンより前に、ファームウェアの代わりに `contiki/tests/host_tests.cmake` を読み込む）、ホストの `cc` で Pico SDK の偽物（`contiki/tests/pico_fake`: TIMER とアラーム、NVIC（優先度、保留、user IRQ）、PRIMASK、WFI と WFE、stdio。
KV の領域をファームウェアが読むアドレスに置き、SDK の書き込み・消去・`flash_safe_execute()` を持つ。各操作が、割り込みを止めて、領域の中で、
揃っているかを確かめる）の上に次のプログラムをビルドし、同じ名前の CTest のテストとして走らせます。ただし 6 つの `run.sh`（`nina`、`sock`、`time_sync`、
`mqtt`、`telnet`、`zperf`）はそれぞれ 1 つのテストです。`i2c_same` と `lsm6dso_same` は `i2c_ref` と `i2c_contiki`、`lsm6dso_ref` と `lsm6dso_contiki` の
記録を比べます（CTest はその 2 つを先に走らせます）:

| テスト | 範囲 |
|---|---|
| `platform` | プラットフォームの上のカーネル: 起動の段階と RAM ログの開始と前回の異常停止の記録、NINA の中継モードの要求（共有のコアの要求と確認。再起動のあとの起動が RAM ログと記録のあとで中継を走らせ、要求を消す）、時計、poll とイベント、アイドルとスタックの検査、イベントタイマーの起こし方、ctimer と rtimer、割り込みを止める区間 |
| `executor` | 段: 起動のあとの優先度、executor のロック（起床を残して解除のときに走らせる）、表の順、起床が無くなるまでの繰り返しと失われない起床（走っている間の起床を含む）、終わったタスク、表の上限、上の段が中の段に割り込みデバイスが両方に割り込むこと、waker（タスクとプロセス）、段のタイマー（期限順、マイクロ秒、期限切れ、停止、置き直し）、ロック（3 つの段をまたぐ来た順、解除で次へ渡す、上限なし）、アイドルの時間（WFI はアイドル、段のハンドラーは使用中）、`ps` の時間（タスクとプロセスの時間、中の段に割り込んだ上の段の時間は中の段に入らない、残りはアイドル、合計が区間に等しい、取り出しで 0 に戻る）、ハンドラーの出口のスタックの検査 |
| `kv` | ファームウェアと同じにビルドした KV を、スレッド 1 つの上の互換層で: ほかの OS のファームウェアが残した領域（Zephyr の NVS。テストが 1 バイトずつ書く）を、書き込みなしにマウントして読む。新しいキーと変えた値は Zephyr の形式で後ろに足され、ほかは変わらない。削除。ほかの項目（Wi-Fi の資格情報）を残すガベージコレクション。別の形式のデータは使わず、触れず、知らせる。消去 |
| `console` | ファームウェアと同じにビルドしたシェル: USB のセッションの開始。同じキーに対して、ほかの OS のファームウェアのシリアルのセッションと同じ出力になること（行の編集、Tab 補完、履歴、Ctrl-C、いちばん長い行、コマンドのエラー）。FreeRTOS 版のシェルと KV のテストの入力での各コマンドの出力（`fault`、偽のフラッシュの上で起動時にマウントした KV の `kv`、マウントの行を含む `dmesg`）。前回の異常停止の表示。応答しないモジュールの上の `nina`・`wifi`・`ifconfig` と help の表。`sleep`（待つ間はプロンプトを出さず入力を取らない、Ctrl-C とあとに続く行、0 といちばん長い値）。眠っても互いを止めない 2 つのセッション。取り消し。`i2c` と `i2c_dma`（I2C のテストの模擬のチップの上で。FreeRTOS 版の I2C のテストの入力と出力: speed、read_byte、write_byte、DMA の read の hexdump、デバイスなし、1 バイトの読み出しの scan、recover。引数の数の help のデバイス名、ノードのラベル、NACK、read の数の制限、`i2c_dma mode` と `stats`）。そのチップの上の LSM6DSOX の起動（`dmesg` の行）と、FreeRTOS 版のセンサーのテストの入力と出力での `imu`（`status`、`stop`、`cal`、アドレスでない `imu.host`、開始の表示、ほかのセッションの `Already running` と `cal zero`、poll ごとに FIFO を読む間の数、その間の `i2c read_byte`、オーバーランの新しい epoch、停止、4 バイトでないセッションの数。ブローカーが接続を拒否する間は 3 s 待ってから始める）。時刻同期と MQTT の送信（`lib/time-sync`、`lib/mqtt` をファームウェアと同じに）をテストのソケット（`tests/console/fake_sock.c`: すぐに答える呼び出しの上のブローカーと NTP サーバー。ソケットの層は `sock` のテストが比べる）の上で: Wi-Fi の前の `ntp status`（FreeRTOS 版の時刻同期のテストの期待）、接続のイベントのあとのやり取り、`ntp status`、サーバーの時刻の `date`、2 s 後の次の問い合わせ、切断でソケットを閉じて問い合わせが止まること。`imu start` がすぐ接続し、CONNECT、info（QoS 1、retain）、status、バッチを送り、`imu stop` が残りと "stopped" を送って閉じること、`imu status` の mqtt と time の項目、ブローカーが受けた数と `published` の一致、`dmesg` の接続の失敗の行（ブローカーが拒否する間は 1 回）。`sensor`（FreeRTOS 版のセンサーのテストの入力と出力: help、2 つのセッションからの `get`（ノードのラベル、全チャンネル、Tab）、`attr_set`（順に、エラー）、`attr_get`。`sensor stream`: 始めたセッションだけのバッチ、その間の `get`・`attr_set`・`imu start`・`imu cal zero`・2 つめの `on` の拒否、ほかのセッションからの `off`、端末の喪失、オーバーラン、IMU の取得が FIFO を持つときのプロンプトの前の拒否）。Telnet の起動（`dmesg` の行）と、待ち受けと受け付けができるテストのソケット。help の `zperf`。`ps`（列、タスクとプロセスごとの行、`IDLE`、`(stack)`、説明、CPU の合計）。スレッド 1 つの上の互換層のプリミティブ。`fault_os.c`（走っているプロセスの名前、外では `main`、RAM とフラッシュの外のものは読まない。スタックの底が書き換わると出口に入る。アイドルからも）。`nina passthrough`（`confirm` の無い拒否、表示、100 ms のあとの要求と再起動、次の起動の確認が要求を見つける）。`reboot` と `bootsel`（行を書き、100 ms あとに再起動。セッションの外ではハンドラーの中で 100 ms） |
| `wifi` | ファームウェアと同じにビルドした Wi-Fi（`contiki/lib/wifi`、NINA の Wi-Fi の操作と `nina`、`wifi.cmake` が足す共有のファイル）を、偽のフラッシュの上の KV、段とタイマー、シェルのセッション、偽のモジュール（コマンドにすぐ答える `nina_proto_request_pt()` など）の上で。FreeRTOS 版の Wi-Fi のテストの入力と出力: 応答しないモジュールでの起動、`wifi` の help と受け付けないオプション、保存した資格情報（settings の名前と形式、`list`、`delete`、受け付けないオプション）、`connect`（イベント、アドレス、`-EALREADY`）、`status`（SSID を文字として）、`disconnect`、`scan`（能力のビットごと: リンクを保つもの、非同期と 100 ms ごとの状態、失敗、終わらないもの、スキャン中のリンクの喪失、3.0.2）、鍵なしの接続、`auto_connect` と自動の接続（2 s ごとの見張りで 2 回見て切断、その 4 s あとに接続）、`nina version`、`ifconfig`、KV のガベージコレクションのあとの資格情報 |
| `i2c_ref`、`i2c_contiki` | I2C0 の差分テスト: 同じ模擬のチップ（`contiki/tests/i2c_dw/sim.c`。Embassy 版の `embassy/tools/i2c-dw-ref/src/sim.rs` の C のコピー）の上で、待ちを止めて待つ共有のコア（Embassy 版の差分テストのハーネス `embassy/tools/i2c-dw-ref/c` をそのまま使う）と、このビルドの I2C0（ファームウェアと同じにビルドしたコアと protothread。段、タイマー、waker、ロックの上で、操作を上の段とメインループで交互に走らせる）に、同じシナリオ（Embassy 版の `diff.rs` と同じもの。乱数の 150 個を含む）を流し、記録（すべてのレジスターの読み書きと DMA の呼び出しとその時刻、結果、読んだバイト、DMA の数、隔離、ログ）がバイト単位で一致すること、両側の DMA の読み出しが DMA のバッファーの、メッセージのバッファーの番地の下位 2 ビットと同じ位置に入ること（その 4 通りのバッファーへの読み出し）を確かめる |
| `lsm6dso_ref`、`lsm6dso_contiki` | LSM6DSOX の差分テスト: 同じ模擬のチップ（`contiki/tests/lsm6dso/chip.c`。Embassy 版の `embassy/tools/lsm6dso-ref/src/chip.rs` の C のコピー）の上で、待ちを止めて待つ共有のコアとストリーム（Embassy 版の `embassy/tools/lsm6dso-ref/c/traffic_harness.c` と境界をそのまま使う）と、このビルドのドライバー（ファームウェアと同じにビルドしたコア、protothread、再実行するバス。I2C0 は転送をすぐに行う）に、同じシナリオ（Embassy 版の `lsm6dso_traffic.rs` のうち、レンジと単発の読み出しを除いたもの: 起動の種類と乱数のレジスターの上の起動、レート、FIFO、INT1 の経路、タイムスタンプ、静止時のジャイロのバイアス、INT1 と時計の失敗を含むストリーム）を流し、さらにそれぞれのバスの転送を 1 つずつ失敗させて（`-EIO`、`-EAGAIN`）流し、記録（すべての転送のバンク・レジスター・バイト・結果、待ち、時計、INT1、校正の lookup、バッチと終わり、結果）が一致することを確かめる（40,809 回）。`lsm6dso_contiki` は加えて、静止時のジャイロのバイアスの測定の途中の校正の読み直し（成功、更新が無ければ `-EAGAIN`） |
| `nina_ref`、`nina_contiki` | NINA の差分テスト（`contiki/tests/nina/run.sh`）: 同じ模擬のモジュール（`contiki/tests/nina/sim.c`。Embassy 版の `embassy/tools/nina-ref` の `sim.rs` と `module.rs` の C のコピー）の上で、待ちを止めて待つ共有のコア（Embassy 版の差分テストのハーネス）と、このビルドの protothread（段とメインループで交互に）に同じシナリオを流し、記録（SPI のすべてのバイト、線の操作、眠りと待ちとその時刻、コールバック、結果）が一致することを確かめる。3 つの段からの同時の要求 |
| `sock_ref`、`sock_contiki` | ソケットの差分テスト（`contiki/tests/sock/run.sh`）: ほかの OS のソケットの offload（`nina_socket.c` と `nina_sock.c`、`nina_dns.c`。Embassy 版の差分テストのハーネス `embassy/tools/nina-ref/c` のまま）と、このビルドの protothread（上と中の段とプロセスで順に。別のタスクの呼び出しは次の段で）を、同じ模擬のモジュール（`tests/nina` のものに lwIP のソケットの模擬を足したもの）と同じシナリオ（Embassy 版の `tests/sock.rs` と Wi-Fi の喪失。待っている receive・send・connect・poll のソケットの close と、呼び出しが再開する前にその番号を取る新しいソケット。2^32 µs と 2^32 ms の時計の折り返しをまたぐ receive と poll の時間制限）で走らせ、SPI のすべてのバイト、線の操作、時計、眠りと待ちとその時刻、各呼び出しの結果と出力が一致すること、シナリオが期待する結果と出力になることを確かめる。`sock_contiki` は加えて、3 つの段からの同時の呼び出し、上の段からの close、呼び出しの始めの 2 つの読み出しの間（世代と開いているか。poll も）の close と新しいソケット（256・65,535・65,536 回。世代は C と同じ 16 ビット）、表のロックを待つ accept と receive の間の close と新しいソケット |
| `ts_ref`、`ts_contiki`、`ts_ref_name`、`ts_contiki_name` | 時刻同期の差分テスト（`contiki/tests/time_sync/run.sh`）: ほかの OS の `time_sync.c`（待つスレッド。Embassy 版の差分テストの偽のヘッダーの上で、仮想の時間で）と、このビルドのタスク（段と段のタイマーの上で）を、同じネットワークと NTP サーバーの模型（間に合う・失われる・遅れる・壊れた・ほかからの・重複した応答、失敗する送信とソケット、速い・遅い・跳ぶ・2036 年の時計、無い・変わるゲートウェイ、やり取りの途中を含む Wi-Fi の喪失と復帰、続けて数百回の問い合わせ）の上で走らせ、ソケットの呼び出しとその時刻とバイト、ネットワークのイベント、呼び出しごとと 1.3 s ごとの `time_sync.h` の状態のすべてが一致することを確かめる。2^32 µs と 2^32 ms の折り返しの直前から始め、失われた要求の待ちと再試行がそれをまたぐシナリオを含む。どのシナリオも、終わりでタスクがまだ待っていて（Wi-Fi を失っていなければ期限つきで）、シナリオごとの数以上の要求を送っていること、参照のスレッドが戻らないことを確かめる。`_name` はサーバーの名前（`CONFIG_NINA_NTP_SERVER`）と名前の解決 |
| `mqtt_ref`、`mqtt_contiki` | MQTT の送信の差分テスト（`contiki/tests/mqtt/run.sh`）: ほかの OS の送信（`imu_raw_mqtt.c`、`mqtt_min.c` とそのソケットの層、キュー、JSON をそのまま。Zephyr の API をコルーチンで作った模擬の時間のカーネルの上で）と、このビルドの送信（段、段のタイマー、waker の上で）を、同じ模擬のネットワーク（リンクとゲートウェイ、ソケット、パケットを読むブローカー）と同じシナリオ（バッチ、1 s ごとの status、混雑、ブローカーの切断、CONNACK の拒否・2 回の読み出し・無し、TCP の拒否、Wi-Fi の喪失と復帰、起動時のネットワーク無し、固定のサーバー、開始の確認、モジュールが受け取らない間の停止、分けて受け取られる送信、続けての開始と停止（CONNACK の前を含む））で走らせ、ソケットの呼び出しと引数と時刻、ブローカーが読んだバイト、ログの行、結果が一致すること、ソケットはほかに開いていないときだけ作られ、どのシナリオも開いたソケットを残さずに終わることを確かめる。`mqtt_contiki` は加えて、記録の数より多くに分けて受け取られる publish（ソケットに届かず `-ENOBUFS` で失敗し、閉じて 1 s あとに接続し直す） |
| `telnet_ref`、`telnet_contiki` | Telnet の差分テスト（`contiki/tests/telnet/run.sh`）: ほかの OS の `shell_telnet.c`（そのまま。コルーチンのカーネルの上で 2 つのスレッドとして）と、このビルドのタスクとプロセス（ファームウェアと同じにビルドし、段、段のタイマー、waker、ロックの上で）を、同じソケットと Telnet のクライアントの模型と同じシナリオ（1 行、Telnet のコマンドと subnegotiation、行の終わり、エコーなしで無視するキー、いちばん長い行、長い出力、2 本目のクライアント、すぐ繋ぎ直すクライアント、読まない・ゆっくり読むクライアント、失敗する送信、Wi-Fi の喪失、待ち受けのソケットのエラーと再起動、`socket()`・`bind()`・`accept()`・`poll()` の失敗、満ちた入力のバッファー、ほかの文脈のテキストと行の途中、コマンドが走る間に切断するクライアントを含む乱数の 400 個）で走らせ、ソケットの呼び出しと時刻・引数・バイト・結果、ログの行、実行した行が順に一致することを確かめる |
| `telnet_shell` | `lib/telnet` を `contiki/lib/shell` のセッションとエンジン（ファームウェアと同じにビルド）の上で: 切断したクライアントの `sleep` は最後まで走り、次のクライアントの行はそのあとに走る。USB と Telnet のセッションが互いを止めない。Tab と Telnet のコマンドは何もしない。クライアントの出入りでセッションの端末の番号が変わる。Telnet の `reboot` は行が届いてから 100 ms あとに再起動する |
| `zperf_ref`、`zperf_contiki` | iperf3 の差分テスト（`contiki/tests/zperf/run.sh`）: ほかの OS の `zperf_iperf3.c`（そのまま。Embassy 版のテストのハーネスでサーバーと停止を pthread として）と、このビルドの protothread（ファームウェアと同じにビルドし、同じ JSON で、Contiki-NG のプロセスと段の waker とタイマーの上で）を、同じ模擬のネットワークと同じシナリオ（Embassy 版の `zperf-ref` のもの: プロトコルに従う・拒否する・早く終わる・遅れて答える・分けて答える・誤って答えるサーバー、失敗する・少ししか受け取らないソケット、乱数の 300 個。サーバーの側の試験全体、拒否するパラメーター、違う cookie、2 つめのクライアント、黙った試験、停止、失敗するソケット、1 バイトずつ受け取るソケットでの試験の終わりの読み切りの上限、乱数の 150 個）で走らせ、ソケットの呼び出しと時刻とバイト、譲り、報告、結果とエラーが一致することを確かめる。`zperf_contiki` は加えて、試験のブロックの間にほかのプロセスが走ること、その間の 2 つめの試験の拒否、コマンドの全体、取り消し、待ち受けのソケットの失敗のログの行、前の停止のプロセスが走る前の 2 つめの開始と停止（どちらも 0） |
| `zperf_contiki_shell` | `zperf` のコマンドの差分テスト: `common/shell/zperf/zperf_shell.c`（Embassy 版の偽のシェルの上で）と `lib/zperf/shell` のコピー（テストのセッションの上で）を、同じ偽の iperf3 と Embassy 版のテストの語（固定のもの、乱数の upload 20000 個、download 10000 個、報告 5000 個）で走らせ、出力、パラメーター、戻り値、コマンドの木と help が一致することを確かめる。セッションの外のコマンドと取り消した試験 |
| `nina_os` | `nina_os_contiki.c`: 眠りの時刻、READY の端（待つ前の端を含む）、IRQ の線のイベント（全員を起こす）、Wi-Fi のタスクの post |
| `nina_board` | ボードの部分（`nina_bus_board.c` と `nina_bus_rp2040.c`）を GPIO・SPI・DMA・リセットの偽物の上で: SPI1 と線の起動、I2C0 のあとのチャンネル、DMA のしきい値（63 バイトは CPU、64 バイトは DMA で、`DMA_IRQ_1` で待つ側を起こす）、期限（送信の開始から数える。チャンネルを止めて `-EIO`）とオーバーラン、READY と IRQ の線の端で待つ側を起こすこと |

差分テスト（`nina`、`sock`、`time_sync`、`mqtt`、`telnet`、`zperf`）の `run.sh` は、記録が一致することに加えて、記録にシナリオ（`zperf` は upload、サーバーの台本、コマンド）が決まった数だけあり、
シナリオごとの終わりの印（`time_sync` の `done`、`mqtt` と `telnet` の `end`。`nina` と `sock` はシナリオを終えたときに行を書く）があることを
`contiki/tests/check_scenarios.sh` で確かめます。両側が同じ所で途中で止まっても、記録は一致するためです。
