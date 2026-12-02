# Contiki-NG のポート

[English](contiki-port.md) | 日本語

このリポジトリーのファームウェアは、同じファームウェアをいくつかの OS の上でそれぞれビルドしたものです（Zephyr、NuttX、
Pico SDK + FreeRTOS、Pico SDK + ThreadX と、Rust で書き直して Embassy の上でビルドしたもの）。この文書は、Pico SDK と
Contiki-NG の上でビルドするもの（`contiki/`）の内部を説明します。使い方は [`contiki/README_ja.md`](../contiki/README_ja.md)、
細部は各ファイルの冒頭のコメントにあります。

Contiki-NG は release/v5.2 のカーネルだけを使います: `os/contiki-main.c` をそのままと、`os/sys` のプロセスとタイマー。ネットワークは
Contiki-NG の null の部品（nullnet、nullmac、nullrouting）で切ってあります。起動、クロック、USB は Pico SDK 2.3.1 のものです。いまあるのは
USB のシェル（汎用のコマンドと RAM ログ）、KV、異常停止の記録です。`common/` の共有のソースは Zephyr の API で書いてあり、Pico SDK の上のほかの OS の
ファームウェアは、その API を Zephyr の名前で提供する層（「互換層」、`common/compat`）の上でそれを動かします。Contiki-NG には
スレッドが無いので、このビルドは互換層のうち自分のスレッドを要らない部分だけを使い、シェルのセッションは自分で書きます。

## ディレクトリー

| 場所 | 内容 |
|---|---|
| `contiki/app/usb-console/` | ビルド（`CMakeLists.txt`）、Contiki-NG のアプリの設定（`project-conf.h`）、`src/`: プロセス "console"（`console.c`: USB のセッション）、コマンドの表（`commands.c`）、プロンプト（`console.h`） |
| `contiki/platform/` | Pico SDK の上の RP2040 で Contiki-NG を動かす部分: カーネルのビルド（`contiki_ng.cmake`）、設定（`contiki-conf.h`）、起動の段階とアイドル（`platform.c`）、時計（`clock.c`）、rtimer（`rtimer-arch.c`）、割り込みの停止（`int-master.c`）、watchdog（`watchdog.c`） |
| `contiki/lib/compat/` | このビルドが使う互換層の部分（`compat.cmake`。`common/` の部品を共有の cmake の関数で足す `contiki_common()` を含む）、互換層の汎用のカーネル部分のための、スレッドを持たない OS のプリミティブ（`zephyr_kernel_os_impl.h`、`zephyr_kernel_os.c`、`priorities_os.h`）、異常停止の Contiki-NG の部分（`fault_os.c`、`fault_os_stack.h`） |
| `contiki/lib/shell/` | シェル（`shell.cmake`）: セッションと待つコマンド（`shell_session.c`、`include/shell_session.h`、`include/shell_pt.h`）、このビルドの `sleep` と `free`（`contiki_kernel_shell.c`）、汎用のコマンドの OS の部分（`kernel_shell_os_impl.h`、`kernel_shell_pico_sdk_os.c`） |
| `contiki/tests/` | ホストテスト（`platform/`、`kv/`、`console/`）と Pico SDK とフラッシュの偽物（`pico_fake/`） |
| `contiki/script/` | `setup.sh`、`build.sh`、`flash.sh`、`format.sh`、`host_tests.sh` |

`contiki/contiki-ng`（構成のときに `contiki/contiki-ng.cmake` が取得）、`contiki/pico-sdk`、`contiki/toolchain`、`contiki/picotool` は
Git の管理外です。Contiki-NG のソースは変えずにビルドします。

## プラットフォーム

- 時計は TIMER のミリ秒（`CLOCK_SECOND` 1000）です。イベントタイマーは TIMER のアラームの 1 つで起こし、rtimer は別のアラームを使います。
- アイドル（`platform_idle()`）は割り込みを止めたまま WFI します。メインループの確認と WFI の間に割り込みから来た poll を失わないためです。
- 起動（`platform_init_stage_one()`）は、最初に RAM ログ（`log_ram_initialize()`。Pico SDK の初期化しない RAM にあり、再起動をまたいで残る）を
  始め、次に前回の実行を止めた異常停止の記録を取り出します（`fault_boot()`）。Pico SDK の上のほかの OS の `main()` の始めと同じ順です。
  stdio は 2 つめの段階で始めます。
- スタックは 1 つ（プロセスと割り込みハンドラー）で、scratch RAM の上端の 8 KiB です（`PICO_STACK_SIZE` 0x2000、SCRATCH_Y は 0x20040000 から）。
  Contiki-NG のスタックの検査（`os/sys/stack-check.c`）が起動時に決まった値で埋めます。`_stack` と `_stack_origin` は Pico SDK の `__StackBottom` と
  `__StackTop` です（`contiki_ng.cmake` の `--defsym`）。周期の検査のプロセスは止めてあり（`STACK_CHECK_CONF_PERIODIC_CHECKS 0`）、結果は `free` が読みます。
  アイドルがスタックの底を確かめます（「異常停止」の節）。

## スレッド 1 つの上の互換層

Contiki-NG のプロセスは protothread で、メインループが 1 つのスタックの上で順に走らせます。走っているプロセスは、戻るまでほかへ移れません。
互換層から見ると、プロセスをすべて含むメインループがただ 1 つのスレッドで、割り込みハンドラーが ISR です。プリミティブ
（`contiki/lib/compat/zephyr_kernel_os_impl.h`）:

| プリミティブ | ここでは |
|---|---|
| スレッドと優先度 | ハンドル 1 つ（`z_os_contiki_main`、名前 "main"）、優先度 0 |
| `z_os_thread_start()`、`z_os_thread_exit()` | `-ENOSYS`、`panic()` |
| `z_os_task_lock()`、`z_os_isr_lock()` | PRIMASK（`save_and_disable_interrupts()`）。前者は入れ子の数を持つ |
| 起床フラグ、`z_os_wait()`、`z_os_sleep()` | フラグ 1 つ。立つか時刻が来るまで WFE（`best_effort_wfe_or_timeout()`）。その間、割り込みハンドラーは動き、ほかのプロセスは動かない |
| `z_os_wake_from_isr()` | フラグを立てて `__sev()` |
| スレッドローカルの記憶域 | ポインター 1 つ。セッションが走る間、そのコンソールを入れる |
| `k_mutex` | 入れ子の数。ほかの持ち主はありえないので、待たない |
| 時計 | TIMER（`rp2040_timer_us()`）。tick は 1 ms |
| `Z_OS_ASSERT()` | 異常停止の `app_assert_failed()`（ファイルと行）。FreeRTOS 版の `configASSERT()` と同じ |

`common/` からは、自分のスレッドを要らないファイルを、変えずに足します（`contiki/lib/compat/compat.cmake`、`contiki/lib/shell/shell.cmake`）:

| 足したもの | 足さないもの（理由） |
|---|---|
| `compat/kernel_generic/zephyr_kernel.c`、`zephyr_mutex.c` | `compat/zephyr_init.c`、`zephyr_work.c`、`zephyr_rtio_workq.c`（ワークキューのスレッド） |
| `compat/port/pico_sdk/zephyr_sys_clock.c`、`zephyr_hwinfo.c`、`shell_stdio.c`、`stdio_wrap.c`、`fault.c`、`compat/log/fault_record.c` | `compat/port/pico_sdk/idle.c`（アイドルの `cpu_active` と LED）、`irq_stack.c`（`ps` の割り込みスタック。このビルドのスタック 1 つは stack-check が見る） |
| `compat/shell_engine/cli.c`、`getopt_state.c`、`shell_console.c`、`shell_engine.c`、`shell_argv.c` | `compat/shell_engine/shell_serial.c`、`shell_telnet.c`（セッションごとのスレッド。`contiki/lib/shell` で置き換える） |
| `compat/shell_cmd/zshell.c`、`subcmd.c`、`fnmatch.c`、`getopt.c`、`getopt_long.c` | `compat/sensor_shell_stream.c`、`zephyr_net_mgmt.c`、`zperf` のサーバー（スレッド） |
| `compat/log/log_ram.c`、`log_ring.c` | |
| `shell/kernel/kernel_shell.c`（その `sleep` と `free` は表に入れない）、`shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c`（`version`）、`shell/dmesg/dmesg_shell.c` | `ps` |
| `app/app_main.c`（最初のログの行と KV のマウント。そこから始めるほかのモジュールはビルドしない） | `app/app_init.c`（Wi-Fi の資格情報とスレッド） |
| KV: `compat/port/pico_sdk/kv.cmake`（`zephyr_flash_kv.c`、Zephyr の settings・NVS・CRC-8 のコピー、`chip/rp2040/rp2040_flash_kv.c`、`chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c`、リンカースクリプトの部分）、`services/kv/port/pico_sdk/kv_store.cmake`（`kv_store.c`、`port/generic/kv_store_wipe.c`）、`shell/kv/port/pico_sdk/kv_shell.cmake`（`kv_shell.c`、`compat/lib/utils/hex.c`）の関数で足す | Wi-Fi の資格情報（`compat/wifi_credentials*.c`。ほかのビルドと同じく Wi-Fi といっしょに `compat/port/pico_sdk/wifi.cmake` で足す） |

セッションは `common/compat/internal/cli.h`（行の編集）を `contiki/lib/shell/include/shell_session.h` から読みます。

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
  入ります。FreeRTOS がタスクの切り替えのたびにスタックの端を確かめるのと同じ考えです。確かめるのはプロセスの間なので、記録の
  名前は `main` です。あふれは、それでファームウェアが先に止まらなければ、次のアイドルで見つかります。RP2040 の MPU（Pico SDK の
  `PICO_USE_STACK_GUARDS`）は使いません。Cortex-M0+ では、ガードへの書き込みで HardFault に入るときの例外フレームもガードに
  かかってコアがロックアップし、再起動するものがないためです。

## シェル

エンジンはほかの OS のファームウェアと同じもの（`common/compat/shell_engine`: 行の編集、コマンドの表とその実行、コンソール）です。
セッションは `contiki/lib/shell` のもので、ほかの OS のファームウェアのシリアルのセッション（`shell_serial.c`）と同じに振る舞います。

- セッション（`struct shell_session`）は、行の編集、コンソール、protothread（`shell_session_input()`）からなります。プロセスが読み込みのたびに
  この protothread を spawn します。protothread は文字を、セッションのコンソールに束ねた行の編集に渡し、コマンドが protothread を始めたら
  それを走らせます。プロセスごとにセッションを 1 つ持てます。USB のセッションはプロセス "console"（`src/console.c`）で、2 つめのセッションは
  同じ形の 2 つめのプロセスです（ホストテストは 2 つ走らせる）。
- プロセス "console" は poll を待ちます。stdio_usb のコールバック（文字の到着、DTR の変化）が poll します。端末がポートを開くと、
  ほかの OS のファームウェアのセッションと同じく 50 ms 後に `"\r\n"`、プロンプト、それまでに打った行を書きます。
- セッションのコンソールが既定のコンソールです。プロセスが `printf()` で書いたものは USB に出ます。

### 待つコマンド

待つコマンド（いまは `sleep`）は、ハンドラーの中で止まれません（メインループ全体が止まる）。ハンドラーは引数を確かめ、残りに要るものを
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
バッファーで待ち、コマンドのあとで効きます。その間もほかのセッションのプロセスは動きます。`reboot` と `bootsel` はハンドラーの中で待ちます
（メインループは 100 ms 止まる。最後の行は USB の割り込みが送る）。

コマンドの protothread の決まり:

1. **待ちをまたいで使うものは状態に置く。** `SHELL_PT_STATE(sh, type)`（セッションごとに `SHELL_PT_STATE_SIZE` バイト。コンパイル時に確かめる）。
   ローカル変数に置かない。ハンドラーが埋める。
2. **argv は残らない。** コマンドの処理は、ハンドラーが戻ると語のコピーを解放する。ハンドラーが解析して、要るものをコピーする。
3. **どの待ちの条件にも `shell_pt_cancelled(sh)` を入れる。** 待ちのあと、始めたもの（`etimer_stop()`）を止めて終わる。
   `shell_session_cancel()` がセッションのコマンドを取り消す。USB のセッションは使わない（ほかの OS のファームウェアと同じく、端末を閉じてもコマンドは最後まで走る）。
4. **`shell_print(sh, ...)`（か `printf()`）で書く。** protothread が走る間、セッションがコンソールを束ねている。
5. **待ちをまたいで `k_mutex` やロックを持たない。** 中で互換層の待ち（`k_sleep()`、`k_sem_take()`）を使わない。メインループが止まる。
6. **1 回の実行を短くする。** 長いループは数百 µs ごとに譲る（`PT_YIELD()`）。ほかのプロセスとセッションを走らせるため。
7. **入れ子の待ちは子の protothread にする**（`PT_SPAWN()`。その `struct pt` は状態に置く）。`switch` の中で待ってよい。Contiki-NG の protothread は
   GCC のラベルのアドレスを使う（`contiki-conf.h` の `LC_CONF_INCLUDE`）。それが使われるよう、`sys/pt.h` より先に `contiki.h` を読む。
8. **名前**は protothread を `<コマンド>_thread`、状態を `struct <コマンド>_state` にし、ハンドラーの隣に置く。
9. セッションの外で走ったハンドラー（`shell_pt_state()` が NULL。`shell_engine_execute()` を自分で呼ぶもの）は、残りを自分でするか失敗する。
   `sleep` はそこで `k_sleep()` で待つ。

## FreeRTOS 版との違い

コマンドの構文と出力の形は FreeRTOS 版と同じです。違うところ:

| 項目 | FreeRTOS 版 | Contiki-NG 版 |
|---|---|---|
| プロンプト、USB の製品名 | `freertos:~$ `、"FreeRTOS USB Console" | `contiki:~$ `、"Contiki-NG USB Console" |
| `version` | `FreeRTOS kernel <version>, …` | `Contiki-NG release/v5.2, …` |
| `free` | 1 行（malloc） | malloc の行と `stack: reserve 8192 bytes, used at most N`（Embassy 版と同じく、スタックが 1 つ） |
| `ps` | ある | まだ無い |
| `fault` | 「In task」はタスク | 「In task」は Contiki-NG のプロセス（プロセスの間は `main`）。スタックのあふれは次のアイドルで見つかり、名前は `main` |
| 起動のあとの `dmesg` | settings の `fs_nvs` の行が「USB console started」の前（Wi-Fi の資格情報が先にマウントする） | あと（Wi-Fi の資格情報がまだ無く、`app_main()` がマウントする） |
| `sleep` | セッションのタスクが `k_sleep()` で待つ | イベントタイマーの上の protothread。待つ長さは同じ（ms から ms + 1） |
| DTR からプロンプトまでの待ち | セッションのスレッドが 50 ms ごとに見る | 50 ms のイベントタイマー |

## ホストテスト

`contiki/script/host_tests.sh [-v]` が、ホストの `cc` で Pico SDK の偽物（`contiki/tests/pico_fake`: TIMER とアラーム、PRIMASK、WFI と WFE、stdio。
KV の領域をファームウェアが読むアドレスに置き、SDK の書き込み・消去・`flash_safe_execute()` を持つ。各操作が、割り込みを止めて、領域の中で、
揃っているかを確かめる）の上にビルドして走らせます:

| テスト | 範囲 |
|---|---|
| `platform` | プラットフォームの上のカーネル: 起動の段階と RAM ログの開始と前回の異常停止の記録、時計、poll とイベント、アイドルとスタックの検査、イベントタイマーの起こし方、ctimer と rtimer、割り込みを止める区間 |
| `kv` | ファームウェアと同じにビルドした KV を、スレッド 1 つの上の互換層で: ほかの OS のファームウェアが残した領域（Zephyr の NVS。テストが 1 バイトずつ書く）を、書き込みなしにマウントして読む。新しいキーと変えた値は Zephyr の形式で後ろに足され、ほかは変わらない。削除。ほかの項目（Wi-Fi の資格情報）を残すガベージコレクション。別の形式のデータは使わず、触れず、知らせる。消去 |
| `console` | ファームウェアと同じにビルドしたシェル: USB のセッションの開始。同じキーに対して、ほかの OS のファームウェアのシリアルのセッションと同じ出力になること（行の編集、Tab 補完、履歴、Ctrl-C、いちばん長い行、コマンドのエラー）。FreeRTOS 版のシェルと KV のテストの入力での各コマンドの出力（`fault`、偽のフラッシュの上で起動時にマウントした KV の `kv`、マウントの行を含む `dmesg`）。前回の異常停止の表示。`sleep`（待つ間はプロンプトを出さず入力を取らない、Ctrl-C とあとに続く行、0 といちばん長い値）。眠っても互いを止めない 2 つのセッション。取り消し。スレッド 1 つの上の互換層のプリミティブ。`fault_os.c`（走っているプロセスの名前、外では `main`、RAM とフラッシュの外のものは読まない。スタックの底が書き換わると出口に入る。アイドルからも） |
