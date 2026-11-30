# ThreadX 版の作業ログ

計画は `threadx/PORTING_PLAN.md`。タスクごとに、決めたこと・試して入れなかったこと・イメージの大きさ・実機の結果を追記する。

## 設計の検討と計画（2026-11-24）

- ユーザーの依頼「ThreadX 版を追加しましょう。まずは設計検討から」。ThreadX のソース（v6.5.2.202603b_rel）を読み、3 つの案
  （Pico SDK + ThreadX のカーネル、ThreadX の一式、付属の FreeRTOS 互換層）を比べた。
- ユーザーの決定: Pico SDK + ThreadX のカーネル、Pico SDK の部分は先に共有の場所へ切り出す、ネットワークは互換層のソケット層、計画を書いてから進める。
- FreeRTOS 版の自分のコード約 7,300 行のうち、FreeRTOS の API が中心なのは約 1,800 行（計画の表）。
- 未確認: Pico SDK の上でのビルド、ロックの条件を `_tx_thread_preempt_disable` で満たせるか（T0）、大きさと `cpu_active`。

## T0: 基本の操作と受け入れ試験（2026-11-24、ホストだけ）

- `threadx/script/setup.sh`（ThreadX v6.5.2.202603b_rel = `b2868c3` を `threadx/threadx` へ）、`threadx/script/host_tests.sh`、
  `threadx/drivers/compat/zephyr_kernel_os_impl.h`（基本の操作 26 個、509 行）・`zephyr_kernel_os.c`（ロックの深さと保存したマスクの 2 変数）・`zephyr_os_atomic.h`、
  ボード用の `rp2040/zephyr_os_port.h`（まだビルドに入っていない。arm-none-eabi-gcc で単体のコンパイルだけ確認）、`threadx/tests/compat/`、`priorities_os.h` の下書き。
- 結果: ThreadX の Linux ポートの上で、互換層のカーネルのホストテスト 22 項目が通る（FreeRTOS の POSIX ポートと同じ 3 項目は飛ばす）。約 2.2 秒。`common/` の変更なし。
- ロック: 割り込みを止める + `_tx_thread_preempt_disable++`、いちばん外の解除で戻して `_tx_thread_system_preempt_check()`。マスクだけの対照は spinlock と timeslice が落ちた。
  Cortex-M0 での動きはソースを読んだ範囲（サービスの切り替えは `TX_THREAD_SYSTEM_RETURN_CHECK` で守られている、tick の割り込みも見ている）で、実機では未確認。
- 起こしの印: スレッドごとの `TX_SEMAPHORE` と `tx_semaphore_ceiling_put(…, 1)`。互換層が起こしたスレッドだけが持つ（ほかの方法で作った ThreadX のスレッドは `k_sem_take()` を呼べない）。
- スタックのあとの予約領域: 248 B（TX_THREAD 180 + セマフォ 28 + 入口と引数 8 + 名前 32。FreeRTOS は 136）。`k_mutex` は 52 B。
- 優先度: 互換層の値 = 15 − p（大きいほど急ぐ）、ThreadX の値 = p + 16。Zephyr の −16〜15 が ThreadX の 0〜31 に 1 対 1。
- ミューテックスで ThreadX の内部を使った 2 点:
  1. アプリは作ったあとのミューテックスを 0 で埋める（`mqtt_client_init()` が接続のたびにクライアントごと memset する）。ThreadX は作ったミューテックスを一覧につなぐので、
     そのままだと一覧が壊れる（対照は segfault）。作った直後に一覧から外し、削除しない。
  2. ThreadX は、待ち手がタイムアウトしても持ち主の優先度を下げない（put のときに下げる）。受け入れ試験（Zephyr・FreeRTOS の動き）に合わせ、タイムアウトのときに
     `_tx_mutex_priority_change()` で戻す処理を足した。
- 時分割: 計画は「時分割なし」だったが、試験の timeslice（Zephyr の 20 ms）が通らない。ThreadX 自身の `time_slice` 20 を、Zephyr の優先度 0 以上のスレッドに付けた（計画を直した）。
- タイマー: `TX_TIMER_TICKS_PER_SECOND 1000`、`TX_TIMER_PROCESS_IN_ISR`（タイマーのスレッドなし）。
- 境界について分かったこと（T5 で `design/os-boundary` に反映する）: 起こしの印は全スレッドが持つ前提、全部 0 の `k_mutex` は「使ったあとの memset」にも耐える必要、
  優先度の数は「大きいほど急ぐ」、`<zephyr/sys/clock.h>`・`__assert.h` は OS が書くものの一覧に無い、スレッドの終わりのあと同じスタックで起こし直すには削除が要る。
- 未確認: 実機と Cortex-M0 での動き全部、`TX_NOT_INTERRUPTABLE`・`TX_DISABLE_ERROR_CHECKING` のビルド、長時間、実行可能な持ち主への優先度の変更。

## T1 の下調べ（2026-11-24、読むだけ）

- FreeRTOS 版の自分のコードの約 3 分の 2 は FreeRTOS を呼ばない。切り出しのあと ThreadX 版が書くのは 1,100〜1,250 行の見込み（予測）。
- 新しい境界の案 5 つ（NINA の DMA の待ち、アイドルの入口、スタック検査の入口、起動、`ps` とバージョン）、7 段階の移動の順、置き場所の案
  （`common/pico_sdk/`、`common/drivers/<ドライバー>/port/pico_sdk/`、`common/compat/os_generic/`）をユーザーに提示し、返事待ち。
- 注意: `configASSERT()` は `__FILE__`・`__LINE__` を含むので、`common/compat/zephyr_init.c:83` と `nina_os.c:373` より上の行数を変えるとイメージが変わる。
  `common/tests/i2c_dw_sync.py` は `port/freertos/i2c_dw_instance.h` をパスで読む。`os_clock.h` の `os_ticks_from_us_ceil()`・`os_sleep_us()` は呼び手が無い。

## T2 の前半: 実機の CPU の上の ThreadX と、受け入れ試験の実機での実行（2026-11-24）

- T1 と並行して進めた（ユーザーの提案: 分担できないか）。`threadx/` の新しいファイルだけ。
- `threadx/script/setup.sh` が Pico SDK 2.3.1・Arm GNU 15.2・picotool も取得、`threadx/script/build.sh [--clean] [APP]`（`threadx/app/` か `threadx/tests/` の APP）。
  `threadx/app/usb-console/`: `tx_user.h`、`src/tx_initialize_low_level.c`、`src/tick.c`（`isr_systick`）、`threadx_kernel.cmake`（ThreadX の `common/src` と `ports/cortex_m0/gnu/src` を無変更で）。
  `threadx/drivers/compat/zephyr/sys/{clock.h,__assert.h}`（FreeRTOS のものと同じ内容。T1 のあと共有のものに置き換える）。
- 起動: `main()` → `_tx_initialize_kernel_setup()` → `zephyr_compat_initialize()` と `z_os_thread_start()` → `tx_kernel_enter()`。FreeRTOS 版の `main()` と同じ形で、
  スケジューラーの前にスレッドを作れる。
- 割り込みベクター: Pico SDK の crt0 の弱い `isr_pendsv`・`isr_svcall` を、リンクの `--defsym` で ThreadX のハンドラーに向ける。`isr_systick` は自前の C。
- **優先度: PendSV・SVCall は 0xC0（最低）、SysTick は 0x80（SDK の既定のデバイスの割り込みと同じ）。** ThreadX の Cortex-M0 のスケジューラーは、実行できるスレッドが無いあいだ
  PendSV のハンドラーの中で待つので、SysTick を PendSV と同じ優先度にすると tick が入らず止まる。最低の優先度（0xC0）にした割り込みは、アイドルのあいだ動かない（いまは無い）。
- 試験用のファームウェア `threadx/tests/board_kernel/`（製品には入らない。USB の製品名 "ThreadX kernel test"、LED の点滅で状態を表示）。
- **実機の結果**: USB が列挙され、tick は TIMER の 1,000,008 µs で 1000 回。ロックの直接の試験 3 つ（ロック中の起こし、入れ子、ロック中のアラームの割り込み）が通る
  （アラームは解除の 18 µs 後、起こされたスレッドはその 20 µs 後）。互換層のカーネルの試験は **22 項目すべて通り、飛ばした項目なし**（ホストで飛ばした割り込みからの起こし・
  tick の追いつき・実時間も）。T0 でソースを読んだだけだった Cortex-M0 でのロックの動きを確認できた。
- 大きさ（試験用）: text 59,712、bss 37,588。ThreadX のカーネルとポートは約 6.4 kB（エラー検査あり）。`malloc` はリンクされない。
- 製品のファームウェアで決めること: アイドルと `cpu_active`（最低優先度のスレッドを自前で置く案）、Pico SDK のロックや `sleep_ms` が ThreadX と連携しないこと
  （FreeRTOS には SDK の連携の設定がある。ThreadX では WFE で回る）、割り込みスタックの検査、ThreadX のスケジューラーの待ちに WFI が無いこと。
- `script/flash_uf2.sh` は ThreadX を知らないので、書き込みのあと「3 つのどのコンソールも現れない」と表示する（書き込み自体はできる）。T2 の後半で `--target threadx` を足す。
- 実機: ThreadX の試験用のファームウェア。

## T1: Pico SDK の部分の切り出し（2026-11-24）

- ユーザーの決定（勧めの案 4 つ）: 置き場所 `common/pico_sdk/`、互換層の新しい部分 `common/compat/os_generic/`、起動の順は共有、T1 ではイメージの一致を厳密に守る。
- 7 段階で移した。各段階のあと `SOURCE_DATE_EPOCH=1763337600 freertos/script/build.sh --clean` のイメージが移動の前（`freertos/build/baseline/freertos/t1-before/`）と
  バイト単位で一致することを確かめた（メインも最後の状態で確認）。Zephyr は `snapshot-1124a` と一致、NuttX は同じ大きさでビルド時刻の文字列だけが違う。
  ホストテスト: FreeRTOS 68、Zephyr 61、NuttX 73（tick とアイドルの点滅のテストがカーネルの要らない `common/tests` に移り、`run.sh` の件数が 2 増えた）。
- いまの配置:
  - `common/pico_sdk/app/usb-console/`: `main.c`・`commands.c`・`fault.c`・`idle.c`・`irq_stack.c`、`usb-console.cmake`（`pico_sdk_usb_console()`）、`ram_code.cmake`、リンカースクリプトの部分。
  - `common/pico_sdk/drivers/`: 互換層の Pico SDK の部分（GPIO、hwinfo、時計、`zephyr_os_port_rp2040.h`）、コンソールと stdio、KV のフラッシュ、各ドライバーの cmake（`pico_sdk_<x>()`）。
  - `common/compat/os_generic/`: 互換層の `i2c.h`・`sys/clock.h`・`sys/__assert.h`、プレリュード、センサーのシェルの OS 部分、`app_log_os.h`、`wifi_profile_os.h`。
  - `common/compat/kernel_generic/`: `tick_catchup.h`（`Z_OS_TICK_HZ` の上）、空の `zephyr_os_atomic.h` の既定。
  - 各ドライバーの `port/pico_sdk/`: I2C のデバイス・コントローラー・DMA、センサーのデバイスと開始、NINA の SPI・DMA・ピン・中継モード。
  - FreeRTOS に残ったもの: `FreeRTOSConfig.h`、`tick.c`、`priorities_os.h`、`kernel_shell_os_impl.h`、新しい境界の実装 4 つ（`main_os_impl.h` 79 行、`idle_os.h` 17、`fault_os_impl.h` 50、
    `commands_os_impl.h` 95）、`zephyr_kernel_os_impl.h`、`rp2040/zephyr_os_port.h`（59 行に）、`port/freertos/` の `nina_os.c`・`nina_bus_dma_os_impl.h`・`i2c_dw_os_impl.h`。
    `freertos/app/usb-console/CMakeLists.txt` は 65 行。`freertos/drivers/` は `compat/` と README だけ。
- 新しい境界: `main_os.h`（プロンプト、カーネルの準備、メインのスレッドの開始と終了、スケジューラーの開始）、`idle_os.h`（アイドルの 1 回分の名前）、`fault_os.h`（実行中のスレッドの名前、
  OS 自身の致命的なエラーの入口）、`commands_os.h`（カーネルの名前とバージョン、`cmd_ps()`）、`nina_bus_dma_os.h`（DMA の完了の待ち）、`zephyr_os_port_rp2040.h`。
- 下調べから変えた点: `kernel_shell_os_impl.h` は FreeRTOS に残した（共有にしてイメージを保つには、ファイルの行数より多い入口が要る）。`zephyr_sys_clock.c` は `os_generic` でなく
  `common/pico_sdk`（`k_cycle_get_64()` に替えるとコードが変わる）。`nina_bus_dma_os.h` は `always_inline`（そうしないと ISR の関数の順が変わる）で、`port/` でなく `port/pico_sdk/` に置いた
  （`nina_core_independent` が `port/*.h` を単独でコンパイルするため）。`os_clock.h` は削除（使われていたのは `os_tick_count()` だけ）。
- 同時に入れたもの（作業 B、コンパイルだけ確認）: ThreadX 用の `common/drivers/i2c_dw/port/threadx/i2c_dw_os_impl.h`、`common/drivers/nina/port/threadx/nina_os.c`・`nina_bus_dma_os_impl.h`。
  待ちはドライバーが自分で持つ `TX_SEMAPHORE`（ThreadX のセマフォは軽い作りで、FreeRTOS のキューのセマフォとは事情が違う。スレッドの停止と再開は起こしを取りこぼすので取らない）。
  動作は未確認。ホストテストは未作成。
- 境界について分かったこと（T5 で反映）: `nina_bus_dma_os.h` の「スレッド自身の起こしを共用する」は FreeRTOS の作りのまま。`i2c_dw_os_sem_init()` は境界の外なのに共有のコードが呼ぶ。
- `threadx/` の実機用のファイル（`tick.c`、`threadx_kernel.cmake` など）への T1 の追従は、作業 A（アイドル・実行時間・SDK との連携）の commit に入る。この commit の時点では
  `threadx/script/build.sh` は通らない（ホストテストは通る）。
- 実機: 変更なし（ThreadX の試験用のファームウェアのまま）。FreeRTOS 版はイメージが同じなので書いていない。

## 作業 A: アイドル、実行時間、Pico SDK との連携（2026-11-24、T1 と並行）

- `tx_user.h`: `TX_LOW_POWER`、`TX_ENABLE_WFI`、`TX_EXECUTION_PROFILE_ENABLE`、`TX_EXECUTION_TIME_SOURCE`（TIMER の生の下位ワード）。`.S` も `tx_user.h` を読むので、
  中身は `#define` だけにし、C の部分は `#ifndef __ASSEMBLER__` の中。
- アイドル（`threadx/app/usb-console/src/idle.c`）: `tx_low_power_enter()` で区間を開いて LED を点滅、`tx_low_power_exit()` で閉じる。`cpu_load_get()`・`idle_ps_window()`・`idle_led_init()`。
  計算は共有の `cpu_load.h`。共有の `idle.c`（`IDLE_OS_HOOK`、1 回分に WFI を含む形）は ThreadX に合わない（待ちは ThreadX のアセンブリーの中）ので、約 40 行が二重。
  合う形の案: 共有のファイルが `IDLE_OS_ENTER`・`IDLE_OS_EXIT` を定義し、`IDLE_OS_HOOK` はその 2 つから組む（T2 の後半で直す。FreeRTOS のイメージの一致を確かめる）。
- 実行時間（`run_time.[ch]`）: ThreadX 付属のキットを無変更で。合計は 64 ビット。割り込みの時間は割り込まれたスレッドに付く（FreeRTOS の実行時間の統計と同じ）。
  切り替え 1 回あたり約 100 サイクル（逆アセンブルからの見積もり）。`TX_THREAD` が 12 B 増える。
- Pico SDK との連携（`threadx/drivers/pico_sdk_interop/`）: SDK の `lock_core` の入口を ThreadX に向ける（FreeRTOS の RP2040 ポートと同じ作り）。持ち主の ID はスレッドのポインター、
  待ちは `TX_EVENT_FLAGS_GROUP` 1 つ（ビット = スピンロックの番号）。**正しさのために必要**: 既定の持ち主の ID（コアの番号）では、2 つ目のスレッドが `stdio_usb` のミューテックスを
  自分のものと見て、出力や入力が黙って捨てられる。`malloc` のミューテックスも有効にした。`flash_safe_execute()` は割り込みを止めるだけなので対応不要。約 1.7 kB。
- **実機の結果**（試験用のファームウェア、`board_test: 11 passed, 0 failed`、カーネルの試験 22 項目も通る）:
  - idle: 何もしないとき `cpu_load` 0.2%（`tx_low_power_enter` は 1 秒に 1010 回 = 1 ms の tick）、回り続けるとき 100.0%。
  - profile: 300 ms と 100 ms 回したスレッドが 300,024 µs と 100,008 µs。スレッドの合計 400‰ と `cpu_load` 401‰ が合う。
  - SDK のミューテックス: 待つスレッドは 199,780 µs 止まり、そのあいだ最低優先度のスレッドが動いた。`timeout_ms(50)` は 50,003 µs で時間切れ。`sleep_ms(100)` は 100,007 µs。
  - 2 つのスレッドからの同時の `printf()`: 最長 165 µs。ロックの試験のアラームは解除の 31 µs 後（キットを入れる前は 18 µs）。
- 大きさ（試験用）: text 66,512、bss 46,216。
- 試験用のファームウェアには `bootsel` が無い。BOOTSEL に入れるには、USB のポートを 1200 bps で開く（Pico SDK の `stdio_usb` の機能）。
- T1 への追従（`tick.c`、`threadx_kernel.cmake`、`rp2040/zephyr_os_port.h`、試験の `CMakeLists.txt`）もこの commit に入る。`threadx/script/build.sh board_kernel` が通る。
- 実機: ThreadX の試験用のファームウェア（このビルド）。

## T2〜T4 の入口: 製品のファームウェアの組み立てと、実機での最初の確認（2026-11-24）

- `threadx/app/usb-console/`: `CMakeLists.txt`（共有の `pico_sdk_usb_console()` の上。USB の製品名 "ThreadX USB Console"）、境界の実装 `src/main_os_impl.h`・`fault_os_impl.h`・
  `commands_os_impl.h`（`version`・`ps`）・`kernel_shell_os_impl.h`・`idle_os.h`、`priorities_os.h`。`script/flash_uf2.sh --target threadx`、`threadx/script/{flash,format}.sh`、`setup.sh` は stmemsc も取得。
- 共有のコードの変更は 1 つだけ: `common/pico_sdk/app/usb-console/src/idle.c` が、区間を開く・閉じるの 2 つの半分を持ち、OS が `IDLE_OS_ENTER`・`IDLE_OS_EXIT`（ThreadX: `tx_low_power_enter`・`_exit`）
  か、1 回分の全体 `IDLE_OS_HOOK`（FreeRTOS）のどちらかを名付ける。ThreadX の `idle.c` の写しは削除。FreeRTOS のイメージは `t1-before` と一致（subagent が 2 回確認）。
- 起動: `main_os_kernel_init()`（`_tx_initialize_kernel_setup()`）からスケジューラーの開始まで割り込みは止まったまま。そのあいだの `main()` は割り込みも時間の経過も要らないことを
  読んで確かめた（USB の接続待ちは 0、I2C は転送なし、ログは RAM へ）。メインのスレッドのスタック（SCRATCH_X、noload）の予約領域は、起動のたびに 0 で埋める
  （ウォッチドッグの再起動のあとに前の ThreadX のオブジェクトの ID が残るため）。
- スタックの検査: `TX_ENABLE_STACK_CHECKING`（スレッドが自分で待ちに入るとき・再開されるときに確かめる。FreeRTOS の方式 2 と違い、PendSV での横取りのときは確かめない）。
- `ps`: FreeRTOS 版と同じ列。PRIO は ThreadX の数（0 が最優先、Zephyr の p + 16）。終わったスレッド（"main"）は出さない。`(idle)` の行はキットのアイドル時間。
- **よく通るコードの RAM への配置**: subagent は ThreadX のカーネルのよく通る部分（約 5.5 KiB）も RAM に置いたが、メインが外した（FreeRTOS 版はカーネルをフラッシュに置いたまま。
  「スケジューラーまわりを RAM に足さない」という以前の決定にも合わせる）。OS の分は FreeRTOS 版と同じ `nina_os.c` だけ。T5 で測ってから判断する。
- 大きさ: text 248,580、bss 113,660（FreeRTOS は 247,832・116,840）。`free`: まだ取れる量 90,112 B。スレッドごとの予約領域は 272 B（キットで `TX_THREAD` が 12 B 増えた）。
- **実機（書き込み直後の最初の起動から）**:
  - USB が列挙され、プロンプト `threadx:~$`。`version`・`ps`・`uptime`・`free`・`fault`・`dmesg`（`<err>` なし）。
  - `i2c read_byte … 6a 0f` = 0x6c、`sensor get`、`kv get imu.port`（ほかの OS のファームウェアが書いた KV が読める）。Wi-Fi は自動で接続、`nina version` 3.0.2、`ntp status` は同期。
  - **送信（書き込み直後の最初の計測、60 秒）: `cpu_active` 18.5%、欠番 0、時刻の逆行 0、`published` = `batches` 2446、`max_transfer_us` 5892。**
    スレッドの内訳は mqtt 2.7・fifo 14.2・stream 17.8（FreeRTOS は 2.8・14.1・17.3）。
  - `sensor stream`（送信の計測のあと、watermark が 128 語のまま。FreeRTOS 版の計測とは条件が違う）: 104・833・3333・6667 Hz とも 30 秒止まらず、2.x・5.7・20.5・37.5%。
  - KV の書き込み → `reboot` → 削除。`devmem 30000000` → 再起動後の `fault` に HardFault、タスク console、pc・lr・sp。
  - スタックの残り（送信と `sensor stream` のあと）: sysworkq 136 / 384、imu_raw_mqtt_tid 788、割り込みスタック 1660。sysworkq は余裕が少ないので T5 で見直す。
- まだ確かめていない: 送信中の Telnet の接続と切断、切断と再接続、`wifi scan`、`zperf`、中継モード、再起動の直後の `sensor stream`（watermark 32）、長時間。
  ドライバーの待ちのホストテスト（別の subagent が作業中。その途中の `port/threadx/` の変更を含むビルドで上の確認をした）。
- 実機: ThreadX 版（このビルド）。

## ドライバーの待ちのホストテストと、実機の確認の続き（2026-11-24）

- ホストテスト: `threadx/tests/i2c_dw/`・`threadx/tests/nina/`（ThreadX の Linux ポートの上。割り込みは `tx_test_isr.c` が 1 本の Linux のスレッドで
  `_tx_thread_context_save()`・`_restore()` に包んで動かす）。FreeRTOS のテストの本体（`freertos/tests/{i2c_dw,nina}/main.c`）をカーネルに依存しない形にし、
  カーネルごとの部分を `*_test_os.[ch]` に出して、ThreadX はパスで再利用する。`threadx/script/host_tests.sh` は先に `common/tests/run.sh` を動かす（56 件、約 25 秒）。FreeRTOS は 68 のまま。
- `i2c_dw_os_impl.h`（ThreadX）で見つけて直した不具合 2 つ: (1) カーネルが動く前の 2 回目の `i2c_dw_os_sem_init()` が何もしなかった（削除も作成も断られる）→ その場で数と上限を書く。
  (2) 時間つきの take が、カーネルが動く前と ISR の中で、数があっても失敗した（`TX_WAIT_ERROR`）→ そのエラーのときだけ待たずにもう一度試す。NINA の 2 つのファイルに不具合は見つからなかった。
- 読んで確かめた点（実機でしか確かめられないものは残る）: 待ち手のスタックに置くセマフォと ISR からの put は、マスクの中で一覧を空にするので安全。`tx_semaphore_count` への直接の書き込みは
  「数 > 0 なら待ち手なし」の決まりを保つ。バスのロックは、見た瞬間に待ち手が 0 でそのあと 2 本が続けて入ると、急ぐほうでなく先着が取る（数命令のあいだに横取りが 2 回要る。コードに記載）。
- FreeRTOS と ThreadX で見える違い（どれも境界の範囲内。T5 で `design/os-boundary` に書く）: 最初の待ちの前の Wi-Fi の post を ThreadX は残す（Zephyr と同じ）、FreeRTOS は残さず最初の待ちがすぐ戻る。
  優先度の継承は、ThreadX は解放のたびに「まだ持っているミューテックスの待ち手の最高」まで下げ、FreeRTOS は全部を放してから下げる。
- T0 のカーネルの試験が、10 回のうち 1 回ホストで落ちた（`k_msleep(1)` が 2 tick のはずが 3 tick。ホストの負荷による時間のずれと見ているが未確認）。
- 利用者の発言（2026-11-24）: カーネルは RAM コードでもよいかもしれない。tickless と同様にあとで検討する（計画の T5 に追記）。
- **実機（修正を含むビルド）**:
  - 再起動の直後の `sensor stream`（watermark 32、各 30 秒。FreeRTOS 版と同じ条件）: 104 Hz 2.1%、833 Hz 10.9%、3333 Hz 41.9%、6667 Hz 37.0%、4 つとも止まらない
    （FreeRTOS は 2.6・13.6・52.0・37.6%。表示のバイト数は同じ）。
  - 送信中の Telnet: 3 回とも接続 0.05 秒以内で `uptime` が返る。送信中の `wifi scan`、`wifi disconnect` → `wifi cred auto_connect` で再接続し、送信が戻る。再接続のあとの Telnet も動く。
    この計測の全体で batches 2940、published 2569、dropped 371（スキャンと約 6 秒の切断の分。受信側の欠番 372、時刻の逆行 0、overruns 0）、`cpu_active` 18.4%。
  - スタックの残り: sysworkq 136 / 384（変わらず）、net_mgmt 1296、shell_telnet 1660、imu_raw_mqtt_tid 824、割り込みスタック 1628。
- まだ確かめていない: `zperf`、中継モード、長時間、`-DI2C_DW_I2C1=ON` の実機。
- 実機: ThreadX 版（このビルド）。

## 実機の確認の残りと、カーネルを RAM に置く場合の計測（2026-11-24）

- 中継モード（`nina passthrough confirm`）: `esptool` で NINA のフラッシュ 2 MB を 115200 bps（191 秒）と 921600 bps（26 秒）で読み、2 回が一致し、書き込みのあとの退避とも一致。
  300 bps で閉じて通常のファームウェアに戻る。読んだダンプは削除した。
- `zperf`: `zperf tcp upload 10.42.0.1 5201 5 1024` は 3.62 Mbps・エラー 0、`zperf tcp download` に `iperf3 -c` で 2.52 Mbps。`zperf_server_tid` のスタックの残り 872。
- **カーネルを RAM に置くかどうかの計測**（送信中、同じ日に続けて。各 30 秒を 2 回。XIP は `devmem 0x1400000c`・`0x14000010` を 12 秒の区間で）:

  | 構成 | `cpu_active` | XIP のアクセス | XIP の外れ | `free` の「まだ取れる量」 |
  |---|---|---|---|---|
  | カーネルはフラッシュ（commit 済み。OS の分は `nina_os.c` だけ） | 18.4%、18.5% | 約 116 万回/秒 | 約 5,530 回/秒 | 90,112 B |
  | カーネルのよく通る部分・tick・アイドルのフック・SDK との連携も RAM（32 ファイル） | 18.3%、18.3% | 約 23 万回/秒 | 約 1,970 回/秒 | 81,920 B |

  差は 0.1〜0.2 ポイント。フラッシュから実行するコードは 5 分の 1 に減るが、外れはもともと少ない（FreeRTOS 版と同じ約 6 千回/秒の水準）ので、`cpu_active` はほとんど変わらない。
  RAM は約 7 kB（`free` の表示では 8 kB）減る。計測用のビルドは commit していない。実機は commit 済みの構成に戻した。
- 基準: `freertos/build/baseline/threadx/snapshot-1124a/image.bin`（248,580 B）。
- 実機: ThreadX 版（commit 済みの構成）。

## カーネルを RAM に、文書（2026-11-24）

- ユーザーの決定: 「RAM がそこそこ空いているのでカーネルも RAM に置く。あとで Zephyr・NuttX・FreeRTOS もそうする」「tickless は実際に動かしてみないと判断できない」。
- `RAM_CODE_OS_SOURCES` に ThreadX のよく通る部分（32 ファイル）を戻した。text 248,644、`free` のまだ取れる量 81,920 B。
  実機（書き込み直後の最初の計測、60 秒）: `cpu_active` 18.2%（status 18.3%）、欠番 0、batches 2445 = published。
- 文書（subagent）: `design/os-boundary(-ja).md` を 4 つの OS の今の状態に（T の列、2.6 に境界の決まり、6.1 に F と T で見える違い、「新しい OS で書くもの」を ThreadX が実際に書いたものと照合）、
  `threadx/drivers/README(_ja).md`（新規）、ほかの設計書・ドライバー説明の「3 つ」と古いパスの修正。
- ThreadX 版が書いた量（`wc -l`、かっこ内はコメントと空行を除く）: ファームウェア 2,825 行（1,342）、スクリプト 587、ホストテスト 1,426、実機の試験用ファームウェア 1,351。
  下調べの見積もり（1,100〜1,250 行）に対して、コードの行は 1,342。
- まだ: `threadx/README`（日英）とルートの README（メインが書く）、共有のソースのコメントに残る「FreeRTOS だけ」の書き方の修正（subagent が一覧を作った。行数を変えると
  FreeRTOS のイメージが変わる所があるので、イメージを確かめながら直す）、tickless の実装と計測、ほかの 3 つの OS のカーネルを RAM に置く作業。
- 実機: ThreadX 版（カーネルを RAM に置いたビルド）。

## tickless の試作と計測、採らないと決めたこと（2026-11-24）

- ユーザーの発言の流れ: 「tickless は実際に動かしてみないと判断できない」→「アイドルのあいだだけ止めるなら、実質 Zephyr と同じでは」（ほぼそのとおり。違いはスレッドが動いている間だけ）→
  「100 µs にすると動いている間の tick が 100 µs になる」→「1 ms で止めて消費電力を稼ぐのが妥当か」→ WFI はコアを止めるだけと分かり「消費電力の面でも利点は減る」→
  試作を最後まで作って測り、差が無ければ採らない、で了承。
- 試作（subagent。`-DTHREADX_TICKLESS=ON`、`-DTHREADX_TICK_HZ=10000` で切り替え。commit していない）:
  - ThreadX 付属の `utility/low_power/tx_low_power.c` を無変更で使う。`tx_user.h` の `TX_LOW_POWER_TIMER_SETUP`・`_USER_ENTER`・`_USER_EXIT`・`_USER_TIMER_ADJUST` を自前の `tickless.c` と
    共有の `idle.c` の 2 つの半分に向ける。`TX_LOW_POWER_TICKLESS` は定義しない（期限が無くても時刻を保つ）。
  - SysTick は数え続けたまま、割り込みだけを止める（位相が保たれる）。眠る前と起きたあとに SysTick の数と TIMER を一緒に読み、過ぎた周期の数を出す。1 つは tick の割り込みに残し、
    残りを `tx_time_increment()` と互換層の `zephyr_compat_tick_announce(n)` でまとめて進める。追いつき（`tick_catchup.h`）とは同じ周期を数えるので食い違わない。
  - 起こすのは TIMER のアラーム（`hardware_alarm_claim_unused()`。SDK の既定のプールは 3）。ThreadX の次のタイマーと互換層の次のタイムアウト（`zephyr_compat_tick_next()`）の早いほう、上限 250 ms（LED の点滅のため）。
  - 共有のコードの追加は `Z_OS_TICKLESS_IDLE` が 1 のときだけコンパイルする形（守らないと、FreeRTOS のコードは同じでもリンカーが長い分岐の中継を並べ替えてイメージが変わる）。
    ドライバーの ThreadX の部分の `#error "1 ms tick"` は「1,000,000 を割り切る」に広げた。既定のビルドはバイト単位で同じ、FreeRTOS のイメージも同じだった。
- 試験用のファームウェア（実機）: 「止める・1 ms」は 17 項目 + カーネルの 22 項目が全部通る。何もしないとき tick の割り込みは 1 秒に 4 回、`cpu_load` 0.0%、5 秒の混ぜた負荷で tick と TIMER のずれ 0。
  「止める・100 µs」は 1 項目が落ちた（`tick_two_lists`: スリープからの復帰が 600 tick でなく 601 tick。tick が来てからスレッドが時刻を読むまで約 106 µs かかり、1 tick を超える）。
  `k_usleep(100)` は 2 tick・204 µs、`k_usleep(300)` は 4 tick・390 µs。
- **製品のファームウェアの計測**（同じ日に続けて、書き込み → 再起動の直後の `sensor stream` 4 レート各 30 秒 → 送信 60 秒を 2 回 → 時刻の確認。どの回も欠番 0、`published` = `batches`）:

  | 項目 | 1 ms 固定（commit 済み） | 止める・1 ms | 止める・100 µs |
  |---|---|---|---|
  | 送信中の `cpu_active` | 18.3%、18.2% | 19.4%、19.4% | 20.2%、20.2% |
  | 何もしないとき | 0.5%（17 秒）、0.5%（38 秒） | 0.3%、0.4% | 0.4%、0.4% |
  | `sensor stream` 104 Hz | 1.9% | 1.9% | 2.0% |
  | `sensor stream` 833 Hz | 9.3% | 9.7% | 10.0% |
  | `sensor stream` 3333 Hz | 35.1% | 37.3% | 38.6% |
  | `sensor stream` 6667 Hz | 36.7% | 37.1% | 37.3% |
  | 約 413 秒後の tick と TIMER | 413,183 tick / 413.185 s | 416,804 / 416.806 s | 4,128,603 / 412.863 s |
  | text | 248,644 | 249,820 | 250,140 |

  止めると、何もしないときは 0.1〜0.2 ポイント下がるが、送信中は 1.1 ポイント、100 µs では 1.9 ポイント上がる。アイドルに入るたびに次の期限の計算（ThreadX のタイマーの 32 個の枠の走査、
  除算 2 回）とアラームの設定が入り、送信中はアイドルの出入りが毎秒数千回あるため（subagent の見積もりは 1 回 3〜5 µs。測ってはいない）。時刻のずれはどの構成にも無い。
  同じ日の 1 ms 固定の `sensor stream` は、前の計測（2.1・10.9・41.9・37.0%）より低い（1 回ずつの計測の幅）。
- **決定: 採らない。1 ms 固定のまま。** 試作の変更は作業ツリーから取り除いた（共有のコードも元のまま）。作り直すときは上のやり方で。送信中の負荷を戻すには、アイドルの入口で
  「次の期限が次の tick なら何もしない」を安く判定する自前のフックが要る（付属のユーティリティーをやめて、`tx_timer_get_next()`・`tx_time_increment()` に当たるものを ThreadX の内部の上に書く）。
- 実機: ThreadX 版（commit 済みの構成。`snapshot-1124a` と同じイメージ）。

## カーネルはフラッシュに、長時間の送信、コメントとスタック（2026-11-24）

- **カーネルの置き場所の経緯**: ユーザーの指示で Zephyr・NuttX・FreeRTOS もカーネルを RAM に置く作業を 3 つの subagent で並行して作った（どれも実機は未確認、commit していない）。
  - Zephyr: 18 ファイル（`sched.c`・`thread.c`・SysTick のドライバー・`usage.c`・除算器など）、RAM のコード 55,498 → 62,420 B、残り 64,672 → 58,072 B。パッチの変更なし。
    異常停止の報告が通る RAM のコードが増える（時刻の印の SysTick のドライバーと除算器など）。
  - NuttX: 43 オブジェクト・8,188 B、RAM のコード 44,862 → 53,050 B、ヒープ 112,052 → 104,068 B。検査の決まりを 2 つ狭める必要があった。(1) `svc` を含むコード: ARMv6-M では割り込みを止めたままの
    `svc` がハードフォールトに格上げされ、`arm_hardfault.c` は PC がフラッシュの `.text` にあるときだけ SVCall へ回す。RAM の範囲（`_stextram`〜`_etextram`）からも回す新しいパッチ 0014 が要る。
    (2) 異常停止の経路: 厳しいままだとカーネルの部分の 73%（割り込みの入口、`sem_wait`・`sem_post`、切り替えなど）が置けない。
  - FreeRTOS: `port.c`・`tasks.c`・`queue.c`・`list.c`・`event_groups.c`・`timers.c` ほか 11,632 B、まだ取れる量 89,592 → 78,072 B。`stdio_usb` の 1 ms の処理が、割り込みの中の SDK のロックの解放 →
    イベントグループ → タイマーのタスク、と通るので、タイマーのタスクもよく通る経路にある。
  - ユーザーの判断:「制約が多い。カーネルを RAM に置くことに障害が大きいなら、フラッシュに置いたままでよい」。アーキテクチャとしてどちらがよいかを問われ、メインは
    「カーネルはフラッシュ（書き換わらない、異常停止の報告が確実、OS の作りに手を入れない）、RAM は計測で効果が大きいコードだけ」と答えた。
    **決定: 4 つの OS ともカーネルはフラッシュ。ThreadX 版も戻す。3 つのビルドは測らずに取り除く。**
  - 取り除いたあと: Zephyr のイメージは `snapshot-1124a` と一致、FreeRTOS は `t1-before` と一致（コメントの修正を含む状態で）、NuttX は RAM のコード 44,862 B・ヒープ 112,052 B に戻り、
    取得したツリーはパッチ 0001〜0013 の状態。ThreadX の `RAM_CODE_OS_SOURCES` は `nina_os.c` だけ。
- **共有のソースのコメント**（subagent、コードの変更なし）: 「FreeRTOS だけ」と書いていた箇所を 4 つの OS の今の状態に（`nina_bus_dma_os.h` の起こしの書き方、`i2c_dw_os_sem_init()` が境界の一部であること、
  `zephyr_kernel_os.h` の起こしの印・`k_mutex`・優先度の継承・スタックの再利用、`main_os.h` の割り込みの状態と noload の領域、ビルドの一覧の括弧書きなど）。行数は、コードや `__LINE__` を持つファイルでは
  変えていない。FreeRTOS と ThreadX のイメージは同じ `SOURCE_DATE_EPOCH` のビルドで一致。`flash.sh` の「three builds」も 4 つに。
- **ThreadX 版の 30 分の送信**（カーネルを RAM に置いていたビルドで）: 62,843 バッチ、欠番 0、時刻の逆行 0、overruns 0、`cpu_active` 18.2%（1800 秒）、`dmesg` に警告・エラーなし。
  約 3103 秒後の tick は 3,103,369 で TIMER と一致。スタックの残りは変わらず（sysworkq 136、imu_raw_mqtt_tid 788、割り込みスタック 1632）。
- **スタック**: ThreadX の `APP_STACK_SYSWORKQ` を 384 → 512（残り 136 → 264）。
- **最終の構成の ThreadX 版**（カーネルはフラッシュ、スタック 512）: text 248,580、bss 113,788。実機（書き込み直後の最初の計測）: `cpu_active` 18.5%、欠番 0、batches 2445 = published、
  `free` のまだ取れる量 90,112 B。基準 `freertos/build/baseline/threadx/snapshot-1124a/image.bin` を取り直した。ホストテスト: FreeRTOS 68、ThreadX 56、Zephyr 61、NuttX 73。
- `i2c scan`: ユーザーが ThreadX 版で実行し、「未対応と表示して失敗」を見た。1 バイトの読み出しで調べる方式に変えて動くようにする（ユーザーの指示。作業の最後に）。
- 実機: ThreadX 版（最終の構成）。

- （追記）`i2c scan` は 1 バイトの読み出しで動くようにした。4 つの OS の実機で確認済み。記録は `freertos/PORTING_STATUS.md` の同日の節。

## 入口の `main()` を OS のディレクトリーに（2026-11-24、ユーザーの指摘）

- ユーザーが `threadx/app/usb-console/src/main_os_impl.h` を開いて「main 関数は結局どこにいったのですか」「なんだかわかりにくい」。原因は作り: Pico SDK の上の 2 つだけ、共有の `main()` が
  OS のヘッダーを読み込んで穴を埋める形で、Zephyr 版・NuttX 版（OS の入口が共有の関数を呼ぶ）と向きが逆だった。T1 で FreeRTOS のイメージを変えないことを優先して残った形。
- 直した形（ユーザーの了承）: `freertos/app/usb-console/src/main.c` と `threadx/app/usb-console/src/main.c` に `main()` を置き、共有の 4 つの関数を順に呼ぶ:
  `usb_console_early_init()`（RAM ログ、中継モードの確認）→ OS のカーネルの準備 → `usb_console_init()`（コンソール、互換層、I2C、KV）→ スレッド "main"（本体は `usb_console_main_thread()`）→
  `usb_console_shell_start()` → OS のスケジューラーの開始。共有の本体は `common/pico_sdk/app/usb-console/src/usb_console.[ch]`（もとの `main.c`）。`main_os.h` と 2 つの `main_os_impl.h` は削除。
  FreeRTOS の `app_run_time_us()` は `commands_os_impl.h` へ（`ps` の時計）。panic の文字列 1 つが `"z_os_thread_start"` に変わった。
- 逆アセンブルで、起動の呼び出しの順が前後で同じことを確かめた（subagent）。text: FreeRTOS 247,904（+48）、ThreadX 248,652（+40）。ホストテスト 68・56。Zephyr のイメージは `snapshot-1124b` と一致。
- 文書: `design/os-boundary` の 4.6 に「起動の入口」（4 つの OS の入口のファイルと手順を同じ形で並べた）、3 節の行、ドライバー説明、README の表。
- **実機**: FreeRTOS 版と ThreadX 版とも、書き込み直後に起動してプロンプトが出る、`ps` に "main" の行が無い、`dmesg` に `<err>` なし、送信 60 秒は 19.3%・18.5% で欠番 0。
  中継モードへの入り方は、この変更のあとでは確かめていない（呼び出しの順は同じ）。
- 同じ「共有のファイルが OS のヘッダーを読み込む」形の残り 3 か所（subagent の評価。未着手、ユーザーに相談）: 異常停止（`fault.c`。反転すると少し読みやすい）、
  `ps` とバージョン（`commands.c`。反転してよい、効果は中くらい）、アイドル（`idle.c`。フックの名前を決めるマクロだけなので、そのままを勧める）。
- 実機: ThreadX 版（このビルド）。

## 異常停止と `ps`・バージョンも、OS の側のファイルが共有の関数を呼ぶ形に（2026-11-24、ユーザーの了承）

- 起動と同じ形にそろえた（アイドルはそのまま。`idle_os.h` はフックの名前を決めるマクロだけ）。
- 異常停止: 共有の `fault.h` が `fault_begin()`・`fault_finish()`（どの文脈からでも呼べる。待たない、確保しない、OS を呼ばない）と `FAULT_RAM_START`・`_END` を宣言し、OS の `src/fault_os.c` が
  カーネルから呼ばれる入口（FreeRTOS: `vApplicationStackOverflowHook()`、ThreadX: `fault_os_stack_error()`）と `fault_os_thread_name()`（普通の関数になった）を持つ。`fault_os.h` と 2 つの `fault_os_impl.h` は削除。
- `ps`・バージョン: OS の `src/commands_os.c` が `commands_os_ps()`・`commands_os_kernel_name()`・`_version()` を持つ（FreeRTOS は `app_run_time_us()` も）。登録と表は共有の `commands.c` のまま。
  2 つの `commands_os_impl.h` は削除。ThreadX の `ps` を `run_time.c` に入れなかったのは、`run_time.c` を実機の試験用のファームウェア（シェルなし）もビルドするため。
- 逆アセンブルで、異常停止の呼び出しの順と、異常停止の関数がフラッシュにあることを確かめた（subagent）。文字列の差は `version` の書式だけ（出力は同じ）。
  text: FreeRTOS 248,016（+112）、ThreadX 248,740（+88）。ホストテスト 68・56。Zephyr・NuttX はこれらをコンパイルしない。
- **実機**（FreeRTOS 版と ThreadX 版とも）: `version` の 1 行が前と同じ、`ps` の形が前と同じ（ThreadX は `(idle)` の行）、`devmem 30000000` のあと再起動して `fault` に HardFault・タスク console・pc・lr・sp、
  送信 60 秒は 19.3%・18.4% で欠番 0。スタックのあふれは起こす手段が無いので実機では確かめていない。
- あわせて `nuttx/apps/bootsel/bootsel_main.c` の古いコメント（`bootsel` の場所）を直した（コメントだけ、行数は同じ）。
- 実機: FreeRTOS 版（このビルド）。

### カーネルのポートを `<OS>/port/` へ（2026-11-30）

きっかけはユーザーの指摘（「`threadx/drivers` は `threadx/port` のほうがよくないか」「もっといい置き場は無いか」）。`threadx/drivers/pico_sdk_interop/` をまず `threadx/port/` に
改名し（`dafab23`）、続けて、RP2040 で Pico SDK の上にカーネルを動かす部分（OS のポートに当たるもの。FreeRTOS は上流の `portable/ThirdParty/GCC/RP2040` が持つ）を
アプリのディレクトリーから `<OS>/port/` にまとめた（場所と名前だけ）。FreeRTOS 版も `tick.c` を `freertos/port/` へ移して形をそろえた（ユーザーの選択）。
ThreadX は `threadx_kernel.cmake`・`tx_initialize_low_level.c`・`tick.c` を `threadx/app/usb-console/` から、`pico_sdk_interop.{c,h,cmake}` をサブディレクトリーから、
どれも `threadx/port/` の直下へ。アプリのディレクトリーに残るのは入口の `main.c`、カーネルの設定（`FreeRTOSConfig.h`、`tx_user.h`）、`fault_os.c`、`commands_os.c`、
`idle_os.h`、ThreadX の `run_time.[ch]`。`threadx_kernel.cmake` は `tx_user.h` のディレクトリーを呼び出し側の `THREADX_USER_DIR` から取る
（usb-console は自分のディレクトリー、board_kernel は `threadx/app/usb-console`。どちらも今までと同じ `tx_user.h`）。ポートのソースの変数は `THREADX_RP2040_DIR`
（上流の `THREADX_PORT_DIR` と区別）。
確認: `SOURCE_DATE_EPOCH=1763337600` の clean build で、FreeRTOS の usb-console、ThreadX の usb-console と board_kernel の `.bin` が移動の前とバイト単位で一致。
ホストテスト（FreeRTOS 69、ThreadX 57）と整形の検査は通過。イメージが同じなので実機には書いていない。`tick.c` は RAM のコードの一覧に入っておらず、フラッシュにある。
os-boundary の ThreadX の行数の表を数え直した（前から合っていない行があった。ファームウェアの合計 2,827 行、コメントを除いて 1,341 行）。
残っていること: board_kernel がアプリのディレクトリーから読む `run_time.[ch]`・`idle_os.h`・`tx_user.h` はそのまま（設定とアプリの境界として残した）。
`threadx/app/usb-console/CMakeLists.txt` の `THREADX_SRC`・`THREADX_PORT_SRC` は使われていない変数に見える（未整理）。
