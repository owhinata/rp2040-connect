# IMU RAW データ取得・MQTT 配信の設計

[English](imu-raw-mqtt-design.md) | 日本語

## 1. 目的と位置付け

Arduino Nano RP2040 Connect の LSM6DSO から加速度と角速度を取得し、
PC 上のアプリケーションに MQTT で送信する。各軸はセンサーの符号付き
16-bit RAW 整数のまま送る。

この文書は、実装（`zephyr/app/usb-console`、PC 側の `host/`）の設計と、実機で確認できた範囲・
できていない範囲を記す。全体はまだ実験段階で、ペイロード形式やトピックは実装済みだが
確定ではなく、PC 側の専用アプリの仕様に合わせて見直す前提である。使い方は
[README](../README_ja.md) を参照。
このファームウェアは Zephyr のほか、NuttX 13.1.0（`nuttx/`）、Pico SDK + FreeRTOS（`freertos/`）、Pico SDK + ThreadX（`threadx/`）の
上でもそれぞれビルドでき、それぞれを Zephyr 版・NuttX 版・FreeRTOS 版・ThreadX 版と呼ぶ。4 つの OS のファームウェアで共有する
ソース（`common/`）の構成と、OS が違うことによる設計上の違いは §9 に記す。Rust で書き直して Embassy の上でビルドした
Embassy 版（`embassy/`。`common/` は使わない）もあり、内部は [`embassy-port-ja.md`](embassy-port-ja.md) に記す。

### 合意済みの要求

- 加速度・角速度とも設定 ODR 6667 Hz、各 3 軸の RAW データを取得する。
- PC に MQTT でバイナリ送信する。PC 上の受信アプリは今後作成する。
- Wi-Fi が切断されても計測は続ける。切断中に送れないデータは破棄してよい。
- PC の時刻との同期を基本とし、誤差が数 ms 以内になることを目標とする。

通信断以外でも無条件に欠落しないことを保証するものではない。FIFO
オーバーラン、通信輻輳、PC の受信停止などは検出・報告する対象とする。

### 実装状況

| 項目 | 状態 |
|---|---|
| RAW 取得・番号付け・バッチ化 | 実装済み |
| MQTT 送信（QoS 0）、切断中の破棄、再接続 | 実装済み |
| info / status 通知 | 実装済み（実験的な JSON） |
| FIFO エラー後の回復と `epoch_id` | 実装済み（注入したオーバーランのみ実機確認） |
| センサー時刻（tick）の付与 | 実装済み |
| PC 時刻との同期、バッチへの PC 時刻の付与 | 実装済み（NTP、ペイロード v2） |
| 計測の開始・停止 | シェルの `imu start` / `imu stop`（PC から操作する経路は未実装） |
| セッション ID・接続先 | 実装済み（自動採番、既定はデフォルトゲートウェイ、KV で変更） |
| 校正値の算出と、ボードの `sensor get` / `stream` への適用 | 実装済み（§8） |
| PC 側の受信・保存アプリ | 一部実装（`host/ImuStudio`：受信、校正の適用、姿勢・スペクトル・位置の表示、記録と再生） |
| 実際の MQTT ブローカーでの運用 | 未検証 |

### 確認した範囲

条件は特記しない限り、加速度・角速度とも 6667 Hz、FIFO watermark 128、I²C 1 MHz、
タイムスタンプ decimation 8、UGREEN の USB アダプターを PC 上で AP にした 2.4 GHz 接続、
受信は `imu-host check`（試験時は、同じ処理の移行前のスクリプト）。**各試験は 1 回ずつ**であり、長期の保証ではない。

I²C0 は起動時からこの設定で、FIFO のストリーム（`imu start`、`sensor stream`）も単発の読み書きも同じ速さで行う（100 kHz では、833 Hz 以上の FIFO を読み切れない）。
「I²C 1 MHz」は速度の区分（Fast-mode Plus）の指定で、実際の SCL は 1 MHz を超える。DesignWare のドライバーの数え方では、
125 MHz のクロックで SCL の High が 39 クロック（312 ns）、Low が 32 クロック（256 ns）になり、3584 バイトの読み出しが
22.9 ms だった記録から見積もると約 1.4 MHz である（波形は測っていない）。LSM6DSOX の規格（1 MHz 以下、Low は 0.50 µs 以上、High は 0.26 µs 以上）の
外で使っている（Low が足りず、周波数も超える）。6667 Hz の FIFO のデータは毎秒 約 89 万クロックを要し、規格の上限の 1 MHz でもバスの約 89% を占めて、
レジスターの指定や転送の間の空きに残るのは約 11% だからである。規格内の設定（Low 504 ns、High 360 ns。FIFO いっぱいの 3584 バイトの
読み出しが 32.1 ms、約 1.0 MHz）で FreeRTOS 版を試すと、約 70 秒の送信で FIFO のオーバーランが 136〜137 回起きた（3 回とも）。

次の表は Zephyr 版の結果である。ほかの OS のファームウェアで確かめた範囲は、表のあとに OS ごとに書く。

| 項目 | 状態 |
|---|---|
| RAW 単体・ペイロード形式（ホストテスト） | 済み |
| 連続送信（10 分、30 分） | 済み（各 1 回。30 分は 63128 バッチで欠番 0、全バッチに PC 時刻、時刻の逆行 0、FIFO オーバーラン 0） |
| 受信器の停止（6 秒）、受信側の読み出し停止によるキュー満杯、AP の停止（約 50 秒・約 86 秒） | 済み（各 1 回。いずれも IMU 取得は継続し、ボードの破棄数と PC 側の欠番が整合した） |
| FIFO オーバーランからの回復 | 済み（注入による。新しい epoch で自動再開し、計測は継続した） |
| I²C 障害、回復を諦める経路、想定外タグ | 未（実機で発生させていない） |
| 時刻：ボードの時計 ⇔ PC（USB 照合） | 済み（−2.3〜+0.6 ms の範囲、30 分間安定。§7.3） |
| 時刻：センサー内部の遅れ | 未（物理的な基準が必要） |
| 時刻：同期切れ、Wi-Fi 再接続 | 済み（各 1 回。chrony の停止（約 90 秒）と AP 断の後も時刻は逆行しなかった。§7.4） |
| 6667 Hz・decimation 8 以外の設定、加速度と角速度で異なる ODR | 未 |
| 開始・停止の繰り返し、リブート後の再開 | 未 |
| 実際の MQTT ブローカー、数時間以上の運用 | 未 |
| 校正：合成データでの復元、実機の記録 2 つでの相互検証 | 済み（§8.6） |
| 校正：角速度の再現性、温度の影響、±8 g・±2000 dps 以外のレンジ | 未 |
| 校正値の書き込み（Telnet、USB）、レンジ変更時の切り替え、起動時の読み込み | 済み（各 1 回） |
| 角速度のバイアスの追従（記録の再生、計測中、`sensor stream`、`imu cal zero`） | 済み（§8.5） |
| 角速度のバイアスの追従：動かしながらの実機確認、範囲外の拒否 | 未（記録の再生とホストテストのみ） |

負荷の目安として、時刻付与まで含めた 6667 Hz 送信中の `cpu_active` は次のとおり（2026-12-03。同じ手順: 書き込み、接続と時刻同期を待ち、`imu-host check` で `imu start` から 70 秒後の `imu stop` までを各 2 回）。機能を変えなくても、
イメージの配置で動く。

| Zephyr 版 | NuttX 版 | FreeRTOS 版 | ThreadX 版 | Embassy 版 | Contiki-NG 版 |
|---|---|---|---|---|---|
| 13.4% | 15.1% | 11.7% | 10.9% | 9.2% | 9.6% |

NINA の SPI は、64 バイト以上の転送を DMA で行って呼んだスレッドを待たせ、短い転送はポーリングする（[NINA-W102 のドライバー](../common/drivers/nina/README_ja.md#各-os-のグルーコード)の各 OS の節）。
全バイトを決まった値にして PC 側で照合する確認では、Zephyr 版・NuttX 版・FreeRTOS 版とも約 1800〜2050 万バイトで不一致は 0 だった。
よく通るコードを RAM で動かす配置は §9.1 の「RAM に置くコード」に書く。

#### Zephyr 版

上の表の実機の確認は、ほとんどが NINA のドライバーを共有のコアへ載せ替える前のイメージのもの。載せ替えたあとのイメージでは、
書き込み直後の送信、送信中の Telnet と `wifi scan`、手動の切断と復帰、`zperf` の受信を繰り返したあとの Telnet、ほかの OS のファームウェアが
書いた KV と資格情報での自動接続、接続中の `zperf tcp download stop` の繰り返しのあとの USB と Telnet のシェル、中継での NINA の flash の読み出し、
`bootsel` を確かめた。AP 断からの復帰、受信側の輻輳、長時間の連続は、載せ替えたあとのイメージでは未確認（Zephyr 版・NuttX 版・FreeRTOS 版とも）。
異常停止の後の再起動は §9.2.5。

#### NuttX 版

確認した範囲（実機。条件と結果の値は記録に残し、この文書には書かない）:

- USB コンソールと Telnet のシェル、書き込みスクリプト、`reboot`。
- KV の読み書き・再起動後の保持・容量の境界、Zephyr 版からの移し替え（KV と Wi-Fi の資格情報）。
- NINA の転送、ソケット（TCP・UDP、待つ送信の期限、接続の失敗）、Wi-Fi の接続・自動再接続・スキャン後の
  復帰・手動切断後に再接続しないこと。
- I2C0 と DMA の読み出し、LSM6DSOX の初期化と FIFO のストリーム。
- 6667 Hz での取得と MQTT の送信（`imu-host check` で、書き込み直後の最初の計測、10 分の連続、受信器の
  切断と読み出しの停止、ボード側の Wi-Fi の切断、送信中の Telnet の接続と切断）。欠番、時刻の有効数と逆行、
  `imu status` の `errors`・`fifo`。
- NTP の同期、Wi-Fi の切断で同期が無効になることと再接続後の復帰、実時間時計が前にだけ進むこと。
- 校正値の読み込み・`imu cal` の各サブコマンド・レンジ変更での切り替え、`sensor` の各サブコマンドと計測との排他。
- 異常停止の後の自動再起動と報告。
- `imu-host` の `record`・`check`・`write`（USB と Telnet）と、NuttX 版で取った記録の `calib` による読み込み。
- Zephyr 版・FreeRTOS 版と同じ日・同じ手順での、送信中の CPU 負荷と TCP の速度の比較（2026-11-18。値は README）。
- NuttX 版の後で書き込んだ Zephyr 版が、KV と保存済みの Wi-Fi の資格情報をそのまま使うこと（2026-11-18）。
- 最終のイメージ（2026-11-18。除算器、ROM の `memcpy`・`memset`、新しいファームウェアへの対応、`bootsel`、`nina passthrough`）:
  書き込み直後の送信、`nina version` の機能のビット、`iperf`、中継での NINA の flash の読み出し、`bootsel`（Telnet は 1 つ前のイメージで確認）。
  除算器の退避は試験のイメージで確かめた（[`nuttx-porting-ja.md`](nuttx-porting-ja.md#整数の割り算) の「整数の割り算」）。

未確認の範囲:

- 今のイメージでの Zephyr 版との NTP の往復、`sensor stream` の高い ODR の比較。
- FIFO のエラーからの自動再開、CQE のあふれ、計測中の KV の整理など、実機で起こしていない経路。
- 電源断（KV の耐性、RAM ログが消えること）、USB の抜き差し・RESET ボタン・PC のサスペンド。
- AP 側を止めたときの切断の検出、受信側の輻輳、実際の MQTT ブローカー、数時間以上の運用（最終のイメージでは、手動の切断と
  復帰、受信器の停止も未確認）。
- ImuStudio の GUI からの操作（シェルの部分はテストで確認）。

#### FreeRTOS 版

確認した範囲（2026-11-17、実機。各 1 回）:

- USB と Telnet のシェル、`script/flash_uf2.sh`（`bootsel` の自動送信）、`reboot`、異常停止の後の自動再起動と記録。
- KV の読み書き・再起動後の保持・整理（消去）、NuttX 版が書いた KV と Wi-Fi の資格情報の読み込み。
- NINA の転送、I2C0 と DMA の読み出し、LSM6DSOX の初期化と FIFO のストリーム。
- Wi-Fi: 保存した資格情報での自動接続、スキャン後の復帰、手動切断の後に再接続しないこと、計測中の切断と再接続。
- Telnet の 1 接続と 2 本目の拒否、短い間隔での繋ぎ直し、`zperf` の送信と受信。
- NTP の同期、Wi-Fi の切断で問い合わせが止まり、再接続で同期に戻ること。
- 6667 Hz での取得と MQTT の送信（`imu-host check` で、書き込み直後の最初の計測、受信器の切断と読み出しの停止、
  ボード側の Wi-Fi の切断、送信中の Telnet の接続と切断、開始と停止の繰り返し）。欠番、時刻の有効数と逆行、
  `imu status` の `errors`・`fifo`。計測中の KV の整理（FIFO のオーバーランと自動の回復が 1 回。NuttX 版と同じ）。
- 校正値の読み込み、`imu cal` の各サブコマンド、レンジ変更での切り替え、`sensor` の `get`・`attr_set`・`stream` と計測との排他。

最終の既定のイメージ（`-Os`、tick 1 ms、READY の割り込み待ち。2026-11-18、各 1 回）で確かめたこと: 書き込み直後の送信、静止時、
`zperf` の送信と受信、送信中の `zperf` と Telnet の併用、ボードでの互換層のカーネルの試験（22 項目。tick の追いつきを含む。そのイメージの `-DSELFTEST=ON` のビルドの `selftest` コマンド）、Zephyr 版・NuttX 版と
同じ日・同じ手順での送信中の CPU 負荷と TCP の速度の比較（値は README）、新しいファームウェア（0001〜0006）への対応（機能の
ビット、接続中の `wifi scan` で接続が保たれること、手動の切断と復帰）、中継での NINA の flash の読み出しと書き込み、`bootsel`。受信器の切断と読み出しの停止、計測中の Wi-Fi の切断などの上の項目は
2026-11-17 のイメージ（`-O3`、tick 100 µs、READY のポーリング）で確かめたもので、最終のイメージでは未確認。

未確認の範囲:

- 数十分以上の連続の計測、10 秒を超える輻輳、AP 側を止めたときの切断の検出（最終のイメージでは受信器の停止も未確認）。
- 計測中の `kv set` のあとの tick。
- 切断が続いたときに時刻が無効になること、NTP サーバーを名前で指定する経路。
- `kv wipe confirm`、FreeRTOS 版が書いた KV を NuttX 版が読むこと（Zephyr 版は 2026-11-18 に読めた）。
- フラッシュの消去中の異常停止、NINA が応答しないとき。
- `imu-host` の `record`・`write`、`script/kv_transfer.py`（USB の自動検出を含む）を FreeRTOS 版に対して使うこと。
- 電源断、USB の抜き差し、RESET ボタン。
- コードを RAM に置いたイメージ（§9.1 の「RAM に置くコード」）で測ったのは、送信中の `cpu_active` と XIP キャッシュの外れ（欠番 0）だけ。

#### ThreadX 版

確認した範囲（2026-11-24、実機。各 1 回）:

- ホスト: 互換層のカーネルの試験 22 項目、I2C と NINA のドライバーの待ちを、ThreadX の Linux ポートの上で（`threadx/tests/host_tests.cmake`）。
- 実機の試験用のファームウェア（`threadx/tests/board_kernel`）: 互換層のカーネルの試験 22 項目（ホストで飛ばす割り込みからの起こし・tick の追いつき・
  実時間を含む）、ロックの中の起こしと入れ子、ロックの中のアラームの割り込み、アイドルと実行時間、Pico SDK のロックの連携。
- 書き込み直後の最初の起動から: USB の列挙とプロンプト、`version`・`ps`・`uptime`・`free`・`fault`・`dmesg`（`<err>` なし）、`i2c read_byte`、`sensor get`、
  ほかの OS のファームウェアが書いた KV の読み出し、Wi-Fi の自動接続、`nina version`、`ntp status` の同期。
- 6667 Hz での取得と MQTT の送信（`imu-host check` で、書き込み直後の最初の計測 60 秒）: 欠番 0、時刻の逆行 0、`published` = `batches`。
- 30 分の連続の送信: 62,843 バッチで欠番 0、時刻の逆行 0、オーバーラン 0、`dmesg` に警告・エラーなし、約 3103 秒後の tick が TIMER と一致
  （カーネルのよく通る部分を RAM に置いていたビルドで。今の構成ではカーネルはフラッシュ）。
- 送信中の Telnet の接続（3 回）、送信中の `wifi scan`、`wifi disconnect` と `wifi cred auto_connect` での再接続と送信の復帰、再接続のあとの Telnet
  （この計測でボードの破棄 371、受信側の欠番 372、時刻の逆行 0、オーバーラン 0）。
- 再起動の直後の `sensor stream`（watermark 32、104・833・3333・6667 Hz、各 30 秒）: 4 つとも止まらない。
- KV の書き込み・再起動後の保持・削除。`devmem 30000000` のあとの再起動と、`fault` の HardFault・スレッドの名前・pc・lr・sp。
- 中継モード（`nina passthrough confirm`）: `esptool` で NINA のフラッシュ 2 MB を 115200 bps と 921600 bps で読み、2 回が一致し、退避したイメージとも一致。
- `zperf tcp upload`（3.62 Mbps、エラー 0）と、`iperf3 -c` からの `zperf tcp download`（2.52 Mbps）。
- `i2c scan`。

未確認の範囲:

- スタックのあふれの検出（起こす手段が無い）、`-DI2C_DW_I2C1=ON` の実機、入口の `main()` を OS のディレクトリーに移したあとの中継モードへの入り方。
- 受信器の停止と読み出しの停止、AP 側を止めたときの切断の検出、受信側の輻輳。
- `kv wipe confirm`、`imu-host` の `record`・`write`、`script/kv_transfer.py` を ThreadX 版に対して使うこと。
- 電源断、USB の抜き差し、RESET ボタン。

#### Embassy 版

Rust で書き直したファームウェア（`embassy/`）。`common/` の C との一致はホストの差分テストで確かめている（[`embassy-port-ja.md`](embassy-port-ja.md)）。確認した範囲（2026-12-01、実機。各 1 回。送信と `cpu_active` は各 2 回）:

- USB の列挙とプロンプト、行の編集・Tab・履歴・エラーの文言、`help`・`id`・`uptime`・`version`・`sleep`・`devmem`、`reboot`、`bootsel` と 1200 bps での BOOTSEL、`script/flash_uf2.sh` の往復。
- KV: RTOS のファームウェアが書いた KV の読み出し、`kv set`・`get`・`delete`、再起動後の保持、GC を通る書き込み（45 回、読み戻し一致）。FreeRTOS 版との相互の読み書き、保存済みの資格情報での接続、`script/kv_transfer.py backup --usb`。
- I2C0: `i2c scan`、WHO_AM_I、DMA の読み出し（64・32 バイト）と DMA を切った同じ読み出し、`speed`、`recover` の失敗、NACK の `dmesg`。
- NINA と Wi-Fi: MAC、`nina version`、起動後の自動接続、PC からの ping、`wifi status`・`scan`（接続を保つ）・`disconnect`・`cred auto_connect`。
- 6667 Hz での取得と MQTT の送信（`imu-host check`、書き込み直後の最初の計測を含む 70 秒 × 2 回）: 欠番 0、時刻の無効 0、逆行 0、オーバーラン 0、`dmesg` に `<err>` なし。`ntp status` の同期と `date`。送信中の `wifi disconnect` と `wifi cred auto_connect` での再接続（ボードの破棄と受信側の欠番が整合）。
- 既知の負荷（10 ms ごとに 3 ms の空回し）を足したイメージでの `cpu_active` の検算（見込みと一致）。
- `ps`・`free`（スタックの最大の使用量）、`devmem 30000000` のあとの再起動と `fault`・`dmesg` の HardFault の記録とバナー。
- Telnet での `version`・`uptime`・`wifi status`、`sensor get`・`attr_get`、`zperf tcp upload` と `download`。
- 中継モードへの出入り（同じ名前のポート、300 bps で通常の起動へ戻ること、`nina version` と Wi-Fi の再接続）。

未確認の範囲:

- 中継モードを通した `esptool` での NINA のフラッシュの読み書き、`sensor stream`、panic の記録。
- AP 側を止めたときの切断の検出、長時間の運転、受信側の `--drop-at`・`--stall-at`。
- Telnet の 2 本目の拒否、`kv wipe confirm`、`script/kv_transfer.py restore`、`imu-host` の `record`・`write`。
- 電源断、USB の抜き差し、RESET ボタン。
- 計算だけのクレート（`lsm6dso`・`imu`・`time-sync`）を thumbv6m の上で C と比べること。
- ホストテストの不安定の報告（`i2c-dw-ref` の 3 本、`imu-mqtt-ref` の差分テスト。再現していない）。

未決定の点は §10、校正の確認結果は §8.6 にある。

### ビルドとホストテスト

ビルド・書き込み・ホストテストのコマンドは各 OS の README にある。

| OS | 使い方 | ホストテスト |
|---|---|---|
| Zephyr | [README](../README_ja.md) | `zephyr/script/host_tests.sh` |
| NuttX | [`nuttx/README_ja.md`](../nuttx/README_ja.md) | `nuttx/script/host_tests.sh` |
| FreeRTOS | [`freertos/README_ja.md`](../freertos/README_ja.md) | `freertos/` で `cmake --workflow --preset host-tests` |
| ThreadX | [`threadx/README_ja.md`](../threadx/README_ja.md) | `threadx/` で `cmake --workflow --preset host-tests` |
| Embassy | [`embassy/README_ja.md`](../embassy/README_ja.md) | `embassy/script/host_tests.sh` |

構成は各 OS とも 1 つで（Zephyr 版は `prj.conf`）、RAW 送信と時刻付与は常に含まれる。どの OS のホストテストも（Embassy 版を除く）、
共有ソースのホストテスト（`common/tests/run.sh`）を動かす。その
`fifo_words`、`imu_raw_packet`、`imu_raw_batch`、`imu_raw_queue`、`imu_raw_status`、
`imu_raw_time`、`imu_tick_clock`、`time_offset`、`lsm6dso_cal`、`lsm6dso_zero` などが対象の機能を検証する。

## 2. 全体構成

```mermaid
flowchart LR
    IMU[LSM6DSO FIFO] -->|I2C| STREAM[Sensor Streaming / RTIO]
    STREAM --> RAW[RAW 解析・番号付け・時刻付与]
    RAW --> QUEUE[送信用の有界キュー]
    QUEUE --> MQTT[MQTT 送信]
    MQTT -->|Wi-Fi / TCP| REC[PC の MQTT 受信側]
    NTP[PC の NTP サーバー chrony] -->|Wi-Fi / UDP| SYNC[ボードの時刻推定]
    SYNC --> RAW
```

| 役割 | 実装 |
|---|---|
| FIFO ワードの解析 | `common/drivers/lsm6dso/lsm6dso_fifo.c`（宣言は `include/lsm6dso_fifo.h`。`<zephyr/drivers/sensor/lsm6dso.h>` を通して読む） |
| バッチ化・番号付け・epoch | `common/services/imu/internal/imu_raw_batch.*` |
| ペイロードの組み立て | `common/services/imu/internal/imu_raw_packet.*` |
| FIFO タイムスタンプ → サンプルの tick | `common/services/imu/imu_raw_time.c`、`include/imu_raw_time.h` |
| tick → ボードの時計 | `common/services/imu/internal/imu_tick_clock.*` |
| ボードの時計 → PC 時刻 | `common/services/time_sync/`（`time_sync.c`、`include/time_sync.h`、`internal/time_offset.*`）、`ntp` コマンド `common/shell/ntp/ntp_shell.c` |
| 送信キュー | `common/services/imu/internal/imu_raw_queue.*` |
| MQTT 送信・再接続・status / info | `common/services/imu/imu_raw_mqtt.c`、`imu_raw_status.c`（`include/imu_raw_mqtt.h`、`include/imu_raw_status.h`） |
| 取得スレッド・回復・開始・停止・状態 | `common/services/imu/imu_stream.c`（`include/imu_stream.h`） |
| シェルの `imu` コマンド | `common/shell/imu/imu_shell.c` |
| NINA のソケット | `common/drivers/nina/port/zephyr/nina_socket.c`、`common/drivers/nina/nina_sock.*`（[NINA-W102 のドライバー](../common/drivers/nina/README_ja.md#ソケット)） |

`src/`・`drivers/` は `zephyr/app/usb-console` の下、`common/` はリポジトリのルートの下で、NuttX 版・FreeRTOS 版・ThreadX 版と
同じファイルを使う部分（§9.1）。

FIFO 読み出しと送信は独立している。Wi-Fi・MQTT の切断や送信待ちで FIFO の読み出しを
ブロックしない。スレッドの優先度は、計測（バッチ化）と時刻同期が 9、FIFO の読み出し
ワーカーが 10、MQTT 送信が 11。送信側は、キューの排他（mutex）以外で取得側を待たせない。

PC 側は現状、`host/` の `imu-host` が MQTT クライアント 1 台を直接受け付ける。検証用の受信
（`check`）と校正（§8）のためのツールで、汎用ブローカーでも常時の受信・保存アプリでもない。
使い方は [`host/README_ja.md`](../host/README_ja.md) を参照。

## 3. RAW 取得

### 3.1 取得と解析

1. Zephyr の `sensor_stream()` と RTIO で FIFO watermark ごとにバッファを取得する。
2. `lsm6dso_fifo_buffer_words()` でバッファから FIFO のワードを取り出し、
   `lsm6dso_fifo_next_entry()` で FIFO 順に解釈して、加速度・角速度のサンプル、タイムスタンプ、
   それ以外のタグを区別する。各ワードの 2-bit タグカウンターと、タイムスタンプのワードが持つ
   カウンター値も取り出す。計測側はバッファー全体を、検査を 1 回にして同じように読む
   （`lsm6dso_fifo_check()` のあと、FIFO word ごとに `lsm6dso_fifo_word_entry()`）。
   バッファの先頭のヘッダーとワードの中身の形式を知っているのはドライバーだけで、
   計測側はこれらの関数の結果だけを使う。
3. サンプルに番号を割り当て、最大 384 ワードのバッチに詰める。
4. バッチが満杯になるか、最後の追加から 100 ms 経つと送信キューへ渡す。

加速度と角速度が FIFO に交互に入ることは仮定せず、種類はワードごとのビット列で運ぶ。

### 3.2 サンプル番号・バッチ番号・epoch

- 計測ごとに `session_id` を与え、加速度・角速度それぞれの番号とバッチ連番を 0 から始める。
- 番号は送信可否に関係なく、FIFO から取得した時点で付ける。切断中やキュー満杯で破棄しても
  番号は進むので、PC は受信した番号の飛びから欠落範囲を検出できる。
- FIFO オーバーランなど、**失われた個数が分からない**不連続では `epoch_id` を 1 進める。
  番号はセッション内で一意になるよう進み続けるが、epoch の境界では番号が連続していても
  サンプルは連続していない。

### 3.3 FIFO エラー後の回復

ドライバーは、FIFO オーバーラン、バッファ不足、I²C エラーを検出すると FIFO を止めて
ストリームをエラーで終える。計測スレッドはそれを受けて、集めた分を送り、epoch を進め、
ストリームを開始し直す。次の場合は回復を諦め、エラーで計測を終える。

- センサーの FIFO を停止できなかった。
- 再開してもデータが届かないまま 3 回続けて失敗した。

想定外のタグを含むパケットは、その残りを捨てて epoch を進め、計測を続ける。
回復は、FIFO 処理を意図的に止める試験用コマンドでオーバーランを起こして確認した。
このコマンドは今のファームウェアに無いので、今の実機では再現できない。I²C 障害、回復を
諦める経路、想定外タグは実機で発生させていない。

### 3.4 センサーを読む 3 つの経路

センサーを読む経路は `sensor get`、`sensor stream`、`imu start` の 3 つである。どれも Zephyr のセンサーの API と RTIO を通り、
その下のドライバー（`common/drivers/lsm6dso`）と I2C を共有する。違うのは、API を使う側のスレッドとバッファである。

3 つの図は同じ配置で、横線がセンサーの API と RTIO の境界である。上が API を使う側、下が実装する側で、その経路が使う箱と線だけを
濃く描いている。橙の実線は要求と通知、青の破線はデータの流れで、番号は図の下の手順に対応する。

**`sensor get`（1 回だけ読む）**

![sensor get の経路](./img/sensor-path-get-ja.svg)

1. `console` が 1 回の読み出しを要求する（`sensor_read_async_mempool()`）。
2. `RTIO WQ 0` が、ドライバーと I2C を通してレジスターを読む。
3. 読んだ値は、シェルのプール（`sensor_read_rtio`）から借りたバッファに入る。
4. 読み出しの完了の通知で `sensor_shell_tid` が起きる。
5. `sensor_shell_tid` が物理量に換算し、自分で端末に書き出す。`console` は通らない。

**`sensor stream`（FIFO を読み続けて表示する）**

![sensor stream の経路](img/sensor-path-stream-ja.svg)

1. `console` が連続の読み出しを要求する（`sensor_stream()`）。要求はドライバーが保持し、コマンドはすぐ戻る。
2. FIFO がしきい値に達すると INT1 の割り込みが入る。割り込みハンドラーは `sysworkq` に処理を渡すだけである。
3. `sysworkq` が、読み出しの処理を `imu_fifo_worker` に渡す。
4. `imu_fifo_worker` が、FIFO を I2C（DMA）で読む。
5. データは、シェルのプールから借りたバッファに直接入る。
6. 完了の通知で `sensor_shell_tid` が起きる。
7. `sensor_shell_tid` が換算し、1 回分の平均を自分で端末に書き出す。

2〜7 を繰り返す。

**`imu start`（FIFO を読み続けて MQTT で送る）**

![imu start の経路](img/sensor-path-imu-ja.svg)

1. `console` が `imu_stream_tid` に開始を通知する（`k_sem_give(&start_request)`）。
2. `imu_stream_tid` が連続の読み出しを要求する（`sensor_stream()`）。
3. FIFO がしきい値に達すると INT1 の割り込みが入り、`sysworkq` に処理が渡る。
4. `sysworkq` が、読み出しの処理を `imu_fifo_worker` に渡す。
5. `imu_fifo_worker` が、FIFO を I2C（DMA）で読む。
6. データは、計測のプール（`imu_rtio`）から借りたバッファに直接入る。
7. 完了の通知で `imu_stream_tid` が起きる。生の値のままバッチにまとめ、時刻を付ける。
8. バッチは送信待ちのキュー（バッチ 8 個分）に入る。
9. `imu_raw_mqtt_tid` がキューから取り出して MQTT で送る。

3〜9 を繰り返す。

| | `sensor get` | `sensor stream` | `imu start` |
|---|---|---|---|
| 要求するスレッド | `console` | `console` | `imu_stream_tid` |
| センサーから読むスレッド | `RTIO WQ 0` | `sysworkq` → `imu_fifo_worker` | 同じ |
| 読むもの | レジスター | FIFO | 同じ |
| バッファ | シェルのプール 4 kB（64 バイト × 64 個） | 同じ | 計測のプール 8 kB（64 バイト × 128 個） |
| 通知を受けるスレッド | `sensor_shell_tid` | `sensor_shell_tid` | `imu_stream_tid` |
| 受けたあとの処理 | 換算して表示 | 換算し、平均を表示 | バッチ化し、MQTT で送る |

- プールは API を使う側が持つ。ドライバーは自分のバッファを持たず、読み出しのたびに使う側のプールから借りて、読んだデータを入れて返す。
- 1 回の読み出しは、プールから取れるだけ大きく、最大で FIFO 全体（FIFO word 512 個、約 3.6 kB）の分まで借りる。シェルのプールには 1 回分しか入らない。
  通知を受けるスレッド（`sensor_shell_tid` は優先度 0、`imu_stream_tid` は 9）が `imu_fifo_worker`（10）より優先度が高いので、
  受けた側が処理を終えてバッファを返してから、次の読み出しが始まる。
- FIFO はチップに 1 つなので、`sensor stream` と `imu start` は同時には使えない。先に始めたほうが使い、あとのほうは断られる。

## 4. 通信と切断時の動作

### 4.1 方針

- MQTT 3.1.1、RAW データは QoS 0、retain なし。
- 1 PUBLISH のペイロードに、自己完結する 1 バッチを入れる。
- 送信キューは 8 バッチ（約 0.23 秒分）の固定長で、FIFO 処理からの投入は待たない。満杯時は新着バッチを
  破棄し、破棄したバッチ数と加速度・角速度のサンプル数を数える。
- 未接続の間は、キューの中身と新着バッチを破棄する。送信に失敗したバッチは再送しない。
- 切断後は 1 秒間隔で再接続を試み、再接続したら info と status を再通知して新着バッチから
  送る。切断前後で `session_id` は変えず、番号は進め続ける。

QoS 0 なので、ボードが送信済みと数えたバッチが届かないことがある（切れかけの接続に
書き込まれた分）。実機の切断試験では 1〜19 バッチの差が出た。PC は連番の飛びで検出できるが、
次のバッチを受信できなければ末尾の欠落範囲は確定できない。

AP が消えた直後は、送信が最大約 9 秒ブロックしてから切断として認識された。その間は
「接続中のキュー満杯」として破棄される。取得には影響しない。

### 4.2 送信先と開始時の動作

送信先は KV の `imu.host`・`imu.port`（既定はデフォルトゲートウェイの 1883 番）。`imu.host` が
ない場合、接続を試みるたびにデフォルトゲートウェイを引き直すので、Wi-Fi に繋がる前でも
計測を開始でき、別の AP に移ればその AP の PC へ接続する。

`imu start` は最初の接続を最大 3 秒待ってから取得を始める。待っても繋がらなければ取得だけ
始め、繋がるまでのバッチは破棄して数える。接続ではブローカーの CONNACK を最大 5 秒待ち、何回に
分かれて届いても読み終えるまで読む。

`imu start` が設定をしている間に（もう一方のシェル、USB のコンソールか Telnet から）`imu stop` が
来たら、その開始を取り消す（「Stopped while starting」）。3 秒の待ちの間に来たら、センサーの FIFO を
始めずに計測を終える。

### 4.3 状態遷移

| 状態 | IMU 取得 | RAW の扱い |
|---|---|---|
| 未計測 | 停止 | 送信しない |
| 計測中・MQTT 接続済み | 継続 | キューから送信。満杯時は新着を破棄して記録 |
| 計測中・未接続 | 継続 | 未送信・新着データを破棄して記録 |
| 再接続 | 継続 | info / status を再通知し、新着データを送信 |
| FIFO エラー | 自動で再開 | epoch を進める（個数不明の欠落） |
| 計測停止 | 停止 | 残りを送り、`stopped` の status を送信 |

## 5. MQTT トピック

`<device_id>` は英数字・`-`・`_` のみの識別子で、KV の `imu.device`（既定 `rp2040`）で決まる。

| トピック | 方向 | ペイロード | QoS / retain | 状態 |
|---|---|---|---|---|
| `imu/<device_id>/raw` | ボード → PC | §6 のバイナリ | QoS 0、なし | 実装済み |
| `imu/<device_id>/info` | ボード → PC | 計測設定の JSON | QoS 1、あり | 実装済み |
| `imu/<device_id>/status` | ボード → PC | 状態・カウンターの JSON | QoS 0、なし | 実装済み |

### 5.1 info

計測開始時、再接続時と、エポックが変わるたび（FIFO エラーからの再開、未知の FIFO word）に送る。
retain の info はいつもバッチと同じエポックを持つ。QoS 1 だが、PUBACK が来なくても再送は
しない（次の再接続か変更時に送り直す）。

| 項目 | 意味 |
|---|---|
| `v` | この JSON の形式のバージョン（1） |
| `session`、`epoch`、`device` | セッション ID（32 桁 hex）、epoch、デバイス ID |
| `sensor`、`payload`、`payload_version`、`raw`、`axes` | `LSM6DSO`、`IMU1`、`2`、`int16le`、`xyz` |
| `accel_odr_hz`、`gyro_odr_hz` | 設定 ODR（実測値ではない） |
| `accel_ug_per_lsb`、`gyro_udps_per_lsb` | 感度。レンジは `app.overlay` で加速度 ±8 g、角速度 ±2000 dps にしており、値は 244 と 70000 |
| `fifo_watermark`、`timestamp_decimation` | FIFO の設定 |
| `time`、`tick_hz_nominal`、`freq_fine` | tick の種別（`sensor_tick`）、公称 40000 Hz、センサーの周波数補正値 |

`freq_fine` から求まる tick の速さは目安であり、実測値とは一致しない（§7.2）。

### 5.2 status

接続・再接続時、状態の変化時、および 1 秒周期で送る。切断中の分は保持せず、再接続後に
累積値が届く。

| 項目 | 意味 |
|---|---|
| `state` | `idle` / `measuring` / `stopped` |
| `accel`、`gyro`、`next_batch`、`timestamp_words` | 取得した数と次のバッチ番号（送信可否と無関係） |
| `fifo_overruns`、`i2c_errors`、`raw_error`、`error` | 取得側のエラー |
| `dropped_batches`、`dropped_accel`、`dropped_gyro` | 送信側で破棄した数 |
| `published`、`connects`、`failures`、`queue_high` | 送信数（到達数ではない）、接続回数、失敗数、キュー最大使用量 |
| `tick`、`tick_mono_us`、`tick_window_us` | センサーの tick とボードの時計を同時に読んだ対応点（§7.2） |
| `unix_us`、`unix_estimate_us`、`sync_delay_us` | その時点の PC 時刻の推定（寄せた値・生の値）と、根拠にした NTP の往復時間 |
| `sync` | `ntp` / `unsynchronized` |

## 6. RAW ペイロード（バージョン 2）

### 6.1 共通規則

- 複数バイトの整数と RAW 値は little-endian。RAW のみ符号付き 2 の補数 `int16`。
- センサーごとの RAW の並びは FIFO から取得した順序とする。
- 1 ワードは X、Y、Z の 3 軸、計 6 バイト。種類は別のビット列に置く。
- 1 PUBLISH はヘッダー、種類ビット列、RAW すべてを含む。PUBLISH 境界をまたがない。

### 6.2 ヘッダー（96 バイト）

オフセット 0〜79 はバージョン 1 と同じ配置で、80 以降がバージョン 2 の追加である。

| オフセット | 型 | 項目 | 意味 |
|---:|---|---|---|
| 0 | bytes[4] | magic | ASCII `IMU1` |
| 4 | u8 | version | `2` |
| 5 | u8 | flags | 下表 |
| 6 | u16 | header_len | `96` |
| 8 | bytes[16] | session_id | 1 計測を識別する 128-bit 値 |
| 24 | u64 | batch_seq | バッチ連番。セッション内で 0 から |
| 32 | u64 | accel_first_index | このバッチ内の最初の加速度番号 |
| 40 | u64 | gyro_first_index | このバッチ内の最初の角速度番号 |
| 48 | u64 | accel_first_tick | 最初の加速度のセンサー時刻（64-bit に拡張した tick） |
| 56 | u64 | gyro_first_tick | 最初の角速度のセンサー時刻 |
| 64 | u16 | word_count | 1〜384 |
| 66 | u16 | bitmap_len | `ceil(word_count / 8)` |
| 68 | u32 | epoch_id | 個数不明の欠落ごとに 1 進む |
| 72 | u32 | time_map_id | 未使用（常に 0） |
| 76 | u32 | reserved | `0` |
| 80 | u64 | accel_first_unix_us | 最初の加速度の PC 時刻（1970 年からの µs） |
| 88 | u64 | gyro_first_unix_us | 最初の角速度の PC 時刻 |

| flags | 意味 |
|---|---|
| bit 0 | `accel_first_tick` が有効 |
| bit 1 | `gyro_first_tick` が有効 |
| bit 2 | `accel_first_unix_us` が有効（bit 0 が必要） |
| bit 3 | `gyro_first_unix_us` が有効（bit 1 が必要） |
| その他 | 0 |

このバッチに存在しない種類の `first_index` は `UINT64_MAX`。無効な tick・PC 時刻は 0 で、
値ではなくフラグで有効性を判定する。

### 6.3 種類ビット列と RAW

ヘッダーに続く `bitmap_len` バイトのビット `i % 8` はワード `i` の種類を示し、
`0` が角速度、`1` が加速度。使用しない最終バイトの上位ビットは 0。続く
`word_count × 6` バイトに各ワードの `x, y, z` を順に格納する。

受信側は magic、version、長さ、予約領域、フラグ、bitmap の未使用 bit と、
`payload_len == 96 + bitmap_len + 6 × word_count` を検査し、範囲外や未対応 version を
誤解釈せず拒否する。`host/imu_host/packet.py` がこの検査を行う。

384 ワードのバッチは 48 バイトのビット列と 2,304 バイトの RAW を持ち、ヘッダーを含め
**2,448 バイト**。加速度と角速度がともに 6667 Hz のとき約 28.7 ms 分で、毎秒約 35 バッチ、
ペイロード量は約 0.68 Mbit/s になる。

### 6.4 受信側での時刻の扱い

- バッチの先頭サンプルの時刻は、有効フラグが立っていれば `*_first_unix_us` をそのまま使う。
- バッチ内の 2 番目以降は、次のバッチの先頭時刻との間をサンプル番号で等分する。
- PC 時刻が無効なバッチも tick は持つので、前後の有効なバッチや status の対応点から補える。
- tick の速さを固定値として扱わない。センサーの発振器は公称値から 0.55% ずれており、
  30 分の間にも約 70 ppm 変動した。

### 6.5 セッション識別

`session_id` は `imu start` のたびに自動で割り当てる。先頭 8 バイトがチップ固有の ID、続く
4 バイトが KV に保存した通し番号（big-endian）、残りは 0 である。通し番号は開始前に保存する
ので、再起動や電源断をまたいでも同じ ID は使われない。KV の領域を消去すると通し番号は
1 に戻る。通し番号を 1 から始めるのは `imu.session` が無いときだけで、読めない値や 4 バイトでない
値では `imu start` を断り（「Cannot assign a session ID」。長さの違いは -22）、値はユーザーが
確かめたり消したりできるように残す。

## 7. 時刻

### 7.1 3 つの時計

1. **センサーの tick**：LSM6DSO 内部のタイムスタンプカウンター。公称 25 µs。
2. **ボードの時計**：RP2040 の 1 MHz ハードウェアタイマー。補正で書き換えない。
3. **PC 時刻**：PC の実時間（Unix 時刻）。chrony が提供する。

ボードの時計に Zephyr のカーネル時計（`k_uptime`、`k_cycle`）は使わない。カーネル時計は
SysTick で動いており、アイドル時は正確だが、6667 Hz 送信中は約 480 ppm 遅れた
（122 秒で −59 ms）。原因は調べていない。`imu status` の `elapsed_ms` はボードの時計に
よる値だが、`kernel uptime` や status の `uptime_ms` はカーネル時計なので、送信中は
同程度ずれ得る。

### 7.2 センサーの tick とボードの時計

**サンプルへの tick の対応付け。** センサーは同じ瞬間のワードに同じ 2-bit のタグカウンターを
付け、カウンターは瞬間ごとに 1 進む。タイムスタンプのワードは、同じカウンターを持つ直後の
サンプル群の時刻を表す。これは decimation 8 の実機で観測した規則で、実行時にも検査して
逸脱を数える。タイムスタンプ直後のサンプルにはその値を使い、それ以降は直近 2 つの
タイムスタンプの間隔から求めた 1 瞬間あたりの tick 数で進める。間隔が整数 tick で
割り切れない、カウンターが飛んだ、などの場合は tick を無効にする。32-bit のカウンターは
約 30 時間で一周するので 64-bit に拡張する。

1 つのタイムスタンプだけでは、古い値や壊れた値と区別できない。そこで tick は、根拠にした
タイムスタンプが次のタイムスタンプと整合した時点で有効とする（バッチを送る時点で判定する
ので、バッチの先頭サンプルの tick も通常は有効になる）。タイムスタンプが一周でもないのに
巻き戻った場合は、カウンターの再始動として扱い、それ以前に求めた tick は使わない。

6667 Hz・decimation 8 では、タイムスタンプの間隔は常に 48 tick・8 サンプルで、
1 サンプルは 6 tick だった。

**tick とボードの時計の対応付け。** 計測中は 1 秒ごとに、センサーのタイムスタンプレジスタを
I²C で読み、その前後でボードの時計を読む（読み取りは 0.1〜0.4 ms）。この対応点を直近
16 個保持し、最も古い点と新しい点から tick の速さを実測して、tick をボードの時計に変換する。

- 実測した速さは毎秒約 40219 tick（1 tick 24.864 µs）で、公称より 0.55% 速く、
  `freq_fine` から計算した値とも 0.05% 違った。
- 速さを実測できるまで（計測開始から約 1 秒）は、前回の計測の実測値、それもなければ
  `freq_fine` から求めた値を使う。
- 変換結果が直前の結果より前になる場合は、直前の値の直後に留める（逆行させない）。
- 読み取った値は FIFO のタイムスタンプと照合し、それより前、または 2 秒以上先の値は
  対応点にしない。前の対応点とつながらない値（1 tick が 23〜27 µs の範囲に収まらない）が
  来たら、そこから取り直す。対応点から大きく離れた tick（5 秒以上先、20 秒以上前）は
  変換しない。1 つの異常値で、逆行を防ぐ仕組みが以後の時刻を抑え込まないようにするためである。

書き込み直後の最初の計測では、レジスタの最初の読み取りが古い値を返すことがあった
（再起動だけでは起きなかった。原因は調べていない）。上の照合はこれを捨てる。

tick が、センサーが実際にサンプリングした瞬間とどう対応するか（センサー内部の遅れ）は
測定していない。

### 7.3 ボードの時計と PC 時刻

ボードは NTP 形式で PC に問い合わせる。問い合わせ先は既定でデフォルトゲートウェイ
（AP になっている PC）で、`CONFIG_NINA_NTP_SERVER` で固定のサーバーも指定できる。
PC には chrony を導入し、AP 側のサブネットからの
問い合わせを許可する（`allow 10.42.0.0/24`、`local stratum 10`）。

- 2 秒ごと（`CONFIG_NINA_NTP_INTERVAL_MS`）に問い合わせ、応答は 1 ms 間隔で確認する。応答として
  受け取るのは、サーバーのアドレスとポートから来て、要求の送信時刻を持つデータグラムだけ。
- 直近 8 回のうち往復が最短の応答を、ずれの推定に使う。往復の非対称による誤差は
  往復時間の半分が上限なので、短い応答ほど確かである。
- ドリフトは、8 回ごとの最短応答どうしの変化から求める。
- 60 秒応答がなければ、推定を無効とする。Wi-Fi の再接続時は推定を取り直す。送ったときの接続が切れたあとに届いた応答は使わない。

**逆行しない時計。** 推定は、使う応答が入れ替わるたびに前後へ数 ms 飛ぶ。バッチに付ける
時刻やボード内で使う時刻は、推定をそのまま使わず、最大 ±500 ppm の速さで寄せた時計から
求める。この時計は連続で、必ず増える。差が 0.5 秒以上あるとき（初回、PC の時計が飛んだ
とき）だけ即時に合わせる。カーネルの実時間時計（`date`）は前にしか動かさない。

**確認できた精度。** USB でボードに 1 バイト送り、ボードが即座に返す推定時刻を、PC の
送信時刻と受信時刻で挟む照合を行った（照合用のコマンドは今のファームウェアに無い）。30 分・30712 回の照合で範囲外は
0 回、推定時刻は送信時刻の 0.15〜0.57 ms 後、受信時刻の 1.4〜2.3 ms 前に最も近づいた。
誤差が試験中一定だったとすれば、−2.3〜+0.6 ms の範囲にあったことになる。Wi-Fi とは
別の経路での確認であり、往復の非対称による偏りも含む上限である。

NTP の往復時間は、送信中で中央値 約 7 ms、推定に使われた応答は 4〜6 ms だった。

**採用しなかった方式。** MQTT 経由の同期要求・応答は、実験した結果、送信中の往復が
中央値 約 30 ms で数百 ms の裾があり、受信確認を細かくすると CPU 負荷が 84% まで上がった。

### 7.4 同期が取れていないとき

同期前や、60 秒以上 NTP の応答がない間は、バッチの PC 時刻を無効（フラグなし）にする。
取得と tick の付与は続く。chrony を約 90 秒止めた試験では、約 30 秒分のバッチが無効になり、
再開後は最大 2 ms 程度の補正を寄せて適用し、時刻は逆行しなかった。AP を約 86 秒落とした
試験でも、復帰後の時刻は切断前より前に戻らず、前後の整合は 1.4 ms 以内だった。

## 8. 校正と物理量への変換

MQTT で送るのは RAW のままで、校正は掛けない。校正値は PC 側で求め、PC 側で RAW に掛けるか、
ボードに書き込んで `sensor get` / `sensor stream` の出力に適用する。使い方は
[`host/README_ja.md`](../host/README_ja.md) を参照。

### 8.1 校正値の算出

- 方法は多姿勢法（Tedaldi らの方法）で、[imu_tk](https://bitbucket.org/alberto_pretto/imu_tk/) を
  Docker で実行する。基準器は使わない。静止時の加速度の大きさが重力に等しいこと、姿勢の間の
  回転が角速度の積分に等しいことから、加速度と角速度それぞれのスケール、軸のずれ、バイアスを
  求める。
- 記録は本番と同じ 6667 Hz で取り、間引かずに渡す。imu_tk の「各静止区間から使うサンプル数」と
  「静止判定の窓」はサンプル数で指定するため、どちらも約 1 秒（6667）にする。角速度の最適化の
  初期スケールは info の感度から決める。これらはイメージのビルド引数で、
  [owhinata/ubuntu-imu_tk](https://github.com/owhinata/ubuntu-imu_tk) のコミットを固定して
  ビルドする。
- 入力は LSB のまま、時刻はセンサーの tick から作る。tick の速さは公称値から約 0.5% ずれて
  おり、公称値を使うとその分が角速度のスケールの誤差になる。そのため status の対応点（tick と
  ボードの時計）から実測する。NTP の同期は要らない。
- 欠落、epoch の変化、飽和のある記録は使わない。姿勢の間の欠落は積分を壊すためである。
- **姿勢を変えるときの回転が 3 軸に行き渡っている必要がある。** 重力と同じ軸まわりの回転は、
  加速度から見て姿勢が変わらず、情報にならない。そこで、各軸の回転に sin（その軸と重力の
  なす角）を掛けて積算した値を表示し、500 度に満たない軸があれば警告する
  （目安は各軸 1000 度以上）。この 2 つの値は、手元の記録から決めた暫定値である。

### 8.2 ボードでの変換

RAW から物理量への変換は、校正の有無にかかわらず 1 つの関数で行う
（`common/drivers/lsm6dso/lsm6dso_cal.c`）。FIFO のデコーダーと単発読み出しの両方がこれを使う。

```text
out = M · (raw − bias)
```

| 値 | 表現 |
|---|---|
| `M`（3×3） | スケールと軸のずれをまとめた行列。出力の単位あたり 14 ビットの小数を付けた int32 |
| `bias` | LSB に 8 ビットの小数を付けた int32 |
| 途中の和 | int64 |
| `out` | Q31（shift 9）。1 単位は 2⁻²² m/s² または rad/s |

浮動小数点は使わない。係数の整数化は PC 側で行う。丸めによる誤差は 1 LSB の 0.2% 以下で、
センサーのノイズ（6667 Hz で加速度 約 5 mg、角速度 約 1.7 dps の RMS）より十分小さい。
校正値がないときは、公称感度を対角に置いた行列とバイアス 0 で同じ関数を通す。

### 8.3 校正値の保存と選択

校正値は KV に、センサーと感度ごとのキーで置く。

```text
imu.cal.accel.<µg/LSB>      imu.cal.gyro.<µdps/LSB>
```

- 値は 56 バイト（形式のバージョン、種類、感度、係数 9 個、バイアス 3 個。`common/services/imu/include/imu_cal.h`）。
- ドライバーは KV を直接読まない。アプリが「感度から校正値を引く関数」を登録し、ドライバーは
  登録時、読み直しの要求時、レンジの設定時にそれを呼ぶ。
- **現在の感度のキーがなければ適用しない。** スケールはレンジごとに個体差があり、別のレンジの
  校正値を換算して使うと、校正済みに見えて精度が保証されないためである。レンジごとに校正して
  書き込めば、キーが増えるだけで切り替わる。
- ODR では区別しない。校正は 6667 Hz で行うが、同じ姿勢で 104・833・6667 Hz を比べた差は
  1 mg 以内だった（1 回の確認）。
- FIFO のバッファには読み出し時点の係数を入れる。デコーダーはバッファだけで変換できる。

### 8.4 書き込みの経路

既存の `kv sethex` を使う。Telnet と USB コンソールのどちらでも同じコマンドで、PC 側の
`imu-host write` は経路だけを切り替える。書き込み用の実装はボード側に足していない。

KV のイメージを作って BOOTSEL で書く方法は採らなかった。KV は Wi-Fi の設定などと同じ領域に
あり、イメージで置き換えると他の値が消える。領域を分けるには保存の仕組み（settings は保存先が
1 つ）と、PC 側での NVS のイメージ生成が要る。校正値だけ別の形式・別の API にする案も、
保守の対象が増えるので採らなかった。

### 8.5 角速度のバイアスの追従

角速度のバイアスは、1 回の計測の中ではほとんど動かないが、計測の間や電源の入れ直しで動く。

| 観測 | 変化 |
|---|---|
| 約 6 分の記録の中（4 区間の平均の差） | 0.25 LSB（0.02 dps）以内 |
| 約 40 分あけた 2 回の記録の間 | 最大 1.0 LSB（0.07 dps） |
| 電源を入れ直した直後と数時間前 | 最大 1.0 LSB |
| 同じ姿勢での 104 Hz と 6667 Hz | 0.3〜0.6 LSB |
| 重力の向きとの相関 | 1 g あたり 0.1 LSB 以下 |

そこで、校正値のバイアスを固定で使わず、静止している間のデータから取り直す
（`common/drivers/lsm6dso/lsm6dso_cal.c` の `lsm6dso_zero_*()`）。変換 `M · (raw − bias)` の `bias` だけを差し替え、`M` は
校正値のままとする。

- サンプルを 1/8 秒ごとに区切り、8 区切り連続で角速度の平均（0.3 dps 以内）と加速度の平均
  （2 mg 以内）が揃っていれば静止とみなす。1 サンプルごとの値で判定しないのは、6667 Hz では
  1 サンプルのノイズ（約 1.7 dps）が有用なしきい値より大きいためである。バイアスの推定を
  狂わせるのは窓の中の正味の回転であり、それは区切りの平均に現れる。
- 静止した窓の平均を、最初の 20 回は単純平均、その後は 1/20 の指数平滑で取り込む。
- 重力と同じ軸まわりの回転は加速度を変えないので、ゆっくりした一定の回転はバイアスと
  区別できない。保存してあるバイアスから 1 dps（校正値がなければ 0 から 5 dps）以上離れた
  窓を採用しないことで、影響を限る。
- **センサーを自動で動かすことはしない。** 追従するのは、FIFO のストリームが動いている間
  （`imu start` の計測中、`sensor stream`）だけである。それ以外は、`imu cal zero` を実行した
  ときに、加速度・角速度とも今の ODR によらず 104 Hz で最長 3 秒動かして 1 回取り直し、
  終わったらもとの ODR に戻す。
- 値は RAM にだけ持つ。再起動、KV の読み直し、レンジの変更で、保存してあるバイアスに戻る。
- MQTT の RAW には反映しない。PC 側で RAW に校正を掛ける場合のバイアスは、PC 側で静止区間から
  求める。`host/ImuStudio` は、ボードと同じ方法で追従する。

手元の 2 つの記録（各約 6 分）をこの処理に流すと、姿勢を変えている間には更新されず、
置いてから 1〜2 秒で更新が再開した。最終値は、静止区間の平均と 0.3 LSB（0.02 dps）以内で
一致した。実機では、計測中に 1 秒ごとに更新され、`cpu_active` の増加は 0.3〜0.6 ポイント
だった。`imu cal zero` は約 1.4 秒で終わった。

### 8.6 確認した範囲と制約

- 合成データ（既知の校正値、約 4 分、40 姿勢）で、スケールを 0.03% 以内、バイアスを 0.3 LSB
  以内で復元した。
- 実機で 2 回記録した。3 軸の回転が揃った記録の校正値は、もう一方の記録でも誤差を下げた
  （静止時の加速度の誤差 RMS 0.8 mg、姿勢間の重力の向きの予測誤差 0.20 度。公称感度では
  0.29 度）。回転が偏った記録の校正値は、角速度の 1 軸のスケールが公称値から 7.9% ずれ、
  もう一方の記録では公称感度より悪くなった（2.25 度）。
- 加速度の校正値は 2 回でよく一致した（スケールの差 0.06% 以内、バイアスの差 0.3 LSB 以内）。
  角速度は、3 軸が揃った記録が 1 つだけで、再現性は未確認である。
- ボードの出力は、同じ姿勢の校正なしの出力を PC で校正した値と、加速度で 0.2 mg、角速度で
  7×10⁻⁵ rad/s 以内で一致した。
- **校正値は校正時の状態のものである。** 約 2 時間半後（電源を入れ直したあと）には、静止時の
  加速度の大きさが重力値より 2〜3 mg 小さく、角速度に約 0.1 dps のバイアスが残っていた。
  角速度のバイアスは §8.5 の追従で取り直す。加速度には同様の仕組みはない。
  RAW に温度は含まれておらず、温度による補正はしていない。

## 9. 共有ソースと各 OS

4 つの OS のファームウェアで、§1〜§8 の設計（取得、番号付け、ペイロード、トピック、切断時の動作、時刻の付与、校正）はそのまま同じである。
この章は、共有するソース（`common/`）の構成（§9.1）と、OS が違うことによる設計上の違い（§9.2〜§9.5）を記す。各 OS のファームウェアが
書くもの（OS との境界）の一覧は [`design/os-boundary-ja.md`](os-boundary-ja.md) にある。各 OS で確かめた範囲は §1 の「確認した範囲」にまとめる。

### 9.1 共有ソース（`common/`）の構成

4 つの OS のファームウェアは、OS に依存しない処理と Zephyr の API で書いたドライバー・サービスを、リポジトリの `common/` の 1 本の
ファイルで共有する。Zephyr 版はそれを Zephyr 本体の上でビルドし、NuttX 版・FreeRTOS 版・ThreadX 版は Zephyr の API を
Zephyr の名前のまま提供する互換層の上でビルドする。ホストテスト（`common/tests/run.sh`）は 4 つの OS のファームウェアの
ホストテストが実行する（Zephyr 版と NuttX 版のスクリプトは最初に、FreeRTOS 版と ThreadX 版はテスト `common` として）。

| 場所 | 中身 | 使うファームウェア |
|---|---|---|
| `common/app/` | アプリの起動（`app_main.c`、`app_init.c`、`app_main.h`） | 4 つとも（`app_init.c` は NuttX 版・FreeRTOS 版・ThreadX 版） |
| `common/services/imu/` | IMU の取得サービス（`imu_stream.c`。API は `include/imu_stream.h` で、`imu_stream_start()`・`imu_stream_stop()`・`imu_stream_is_running()` と、カウンターのコピーを取る `imu_stream_status_get()`）、時刻の対応付け（`imu_raw_time.c`）、校正（`imu_cal.c`・`imu_cal_codec.c`・`include/imu_cal.h`）、MQTT の送信（`imu_raw_mqtt.c`・`imu_raw_status.c`・`include/imu_raw_mqtt.h`・`include/imu_raw_status.h`）と送信の代わりの `imu_raw_mqtt_null.c`。`internal/` にバッチ・ペイロード・キュー・tick の時計と、このポートの最小の MQTT クライアント（`mqtt_min.[ch]`・`mqtt_min_sock.c`）。それとビルドの定義（`port/nuttx/`・`port/pico_sdk/`・`port/zephyr/`） | 4 つとも（MQTT のクライアント `mqtt_min*` は NuttX 版・FreeRTOS 版・ThreadX 版。Zephyr 版は Zephyr の MQTT ライブラリー。代わりのファイルはそのモジュールを持たないビルドだけ） |
| `common/services/kv/` | KV のストア（Zephyr の settings の上の `kv_store.c`。API は `include/kv_store.h` で、`kv_store_key_allowed()`・`kv_store_wipe()` も。`kv_store_wipe()` は Zephyr 版が `port/zephyr/kv_store_wipe.c`、互換層の settings の上のビルドが `port/generic/kv_store_wipe.c`）と、そのビルドの定義（`port/nuttx/`・`port/pico_sdk/`・`port/zephyr/`） | 4 つとも |
| `common/services/time_sync/` | 時刻同期（`time_sync.c`。API は `include/time_sync.h` で、状態のコピーを取る `time_sync_status_get()` も。推定は `internal/time_offset.[ch]`、代わりの `time_sync_null.c`）と、そのビルドの定義（`port/nuttx/`・`port/pico_sdk/`・`port/zephyr/`） | 4 つとも（代わりのファイルはそのモジュールを持たないビルドだけ） |
| `common/services/wifi_profile/` | Wi-Fi のプロファイルと自動再接続（`wifi_profile.c`、`include/wifi_profile.h`。OS ごとの `wifi_profile_os.h` は `port/zephyr/`・`port/nuttx/`・`port/generic/`）と、そのビルドの定義（`port/nuttx/`・`port/pico_sdk/`・`port/zephyr/`） | 4 つとも |
| `common/drivers/lsm6dso/` | LSM6DSO のドライバー。直下に OS を持たないコア（`lsm6dso.c`・`lsm6dso_stream.c`・`lsm6dso_cal.c`・`lsm6dso_fifo.c`。ヘッダーは `include/`・`internal/`、境界 `lsm6dso_os.h`・`lsm6dso_stream_req.h` は `port/`）、`port/zephyr/` に FIFO のストリームの RTIO 側を含む Zephyr 向けのグルーコード（コアを Zephyr の API につなぐ部分。Zephyr 版では Zephyr のモジュール。拡張 API の `<zephyr/drivers/sensor/lsm6dso.h>` は `include/lsm6dso.h`）、`port/nuttx/` に NuttX 版の、`port/pico_sdk/` に Pico SDK の上のビルド（FreeRTOS 版・ThreadX 版）のデバイス | 4 つとも |
| `common/shell/sensor/` | sensor シェル `sensor_shell.c`。OS ごとの `sensor_shell_os.h`（`port/nuttx/`・`port/generic/`）を除き、Zephyr 版のパッチを当てたツリーのファイル（パッチ 0006 と 0021、下）。コマンドのビルドの定義（`port/nuttx/`・`port/pico_sdk/`）も | 4 つとも |
| `common/drivers/nina/` | NINA のコア（SPI の転送層、ソケット、名前解決、Wi-Fi の操作 `nina_wifi.[ch]`、ソケットの待ち `nina_wait.[ch]`、宣言 `nina_proto.h`）と esptool の中継 `nina_passthrough.[ch]`（境界 `nina_passthrough_bus.h`・`nina_passthrough_os.h`）。OS の定義を持たない | 4 つとも |
| `common/drivers/nina/port/zephyr/`、`nuttx/`、`pico_sdk/`、`freertos/`、`threadx/` | コアの Zephyr の API 向けのグルーコード（Wi-Fi 管理とインターフェース、カーネルの機能、ソケットのオフロード、devicetree binding とオプション。Zephyr 版では Zephyr のモジュール）、NuttX の API 向けのグルーコード（`wlan0` と wapi、アプリが使う Zephyr の Wi-Fi 管理、カーネルの機能、usrsock）、Pico SDK 向けのグルーコード（SPI・DMA・線、中継のモジュール側）、FreeRTOS と ThreadX 向けのグルーコード（カーネルの機能 `nina_os.c`: ロック、要求、sleep、時計、READY と IRQ の線のエッジ割り込みでの待ち。DMA の完了の待ち `nina_bus_dma_os_impl.h`）。`zephyr/`・`nuttx/`・`pico_sdk/` に中継のホスト側 `nina_passthrough_os.c`（Zephyr の CDC ACM、cdcacm、TinyUSB） | `zephyr/` は Zephyr 版と FreeRTOS 版・ThreadX 版（Wi-Fi とソケットのグルーコードを互換層の上で）、`nuttx/` は NuttX 版、`pico_sdk/` は FreeRTOS 版と ThreadX 版、`freertos/` は FreeRTOS 版、`threadx/` は ThreadX 版 |
| `common/drivers/i2c_dw/` | I2C のコア（I2C0 と I2C1。ファイル名は Zephyr のものに合わせる: 直下に `i2c_dw.c`、`internal/` に `i2c_dw.h`・`i2c_dw_registers.h`・`i2c_dw_rp2040.h`・`i2c_dw_rp2040_dma_priv.h`（DMA 読み出しとそのコマンド語））、`i2c_dma` の関数の宣言 `include/i2c_dw_rp2040_dma.h`、`port/` に境界 `i2c_dw_os.h`・`i2c_dw_dma_os.h`、`port/nuttx/`・`port/pico_sdk/`・`port/freertos/`・`port/threadx/` にコアのグルーコード | NuttX 版・FreeRTOS 版・ThreadX 版（Zephyr 版はパッチ 0003 の同じドライバー。下） |
| `common/drivers/stmemsc/` | ST のドライバーと Zephyr の I2C の API をつなぐグルーコード | NuttX 版・FreeRTOS 版・ThreadX 版 |
| `common/compat/` | 互換層の OS に依存しない部分と、Zephyr のライブラリーのコピー（KV の NVS と settings、Wi-Fi の資格情報、getopt など）。Zephyr のシェルのコマンド処理の再現（`shell_cmd/`: `zshell.c`・`subcmd.c`）とシェルのエンジン（`shell_engine/`）も。コマンドはエンジンの `help` のほかに登録しない | NuttX 版・FreeRTOS 版・ThreadX 版（シェルのエンジンは FreeRTOS 版・ThreadX 版） |
| `common/shell/`、`common/compat/log/` | `LOG_*` と RAM ログのリング。シェルのコマンドはコマンドごとのディレクトリーで、OS ごとのビルドの定義はその `port/<OS>/`（`dmesg`、`i2c`、`i2c_dma`、`imu`、`kernel`: 汎用のコマンド、`version`・`free`・`ps` と `ps_interval.h`、NuttX 版の `bootsel`・`irqstack`、`kv`、`net`: `ifconfig`、`nina`、`ntp`、`sensor`、`wifi` と `wifi cred`、`zperf`） | NuttX 版・FreeRTOS 版・ThreadX 版（`i2c_dma`・`dmesg`・`imu`・`kv`・`ntp`・RAM ログのリングは 4 つとも、`nina` は Zephyr 版・FreeRTOS 版・ThreadX 版、`kernel`・`net`・`zperf` は FreeRTOS 版・ThreadX 版、`wifi` は NuttX 版（`wifi cred` だけ）・FreeRTOS 版・ThreadX 版） |
| `common/chip/rp2040/` | どの OS も持たない RP2040 のコード（TIMER の読み出し、watchdog での再起動、KV の領域の flash の境界） | 4 つとも（flash の境界は NuttX 版・FreeRTOS 版・ThreadX 版） |
| `common/app/port/pico_sdk/` | Pico SDK の上のアプリの部分（起動の共有の段階、コマンドの表、ビルド） | FreeRTOS 版・ThreadX 版 |
| `common/compat/port/pico_sdk/` | 互換層の Pico SDK の上の部分と、そこにある OS の土台（アイドルの区間、異常停止、割り込み用スタック） | FreeRTOS 版・ThreadX 版 |
| `common/app/port/zephyr/`、`common/chip/rp2040/port/zephyr/`、`common/services/{kv,imu,time_sync,wifi_profile}/port/zephyr/`、`common/shell/{dmesg,i2c_dma,imu,kv,nina,ntp}/port/zephyr/` | 自分の Zephyr 向けのグルーコードを持たない部品の、Zephyr 版のビルドの定義: アプリのモジュール（自分とサービスのオプションを持つ Zephyr のモジュール）、RP2040 の除算器（Zephyr のモジュール）、サービス（`kv_store.cmake`・`imu.cmake`・`time_sync.cmake`・Zephyr 版の `wifi_profile_os.h` を持つ `wifi_profile.cmake`）、`dmesg`・`i2c_dma`・`imu`・`kv`・`nina`・`ntp` コマンド（`dmesg_shell.cmake`・`i2c_dma_shell.cmake`・`imu_shell.cmake`・Zephyr 版の `kv_shell_os.h` を持つ `kv_shell.cmake`・`nina_shell.cmake`・`ntp_shell.cmake`） | Zephyr 版 |

`common/` の各モジュールは同じ形に並べる: ほかのモジュールが読むヘッダーは `include/`、自分だけが読むヘッダーは `internal/`、
OS が実装する境界のヘッダーは `port/`、ある OS の実装は `port/<OS>/`、Pico SDK の上の OS のファームウェアで共有する実装は
`port/pico_sdk/`、その仕組みを自分で持たない OS のための実装は `port/generic/`（`design/os-boundary-ja.md`）。OS ごとの部分は、
狭い境界のヘッダーの実装として、各モジュールの `port/<OS>/` と各 OS のディレクトリーに置く。

- 互換層のカーネルの部分（`k_mutex`、`k_sem`、スレッド、時計など。一覧は `common/compat/include/zephyr/kernel.h` の先頭）:
  `common/compat/port/nuttx/`、`common/compat/port/freertos/`、`common/compat/port/threadx/`。
- 優先度の対応 `priorities_os.h`（`common/compat/include/priorities.h` が読む）、NINA の `nina_os.h`・`nina_bus.h`（`nina_os.h` の OS ごとの
  実装はコアのグルーコード `common/drivers/nina/port/zephyr/`・`nuttx/`・`freertos/`・`threadx/` にある）、I2C の
  `i2c_dw_os.h` と DMA 読み出しの `i2c_dw_dma_os.h`（実装はコアのグルーコード `common/drivers/i2c_dw/port/nuttx/`・`pico_sdk/`・`freertos/`・`threadx/` にある）、KV の flash の `flash_kv_os.h`、シェルのバックエンド `zshell_os.h`、ログの `app_log_os.h`・`log_ram.h`・`log_ram_os.h`。
- OS ごとに違う数行: `sensor_shell_os.h`（`sensor get` の待ち）、`wifi_profile_os.h`、`lsm6dso_instance.h`（デバイスの
  生成。`lsm6dso_sensor.c` が末尾で読む。Zephyr 版はデバイスツリーのインスタンス化のマクロ、NuttX 版はボードの値を使うデバイス 1 つ）。

#### 互換層

共有するソースは、NuttX 版・FreeRTOS 版・ThreadX 版では、OS の呼び出しを **Zephyr の名前のまま**提供する互換層（OS に依存しない部分は
`common/compat/`、OS ごとの実装は `common/compat/port/<OS>/`）の上で動かす。互換層は、移したソースが使う部分だけを持つ（`struct device`、
センサーの API、RTIO、ワークキュー、`k_sem`・`k_mutex`・`k_poll` の一部、`net_mgmt` のイベント、`zsock_*()`、シェルのコマンドの表）。
定数、分岐、順序、待ち時間、カウンター、出力の文は Zephyr 版のソースのものがそのまま使われる。OS を呼ぶソースのうち `imu_stream.c`、`time_sync.c`、
`imu_raw_mqtt.c`、`imu_cal.c`、`wifi_profile.c`、LSM6DSO のドライバーの Zephyr 向けのグルーコード（`port/zephyr/` の `lsm6dso_sensor.[ch]`、`lsm6dso_rtio.c`、ストリームの RTIO 側）、
sensor シェルの `sensor_shell.c` と、KV のストア（`common/services/kv`）、コマンドの `kv_shell.c`・`imu_shell.c` も `common/` の 1 本を使う（コマンドの登録も Zephyr 版の文のまま）。

#### LSM6DSO のドライバーと sensor シェル

**LSM6DSO のドライバー（`common/drivers/lsm6dso/`）** は、Zephyr 版でも NINA と同じく `common/` から使う。Zephyr 向けのグルーコード
`port/zephyr/` は Zephyr のモジュール（`zephyr/module.yml`。アプリの `ZEPHYR_EXTRA_MODULES` に入れる）で、そのオプション
`CONFIG_LSM6DSO_LOCAL` が同じデバイスツリーのノードの Zephyr のドライバーに代わり（`prj.conf` で `CONFIG_LSM6DSO=n`）、
そのライブラリーがコアとグルーコードを持ち、`<zephyr/drivers/sensor/lsm6dso.h>` を公開する。NuttX 版・FreeRTOS 版・ThreadX 版は同じコアと
グルーコードを互換層の上でビルドし、互換層が `<zephyr/drivers/sensor/lsm6dso.h>` も提供する（`common/compat/include/zephyr/drivers/sensor/`）。
`lsm6dso_instance.h` は OS ごとに持つ（`port/nuttx/`、Pico SDK の上のビルドは `port/pico_sdk/`）。LSM6DSO のドライバーのコア（`lsm6dso.c`、FIFO のストリームの状態機械の `lsm6dso_stream.c`、`lsm6dso_cal.c`、`lsm6dso_fifo.c`）は OS を持たず、境界 `port/lsm6dso_os.h` を通して OS に、`port/lsm6dso_stream_req.h` を通してストリームを使う側につながる。その実装は 4 つの OS のファームウェアとも Zephyr 向けのグルーコードの `port/zephyr/lsm6dso_os_impl.h` と `lsm6dso_os.c`、`lsm6dso_stream_req_impl.h`（RTIO。NuttX 版・FreeRTOS 版・ThreadX 版では互換層の上）で、互換層を持つほかの OS はこのドライバーのために何も書かない。

**sensor シェル（`common/shell/sensor/sensor_shell.c`）** は、
Zephyr 版では Zephyr の `drivers/sensor/sensor_shell.c` にローカルのパッチ 0006 と 0021（`zephyr/manifest/zephyr/patches/zephyr/`）を
当てたもので、NuttX 版・FreeRTOS 版・ThreadX 版も同じファイルを使い、`sensor_shell_os.h` は OS ごとに持つ。パッチを当てたツリーのファイルとバイト単位で
同じことを、ホストテスト `zephyr_sensor_shell_patched` が確かめる（ツリーがあるとき。ツリーの HEAD とパッチから作る）。

#### NINA のドライバー

NINA の OS に依存しないコアは `common/drivers/nina/` にあり、4 つの OS のファームウェアが使う。直下（外から読むヘッダーは `include/`）はドライバーが提供する機能
（Wi-Fi の操作 `nina_wifi.[ch]`、ソケットの表と命令 `nina_sock.[ch]`、名前解決 `nina_dns.[ch]`、esptool の中継 `nina_passthrough.[ch]`）、
`internal/` はコアの内側の部品（プロトコルのバイトと SPI の転送層 `nina_proto.[ch]`、ソケットのループの
待ち `nina_wait.[ch]`）、`port/` は各 OS の側が実装する狭い境界のヘッダー（`nina_os.h`・`nina_bus.h`、中継の `nina_passthrough_os.h`・
`nina_passthrough_bus.h`）とその実装。`nina version` の
`common/shell/nina/nina_shell.c` は Zephyr 版・FreeRTOS 版・ThreadX 版が使う（NuttX 版は同じ構文と出力の自分のもの、`common/shell/nina/port/nuttx/nina_main.c`）。コアの各 OS の API 向けのグルーコードは `port/` の下の OS の名前のサブディレクトリーにある:
`common/drivers/nina/port/zephyr/`（Zephyr の Wi-Fi 管理とネットワークインターフェース `nina_net.c`、`nina_os.c`、ソケットの
オフロード `nina_socket.c`。FreeRTOS 版と ThreadX 版は、Zephyr のソケット層をソケットの実装の一覧のところまで持つ互換層の上で、1 つ目と最後をビルドする）、`common/drivers/nina/port/nuttx/`（wapi の ioctl を
コアの上で受けるネットワークデバイス `wlan0`、アプリが使う Zephyr の Wi-Fi 管理をコアの上で、`nina_os.c`、usrsock）、
`common/drivers/nina/port/freertos/`・`threadx/`（FreeRTOS 版・ThreadX 版の `nina_os.c`。その OS と Pico SDK の上）、
`common/drivers/nina/port/pico_sdk/`（Pico SDK の上の 2 つのビルドが共有する SPI・DMA・線と中継）。Zephyr・NuttX・Pico SDK のどのグルーコードにも esptool の中継のホスト側
（`nina_passthrough_os.c`）がある。チップとボードのものも同じ場所にあり、名前に `_rp2040` が付く（SPI と線 `nina_bus_rp2040.c`、中継のモジュール側 `nina_passthrough_bus_rp2040.c`。RP2040 の
レジスターか SDK の上。Zephyr 版の SPI と線は devicetree から引くので、その `nina_bus.c` はチップに依存しない）。

#### I2C のコア

**I2C のコア（`common/drivers/i2c_dw/`）** は、NuttX 版・FreeRTOS 版・ThreadX 版の I2C のドライバーである（OS の部分の細部は、
[DesignWare I2C のコア](../common/drivers/i2c_dw/README_ja.md#各-os-のグルーコード)の各 OS の節）。

- **何か**: Zephyr 版のドライバー（Zephyr の `drivers/i2c/i2c_dw.c` にローカルのパッチ
  `zephyr/manifest/zephyr/patches/zephyr/0003-i2c-dw-rp2040-fifo-and-dma.patch` を当てたもの）のコピー。意図した違い（OS の
  呼び出し、Zephyr 版で使わない機能の省略など）は `i2c_dw.c` の冒頭の一覧に限る。Zephyr 版はこのコアに載せず、パッチ後の
  ドライバーを使う（NINA のドライバーは 4 つの OS のファームウェアとも共有のコア）。
- **I2C0 と I2C1**: パッチ後のドライバーと同じく、コアはビルドしたコントローラーごとにインスタンスを持つ。i2c0 は
  LSM6DSOX に要るので、NuttX 版では `CONFIG_I2C_DW_I2C0`（既定で有効）、FreeRTOS 版・ThreadX 版では常にビルドする。i2c1 は NuttX 版の
  `CONFIG_I2C_DW_I2C1`、FreeRTOS 版・ThreadX 版の `-DI2C_DW_I2C1=ON`（どれも既定で無効）のときだけ。i2c1 はビルドとホストテストで
  確かめただけで、実際のデバイスで使ったことはない。
- **OS の部分**: 境界 `port/i2c_dw_os.h`（セマフォ、時計、割り込みの登録、リセットとピン、OS のドライバーモデルへの接続）を
  NuttX 版・FreeRTOS 版・ThreadX 版が、その OS 向けのコアのグルーコード（`port/nuttx/`、`port/freertos/`・`port/threadx/` と、Pico SDK の上のビルドが共有する
  `port/pico_sdk/`）で、その OS 自身の機能の上に実装する（FreeRTOS 向けのグルーコードは FreeRTOS のセマフォと遅延、ThreadX 向けのグルーコードは ThreadX のセマフォ、
  どちらも Pico SDK の上。互換層のものは、使う側の API である Zephyr の I2C の API だけ）。
- **DMA 読み出し**（`CONFIG_I2C_DW_RP2040_DMA`）: i2c0 だけ。条件、コマンド語、しきい値、停止、隔離、カウンターはパッチと
  同じ。パッチが Zephyr の DMA API（と、停止の中の Pico SDK のレジスターの関数）を呼ぶところで、コアは DMA の境界
  `port/i2c_dw_dma_os.h` を 1 つずつ呼ぶ。違うのは、チャネルの設定（`dma_config()` とその構造体の代わりに TX 側と RX 側の
  2 つの呼び出し）と、停止の待ち（すべてのチャネルの abort ではなく、各チャネル自身の abort を待つ）だけ。境界は NuttX 版と Pico SDK の上のビルド（FreeRTOS 版・ThreadX 版）が
  OS 自身の DMA ドライバー（Pico SDK の上のビルドは Pico SDK のもの、NuttX 版は `rp2040_dmac.c`）の上に実装する（`port/nuttx/`・`port/pico_sdk/` の
  `i2c_dw_dma_os_rp2040.c`）。コアは DMA の
  レジスターに触れず、境界の関数はどれも DMA のほかの利用者を待たない。
- **DMA を使うほかのコード**: 同じプログラムのほかのコードも、OS の DMA を通常どおり使える。読み出しが持つ 2 つの
  チャネルに触れない、DMA のブロックをリセットしない、チャネルが共有するレジスター（割り込みの有効・状態、CHAN_ABORT）を
  丸ごと書かない（自分のチャネルのビットだけにする）。割り込みの線の扱いなど、OS ごとの規則は [DesignWare I2C のコア](../common/drivers/i2c_dw/README_ja.md#各-os-のグルーコード)の各 OS の節にある。
- **`i2c_dma` コマンド**: 4 つの OS のファームウェアとも `common/shell/i2c_dma/i2c_dma_shell.c`（NuttX 版は `zshell.c` の上）。パッチ後のドライバーと
  コアが同じ 3 つの関数を定義し、コマンドはその宣言を `<zephyr/drivers/i2c/i2c_dw_rp2040_dma.h>` で読む。Zephyr 版では
  パッチが Zephyr のツリーに足すヘッダー、NuttX 版・FreeRTOS 版・ThreadX 版では `common/compat` の同名のヘッダーで、後者はコアの
  `common/drivers/i2c_dw/include/i2c_dw_rp2040_dma.h`（ドライバーを使う側のための唯一のヘッダー）を読む。

パッチ後のドライバーとコアは次のようにしてそろえて保つ。

- どちらかを直したら、もう一方にも同じ変更を入れる（入れない場合は理由を `i2c_dw.c` の冒頭の一覧に書く）。
- ホストテストの `i2c_dw_sync`（`common/tests/i2c_dw_sync.py`。Zephyr のツリーがあるときに `common/tests/run.sh` が実行）が、
  ツリーの HEAD のファイルにパッチを当てたものとコアを比べる。次のどれかが食い違うと失敗する。
  - 両方のヘッダーにある定義、125 MHz での SCL のカウント、DMA の下限・しきい値・割り込みのマスク・IC_CON のビット・待ち・
    タイムアウト、スパイク長（ビルドがあれば、その `.config` と `zephyr.dts` の値も）。
  - 対になる関数: 名前の違いをそろえて文ごとに比べ、差分が保存した `common/tests/i2c_dw_sync.expected` と同じでなければ
    失敗する。コメントと改行の違いは見ない。
  - 読み出しのコマンド語を作る関数 `i2c_dw_rp2040_read_commands()`（パッチとコアのそれぞれの `i2c_dw_rp2040_dma_priv.h` の
    静的関数）が、文ごとに同じであること。
  - パッチが足す `include/zephyr/drivers/i2c/i2c_dw_rp2040_dma.h` とコアの `i2c_dw_rp2040_dma.h` が、コメントとインクルード
    ガードを除いて同じであること。
  - パッチ後のドライバーが、Zephyr のツリーの外のヘッダーを読まないこと。
- 片方だけを変えれば失敗するので、意図した変更なら差分を確かめてから `--update` で書き直す。
- 比べていない関数（Zephyr の初期化、PM、target モード、OS の部分）のずれは検出しない。OS ごとの `i2c_dw_dma_os.h` の実装は、
  OS の DMA の偽物の上の NuttX 版・FreeRTOS 版のホストテストで確かめる。

#### RP2040 の低い層

RP2040 の低い層の 3 つは `common/` に置かず、各 OS への変更として持つ（FreeRTOS 版と ThreadX 版は Pico SDK の既定のまま）。

| 項目 | Zephyr 版 | NuttX 版 | FreeRTOS 版 | ThreadX 版 |
|---|---|---|---|---|
| boot2 のフラッシュのクロック（分周 2、62.5 MHz） | hal_rpi_pico へのローカルのパッチ | ボードの `cmake/Toolchain.cmake` と NuttX へのパッチ 0014 | Pico SDK の boot2 | Pico SDK の boot2 |
| 整数の割り算をハードウェアの除算器で | `CONFIG_RP2040_PICO_DIVIDER` + Zephyr へのパッチ（PendSV で DIRTY のときだけ退避） | `CONFIG_RP2040_PICO_DIVIDER` + `nuttx/0009`（`arm_doirq()` で DIRTY のときだけ退避） | `pico_divider`（ポートが切り替えのたびに 4 語を退避） | `pico_divider`（ThreadX の Cortex-M0 のポートは切り替えで退避しない） |
| `memcpy`・`memset` をブート ROM で | `CONFIG_RP2040_ROM_MEM_OPS`（Zephyr の SoC へのパッチ） | `nuttx/0010` の `CONFIG_RP2040_ROM_MEM_OPS` | `pico_mem_ops` | `pico_mem_ops` |

0 での割り算は、どの OS のファームウェアも Pico SDK のルーチンの結果（32 ビットは飽和した商と余り 0、64 ビットは libgcc と同じ）。

#### RAM に置くコード

センサーの 6667 Hz の経路と送信の経路のコードは RP2040 の 16 KiB の XIP キャッシュに収まらないので、各 OS のファームウェアは
それを RAM で動かす（定数はフラッシュに残す）。Zephyr 版は `zephyr/app/usb-console/ram_code.cmake` にソースを並べる（Zephyr の
コードの再配置。RAM 約 56 KiB、残り 約 64.7 kB）。NuttX 版はボードのリンカースクリプトにオブジェクトを並べ、`.data` のコピーが
運ぶ（約 44 KiB。ヒープは約 112 KiB 残る）。FreeRTOS 版と ThreadX 版は `common/app/port/pico_sdk/ram_code.cmake` で、OS の分として足すのは
NINA のコアのグルーコード（`nina_os.c`）だけ。FreeRTOS 版の RAM は newlib の `malloc()`（使うのはシェル、`zperf`、NINA の
中継モード）の領域から約 49 KiB を取り、約 89 kB が残る（[FreeRTOS 版のポート](freertos-port-ja.md#ram-に置くコード)）。どれも、並べた
オブジェクトのコードが RAM に無いときと RAM の残りが足りないときに、リンクのあとの検査がビルドを止める（[Zephyr 版](zephyr-port-ja.md#ram-に置くコード)・[NuttX 版](nuttx-porting-ja.md#ram-に置くコード)・[FreeRTOS 版](freertos-port-ja.md#ram-に置くコード)のポートの説明）。
カーネルは 4 つの OS ともフラッシュに置く。

#### NINA の中継モード

`nina passthrough confirm`（4 つの OS のファームウェアとも）は、USB の CDC ACM を NINA の UART に中継するモードで再起動する（PC の esptool で NINA の
flash を読み書きする）。中継（再起動の印、DTR・RTS とモジュールの線、レート、両方向のデータ、出口）は NINA のドライバーの共有の
`nina_passthrough.c` で、ホスト側（USB のシリアル、時刻）は各 OS のグルーコード、モジュール側（UART1、モジュールの線、watchdog の
scratch レジスター）は各 OS のグルーコード（`common/drivers/nina/port/<OS>/nina_passthrough_bus_rp2040.c`）にある（Pico SDK の上のビルドは、どちらも `port/pico_sdk/`）。どの OS のファームウェアも通常の起動とは別の起動で、NINA の SPI を起こさない（UART と SPI がピンを共有するため）。

#### NINA のファームウェアの追加機能

NINA のファームウェアの追加機能（`firmware/nina-fw/` のパッチ 0003〜0007。仕様は `firmware/nina-fw/README.md` の
「Host interface of 0003 to 0007」）は、共有のコアが 4 つの OS のファームウェアで同じに扱う（詳しくは
[NINA-W102 のドライバー](../common/drivers/nina/README_ja.md#ファームウェアの追加機能パッチ-00030007)の「ファームウェアの追加機能」）。

- 初期化のあと 1 回、命令 0x6A で機能のビットを得る。命令を持たないファームウェア（3.0.2 など）は `0xEF` で答えるので、
  機能なしとして、追加機能を使わずに動く。
- ビット 0（スキャン中も接続を保つ）: 接続中のスキャンを切断として扱わない。スキャン中の切断は接続監視が検出する。
- ビット 1（非同期のスキャン）: 0x36 → 0x6B（100 ms ごと、10 秒まで）→ 0x27。スキャンの間も NINA のロックを長く持たない。
- ビット 2（ソケットのイベントを IRQ の線で通知）: ソケットの待ち（connect、受信、poll、送信の再試行、NuttX 版の `nina_event`）を
  GPIO2 の立ち上がりのエッジで起こす。命令の前にエッジの数を控え、「まだ」なら数が変わるか 100 ms まで待って尋ね直す
  （`common/drivers/nina/internal/nina_wait.c`、OS の境界 `nina_os_event_*()`）。線は全ソケットで共通なので、エッジのたびに
  待っている全スレッドが起きる。
- ビット 3（setsockopt がオプションのレベルを受け付ける）: 受け付けた TCP の接続ごとに keepalive（30 秒、10 秒間隔、6 回）を
  設定する。リンクが生きたまま消えた相手は 90 秒以内にソケットのエラーになる。
- ファームウェアに依らず、TCP 送信の再試行は全量を送り直す前に poll 命令で書き込み可能を確かめる。

#### KV

- 場所（flash の末尾 8 KiB、4 KiB の消去単位 2 つ）も形式も 4 つの OS のファームウェアで同じ。Zephyr 版は Zephyr の NVS と settings をそのまま使う。
  NuttX 版・FreeRTOS 版・ThreadX 版は Zephyr v4.5.0 の NVS と settings のソースを改変せずにコピーしたもの（`common/compat/subsys/` ほか）を使い、
  API と `kv` のコマンドも Zephyr 版のストア（`common/services/kv/kv_store.c`）とコマンド（`common/shell/kv/kv_shell.c`）をそのまま使う。名前は `app_kv/<キー>`、Wi-Fi の
  資格情報は `wifi_cred/<番号>`。
- flash の操作（読み出し、256 バイトのページの書き込み、4 KiB のセクターの消去）は OS ごとの小さな境界
  （`common/compat/port/flash_kv_os.h`）にあり、範囲は末尾 8 KiB だけに限る。RP2040 では NuttX 版・FreeRTOS 版・ThreadX 版がその検査と読み出しを
  共有し（`common/chip/rp2040/rp2040_flash_kv.c`）、各 OS の側はページの書き込みとセクターの消去だけを書く。割り込みを止めるのはページの書き込み
  1 回と消去 1 回のそれぞれの間（消去は 34〜40 ms）。
- `script/kv_transfer.py` は、KV の領域が失われる場面（別のファームウェアを書くとき、`kv wipe` の前）に、
  シェルの `kv get` で退避し（`backup`）、`kv sethex` で書き戻す（`restore`。校正値の後に `imu cal reload`、
  Wi-Fi の資格情報はパスワードを入力させて `wifi cred add`）。Zephyr 版・NuttX 版・FreeRTOS 版・ThreadX 版の間の書き換えには要らない。
  どの OS のファームウェアかは `kernel version`・`uname -a`・`version` の応答で見分ける。

### 9.2 Zephyr 版

`zephyr/` は Zephyr 4.5 のワークスペースで、アプリは `zephyr/app/usb-console`。使い方は [README](../README_ja.md)、ポートの内部は
[`zephyr-port-ja.md`](zephyr-port-ja.md)、共有のドライバーはそれぞれの README（[NINA-W102](../common/drivers/nina/README_ja.md)、[I2C](../common/drivers/i2c_dw/README_ja.md)、[LSM6DSO](../common/drivers/lsm6dso/README_ja.md)）にある。

#### 9.2.1 方針

- `common/` を Zephyr 本体の上でビルドし、互換層を使わない（§9.1）。NINA と LSM6DSO のドライバーは `common/drivers` のコアと
  Zephyr 向けのグルーコード（`port/zephyr/`）を使い、I2C のドライバーと sensor シェルは Zephyr のものにローカルのパッチ（0003、0006）を当てて使う（§9.1）。
- スレッドの優先度は §2 の Zephyr の値で、ほかの OS のファームウェアはこれを対応の式で換算する（§9.3.1、§9.4.1、§9.5.1）。
- Zephyr 版の
  パッチは `zephyr/manifest/zephyr/patches.yml` にあり、`source zephyr/script/setup.sh` が `west patch` で当てる（仕組みは
  [`zephyr-port-ja.md`](zephyr-port-ja.md#zephyr-へのローカルのパッチ)の「Zephyr へのローカルのパッチ」）。

#### 9.2.2 時計と tick

- §7.1 の「ボードの時計」は RP2040 の TIMER（1 MHz、水晶から）で、時刻の基準には TIMER を直接読む `time_sync_mono_us()` を使う（§7）。
- カーネル時計は CPU クロックの SysTick で、送信中に遅れる（§7.1）。tick は 100 µs。

#### 9.2.3 ソケット

NINA のソケットは Zephyr のソケットのオフロード（`common/drivers/nina/port/zephyr/nina_socket.c`）で、呼び出し元の優先度で SPI を動かし、
`nina_lock` で直列化する。呼び出したスレッドで NINA に尋ねる（MQTT の受信の確認は 100 ms ごと、NTP の応答は 1 ms ごと）。

#### 9.2.4 KV

Zephyr の NVS と settings を使う（§9.1）。KV の領域に Zephyr の NVS でも消去済みでもないデータがあるときは、Zephyr の NVS のとおりに動く（両方のセクターの末尾が
書かれていればマウントに失敗、どちらかが消去済みなら領域を消して空で始める）。`kv wipe confirm` は settings の区画（NVS のバックエンドと同じ式で
選ぶ `storage_partition`）を消し、settings を始め直す（`common/services/kv/port/zephyr/kv_store_wipe.c`）。マウントに失敗した領域もこれで使えるようになる。
そのあとコマンド（各 OS で共有の `common/shell/kv/kv_shell.c`）が、保存した Wi-Fi の資格情報の SSID のキャッシュを空にする（`wifi_credentials_delete_all()`）。
再起動しなくても、消したネットワークは一覧に出ず、その枠は空く。

#### 9.2.5 異常停止とログ

致命的なエラーの後に再起動する（`CONFIG_RESET_ON_FATAL_ERROR=y`。シェルの `devmem` で存在しないアドレスを読んで HardFault を起こし、
報告が RAM ログに残って再起動することを 1 回確認した）。RAM ログは 4 KiB で、`common/compat/log` の共有のリングに Zephyr のログの
バックエンド（`common/compat/port/zephyr/log_ram_backend.c`）が書く。ログの行は Zephyr の log_output が整形し（Zephyr の既定の deferred）、
時刻はほかの OS と同じ `[HH:MM:SS.uuuuuu]`（Zephyr のカスタムのタイムスタンプ）。

#### 9.2.6 CPU 負荷の測り方

`imu status` の `cpu_active` は `CONFIG_CPU_LOAD`（アイドルフックの方式）の値で、アイドルの区間を割り込みの入口で閉じるので、アイドル中に入った割り込みの処理時間は
負荷に数えられる。スレッドごとの割合は `CONFIG_SCHED_THREAD_USAGE`（`kernel ps`・`kernel thread list`）で、切り替えのときに積算し、割り込みの時間は
割り込まれたスレッドに入る。`kernel ps` の値は前回の `kernel ps` からの区間の割合（最初は起動から）。

### 9.3 NuttX 版

`nuttx/` に、同じファームウェアを NuttX 13.1.0 に移植したもの（NuttX 版）がある。使い方とコマンドの対応、エラー番号の対応、細かな違いの
一覧は [`nuttx/README_ja.md`](../nuttx/README_ja.md)、ドライバーは共有のドライバーの README
（[NINA-W102](../common/drivers/nina/README_ja.md)、[I2C](../common/drivers/i2c_dw/README_ja.md)、[LSM6DSO](../common/drivers/lsm6dso/README_ja.md)）と[互換層の説明](../common/compat/README_ja.md)、各機能の移植とポートの内部は [`design/nuttx-porting-ja.md`](nuttx-porting-ja.md) にある。

#### 9.3.1 方針

- §9.1 の共有ソースを、互換層の上で動かす。互換層の NuttX の実装は `common/compat/port/nuttx/`。NuttX 版では
  各ファイルに前置きヘッダー（NuttX の設定と、互換層より先に読む NuttX のヘッダー、ファイルが使う Zephyr の Kconfig の
  値と名前）を付けてコンパイルし、OS ごとに違う数行は OS ごとの小さなヘッダー（§9.1）に出している。
- スレッドの優先度は `NuttX = 118 − Zephyr` で対応させる。Zephyr の協調スレッドに当たるものは 119 の
  通常のスレッドになる（NuttX には協調スレッドがない）。
- 独自のコマンド（`imu`、`kv`、`ntp`、`nina`、`dmesg`、`i2c_dma`、`sensor`、`wifi cred`）は構文と出力を
  Zephyr 版と同じにし、Zephyr 標準のコマンドは NuttX 標準のもの（`wapi`、`ifconfig`、`iperf`、`ps`、
  `reboot`、`i2c`、`date`）に任せる。PC 側のツールが送るコマンドはすべて前者なので、ツールの違いは
  USB コンソールの名前とプロンプトだけになり、`host/firmware_profiles.toml` に書く。
- エラー番号は NuttX の値のまま表示する（Zephyr 版の値へ変換しない）。MQTT の status の
  `raw_error`・`error` も NuttX の値になる。対応表は `nuttx/README_ja.md` にある。
- NuttX 本体と nuttx-apps への変更は `nuttx/patches/` のパッチにする。RP2040 の除算器の切り替え時の退避（`nuttx/0009`）と
  ブート ROM の `memcpy`・`memset`（`nuttx/0010`）は、Zephyr 版のローカルのパッチ（§9.1 の「RP2040 の低い層」）と同じ変更を NuttX に入れたもの。
- NuttX 版のコードはシグナルハンドラーを登録しない（`sigaction()`・`signal()`、SIGEV_SIGNAL のタイマー、`kill()`・
  `pthread_kill()` でハンドラーを走らせる使い方をしない）。シグナルハンドラーの実行中にタスクの切り替え（1 ms ごとの起床と
  優先度の入れ替え）が重なる負荷を掛けると、数秒以内にログを残さずに固まることを実機で確かめた（2026-11-18。除算器の
  変更の有無に依らない）。原因は特定しておらず、修正も入れていない。今のコードにはハンドラーの登録が無く、通常の動作では
  この経路を通らない。

#### 9.3.2 時計と tick

- §7.1 の「ボードの時計」は Zephyr 版と同じ RP2040 の TIMER（1 MHz、水晶から）で、読み方も同じである。
- Zephyr 版のカーネル時計は CPU クロックの SysTick で、送信中に遅れる（§7.1）。NuttX 版は TIMER の
  ALARM0 で 100 µs 刻みの tickless のカーネル時計をボード側に実装した（NuttX の RP2040 移植には tickless が
  無い）。そのため NuttX 版では、カーネル時計（`k_uptime_get()`、status の `uptime_ms`、`clock_gettime()`）、
  `k_cycle_get_*()`、センサーの時計、CPU 負荷の時間の源もすべて TIMER である。待ち時間を tick に切り上げて
  1 tick 足す規則は Zephyr 版と同じにしてある。
- 時刻の基準には、Zephyr 版でも NuttX 版でも TIMER を直接読む `time_sync_mono_us()` を使う（§7）。

#### 9.3.3 ソケット（usrsock）

NINA-W102 のソケットは NuttX の usrsock（`CONFIG_NET_USRSOCK_CUSTOM`）で提供する。カーネル内の
`usrsock_request()` が要求を**呼び出したスレッドの文脈で**同期処理し、NINA の転送層のミューテックスで
直列化する。Zephyr 版の「呼び出し元の優先度で SPI を動かし、`nina_lock` で直列化する」と同じ形である。
ロックの順序は「usrsock のロック → NINA のミューテックス」に固定する。

- usrsock は、受信できる・送信できる・切れた、をドライバーからのイベントで知る。ファームウェア 3.0.2 の NINA は
  割り込みで通知しないので、スレッド `nina_event` が NINA に問い合わせてイベントにする（待っている送信の 1 ms
  ごとの再試行、接続の完了の確認、ソケットの 20 ms ごとの問い合わせ）。ソケットのイベントを IRQ の線で通知する
  ファームウェア（§9.1 の「NINA のファームウェアの追加機能」）では、その問い合わせを線のエッジ（最長 100 ms）で行う。
- 互換層の `zsock_*()` は NuttX のソケットの呼び出しなので、MQTT と NTP のソケットも Telnet・`iperf` と同じ素の
  POSIX のソケットで、これらのイベントを待つ。Zephyr 版は呼び出したスレッドで NINA に尋ねる（§9.2.3）ので、NINA に届く命令とその時刻は Zephyr 版と NuttX 版とで違う。NTP の応答に気づくのは
  `nina_event` が伝えたとき（ソケットのイベントがあれば IRQ の線のエッジ、無ければ最大 20 ms 遅れる）。
- Zephyr 版の「待つ TCP 送信は 10 秒で `EAGAIN`」「NINA が受け取らなかったデータグラムはすぐ `EAGAIN`」を
  作るため、NuttX の usrsock に小さなパッチを当てる（`nuttx/patches/nuttx/0005`）。
- NINA は NuttX のネットワークデバイス `wlan0` としても登録し、`wapi`・`ifconfig` の要求は NuttX 向けのグルーコード
  （`common/drivers/nina/port/nuttx/nina_netdev.c`）からコアの Wi-Fi の操作（Zephyr 版・FreeRTOS 版・ThreadX 版と共有する `common/drivers/nina/nina_wifi.c`）を
  呼ぶ。アプリが使う Zephyr の Wi-Fi 管理（保存したネットワークへの接続、接続のイベント、インターフェースのアドレス）は
  `common/drivers/nina/port/nuttx/nina_wifi_mgmt.c` がコアの上で提供する。

#### 9.3.4 KV

- 場所と形式は §9.1 の「KV」のとおり。NuttX 版は Zephyr の NVS と settings のコピーを、Zephyr 版と同じ Kconfig の値と
  flash のパラメーター（セクター 4096 バイト × 2、書き込み単位 1 バイト、消去値 0xFF）で動かす。Zephyr 版と NuttX 版のどちらが書いた KV も、もう一方がそのまま読み書きする。
- KV の領域に Zephyr の NVS でも消去済みでもないデータ（NuttX 版の以前の形式、別のファームウェアの残り）が
  あると、NuttX 版は消さずにエラーを `dmesg` に出し、KV の操作はエラー（`-EILSEQ`）を返す。`kv wipe confirm`
  で消して使い始める。NVS が最初の ATE を書いている間に電源が切れた領域はこれに当たらず、NVS の起動と同じ扱いでマウントする
  （`common/compat/README_ja.md`）。Zephyr 版の動きは §9.2.4。

#### 9.3.5 異常停止とログ

- NuttX 版は、例外・`PANIC()`・assert の失敗・スタックの番兵で、報告を RAM ログに書いてから自動で
  再起動する（`CONFIG_BOARD_RESET_ON_ASSERT=2`）。Zephyr 版も致命的なエラーの後に再起動する（§9.2.5）。
- RAM ログは Zephyr 版と同じ形式・同じ `dmesg` だが、異常停止の報告が収まるように 8 KiB にした
  （Zephyr 版は 4 KiB）。ログの行は呼び出したスレッドの中で整形する（Zephyr 版の既定は deferred）。

#### 9.3.6 CPU 負荷の測り方

`imu status` の `cpu_active` は Zephyr 版の `CONFIG_CPU_LOAD`（アイドルフックの方式）と同じ意味の値に
する。Zephyr 版はアイドルの区間を割り込みの入口で閉じるので、アイドル中に入った割り込みの処理時間は
負荷に数えられる。NuttX 版は自前のアイドルループで、割り込みを禁止して TIMER を読み、`WFI` で待ち、
起きたら TIMER を読んでアイドル時間に足してから割り込みを許可する（ハンドラーは許可の後で動くので、
負荷の側に入る）。`cpu_active` には NuttX 標準の `CONFIG_SCHED_CPULOAD` を使わない（tick ごとの標本の方式は
意味が違い、切り替えのときに積算する方式はスレッドごとの割合で、割り込みの時間を割り込まれたスレッドに入れる）。

スレッドごとの割合は、`ps` の CPU 列（NuttX 標準の `CONFIG_SCHED_CPULOAD_CRITMONITOR`。時間の源は TIMER）で
見る。Zephyr 版の `CONFIG_SCHED_THREAD_USAGE`（`kernel ps`・`kernel thread list`）と同じく切り替えのときに
積算し、割り込みの時間は割り込まれたスレッドに入る。`ps` の値は移動平均（約 1 秒ごとに半分に減衰）で、
Zephyr 版は前回の `kernel ps` からの区間の割合（最初は起動から）。NuttX 版の区間の割合は
`/proc/<tid>/critmon` の実行時間の合計の差で求める
（`design/nuttx-porting-ja.md` の「CPU 負荷」）。

### 9.4 FreeRTOS 版

`freertos/` に、同じファームウェアを Raspberry Pi Pico SDK 2.3.1 と FreeRTOS カーネル V11.3.3（1 コア）で作ったもの
（FreeRTOS 版）がある。使い方とコマンドは [`freertos/README_ja.md`](../freertos/README_ja.md)、内部の説明と Zephyr 版・NuttX 版との違いの表は
[`design/freertos-port-ja.md`](freertos-port-ja.md) にある。

#### 9.4.1 方針

- §9.1 の共有ソースを、NuttX 版と同じく互換層の上で動かす。互換層の FreeRTOS の部分は `common/compat/port/freertos/`。
- 優先度は `FreeRTOS = 20 − Zephyr` で対応させる。協調スレッドは高い優先度で近似し、優先度継承は 1 段だけ
  （Zephyr は持ち主の連鎖をたどる）。同じ優先度のタスクの選び方は FreeRTOS 標準（切り替えのたびに同じ優先度の
  次のタスク。Zephyr では横取りされたスレッドが続きを走る）で、時分割 20 ms は tick フックで作る。
- 独自のコマンドと `wifi cred`・`zperf` は Zephyr 版と同じ構文と出力にする。`wifi` の `connect`・`disconnect`・`scan`・
  `status` は Zephyr の `wifi` コマンドから、このボードで使えるオプションだけを残したもの。`zperf` は iperf3 の方式の
  TCP だけを自作した。そのほかは短い名前（`version`、`reboot`、`ps`、`uptime`、`ifconfig`、`date`）で、シェルから
  BOOTSEL に入る `bootsel` がある。PC 側のツールとの違いは USB コンソールの名前とプロンプト（`freertos:~$ `）だけで、
  `host/firmware_profiles.toml` に書く。
- エラー番号は newlib の値で、Zephyr 版と同じ（`EILSEQ` は 138）。

#### 9.4.2 時計と tick

- §7.1 の「ボードの時計」は TIMER で、Zephyr 版・NuttX 版と同じ読み方をする。`k_uptime_get()`、`k_cycle_get_*()`、
  センサーの時計、壁時計、CPU 負荷の時間の源もすべて TIMER。
- カーネルの tick は 1 ms（32 ビット）の周期の SysTick（Zephyr 版・NuttX 版の tick は 100 µs）。FreeRTOS の RP2040
  ポートは tickless に対応していない。待ち時間を tick に切り上げて 1 tick 足す規則は Zephyr 版と同じ。
- 割り込みを止めている間（フラッシュの消去・書き込み）は SysTick の割り込みが失われる。tick フックが tick ごとに TIMER と
  比べ、1 tick 以上遅れていれば SysTick を保留にし直して、失われた tick をポートの通常のハンドラーで 1 つずつ数えさせる
  （`common/compat/include/tick_catchup.h`。tick は TIMER より先に進まない）。100 文字の `kv set` 90 回のあとも「TIMER の ms − tick」は 2.8〜3.1 だった
  （2026-11-18）。`xTaskCatchUpTicks()` は、タスクからしか呼べず、補った tick で tick フックが呼ばれないので使わない。
- NINA の READY は GPIO10 のエッジ割り込みで待つ（Zephyr 版・NuttX 版も同じ）。
- センサーの 6667 Hz の経路と送信の経路のコードは RAM で動かす（§9.1 の「RAM に置くコード」）。

#### 9.4.3 ソケット

`zsock_*()` は共有の NINA のコアを、呼び出したタスクで直接呼ぶ（Zephyr 版のソケットのオフロードと同じく、呼び出した
スレッドが NINA に問い合わせて待つ）。NuttX 版の `nina_event` のようなイベントのスレッドは無い。

#### 9.4.4 KV

§9.1 の「KV」と同じ場所・同じ形式で、Zephyr の NVS と settings のコピーを使う。flash の境界は NuttX 版と共有の RP2040 の部分で、
その下の FreeRTOS 版の flash の操作が Pico SDK の `flash_range_program()`・`flash_range_erase()` を、このコアの割り込みを止めて呼ぶ。リンカースクリプトでイメージを領域の
外に置き、書き込みと消去の要求を 3 か所で範囲の検査をする。NuttX 版が書いた KV をそのまま読めることを確かめた。

#### 9.4.5 異常停止とログ

`panic()`、HardFault、アサート、スタックのあふれ、`_exit()` は 1 つの出口に入り、記録を RAM と watchdog の scratch
レジスターに残して watchdog で再起動する。記録は次の起動で `dmesg`・`fault`・コンソールのバナーに出る（`devmem` で
存在しないアドレスを読んで確かめた）。RAM ログは Zephyr 版と同じ 4 KiB（NuttX 版は報告が収まるように 8 KiB）。

#### 9.4.6 CPU 負荷の測り方

`cpu_active` は §9.3.6 と同じアイドルの窓の方式で測る。1 ms ごとの tick の割り込みは負荷に入る（Zephyr 版・
NuttX 版にはこの割り込みが無い）。`ps` の CPU 列は前回の `ps` からの区間の
割合（最初は起動から。アイドルを含み、合計は約 100 %）。

### 9.5 ThreadX 版

`threadx/` に、同じファームウェアを Raspberry Pi Pico SDK 2.3.1 と ThreadX のカーネル（Eclipse ThreadX v6.5.2.202603b_rel。Cortex-M0 のポート
`ports/cortex_m0/gnu`）だけで作ったもの（ThreadX 版）がある。USBX・NetX Duo・FileX は使わない。使い方は
[`threadx/README_ja.md`](../threadx/README_ja.md)、内部の説明と FreeRTOS 版との違いの表は
[`design/threadx-port-ja.md`](threadx-port-ja.md) にある。

#### 9.5.1 方針

- §9.1 の共有ソースを、互換層の上で動かす。Pico SDK の上の部分（`common/` の各モジュールの `port/pico_sdk/` と `port/generic/`）は FreeRTOS 版と共有する。
  互換層のカーネルの部分は、OS の基本の操作の上に置く汎用の実装（`common/compat/kernel_generic/`）で、ThreadX 版が書くのはその基本の操作 26 個
  （`common/compat/port/threadx/zephyr_kernel_os_impl.h`）。ネットワークは互換層のソケット層（`common/compat/net_offload/`）、シェルは共有のシェルのエンジン
  （`common/compat/shell_engine/`）。
- I2C と NINA のドライバーの待ちとロックは、互換層を通さず ThreadX と Pico SDK で直接書く（`TX_SEMAPHORE`、`TX_MUTEX`）。Pico SDK のミューテックス・セマフォ・
  スリープの待ちは、`threadx/port/pico_sdk_interop.c` が ThreadX のスレッドにつなぐ（これが無いと、2 本目のスレッドが `stdio_usb` のミューテックスを
  自分のものと見て、出力や入力が黙って捨てられる）。
- 優先度は `ThreadX = Zephyr + 16` で対応させる（ThreadX では 0 が最優先）。Zephyr の 32 段（−16〜15）が ThreadX の 32 段（0〜31）に 1 対 1 で対応する。
  カーネル自身のスレッド（アイドルスレッド、タイマーのスレッド）は無い。Zephyr の優先度 0 以上のスレッドには ThreadX の時分割 20 tick を付ける。
  優先度継承は 1 段。
- コマンドの構文と出力の形は FreeRTOS 版と同じ。プロンプトは `threadx:~$ `、`version` は ThreadX のバージョンを表示し、`ps` の PRIO は ThreadX の数。

#### 9.5.2 時計と tick

- §7.1 の「ボードの時計」は TIMER で、`k_cycle_*()`・`k_uptime_*()` も TIMER（tick から作らない）。
- カーネルの tick は 1 ms の周期の SysTick（`TX_TIMER_TICKS_PER_SECOND` 1000）で、tick を止めない。待ち時間を tick に切り上げて 1 tick 足す規則は Zephyr 版と同じ。
- 例外の優先度は PendSV と SVCall が 0xC0（最低）、SysTick が 0x80。ThreadX の Cortex-M0 のスケジューラーは、実行できるスレッドが無いあいだ PendSV の
  ハンドラーの中で待つので、SysTick を PendSV より高くしないと tick が入らない。
- `isr_systick`（`threadx/port/tick.c`）が、ThreadX の tick、失われた tick の追いつき（FreeRTOS 版と同じ `tick_catchup.h`）、互換層のタイムアウトの順に動かす。
- センサーの 6667 Hz の経路と送信の経路のコードは RAM で動かす（§9.1 の「RAM に置くコード」）。

#### 9.5.3 ソケット

FreeRTOS 版と同じ互換層のソケット層で、§9.4.3 と同じく、呼び出したスレッドが NINA のコアを直接呼んで待つ。

#### 9.5.4 KV

§9.1 の「KV」と同じ場所・同じ形式。flash の操作は FreeRTOS 版と共有の `common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c`。

#### 9.5.5 異常停止とログ

- `panic()`、HardFault、アサート（互換層の `Z_TX_ASSERT()`）、`_exit()` は FreeRTOS 版と共有の出口（`common/compat/port/pico_sdk/fault.c`）に入る。
  ThreadX のスタックの検査（`TX_ENABLE_STACK_CHECKING`）は `fault_os_stack_error()`（`threadx/port/fault_os.c`）から同じ出口に入る。
  ThreadX は、スレッドが自分で待ちに入るときと再開されるときに確かめ、PendSV による横取りのときは確かめない。
- ThreadX の API のエラー検査は有効のままで、間違った呼び出しはエラーの値を返すだけで、異常停止にはならない。
- RAM ログは FreeRTOS 版と同じ 4 KiB。

#### 9.5.6 CPU 負荷の測り方

ThreadX にはアイドルスレッドが無い。実行できるスレッドが無いと、スケジューラーは PendSV の中で `tx_low_power_enter()`、`WFI`、`tx_low_power_exit()` を
くり返す（`tx_user.h` の `TX_LOW_POWER`、`TX_ENABLE_WFI`）。この 2 つのフックが共有の `common/compat/port/pico_sdk/idle.c` のアイドルの区間を開いて閉じ、
`cpu_active` は §9.3.6 と同じ方式で測る。1 ms ごとの tick の割り込みは負荷に入る。`ps` の CPU 列は ThreadX 付属の実行時間のキット
（`TX_EXECUTION_PROFILE_ENABLE`。時計は TIMER）で、割り込みの時間は割り込まれたスレッドに入り、スケジューラーが待っていた時間は `(idle)` の行に出る。

## 10. 未決定事項

- 計測の開始・停止・設定を PC から操作する経路。現状はシェルの `imu start` / `imu stop` のみ。
- セッション ID を PC 側から指定する必要があるか（現状はボードが自動採番）。
- info / status の項目と周期、retain した info の更新規則。現状は実験的な JSON である。
- `time_map_id` を使うか。現状はバッチに PC 時刻を直接付けており、未使用。
- センサー内部の遅れをどう扱うか（データシートの値を採用するか、測定するか）。
- PC 受信アプリの保存形式と、認証・暗号化を必要とする利用環境。
- PC 側で RAW に校正を掛けるときの角速度のバイアス。ボードは自分の出力用に静止時の値へ
  追従するが（§8.5）、RAW には反映しない。
- 静止の判定のしきい値（0.3 dps、2 mg）と、採用する範囲（1 dps）の妥当性。
- 温度の扱い。RAW に温度がなく、校正値は校正時の温度のものである。
- 回転の不足を判定するしきい値（500 度）と目安（1000 度）の妥当性。

## 参考資料

- [Zephyr Read and Decode](https://docs.zephyrproject.org/latest/hardware/peripherals/sensor/read_and_decode.html)
- [ST LSM6DSO データシート](https://www.st.com/resource/en/datasheet/lsm6dso.pdf)
- [ST LSM6DSO アプリケーションノート AN5192](https://www.st.com/resource/en/application_note/an5192-lsm6dso-alwayson-3d-accelerometer-and-3d-gyroscope-stmicroelectronics.pdf)
- [OASIS MQTT 3.1.1](https://docs.oasis-open.org/mqtt/mqtt/v3.1.1/os/mqtt-v3.1.1-os.html)
- [chrony](https://chrony-project.org/documentation.html)
- D. Tedaldi, A. Pretto, E. Menegatti, "A Robust and Easy to Implement Method for IMU Calibration
  without External Equipments", ICRA 2014（imu_tk の方法）
