# MSXpi VGM Receiver

[Build the distributed ROM/UF2 pair](BUILD.md) | [Receiver versions and checksums](RELEASES.md)


VGM Station の「検出して一括設定…」を押してから、MSX実機で **B → Y** を押すと走査結果を返します。**K** は既知の核スロの主スロットを指定する機能です。内蔵OPLLはその副スロット2です。主スロット1では `1-2`（`89h`）になります。



VGM Station は USB CDC でタイムスタンプ付きの書き込みを MSXpi に送り、再生中も Pico のバッファを補充します。Pico が時刻を管理し、MX-10 の Z80 が実チップの I/O へ転送します。無印 MSXpi のピン割り当てを使います。従来の PSG 診断も選べます。

## クレジット

- ピーガーさんによる MSXpi のハードウェア設計に感謝します。本試作は無印 MSXpi 互換基板向けです。 [MSXpi 公式リポジトリ](https://github.com/piigaa-densetu-two-dai/MSXpi)
- NGLOAD やサウンドカートリッジをはじめ、MSX への数々の貢献に、にがさんへ深く感謝します。SoundCartridge detector の起動画面は、接続状態と操作を表示する際の参考にしました。
- MAMI VGM SOUND DRIVER をはじめ、MSX での実機音源再生への貢献に、ITOKEN さんへ感謝します。

## 用意するもの

- `psg_batch.uf2` を無印 MSXpi の Pico に書き込みます。
- `mxpiscn9.rom`（MSXpi 音源検出診断版、8.3形式、16 KiB）を、NGLOAD などで**別の ROM カートリッジ**に置きます。起動画面に `Scan build: MXPISCN9.ROM` が表示されます。
- スロット着脱は MX-10 の電源を切って行い、MSXpi の USB は VBUS を切ったデータケーブルを使用します。MX-10 の電源投入後に PC 側の USB を接続します。

## サウンドカートリッジの確認

[実機テスト一覧](TESTS.md)に、ROMの操作、PCから送る試験音、カートリッジ構成ごとの確認項目があります。今回追加した試奏には同梱の `psg_batch.uf2` と `mxpiscn9.rom` の両方を使います。

## 実機確認

1. V キーを押して MX-10 を起動します。画面に `MSXpi VGM Receiver by EMEF2247` が出ます。V キーを押さずに起動した場合は通常起動します。
2. 有無判定が通るとメニューが出ます。従来の試験は **D** を押します。一括転送に成功すると短い確認音が鳴り、画面に次の結果が出ます。数字は16進数です。

   ```text
   ID 96 / batch B8 OK
   Blocks (hex)   08
   Missing        0000
   Duplicates     0000
   Bad records    0000
   Out of order   0000
   ```

3. PC で MSXpi の COM ポートを Tera Term などで開き、`?` を送信します。USB CDC の端末設定は 115200 で構いません。ログと画面の写真を保存します。終了時の `enabled=0` は ROM がデバイス選択を解除した結果です。期待値は `blocks=8/8 protocol_errors=0 fifo_pending=0 finish=1 abort=0` です。

## PSG・OPL3・OPNA FM の VGM を USB で再生する

`psg_batch.uf2` と `mxpiscn9.rom` を使います。追加音源の USB 試奏には同梱の UF2 への更新が必要です。V キーを押して起動し、メニューで待機させます。Tera Term などで COM ポートを開いている場合は閉じます。

内蔵 PSG は `A0h/A1h`、OPL3 は MOON モードの `C4h/C5h・C6h/C7h`、OPNA は `14h/15h・16h/17h` を使います。Pico から Z80 へ演奏対象を最初に通知し、実際に使う音源を初期化してから時刻計測を始めます。OPNA の BUSY が解けない場合は試奏を停止し、ログに記録します。 [MSX I/O ポート表](https://map.grauw.nl/resources/msx_io_ports.php) · [YM2608 の書き込み待ち仕様](https://wiki.agiri.ninja/_media/datasheets%3Aym2608_en_t.pdf#page=14)

```powershell
py .\psg_batch\tools\send_psg_usb.py COM9 --vgm .\layered-timing-test.vgm
```

`OK VREADY` が出たら、MX-10 側で **P** を押します。`layered-timing-test.vgm` は PSG、OPL3、OPNA の順に単独音が鳴り、最後に3音源が同時に鳴ります。内蔵 PSG だけの確認には `psg-timing-test.vgm` を使えます。手元の `.vgm` や `.vgz` も指定できます。再生中は MX-10 の **Esc** または送信側の **Ctrl+C** で停止できます。`--wait 0` でアップロードだけ行い、あとで `--status` で結果を表示することもできます。

PC は VGM の待ちを累積した 44.1 kHz のサンプル位置を送信時刻に変換します。Pico は同じ時刻・同じポートに続けて書く場合だけ、最大32件を一つのブロックにまとめます。同時刻でも別音源や別音源バンクへの書き込みをまたいで並べ替えることはありません。VGM の終端までの待ちも保ちます。USB チャンクは Pico が CRC16 で検証し、演奏中の Z80 はブロック番号、レジスター範囲、終端マーカーを確認します。 [VGM 仕様](https://vgmrips.theclassicgamer.net/VGM_Specification)

| ログ項目 | 意味 |
| --- | --- |
| `records / sent / ack` | 曲の総書き込み数、配信した数、Z80 が完了を通知した数 |
| `max_first_us` | 各ブロックの予定時刻から最初の音源書き込み直後の通知までの最大値 |
| `max_block_us` | 各ブロックの予定時刻から最終書き込み後の完了通知までの最大値 |
| `late250` | 最初の書き込みの通知が予定から 250 µs を超えたブロック数 |
| `fifo_pending / frame_errors` | 完了通知時の DMA/FIFO 残り、およびブロック番号・終端などの不整合 |
| `busy_timeouts` | OPNA の BUSY が所定時間内に解けなかった回数 |

集計行に続き `chip=PSG`、`chip=OPL3`、`chip=OPNA` の各行に同じ指標が表示されます。時刻の実測は Pico が Z80 の通知を受けた時点です。音源のアナログ出力の遅れは測定に含まれません。正常終了は `finish=1`、`records=sent=ack`、エラー項目がすべてゼロです。

同時発音の試験では OPNA が低音、OPL3 が中音、PSG が高音です。最後の3音は1.5秒重なります。3音源が同一時刻に各1件の発音開始書き込みを行う最後の箇所について、各音源の行に `onset_due_us`（予定時刻）、`onset_write_us`（書き込み直後の通知を受けた時刻）、`onset_delta_us`（最初の通知からの差）を出します。時刻の起点は Pico の再生開始です。未観測の値は `-` と表示します。

### 録音キャリブレーション用の試奏

PSG・OPL3（MOON）・OPNA FM を接続した構成で、VGMPlayer の MSXpi 出力で `calibration-test.vgm` を選びます。転送後、録音を開始してから MX-10 の **P** を押し、3音源をミキサーでまとめて一つの WAV に録音します。曲の長さは12.5秒です。

| 区間 | VGM上の発音開始時刻 |
| --- | --- |
| 開始マーカー（PSG 3回） | 1.000、1.250、1.500秒 |
| 単独音 | OPNA 2.500秒、OPL3 3.100秒、PSG 3.700秒 |
| 同時発音（8回） | 4.800秒から10.400秒まで、0.800秒間隔 |
| 終了マーカー（PSG 2回） | 11.600、11.850秒 |

**ヘルプ → MSXpi 再生ログ** では最後の同時発音の書き込み時刻を確認できます。この試奏は WAV を用意するためのもので、現行 VGMPlayer の同期キャリブレーション画面からの WAV 自動判定や MSXpi への補正適用は未対応です。

VGM に保存されているコマンド列を1回再生します。1ファイルの上限は、対象3音源合計で 32,768件・30分です。別のチップ、2個目の同種チップ、OPNA の SSG・リズム・ADPCM、AY の I/O レジスターやステレオマスクはスキップし、件数を表示します。対応外の DAC 命令に含まれる待ちも保持します。

## PC の COM ポートから固定データ試験を送る

Tera Term など、同じポートを開いているアプリを閉じます。配布物を展開したフォルダーで実行します。COM 番号は実際の MSXpi の番号に置き換えてください。

```powershell
py -m pip install pyserial
py vgm_receiver/tools/send_psg_usb.py --list
py vgm_receiver/tools/send_psg_usb.py COM5
```

`OK LOADED 256` と表示されたら MX-10 のメニューで **U** を押します。正常時は確認音が鳴り、MX-10 に `USB OK. PSG writes (hex): 0100` が出ます。PC 側にはブロック数と読み出し・PSG 処理時間が出ます。数字 `0100` は 256 件です。

既定の信号は短い診断用の単音です。任意の書き込みを試す場合は、レジスター番号と値を空白区切りで1行ずつ書いたファイルを `--input` で渡します。例では PSG のチャンネル A を鳴らします。

```text
7 0x3e
0 0x70
1 0
8 6
9 0
10 0
```

```powershell
py vgm_receiver/tools/send_psg_usb.py COM5 --input psg.txt
```

一度に 1〜256 件を受け付けます。USB 受信時に CRC16 を確認し、Z80 側でもブロックの連番とチェック値を確認してから書き込みます。許可するのは PSG レジスター 0〜13 です。レジスター 7 の I/O 方向ビットは保持します。アップロード済みで実行前のデータは `--clear` で取り消せます。アップロードだけ行う場合は `--wait 0` を付けます。

**U** は時刻情報なしでブロックを送る診断モードです。待ち時間付きの VGM は **P** を使います。

### 有無判定で止まる場合

- `ID failed. Expected 96; got XX` は、ROM が動作して `40h ← 69h` を試みたものの、Z80 側で `96h` を読めなかったことを示します。USB ログの `WR69` は Pico が受理した選択書き込みの回数、`RD40` は Pico が観測した 40h 読み出しの回数です。最後の書き込み値 `last` は ROM が選択を解除した後なら `00` になります。
- `ID 96 OK. Batch signature was XX` は、基本の読み戻しは通った状態です。この UF2 の追加識別値は `B8h` です。以前の UF2 や i8251 v2／診断版と組み合わせた場合は一括転送へ進みません。
- 旧 i8251 診断版と比較する場合は、開発リポジトリの `i8251_msxpi_diag/README.md` を参照してください。
- `FIFO marker timeout` は、追加識別まで成功した後、次のブロックの先頭が届かなかった場合です。USB ログの `blocks`、`protocol_errors`、`fifo_pending` とあわせて確認します。

### 処理時間と欠落・重複

固定試験の1ブロックは 32 件 × 3 バイトです。Z80 は 96 バイトを `INIR` で読み、PSG のレジスター0へ転送します。画面の欠落・重複・破損・順序違反は、独立した検証ループで全 256 件の連番と内容を照合した結果です。USB モードは最大 32 件ずつ処理し、不正なブロックを検出した時点で停止します。

- `INIR` はブロック開始のコマンドから一括読み完了までです。
- `PSG` は一括読み完了から、データの検証と PSG への `OUT` が終わるまでです。USB モードでは連番とチェック値の検証も含みます。
- `session` は全 8 ブロックを通した時刻差です。ブロック要求、待ち合わせ、独立した連番検証を含みます。

時間には Z80 の境界コマンドと Pico の制御イベント取り込み時間が含まれます。単位は µs です。画面のデータ検証は Z80 が受信したバイトが対象です。音源が書き込みを受理したかの判定は、確認音または実機のバス観測で行います。

## VGM Station と組み合わせる

VGM Station 0.2.13 では、ファームウェア 1.2.3 と ROM を `VGMPROF1.UF2` / `VGMPROF1.ROM` として配布します。ROM 起動後に **B → Y** で走査すると、SFG が 1 台だけ見つかりタイマーが応答した場合に OPM スロットを使えるようになります。複数の SFG がある場合は **S → O** で指定します。OPLL の準備には **L** または **B → Y** を使います。1 曲が終わると受信メニューに戻るので、次の曲でも設定を保ったまま **P** で再生できます。

試験用の `VGMOPM1.ROM` は同じプロトコル B8 を使うため、`VGMPROF1.UF2` と組み合わせて使えます。起動直後は `WRSLT` です。待機メニューの **F** で `WRSLT` と `Direct` を切り替え、各再生は **P** で始めます。設定済みの OPM スロットは切り替え後も使えます。

`Direct` は OPM のデータブロックの間だけページ 0 を選択済みスロットに割り当て、`3FF0h` / `3FF1h` に直接書き込みます。拡張スロットではページ 3 を `FFFFh` のアクセス時だけ切り替えます。完了通知や BIOS 呼び出しの前に元の構成へ戻し、OPM の BUSY タイムアウト時も復元します。スロット検査と再生終了時の消音には従来の MSX システム BIOS 経路を使います。

OPM が同じアドレスで応答するカートリッジは **S → O** から手動指定できます。自動検出では従来の ROM シグネチャとタイマーテストを使います。アドレスやアクセス方式が異なるカートリッジには個別の対応が必要です。

MSXpi を MSX に装着して使用するときは、USB の VBUS（5 V）だけを遮断し、D+・D−・GND を通すパワーブロッカーを使用します。 [PortaPow USB Power Blocker](https://portablepowersupplies.co.uk/product/usb-power-blocker)

USB の `LTRACE <ticket> <cursor>` は、VGM 上の予定時刻の 1 秒区間ごとの書き込み・遅延集計を返します。各区間にはチップ別の完了件数と最大遅延が入ります。ホストが読み出しより遅れた場合は `trace_lost` で未取得の区間数を返します。

## 実装とビルド

- `40h` に `69h` を書いた時点で PIO の読み応答を有効にします。他の値で解除します。選択中は `40h → 96h`、`41h → B8h`、`42h → FIFO` です。`43h` はブロック要求・計測境界の書き込み専用です。
- PIO の読み応答は CPU と USB の処理を待ちません。空の FIFO は `00h` を返し、Z80 はフレーム先頭の `A5h` を有界ポーリングします。PIO が駆動するのは選択中の指定ポートの読みサイクルだけです。PIO が /RD の終了に合わせてデータ線と /BUSDIR を解放します。/WAIT は v2 と同じ解放状態のままです。
- ROM は実験時のみ RAM の `C100h–C39Fh` を使います。固定診断データ、USB 診断データ、時刻付き VGM データは別に保持します。

```sh
export PICO_SDK_PATH="$HOME/pico/pico-sdk"
cmake -S vgm_receiver -B build-psg-batch -DPICO_BOARD=pico
cmake --build build-psg-batch
make -C vgm_receiver/z80
```

Z80 側には SDCC の `sdasz80`、`sdldz80`、`makebin` が必要です。ROM の回帰テストは Z80Ex がある環境で実行します。

```sh
cc -Wall -Wextra -Werror vgm_receiver/tests/rom_test.c -lz80ex -o /tmp/psg-batch-rom-test
/tmp/psg-batch-rom-test vgm_receiver/z80/build/vgmsccd2.rom
cc -Wall -Wextra -Werror vgm_receiver/tests/usb_queue_test.c vgm_receiver/src/usb_queue.c -o /tmp/psg-usb-queue-test
/tmp/psg-usb-queue-test
cc -Wall -Wextra -Werror vgm_receiver/tests/timed_psg_test.c vgm_receiver/src/timed_psg.c vgm_receiver/src/usb_queue.c -o /tmp/timed-psg-test
/tmp/timed-psg-test
python3 -m unittest discover -s vgm_receiver/tests
```


タイミング診断対応は `LINFO` の `PROFILE1` で確認できます。ロード中のチケットに `LPROF <ticket> <start-ms> <end-ms> <start2-ms> <end2-ms>` を送ると、予定時刻の指定範囲で各音源の16ブロックに1回だけ計測します。第2区間を省くときは最後を `0 0` にします。`LPROF? <ticket> <index>` の index は 0–15（2区間×8音源）です。ヘッダー取得・ペイロード区間・完了通知は Pico の µs タイマーで測り、FIFO の IN 命令と OPNA BUSY 待ちは Z80 の命令サイクルで集計します。ペイロード時間には音源書き込みも含まれます。

## 自動走査と自動再生（VGMAUTO1）

`VGMAUTO1.ROM` と `VGMAUTO1.UF2` の組み合わせで、起動時に受信ROMが一括走査を実行します。従来の B → Y と同じI/O検査を行うため、I/Oが重複しない構成で使用してください。SFG候補が複数ある場合の **S → O** によるスロット指定も使えます。

PC側では、VGM Station または DeskTopOrchestra の MSXpi 出力で **再生** を押します。Picoが先読みを終えると、MSX側の待機メニューから再生を始めます。PCの **検出** は待機中の再走査を要求します。曲ごとにPCから届く音源マスクを使用し、選択済みスロットは保持します。再生中に走査は入りません。

- **T** は自動／手動の切り替えです。手動モードでは **B → Y** で走査し、**P** で再生します。自動モードでも手動キーを使えます。
- 受信ROM起動時に **Shift** を押していると自動走査を省略し、手動モードで起動します。Vキーで起動する構成では **V＋Shift** を使います。古いUF2では手動になります。
- USB側の `LSCAN`、`LSTART`／`LEND` は既存のままです。自動化はROMとPicoの間で行うため、この経路を使う両アプリから同じ組み合わせを使用できます。旧版のPCアプリにPキーの案内が出ても、自動モードなら受信側で開始します。

## VGMSCC1 試験版

- 起動画面の `OPM Direct` が再生経路です。OPMの再生はブロック単位の直接書き込みに固定しました。手動でスロットを検査する **S → O** は使えます。
- SCC / SCC-I の検出は待機メニューの **G → Y** またはPCからの `LSCAN SCC` で行います。FM走査は従来のままです。SCCの検出にはマッパー操作を伴うので、使用するカートリッジを装着した状態で明示的に実行します。
- `LSCAN2?` では既存の25バイトの各スロット欄に、10hのSCCフラグと、20hのSCC-Iフラグが加わります。旧 `LSCAN?` は旧アプリ用の形式です。タイムド書き込みの宛先36–55はスロットごとのSCC、56–75はSCC-Iのネイティブモードです。順序はFM-PAC用の20スロットと共通です。両アプリはこの経路を使って接続先を共有できます。
- 走査中に書き換えた波形バイトは戻します。演奏終了または停止時には使用したスロットを消音し、SCCバンクを閉じます。ROMを再起動したらSCCを再検出してください。

## VGMOPM2 試験版

`VGMOPM2.ROM` / `VGMOPM2.UF2` はVGM StationとDeskTopOrchestraで共通です。通常走査ではSFG候補それぞれのTimer Bを確認し、署名とタイマーの結果を別々に返します。署名で見つからない既知のスロットは **S → O** で確認し、その後PCで再検出します。タイマー確認済みの情報はMSX起動中に保持します。

`LSCAN3?` は既存の25バイトのインベントリに各スロットの40h（OPMタイマー確認済み）を返します。従来の `LSCAN?` と `LSCAN2?` は従来のビット範囲を返します。UF2の `LINFO` に `OPM2` を追加。宛先76–95は20スロットのOPM/YM2151互換MMIOです。宛先32は従来の単一選択スロットです。各ブロックで対象スロットをページ0へ出し、Directで順に書き込んで元へ戻します。使った各スロットの8チャンネルを終了・中断時にキーオフします。

## VGMSCCD2 試験版

`VGMSCCK3.ROM` は再生完了・停止後もAUTOと核スロ自動登録を維持します。`VGMSCCK2.UF2` をそのまま使えます。

`VGMSCCK2.ROM` と `VGMSCCK2.UF2` を組み合わせると、AUTOモードのPCホストは `LINFO` の `CORE1` を確認し、`LCORE 0` ～ `LCORE 3` で指定した副スロット2を登録できます。`OK LCORE 1` は受付の応答で、登録結果は `LSCAN3?` で取得します。末尾の ` SCC` はSCCの検出も行います。 `LCORE OFF` は明示設定を解除します。

VGMSCCK2では、再生データの旧式SCC/SCC-I、外部OPLL、OPNBもブロック内で直接書き込みます。ページ1の外部OPLL/OPNBの書き込みループはページ3のRAMで実行し、完了通知の前にスロットを復元します。検出、マッパー設定、消音・ゲート復元にはBIOSスロット操作を使う箇所があります。VGM Station v0.2.20では同じ再生プロトコルで使えます。

`VGMSCCK1.ROM` は `VGMSCCD2.ROM` と同じ `VGMOPM2.UF2` を使います。核スロの主スロットが1の場合は **K → 1 → Y** で `1-2`（89h）の OPLL MMIO を登録します。この手動指定は検出用のROM署名が無い場合にも使えます。登録は再起動まで有効です。

`VGMSCCD2.ROM` を `VGMOPM2.UF2` と組み合わせます。スロット指定付きのSCC/SCC-I再生には起動時からDirectを使います。ブロックごとにページ2を切り替え、受信順に書いて、完了通知の前に元のページを復元します。マッパーの有効化と終了時処理は従来と同じです。

同じ曲・音源割り当てのWRSLTログと比較できます。Stationのログで `routes=`、`records`、`sent`、`ack`、`max_block_us`、`underruns` を確認します。

PCからの自動走査・自動再生はMSX画面をスクロールさせず、起動時のクレジットを保持します。MSXのキーで開始した手動診断には従来の表示が出ます。
