# MXPISCN9 実機テスト

 Receiver 1.1.0 では VGMPlayer 0.2.1 の「検出して一括設定…」を押してから、MX-10で **B → Y** を押すと走査結果を返します。**K** は既知の核スロの主スロットを指定する機能です。内蔵OPLLはその副スロット2です。主スロット1では `1-2`（`89h`）になります。



`mxpiscn9.rom`（8.3形式、16 KiB）と、同梱の `psg_batch.uf2` を組み合わせます。V キーを押しながら MSX を起動し、`Scan build: MXPISCN9.ROM` と `MSXpi detected (ID 96, protocol B8)` を確認します。カートリッジの差し替えは電源を切って行い、I/O が重複する構成では検出・試奏を実行しません。

## ROM 操作

| キー | 表示・設定 |
|---|---|
| **C → Y** | OPN、OPNA、OPN3-L、OPL系をI/O別に一覧表示。OPNはSSG読み戻しとタイマー、OPNA／OPN3-LはデバイスIDとADPCM-B応答を表示。 |
| **I → 0 / 2 / 4** | `C0h/C1h`、`C2h/C3h`、`C4h/C5h` の詳細。初期、リセット後、タイマー開始後、停止後、PCM開始前・開始後・停止後の生値を16進で表示。試行した場合はFMレジスタ `02h` の読み戻しと、MOON側のWave IDも表示。 |
| **L** | 内蔵PSGの2パターン読み戻しと、検出したMSX-MUSIC／FM-PAC候補のスロットおよび識別文字列。OPLLの試奏前に実行。 |
| **S → O / C / I / M / N** | OPM／SCC／SCC-I／SCC-IのSCC互換モード／OPNB。既知のカートリッジを挿したスロットを入力し、表示されたスロットを確認して **Y**。最後に成功した検出先がUSB試奏の対象になります。 |
| **A → 0 / 1 / 2** | MSX-AUDIOのI/O割り当て。**0**で無効、**1**で `C0h/C1h`、**2**で `C2h/C3h`。対象のスロットを入力して **Y**。有効化後は選択したポートのOPL詳細を表示。 |
| **P / Esc** | PCから転送した試験音やVGMを再生／再生を停止。 |

MSX-AUDIOの割り当ては指定したスロットの `7FFFh` に `00h`、`01h`、`02h` を書きます。にがさんから、似非MSXAudioでも純正と同じ切り替え方法で、背面DIPはI/Oアドレスに影響しないと確認できています。試験は電源投入直後の状態から始め、MSX-AUDIOに対応することが分かっているスロットだけを指定してください。 `C0h–C3h` を使うOPL3 AUDIOと同時に割り当てると競合します。 [MSX-AUDIOデータパック](https://map.grauw.nl/resources/datapack/Vol2-4.1MSX-AUDIOHardware.pdf#page=3)

FM-PAC経由の試奏は、`L` で各スロットの `PAC2OPLL` を確認してから使えます。試奏中は確認済みのFM-PACの共通I/Oゲート `7FF6h` bit 0を閉じ、終了後に元の値に戻します。FM-PACにはスロット内の `7FF4h/7FF5h` で書き込みます。`OPLL` 表示はMSX-MUSICの識別文字列を確認した候補です。OPLLの発音はUSB試奏で確認します。I/O専用の外付けOPLLを内蔵OPLLと個別に鳴らすには、それぞれを指定できる基板側の経路が必要です。 [MSX-MUSICデータパック](https://map.grauw.nl/resources/datapack/Vol2-3.1MSX-MUSICHardware.pdf) · [いっぱいOPLL](https://tiny-yarou.com/ippaiopll.html)

## USB試奏

Windows PowerShellでZIPを展開したフォルダーを開き、Tera TermなどCOMポートを使うアプリを閉じます。`COM9`はMSXpiのポート番号に置き換えてください。`OK VREADY` が出たあと、MSX側で **P** を押します。

```powershell
py -m pip install pyserial
py .\psg_batch\tools\send_psg_usb.py --list-tones
py .\psg_batch\tools\send_psg_usb.py COM9 --tone audio-c0
```

複数指定できる組み合わせでは、各音源を順番に約0.6秒ずつ鳴らし、最後に約1.6秒重ねます。FM-PACはスロットを `opll-1` や `opll-1-2` の形で指定します。ROMに表示するMSXスロットコードは、例として `81h` が1-0、`85h` が1-1、`89h` が1-2です。

## 実機構成と確認項目

| 優先 | 構成 | ROM操作と期待する結果 | `--tone` |
|---:|---|---|---|
| 1 | 受信ROM＋MSXpiのみ | **L**で `PSG ... 5A A5`。内蔵OPLL搭載機は `OPLL ... Slot xx`。**C**で外部チップの誤検出がないこと。 | `psg`、内蔵OPLLがある場合は `opll-internal` |
| 2 | 似非MSXAudio 1本、例として2-1。MOONのOPL3と併用可 | **I → 0/2**で割り当て前を記録。**A → 1 → 2 → 1 → Y** で2-1をC0に割り当て、`Y8950 ADPCM compat` とPCM開始・停止時のbit 0の変化を確認。次に **A → 2 → 2 → 1 → Y** でC2へ移し、両ポートを再確認。 | `audio-c0`、割り当て変更後に `audio-c2` |
| 3 | MSX-AUDIOを2本用意できる場合 | **A** で別スロットをそれぞれC0とC2に設定。**C**でY8950が2行。各出力を単独で聴いた後、両方をミックス。 | `audio-c0,audio-c2` |
| 4 | 内蔵OPLL＋FM-PACを1本から3本まで追加 | **L**で台数とスロットの追加を確認。単独音が該当する個体だけに届くか確認する。SoundCoreSLOTは別構成で `PAC2OPLL` の有無と発音を記録。 | 例 `opll-internal,opll-2-0,opll-2-1,opll-2-2` |
| 5 | OPNを2本。MSX設定で12h側と14h側 | **C**の両行が `OPN compatible`。SSGの読み戻しとTimer Aのクリア・開始・停止の値を記録。 | `opn-12,opn-14` |
| 6 | 12h側のOPN＋14h側のOPNA。次に14h側をOPN3-Lに交換 | **C**でOPNAはID `01h` とPCM BUSY bit 5の変化。OPN3-LはネイティブならID `02h`。ID `01h` でPCM応答を確認できなければ `ID01 PCM unproven` を記録。 | `opn-12,opna`、交換後に `opn3l` |
| 7 | 似非OPL3-RAMをMOONとAUDIOで1本ずつ | **C**で2行確認。**I → 4 / 0** でFMレジスタの読み戻しを記録。C2はAUDIO側OPL3の上位バンクとして扱う。 | `opl3-moon,opl3-audio` |
| 8 | MoonSound互換のOPL4を1本ずつ差し替え | **C**で `OPL4 (wave ID)`。**I → 4** でNEW2のOFF/ON時の `7Fh` 生値を記録。確認対象はWave IDとFM発音。両方が標準アドレスのときは1本ずつ試す。 | `opl3-moon` |
| 9 | OPL2またはY8960構成を用意できたとき | **I**でタイマーとPCM BUSYの応答を記録。試奏の1音目と2音目の波形差も記録する。`OPL family only` は型番保留。Y8960は波形差とADPCM応答を別々に記録する。 | `opl2-c0` または `opl2-c2` |
| 10 | 似非OPM-ROM／SFG互換 | **S → O** で実スロットを指定。Timer Bの前／中／後の値を撮影。他の個体はスロットを選び直して同じ手順。 | `opm` |
| 11 | 似非SCCDisk、Yamano oto、Snatcher Sound Cartridge | **S → C** でSCC、**S → I** でSCC-I、**S → M** でSCC-IのSCC互換モード。波形RAMの元の値と `5A A5` の読み戻しを記録。 | `scc`、`scci`、互換モードは `scc` |
| 12 | NEOTRON | **S → N** でスロット指定。`7C00h/7C01h` の `ID/5A/A5` を記録し、SSG単音を確認。 | `opnb` |

## フィードバック

構成ごとに、MSX機種、ROM名、各カートリッジのスロット・I/Oとスイッチ設定、ROM画面の写真、PCの `mode=vgm` 行と `chip=` 行、どの物理出力で音を確認できたかを記録してください。`records=sent=ack` と `finish=1` ならZ80までの転送完了です。アナログ発音は別途聴いて確認します。スロット書き込みではBIOSのスロット切り替えとチップ待ちを含んだ通知時刻を集計しています。

`I` の `P0/P1/P2` はPCM開始前・開始後・停止後です。`--` はその段階まで試行していないことを示します。OPNAの補足表示の `FF` は実際の `FFh` またはステータスが得られなかった段階です。OPL4のID部分は `7Fh` の上位3ビットで判定します。OPN3-LがYM2608互換モードで動いている場合、ID `01h` だけではチップを確定できません。 [YMF278B仕様書](https://map.grauw.nl/resources/sound/yamaha_ymf278b.pdf) · [YMF288仕様書](https://www.cpcwiki.eu/imgs/e/ea/YMF288.pdf) · [Y8950仕様書](https://ebsoft.fr/dms/www/op/op.Download.php?documentid=131&version=1)

**S** のテストは指定した既知のスロットだけを操作します。SCCは波形RAMの試験バイトを戻してマッパーを解除し、NEOTRONはサウンドレジスターだけを使ってマッパーを初期バンクに戻します。複数のスロットに対する調査は順に行います。OPL4 Waveサンプル、MSX-AUDIOのADPCM再生、NEOTRONのADPCM再生はこの試奏の対象外です。 [SCC/SCC+レジスター](https://www.msx.org/wiki/Konami_SCC/SCC%2B_Programming) · [NEOTRONマニュアル](https://dokuwiki.popolon.synology.me/lib/exe/fetch.php?media=neotron.pdf#page=8)

### OPL3 2台の負荷試験

**C → Y** の一覧で、MOON（C4h–C7h）とAUDIO（C0h–C3h）の両方が OPL3-L と出る構成を使います。AUDIO側では C2h/C3h も2台目のOPL3の上位バンクです。この試験には `VGMOPM1.ROM` と `VGMPROF1.UF2` を使います。

```powershell
py .\tools\send_psg_usb.py COM9 --opl3-stress | Tee-Object -FilePath .\opl3-stress.log
```

`OK VREADY` が出たらMSX側で **P** を押します。まずMOONの低音、AUDIOの高音、両方の順で鳴ります。3–5秒、6–8秒、9–11秒は両方を鳴らし、8 msごとに各OPL3へ4、12、24書き込みを送ります。2台合計でそれぞれ約1,000、3,000、6,000書き込み/秒です。負荷中は短い無音を挟んで規則的に発音し、負荷段階の間に1秒の無音があります。

PCのログで `chip=OPL3`（MOON）と `chip=OPL3-AUDIO`（AUDIO）の `records=sent=ack` と `finish=1` を確認します。各秒の `trace` にある `block_us` は、VGM相当の予定時刻から各ブロックの完了通知までの最大遅れです。同じ負荷段階で秒を追って遅れが増えるか、`fifo_pending`、`frame_errors`、`protocol_errors` が出るかを見ます。音の確認は各カートリッジの出力も確認してください。テストデータは再生前に全量をPicoへ転送します。
