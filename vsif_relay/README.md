# vsif_relay — VSIF リレー（ステージ1）

MSXpi（Pico）が USB でデータを受け取り、解釈とタイミング管理を引き受けて、
Z80 には「受け取った書き込みをそのまま実チップへ OUT する」仕事だけを
残すための実験です。設計の詳細は [DESIGN.md](DESIGN.md) を参照してください。

ステージ1は一番肝心な経路の証明に絞っています:

```
PC --(USB CDC)--> MSXpi --(I/Oポート 41h/42h/43h の FIFO)--> Z80 転送ループ --> PSG
```

- 対象は PSG のみ、入力はステージ1専用の単純なテスト形式
- /WAIT は使わない。Z80 は状態ポート（41h）をポーリングして待ち、
  データの出すべき時刻は MSXpi 側が「データあり」を立てる時刻で制御する

## ファイル構成

```
vsif_relay/
├── DESIGN.md               プロトコル設計（ポート割り当て、FIFO、ポーリング同調）
├── CMakeLists.txt
├── src/
│   ├── main.c              Pico ファームウェア本体
│   └── vsif_relay.pio      バス応答 PIO（事前配置ワードで即答、OE 用の補助 SM 付き）
├── z80/
│   ├── vsif_relay_stub.s   Z80 転送ループドライバ（16KB ROM）
│   ├── vsif_relay_stub.rom ビルド済み ROM
│   ├── Makefile            sdasz80 / sdldz80（SDCC）でビルド
│   └── ihx2bin.py          Intel HEX → ROM バイナリ変換
└── tools/
    └── send_psg_test.py    PSG テストパタン送信（PC 側、pyserial）
```

## ビルド

### Pico ファームウェア

pico-sdk と ARM ツールチェーンが必要です（導入手順は
`msx_bus_logger/README.md` の「開発環境の立ち上げ」を参照）。

```sh
export PICO_SDK_PATH=~/pico/pico-sdk
mkdir -p build && cd build
cmake ../vsif_relay
make
# → vsif_relay.uf2 が生成される
```

Pico を BOOTSEL モードで接続し、`vsif_relay.uf2` を書き込んでください。

### Z80 スタブ ROM

ビルド済みの `z80/vsif_relay_stub.rom` がそのまま使えます。
再ビルドする場合:

```sh
cd z80
make        # sdasz80 + sdldz80 + ihx2bin.py → vsif_relay_stub.rom (16KB)
```

この ROM を、保持性のあるカートリッジ（ESE 系への NGLOAD 等）へ書いてください。

## 実機での試し方（MX-10）

接続の順序はリポジトリ README の注意事項（電源逆流の回避）に従ってください。

1. MSXpi に `vsif_relay.uf2` を書き込む
2. `vsif_relay_stub.rom` を書いたカートリッジと、MSXpi を MSX に装着する
   （PSG は MX-10 内蔵なので、音源カートリッジは不要）
3. MSX の電源を入れる
   - スタブが MSXpi を検出すると転送ループに入り、画面は BASIC に
     進まずに止まります（それが正常です。止めるには電源を切ります）
   - MSXpi が検出できない場合は通常起動します（その場合は配線と
     ファームウェアを確認してください）
4. PC と MSXpi を USB で接続し、テストパタンを送る

```sh
pip install pyserial
python tools/send_psg_test.py --port COM8 --repeat 2
```

PSG のフレーズ（C4 E4 G4 C5 A4 G4 E4 C4）が鳴れば、
ステージ1の経路は成立です。

## 既知の制限（ステージ1）

- 配送時刻の精度は Z80 側ポーリングの粒度で決まります
  （最悪約19µs、VGM の1サンプル 22.68µs は下回ります。DESIGN.md 参照）
- FIFO が溢れた場合、PC 側の送信が滞るだけで、欠けた件数の報告はありません
- MSX がバスを止められずに起動することは実機確認済み（2026-12-27）。
  ID ハンドシェイクは、選択に依存しない基本応答へ改めた本版で再検証中
