# fx_capture : 100BASE-FX 受信波形キャプチャ

SFP0 の受信信号を 375MS/s で取り込み、USB 仮想シリアルで PC に送るデバッグ用サンプルです。
PC 側の `fxrecv.py` が保存と復号（FCS 確認）を行います。

**375MHz / 1.30V のオーバークロックを行います。自己責任でご使用ください。**

## 使い方
ビルド（pico-sdk 2.1.1 で確認）して `fx_capture.uf2` を書き込み、PC で実行します。
```
pip install pyserial
python3 fxrecv.py /dev/ttyACM0     # Windows は COM ポートを指定
```
- フレーム開始を検出すると、約 136us 分を送ります。
- SW0 を押すと、その場で取り込みます（折り返し接続の確認用）。

## ファイル構成
| ファイル | 内容 |
| ---- | ---- |
| `main.c` | 初期化、波形の取り込み、USB への送信。データ形式の説明は冒頭のコメント |
| `fx_capture.pio` | PIO プログラム（受信サンプリング、アイドル送信、フレーム開始検出） |
| `fxrecv.py` | PC 側の受信、保存、復号 |
| `CMakeLists.txt` | ビルド設定 |
| `pico_sdk_import.cmake` | pico-sdk の読み込み（SDK 付属のファイル） |

## 注意
保存される `cap_*.bin` には LAN 上の通信内容が含まれます。公開しないでください。
