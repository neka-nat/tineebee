# TineeBee ファームウェア 0.1.0

**PCシミュレーションと、ESP32-S3のエミュレーターでの試験まで済んでいます。実機ではまだ動かしていません。** 最初の確認は、必ずプロペラを外して行ってください。

書き込むだけなら、`prebuilt/tineebee_fc1_v0.1.0_0x0.bin` をアドレス `0x0` に書き込みます。手順は[組み立てマニュアル](../docs/assembly-manual.md)の「3. ファームウェアを書き込む」にあります。

## 中身

| 場所 | 内容 |
|---|---|
| `tineebee/` | 機体のプログラム（Arduino用のスケッチ） |
| `tineebee/flight.h`、`flight.cpp` | 飛行制御。調整する数値は `flight.h` にまとめてある |
| `tineebee/config.h` | ピン配置と、Wi-Fiの初期設定 |
| `ui/index.html` | スマホの操縦ページ |
| `sim/` | PCシミュレーターと試験 |
| `prebuilt/` | 書き込み用のファイル |

機体は3つのポートを使います。80番が操縦ページ、81番が映像、82番が操縦の通信です。映像やページの読み込みが詰まっても操縦が止まらないように分けています。

## 自分でコンパイルする

Arduino IDEに、Espressifの「esp32」ボードパッケージ3.3.13を入れます。追加のライブラリは要りません。

| 項目 | 選ぶもの |
|---|---|
| ボード | ESP32S3 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 4MB (32Mb) |
| Flash Mode | QIO 80MHz |
| Partition Scheme | Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS) |
| PSRAM | QSPI PSRAM |

コマンドで行う場合は、`firmware` フォルダで次のように実行します。

```
arduino-cli compile -b "esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=4M,PSRAM=enabled,PartitionScheme=min_spiffs,FlashMode=qio" tineebee
```

`ui/index.html` を直したら、`python3 ui/embed_ui.py` を実行してからコンパイルします。ページの内容が `tineebee/ui.h` に取り込まれます。

## 機体なしで操縦ページを試す

本物の操縦ページと飛行制御を、PCの中の模擬の機体につなぎます。g++とPythonが必要です。

```
cd sim
g++ -std=c++17 -O2 -shared -fPIC -pthread -I../tineebee simlib.cpp ../tineebee/flight.cpp ../tineebee/protocol.cpp -o libtineebee.so
uv run --no-project --with aiohttp --with numpy --with pillow python sim_server.py
```

ブラウザーで http://localhost:8080 を開きます（8080～8082番ポートを使います）。キーボードの矢印、W、S、A、Dでも操縦できます。

## 飛行の試験

制御の数値を変えたら、次の試験で確かめます。離陸、通信切れ、電池切れ、モーターの故障など17場面と、条件を変えた200機を、数秒で試します。

```
cd sim
g++ -std=c++17 -O2 -pthread -I../tineebee sim.cpp ../tineebee/flight.cpp -o sim && ./sim
g++ -std=c++17 -O2 -I../tineebee test_flowrx.cpp ../tineebee/flowrx.cpp -o test_flowrx && ./test_flowrx
```

## 使っている他者の成果物

`tineebee/bmi270_config.h` は、Bosch Sensortecが配布しているIMUの初期化データです。BSD-3-Clauseライセンスの表示を、ファイルの先頭に残してあります。
