# TineeBee

スマホで操縦する、カメラ付きの室内用小型ドローンの設計データです。M5Stamp Flyのような小型ドローンを、床を見るセンサーで「放せばその場にとどまる」機体にしました。

![TineeBee](docs/img/hero.jpg)

> **まだ実物では飛ばしていません。** 終わっているのは、設計データの検査、PCでの飛行シミュレーション、エミュレーターでのファームウェアの試験までです。確認していない項目は[設計資料](docs/design.md#まだ確認していないこと)にまとめました。

| 項目 | 値 |
|---|---|
| 大きさ、重さ | 131 × 118 × 31 mm、約62 g（計算値） |
| 飛行時間 | 5～6分の見込み（計算では6.4～7.9分） |
| 操縦 | スマホのブラウザー。アプリ不要 |
| 費用 | 1機約¥73,600（基板を国内の会社に2枚頼む場合）。初回の購入は約¥143,800と部品の送料 |
| 印刷 | Bambu Lab A1 miniで約1時間、PETG約15 g、サポートなし |
| 組み立て | ねじ4本。はんだ付け不要 |

## 作る順番

1. [発注先リスト](docs/order-list.md)を見て、基板と部品を注文します。
2. `cad/3mf` のファイルを、番号の順に印刷します。
3. [組み立てマニュアル](docs/assembly-manual.pdf)のとおりに組み立て、プロペラなしで動作を確かめます。
4. 広い室内で飛ばします。

## ファイル

| 場所 | 内容 |
|---|---|
| [docs/assembly-manual.pdf](docs/assembly-manual.pdf) | 組み立てマニュアル（[Markdown版](docs/assembly-manual.md)） |
| [docs/order-list.md](docs/order-list.md) | 発注先リスト。ユニクラフトに基板を頼む手順と、見積もりのときに貼る文も含む |
| [docs/design.md](docs/design.md) | 設計資料。M5Stamp Flyとの違い、確認した結果、出典 |
| [bom/BOM_TineeBee.xlsx](bom/BOM_TineeBee.xlsx) | BOM。機体の部品、基板の部品、費用の計算、発注先 |
| `cad/3mf` | 印刷用のファイル（A1 mini用、印刷設定入り） |
| `cad/step`、`cad/stl` | 3D CADデータ。`TineeBee_assembly.step` が機体全体 |
| `cad/solidcraft`、`cad/src` | SolidCraftの編集用ファイルと、形を作るPythonスクリプト |
| `hardware/kicad` | KiCad 10のプロジェクト。`tineebee` が最新の基板。`tineebee_panel2` は、JLCPCB用に作った古いパネル |
| `hardware/fab/domestic` | **国内の会社に送るデータ**（ガーバー、実装図、部品表、部品位置）と、部品の購入リスト |
| `hardware/fab/jlcpcb_*` | JLCPCB用のデータ。ドローン関係は受けられないと断られたため、使わない |
| `hardware/*.pdf`、`*.jpg`、`*.step` | 回路図、部品配置図、基板の画像と3Dデータ |
| [firmware](firmware/README.md) | ファームウェア、操縦ページ、PCシミュレーター |
