# TineeBee 発注先リスト

価格と在庫は、2026年12月23日に各ページで見た値です。1ドルは162円で計算しています。部品ごとの明細は [bom/BOM_TineeBee.xlsx](../bom/BOM_TineeBee.xlsx) にあります。

## まとめ

基板4枚と、機体1機分の部品を買う場合です。

| 発注先 | 買うもの | 商品 | 送料 | 計 |
|---|---|---|---|---|
| [JLCPCB](https://jlcpcb.com/) | 部品実装済みの基板4枚（2枚つなぎのパネル2枚） | 約¥32,100 | 約¥1,530 | 約¥33,600（見込み） |
| [AliExpress：床センサー](https://ja.aliexpress.com/item/1005010266414724.html) | MicoAir MTF-02P 1個 | ¥3,179 | ¥0 | ¥3,179 |
| [AliExpress：カメラ](https://ja.aliexpress.com/item/1005004835950963.html) | OV2640 21 mm、66°と120°を1個ずつ | ¥2,437 | ¥0 | ¥2,437 |
| [楽天市場 Utakata Zakka](https://item.rakuten.co.jp/utakatazakka/ecgo-57952c1e86-base/) | モーター4個とプロペラ4枚のセット | ¥1,712 | 込み | ¥1,712 |
| 楽天市場 ホームセンターブリコ | [M2×8 なべ小ねじ](https://item.rakuten.co.jp/brico/4979874133793/)、[3M 両面テープ KPS-12](https://item.rakuten.co.jp/brico/4548623157252/) | ¥831 | ¥250 | ¥1,081 |
| [ヘリモンスター](https://helimonster.jp/?pid=193567725) | OVONIC 500 mAh 1Sバッテリー 2個 | ¥1,560 | ¥280 | ¥1,840 |
| **合計** | | | | **約¥43,900** |

このほかに、PETGフィラメント約15 g（約¥50分）を使います。基板の輸入消費税と立替手数料は含みません。

基板が費用の大半を占めます。部品の種類ごとにかかる固定費が大きいため、4枚なら1枚あたり約¥8,400、10枚なら約¥4,800です。

## 注文する前に

1. **基板は試作前の設計です。** 設計ルールの検査は通っていますが、実物では動かしていません。最初は、組み立ての最小数であるパネル2枚（基板4枚）をおすすめします。
2. **JLCPCBに、日本へ発送できるかを問い合わせます。** 中国は、ドローン専用の自動操縦装置の輸出に許可を求めています。この基板は対象外と読めますが、判断するのはJLCPCBと中国の税関です。理由と文例は「[JLCPCBへの問い合わせ](#jlcpcbへの問い合わせ)」にあります。
3. **モーターの店に、軸の太さを質問します。** 商品ページに書かれていないためです。例：「モーターの軸の直径は1.0 mmですか。右回り2個と左回り2個の組み合わせですか。」1.2 mmのものはプロペラと合いません。
4. **基板の金額は、注文画面で確かめます。** 2枚つなぎのパネルは$8の特価の対象外です。パネルの見積もりは取っていないため、上の表は料金表からの推定です。

いちばん時間がかかるのは基板です。製造に4日以上、輸送に3～6営業日が目安です。JLCPCBの工場は2027年1月1日が休みです。

## 基板をJLCPCBに注文する

使うファイルは `hardware/fab/jlcpcb_panel2/` の3つです。

| ファイル | 内容 |
|---|---|
| `tineebee_panel2_gerber.zip` | 基板の製造データ |
| `tineebee_panel2_bom.csv` | 部品表（37種類） |
| `tineebee_panel2_cpl.csv` | 部品の位置（228点） |

`hardware/fab/jlcpcb_single/` は1枚だけのデータで、参考用です。1枚のままでは小さすぎて、この注文方法では組み立てを受け付けてもらえません。

### JLCPCBへの問い合わせ

中国の[輸出管制リスト](https://exportcontrol.mofcom.gov.cn/upload/uploadfile/attach/202611/19/20261119102925281.pdf)（2026年11月18日版、中国語）には、「無人航空機専用に設計した自動操縦装置」（7A103.b）があり、輸出に許可が要ります。

- **対象外と読める理由**：リストの通則では、この番号の品目は、500 kg以上を300 km以上運べる無人航空機などに関わるものとされています。TineeBeeは約62 gの室内用です。
- **それでも確かめる理由**：農業用ドローンの自動操縦装置を許可なく輸出した会社が、[処罰された例](https://finance.sina.com.cn/roll/2026-10-10/doc-iniututc2040809.shtml)（中国語）があります。JLCPCBが今、ドローン用の基板をどう扱っているかは、公開情報では確かめられませんでした。

支払う前に、JLCPCBのチャットか support@jlcpcb.com で確かめます。用途と数量は、事実に合わせて直してください。

> Hello. Before I place a PCBA order, could you confirm that you can assemble this board and ship it to Japan?
>
> It is a controller board (ESP32-S3 and IMU) for a 62 g indoor hobby drone with brushed motors and a flight time of about 6 minutes. It is for personal, non-military use. I need 4 boards (2 panels).
>
> 1. Does it need a Chinese export license (item 7A103.b, MOFCOM Announcement No. 49 of 2026)?
> 2. Which "Product Type" should I select on the quote page?

断られたときは、国内の試作実装サービスなど、中国の外で実装する会社に頼みます。ガーバーと部品位置のデータはそのまま渡せ、部品は[BOM](../bom/BOM_TineeBee.xlsx)のメーカー型番で探せます。費用と、足のない小さな部品に対応できるかは、会社ごとに確かめてください。

### 1. 基板の仕様を選ぶ

[見積もりページ](https://cart.jlcpcb.com/quote)で「Add gerber file」を押し、`tineebee_panel2_gerber.zip` を選びます。次の項目だけを変え、ほかは初期値のままにします。

| 項目 | 選ぶもの |
|---|---|
| Layers | 4 |
| Dimensions | 87 × 80 mm（自動で入る） |
| PCB Qty | 5（最小数。パネルの枚数） |
| Different Design | 1 |
| Delivery Format | **Panel by Customer** |
| PCB Thickness | **0.8mm** |
| Surface Finish | **ENIG** |
| Min via hole size/diameter | 0.3mm/(0.4/0.45mm) |
| Mark on PCB | Remove Mark |

ENIG（金メッキ）は表面が平らで、足のない小さなセンサーのはんだ付けに向きます。LeadFree HASLにすると$12ほど安くなりますが、仕上がりの平らさは劣ります。

### 2. 組み立てを頼む

「PCB Assembly」をONにします。項目名は、画面の更新で変わることがあります。

| 項目 | 選ぶもの |
|---|---|
| 種類（PCBA Type） | **Standard**（ESP32とIMUがEconomicに対応していない） |
| 面（Assembly Side） | Top |
| 枚数（PCBA Qty） | 2（パネルの枚数。基板は4枚になる） |
| Tooling holes | Added by Customer |
| Edge Rail/Fiducials | Added by Customer |
| Confirm Parts Placement | **Yes** |
| 基板の洗浄 | 頼まない（気圧センサーに液が入ると壊れるため） |

### 3. 部品と向きを確かめる

1. 部品表と部品位置のCSVを読み込ませます。37種類すべてに部品番号が割り当てられ、在庫不足がないことを確かめます。
2. 配置の画面で、次の向きを見ます。

| 部品 | 正しい向き |
|---|---|
| U1（無線モジュール） | 黄色いアンテナ部分が、基板の横から外へはみ出す |
| J3（カメラ） | 差し込み口が前の端（CAM側）を向く |
| J1（USB）、J2（バッテリー）、SW1（スイッチ） | 差し込み口やつまみが後ろの端を向く |
| J4～J8（床センサー、モーター） | 差し込み口が左右の外側を向く |
| U2～U9、D1～D9 | 1番ピンや＋－の印が、基板の印刷と合う |
| SW1（スイッチ） | 左右4か所の足が、灰色の端子の中央に乗る |

この画面は参考表示です。最終の配置は、注文の4～6時間後から「Order History」の「DFM Analysis」で見られます。「Confirm Parts Placement」の承認を求められたら、同じ点を確かめてから承認します。

### 4. 送り方を選んで注文する

日本までの送料は、0.23 kgの場合、OCSが$1.00（4～6営業日）、UPSが$9.44（3～5営業日）、DHLが$12.50（1～3営業日）と表示されました。基板の製造が始まると、組み立ては取り消せません。

### 部品が在庫切れのとき

| 部品 | 対応 |
|---|---|
| BZ1（ブザー） | 実装しなくても飛べる。電池残量の警告音は鳴らなくなる |
| D1、D7、D8（LED） | 実装しなくても飛べる。状態は操縦画面で見る |
| U8（カメラ用の1.3 V電源） | 実装しなくても飛べる。その場合、カメラはつながない |
| 抵抗とコンデンサー | 同じ値、同じ大きさ、同じ耐圧以上の品に替えられる |
| U1、U2、U4、U5 | 替えられない。入荷を待つか、JLCPCBの部品取り寄せを使う |
| U3（気圧センサー） | できれば待つ。床までの高さを測れなくなったときの予備で、なくてもシミュレーションでは問題なく飛べた |

2026年12月23日の在庫は、いちばん少ないU8で1,832個、ブザーで3,647個、IMUで4,360個、無線モジュールで8,026個でした。

## ほかの店で買う

| 品物 | 選び方 | 代わりの購入先 |
|---|---|---|
| 床センサー | 種類は **「1pc 02P AUTO」** を選ぶ。ページを開いた直後は、別の型番MTF-02が選ばれている | [メーカーの店（AliExpress）](https://ja.aliexpress.com/item/1005007883248524.html) ¥3,486、[メーカー直販](https://store.micoair.com/product/mtf-02p/) $16.50＋送料$5 |
| カメラ | **OV2640、24ピン、21 mm** の66°か120°。合計1,500円以上で送料無料。OV3660とOV5640は電圧が違うので使えない。160°はレンズが大きく、フレームに入らない | [別の店](https://ja.aliexpress.com/item/1005003906449317.html) 66° ¥1,493 |
| モーターとプロペラ | 8520（直径8.5 mm、長さ20 mm）、**軸1.0 mm**、1.25 mmの2ピンコネクタ付き。右回り2個、左回り2個 | [AliExpress 8個組](https://ja.aliexpress.com/item/1005009015169498.html) ¥2,490。軸は1.0 mmと明記。右回りと左回りが4個ずつか、店に確かめる |
| 予備プロペラ | 55 mm、穴1.0 mm。最初から買っておくと安心 | [AliExpress 20枚](https://ja.aliexpress.com/item/1005013430786663.html) ¥434 |
| ねじ | M2×8のなべ小ねじ。M2×10でもよい。M2×12は長すぎ、M2×5は短すぎる | [Yahoo!ショッピング（同じ店）](https://store.shopping.yahoo.co.jp/hcbrico/4979874133793.html) |
| 両面テープ | 厚さ1 mm前後の発泡タイプ | [カインズ KPR-12R](https://www.cainz.com/g/4550309264222.html) ¥798 |
| バッテリー | 1S、PH2.0コネクタ、18.2 × 58.3 × 7.8 mm以下 | [GNB 660 mAh](https://helimonster.jp/?pid=171345254) ¥780。写真では、基板と同じ極性 |
| フィラメント | PETGなら何でもよい | [Bambu Lab PETG HF](https://jp.store.bambulab.com/en/products/petg-hf) 1 kg ¥3,400 |

充電器は要りません。機体にUSB-Cケーブルをつなぐと充電できます。

床センサーが初期設定のままで認識されなかった場合だけ、3.3 VのUSBシリアル変換アダプター（例：[スイッチサイエンス 9780](https://www.switch-science.com/products/9780)、¥1,012）を買い足します。

## 届いたら確かめること

| 品物 | 確かめること |
|---|---|
| 基板 | 無線モジュールに技適マークと番号 `201-230385` があるか |
| モーター | 軸が1.0 mmか。赤・青の線と、黒・白の線が2個ずつか |
| プロペラ | 向きの違うものが2枚ずつあるか |
| カメラ | ケーブルの端子が24本か。頭の部分が9.0 mm角以下か |
| 床センサー | 本体にMTF-02Pとあるか。ケーブルの並び順が正しいか（マニュアルの手順4） |
| バッテリー | 極性が基板と合うか（マニュアルの手順11） |

フィラメントとUSBシリアル変換アダプターの価格は、検索結果に表示された値です。商品ページは開けませんでした。
