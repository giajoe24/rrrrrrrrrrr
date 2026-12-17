# 黄色い円筒の検知 メモ

| ファイル | 中身 |
| --- | --- |
| `yellow_detect.py` | 解説コメント付き（出どころ・理由・合わせ方） |
| `yellow_detect_plain.py` | 解説コメントなし（中身のコードはまったく同じ） |

## 1. 流れ

```
カラー画像
  ↓ ① HSV に変換
  ↓ ② 黄色の範囲だけ白、残りを黒にする（マスク）
  ↓ ③ 白いかたまりの外側の輪郭を探す
  ↓ ④ 小さいものを捨て、大きい順に最大5つ
  ↓ ⑤ それぞれの重心（中心）を求める
  ↓ ⑥ 中心まわりの深度の中央値 = 距離（mm）
画面：左に結果（緑の輪郭・赤い中心・「番号: 距離」）、右にマスク
ターミナル：1秒ごとに個数・距離・今の調整値
```

## 2. 参考にした公式サンプル

| 手順 | 公式 | 使った所 |
| --- | --- | --- |
| 受け取り・表示 | 課題Aの `cam_test.py`（librealsense `opencv_viewer_example.py` + realsense-ros `show_center_depth.py`） | Subscribe、`spin_once` のループ、左右に並べる表示 |
| ①② 色 | OpenCV チュートリアル「Changing Colorspaces」 | HSV + `inRange`（青 → 黄色に変更） |
| ③⑤ 輪郭・重心 | OpenCV チュートリアル「Contours : Getting Started」「Contour Features」 | `findContours`、`contourArea`、`moments` |
| 丸（任意） | OpenCV サンプル `hough_circle.py` | グレー → `medianBlur` → `HoughCircles` → 描く |
| 合わせ方 | OpenCV チュートリアル「Trackbar as the Color Palette」 | スライダーで値を変える |
| ⑥ 距離 | realsense-ros `show_center_depth.py` | 深度の値（mm）を読む |

## 3. なぜ「色 → 輪郭」が主役で、丸（HoughCircles）は任意か

- `HoughCircles` は **真円** を探す道具。中で Canny（エッジ検出）を使っている。
- 筒を斜めから見ると口は **楕円**、横から見ると **長方形** に見える → 真円の検出は外れやすい。
- 色と輪郭なら、どの向きから見ても場所がわかる。
- 真上から見下ろすカメラなら、`USE_HOUGH = True` にして丸も確認に使える
  （中心が黄色の上にある丸だけ描く＝色と形の両方そろったものだけ）。

## 4. 合わせ方（チューニング）

### 4.1 色の範囲（いちばん大事）

起動すると `tuning` ウィンドウにスライダーが出る。右のマスク（白黒）を見ながら動かす。

| 見え方 | 動かすもの |
| --- | --- |
| 筒の影の部分が黒く抜ける | `V min` を下げる、`H min` を少し下げる |
| 筒全体が黒い（見つからない） | `H min` / `H max` の範囲を広げる（まず 10〜40） |
| 机・床・肌など黄色っぽい物が白い | `S min` を上げる（鮮やかな黄色だけにする） |
| 明るい所だけ拾う | `V min` を下げる |
| 白い点々（ノイズ）が多い | `min area` を上げる |
| 遠くの筒が消える | `min area` を下げる（遠いほど小さく写る） |

参考：昼休みの暗い部屋の写真で測った値

| 場所 | H | S | V |
| --- | --- | --- | --- |
| 明るい側面 | 20〜24 | 110〜190 | 150〜210 |
| 影の側面 | 17〜19 | 190〜220 | 120〜140 |
| 内側・ふち | 20〜25 | 150〜255 | 150〜180 |

→ 初期値は `H 15〜35 / S 100〜255 / V 80〜255`。昼の照明では V が上がるので、実機で合わせ直す。

### 4.2 決めた値を残す

- ターミナルに1秒ごとに `H 15-35 S 100-255 V 80-255 area 1500` のように出る。
- 良い値になったら、ファイル上の `H_MIN` 〜 `MIN_AREA` に書き写す。
- 本番で動かすときは `TUNING = False` にすると、スライダーなしでその値を使う。

### 4.3 距離

| 見え方 | 原因と対処 |
| --- | --- |
| 距離が `---` | 中心まわりが全部「測れなかった点（0）」→ `DEPTH_WINDOW` を大きくする、近づきすぎ（D455 は約 0.4 m より近いと測れない） |
| 距離が筒より奥の値になる | 中心が筒の口の中（底まで）を見ている、または深度が位置合わせされていない |
| 距離が少しずれる | 位置合わせしていない深度を使っている → `aligned_depth_to_color` を使う |

### 4.4 丸（USE_HOUGH = True のとき）

| 見え方 | 動かすもの（`draw_hough_circles` の中） |
| --- | --- |
| 丸が出ない | `param2` を下げる（30 → 20） |
| 関係ない丸がたくさん出る | `param2` を上げる、`param1` を上げる |
| 大きさが合わない | `minRadius` / `maxRadius` を写っている口の大きさに合わせる |

## 5. 深度の位置合わせ（aligned_depth_to_color）

- カラーと深度はカメラの中で別のレンズ。そのままだと同じ座標が同じ点を指さない。
- `DEPTH_TOPIC` は `/camera/camera/aligned_depth_to_color/image_raw` にしてある。
- `ros2 topic list` に出ないときは、RealSense の起動に `align_depth.enable:=true` が必要
  （0.sensor.sh の中身を確認。勝手に変えてよいかはアドバイザーに確認）。
- とりあえず動かすだけなら、課題Aと同じ `/camera/camera/depth/image_rect_raw` でも動く。
  そのときは大きさの違いだけ直して読むので、距離はおおよそになる。

## 6. 使い方

```
# cam_test パッケージに置く場合
#   cam_test/cam_test/yellow_detect.py         （解説付き）
#   cam_test/cam_test/yellow_detect_plain.py   （解説なし）
# setup.py の console_scripts に足す
#   'yellow_detect = cam_test.yellow_detect:main',
#   'yellow_detect_plain = cam_test.yellow_detect_plain:main',
colcon build --packages-select cam_test
source install/setup.bash
ros2 run cam_test yellow_detect
```

- 先に `0.sensor.sh` でカメラを起動しておく。
- `__init__.py` には何も書かない（課題Aでコードがここに入ってエラーになった）。

## 7. 確認したこと

- 暗い部屋で撮った筒の写真で、①〜⑤が動き、筒の輪郭と中心が取れることを確認した
  （奥にあったもう1本の筒も拾えた）。
- 5本並べた作りものの画像と深度で、5つ見つかり、距離が正しく読めることを確認した。
- 深度の大きさがカラーと違う場合も、距離が読めることを確認した。
- ROS 2 とカメラはない環境なので、実機ではまだ動かしていない。
