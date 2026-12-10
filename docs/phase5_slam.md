# フェーズ5: SLAM で部屋の地図を作る

[学習計画](learning_plan.md) のフェーズ5。台車を部屋の中で走らせながら、[フェーズ4-1](phase4_1_lidar.md) の LiDAR の距離と、[フェーズ3-1](phase3_1_odometry.md) のオドメトリから、部屋の地図を作って保存する。地図を作るのは、ROS 2 でよく使われる SLAM のパッケージ `slam_toolbox` である。台車は、[フェーズ4-2](phase4_2_avoid.md) の回避のノードで走らせる（キーボードで走らせる方法も、任意の節で示す）。保存した地図は、壁と箱の位置が分かっている部屋のものなので、ROS 2 を使わないクラスで、地図の壁と箱が本当の位置と重なるかを数値で確かめる。ここで保存した地図は、フェーズ6で、Nav2 が目的地までの道を計画するのに使う。新しい概念は、**SLAM（走りながら地図を作り、同時に地図の上での台車の位置を求める）**の1つである。

- 想定環境: Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic（Gazebo の画面を開かなくても進められる。6-5節の RViz2〈任意〉は、画面を開く）。`slam_toolbox`・`nav2_map_server`・`teleop_twist_keyboard` のパッケージを使う（4-1節で、入っているかを確かめる）
- 前提: [フェーズ4-2](phase4_2_avoid.md)（回避のノード `obstacle_avoider` で走らせる）。[フェーズ4-1](phase4_1_lidar.md)（部屋のワールドと LiDAR。このページで、箱を置いた部屋を足す）。[フェーズ3-1](phase3_1_odometry.md)（オドメトリのノード `ackermann_odometry` と、TF の `odom`）。[フェーズ2-2](phase2_2_drive_node.md)（駆動のノード `ackermann_drive`）。親プロジェクトの節は、フェーズ3-1と同じ
- 所要の目安: 1〜2コマ
- 言語: Python

> **このページの位置づけ**: 地図を作る計算そのもの（走査の重ね合わせと、位置の推定）は、`slam_toolbox` に任せ、このページでは、その考え方と、設定と、できた地図の確かめ方を学ぶ。判定のクラスは、このページの部屋の壁と箱の位置を決め打ちにした、答え合わせのためのもので、シミュレーションでだけ使える（フェーズ4-2の `clearance_meter` と同じ）。導入した `slam_toolbox` の版によっては、地図の端の壁が欠けることがある（2-6節）。そのときは、地図を作り直す（6-4節）。
>
> **期待する結果の出どころ**: 4-1節の `dpkg-query` の表示、4-2節の `ros2 pkg create` の表示、4-3節の `python3` の表示、5-4節の `gz sdf`・`colcon build`・`ros2 pkg executables` の表示、6節の launch とノードのログ・`ros2 node list`・`tf2_echo`・`ros2 topic echo`・`map_saver_cli` の表示と、判定のクラスの表示は、作成時に使い捨てのワークスペースで実際に実行して確かめたものである（Gazebo は、画面なしで起動した。launch の引数 `gz_args:='-r -s'`）。ただし、6-4節の判定の表示のうち `result: OK` の例は、作成時の予備の実験（同じ設定のファイルを、`slam_toolbox` の launch に直接渡して起動した）で保存した地図のものである。時刻・秒数・パス・ユーザー名・距離と向きの値・マスの数・地図の原点と大きさ・切り返しの回数は、実行ごと・PC の速さで変わる。端の壁が欠けるかどうかも、実行ごとに変わる（作成時は、保存した5つの地図のうち3つで欠けた）。6-3節のキーボードの操作と、6-5節の RViz2 の画面の見え方は、作成時には試しておらず、ツールのソースと設定から想定したものである。8節の誤りのときの表示のうち、`Failed to spin map subscription` は、作成時の予備の実験で起きたものである。8節のほかの誤りのときの表示は、作成時には起こしておらず、ツールの振る舞いから想定した要旨である。

## 0. 学習目標と完了条件

1. オドメトリだけで地図を描くと、走るほどゆがむ理由と、SLAM がそれを直す考え方（走査の重ね合わせと、同じ場所に戻ったときの直し）を説明できる（2-1節・2-2節）。
2. TF の木 `map → odom → base_footprint` で、`slam_toolbox` が `map → odom` を出す理由を説明できる（2-3節）。
3. 占有格子の地図の形（マス・解像度・原点、保存した画像と YAML）を説明でき、保存した地図の壁と箱を、ROS 2 を使わないクラスで本当の位置と比べられる（2-4節・4-3節）。
4. `slam_toolbox` を自分の設定で起動し、台車を走らせて地図を作り、保存できる（2-5節・5節・6節）。

**完了条件**:

- 4-3節の表示で、作り物の点のうち、半分を欠けさせた左の壁（`wall_left`）だけが `NG` になる。
- 6-2節で、約3分走らせた後の `tf2_echo map odom` の向き（`RPY (degree)` の3つ目の値）の大きさが、5° 以上になる（`slam_toolbox` が、オドメトリのずれを打ち消している）。
- 6-4節で、保存した地図を判定のクラスで確かめると、`result: OK` になる（4つの壁の覆った割合が、それぞれ 0.9 以上。2つの箱が 0.5 以上。すべての占有のマスのずれが、解像度の2倍 0.10 m 以内）。

## 1. 全体像

T1 でシミュレーション（箱を置いた部屋）を、T2 でフェーズ2-2の駆動のノードを、T3 でフェーズ3-1のオドメトリのノードを、T4 で `slam_toolbox` を起動し、T5 でフェーズ4-2の回避のノードを起動して、台車を走らせる。走らせた後、T6 で地図を保存し、判定のクラスで確かめる。

![フェーズ5で動かすものと、データの流れ。T1 の Gazebo は、箱を置いた部屋で台車を動かし、LiDAR の距離と関節の状態を出す。T1 の ros_gz_bridge が、それを /scan と /joint_states として ROS 2 へ中継する。T3 の ackermann_odometry（フェーズ3-1）は、/joint_states から位置と向きを積算し、TF の odom → base_footprint を出す。T5 の obstacle_avoider（フェーズ4-2）は、/scan を見て切り返しながら走り続けるように /cmd_vel を送り、T2 の ackermann_drive（フェーズ2-2）が、舵と後輪の指令に直して、中継を通して Gazebo へ送る。T4 の slam_toolbox は、/scan と odom → base_footprint から地図を作って /map に出し、TF の map → odom を出す。T6 の map_saver_cli は、/map を画像（room_boxes.pgm）と YAML（room_boxes.yaml）に保存し、T6 の map_checker（このページで書く）は、保存した地図の壁と箱を、本当の位置と比べる](img/phase5_flow.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart LR
    GZ["Gazebo（T1）<br/>箱を置いた部屋で台車を<br/>動かし、LiDAR を計算する"] <-- "センサの値・指令" --> BR["ros_gz_bridge（T1）<br/>Gazebo と ROS 2 の間で<br/>トピックを中継する"]
    BR -- "/joint_states" --> OD["ackermann_odometry（T3）<br/>関節の状態から位置と<br/>向きを積算する（フェーズ3-1）"]
    BR -- "/scan" --> AV["obstacle_avoider（T5）<br/>切り返しながら<br/>走り続ける（フェーズ4-2）"]
    BR -- "/scan" --> SL["slam_toolbox（T4）<br/>走りながら地図を作り、<br/>map → odom を出す"]
    OD -- "TF odom → base_footprint" --> SL
    AV -- "/cmd_vel" --> DR["ackermann_drive（T2）<br/>cmd_vel を、舵と後輪の<br/>指令に直す（フェーズ2-2）"]
    DR -- "舵と後輪の指令" --> BR
    SL -- "/map" --> SV["map_saver_cli（T6）<br/>/map を、画像と<br/>YAML に保存する"]
    SV -- "画像と YAML" --> CK["map_checker（T6）<br/>地図の壁と箱を<br/>本当の位置と比べる"]
    classDef pkg fill:#f3eefa,stroke:#7a5aa6
    classDef own fill:#fff4e5,stroke:#c77d1a
    classDef gz fill:#eef7ee,stroke:#3a8a3a
    class BR,SL,SV pkg
    class OD,AV,DR,CK own
    class GZ gz
```

紫の箱は ROS 2 のノード、橙の箱は自作のノード・プログラム、緑の箱は Gazebo（シミュレータ）である。

</details>

- **slam_toolbox**: 地図を作るノード。`/scan` の距離と、TF の `odom → base_footprint`（オドメトリが求めた台車の位置）から、部屋の地図を作って `/map` に出し、地図の上での台車の位置を、TF の `map → odom` で出す（2-2節・2-3節）。
- **map_saver_cli**: `/map` を受けて、画像と YAML のファイルに保存して終わるプログラム（Nav2 のパッケージ `nav2_map_server` に入っている）。
- **map_checker**: このページで書く、答え合わせのためのプログラム。ROS 2 を使わずに、保存したファイルを読む。
- **ackermann_drive・ackermann_odometry・obstacle_avoider**: これまでのフェーズで書いたノードを、そのまま使う。

## 2. SLAM のしくみ

### 2-1. オドメトリだけで地図を描くと、ゆがむ

LiDAR の距離は、台車から見た壁の位置である。台車の位置と向きが分かっていれば、それぞれの光線が当たった点を、部屋に固定した座標に直して、紙に点を打つように地図を描ける。台車の位置と向きには、フェーズ3-1のオドメトリ（車輪の回転と舵の角度から積算した位置）が使える。

しかし、オドメトリは、走るほど誤差がたまる（フェーズ3-1の2-4節）。とくに向きの誤差は、遠くの壁ほど大きくずらす。向きが 5° ずれていると、2 m 先の壁の点は、横に約 $2 \times \sin 5^{\circ} \approx 0.17$ m ずれる。このページの部屋を、フェーズ4-2の回避のノードで約3分走らせると、作成時は、オドメトリの向きが、約21〜26° ずれた（6-2節の `map → odom` の向き）。オドメトリの位置のままで点を打つと、同じ壁が、少しずつ回った何本もの線として描かれてしまう。

### 2-2. SLAM は、走査を重ね合わせて、位置と地図を同時に直す

**SLAM**（Simultaneous Localization and Mapping。元の語: 同時に〈Simultaneous〉、自分の位置を求め〈Localization〉、地図を作る〈Mapping〉）は、地図を作りながら、その地図の上での台車の位置も求める方法である。`slam_toolbox` は、おおまかに次の2つで、オドメトリの誤差を直す。

- **走査の重ね合わせ**（スキャンマッチング）: LiDAR の1回の走査（1周ぶんの距離）を、それまでに作った地図に、一番よく重なる位置と向きにずらして置く。オドメトリの位置は、ずらす前の見当として使う。壁の形が重なるように置くので、オドメトリの誤差がたまっても、地図はゆがみにくい。
- **ループの閉じ**（ループクロージャ）: 部屋を一回りして、前に通った場所に戻ってきたとき、今の走査と、前にその場所で取った走査が重なることに気づくと、その間のすべての走査の位置を、つじつまが合うようにまとめて直す。`slam_toolbox` は、走査の位置を点、走査どうしの重なり方を線とした図（グラフ）を作り、まとめて直す計算（最適化）をする。起動したときのログの `Using solver plugin solver_plugins::CeresSolver`（6-1節）は、この計算に使う部品の名前である。

走査は、毎回すべてを使うのではない。台車が決めた距離か向きだけ動いたときの走査を、地図に足す（2-5節の `minimum_travel_distance`・`minimum_travel_heading`）。

### 2-3. TF の木と、`map → odom`

フェーズ3-1で、走り始めた場所に固定したフレーム `odom` と、TF の `odom → base_footprint` を作った（オドメトリのノードが出す）。SLAM は、もう1つのフレーム `map`（地図に固定したフレーム）を足す。ROS の規約（[REP 105](https://www.ros.org/reps/rep-0105.html)）では、フレームは次のようにつながる。

```text
map → odom → base_footprint → base_link → …（台車の部品・lidar_link）
```

- **`odom`**: なめらかに動くが、走るほどずれる。台車の短い間の動きを見るのに向く。
- **`map`**: 地図に固定されていて、ずれない。ただし、SLAM が位置を直すたびに、台車の位置がとびとびに変わることがある。

TF の木では、1つのフレームの親は1つだけである（フェーズ3-1の2-5節）。`base_footprint` の親は、すでに `odom` なので、`slam_toolbox` は `map → base_footprint` を出せない。そこで、`slam_toolbox` は、自分が求めた地図の上の台車の位置と、オドメトリの位置の差を、`map → odom` として出す。オドメトリが正しければ、`map → odom` は0のままで、オドメトリがずれるほど、`map → odom` がそのずれを打ち消す値になる。`map` から台車までの位置は、`map → odom` と `odom → base_footprint` をつないで求める。

`slam_toolbox` は、起動したときのオドメトリの位置を、そのまま最初の位置として使うので、`map → odom` は0から始まる（`map` と `odom` が重なる）。このページでは、台車が部屋の原点に、x の正の向きで出て、オドメトリのノードもそこから数え始め、走らせる前に `slam_toolbox` を起動するので、`map` は、部屋の座標（Gazebo のワールドの座標）とほぼ同じになる。4-3節の判定のクラスは、これを前提に、地図の座標と部屋の壁の位置を、そのまま比べる。

### 2-4. 占有格子の地図

`slam_toolbox` が作る地図は、**占有格子**（Occupancy Grid）の地図である。床を、決めた大きさ（**解像度**。このページでは 0.05 m）の正方形のマスに分け、マスごとに、物がある（**占有**）・何も無い（**空き**）・まだ分からない（**未知**）の3つのどれかを決める。

`slam_toolbox`（の中で使っている地図の部品）は、走査の光線ごとに、通り抜けたマスと、当たったマスを数える。光線が、決めた回数（`min_pass_through`。既定値は2）より多く通ったマスのうち、当たった回数の割合が、決めた値（`occupancy_threshold`。既定値は 0.1）より大きいマスを占有、そうでないマスを空きにする。通った回数が足りないマスは、未知のままにする。地図は、それまでに地図に足したすべての走査から、決めた間隔（2-5節の `map_update_interval`）で作り直して、トピック `/map`（[`nav_msgs/msg/OccupancyGrid`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)）に出す。`OccupancyGrid` の主な中身は、次のとおりである。

| 中身 | 意味 |
|---|---|
| `info.resolution` | 1マスの大きさ [m] |
| `info.width`・`info.height` | 横（x の向き）と縦（y の向き）のマスの数 |
| `info.origin` | 地図の左下のマスの角の、`map` の座標での位置 |
| `data` | マスの値の並び（左下の行から、x の向きに並ぶ）。占有が 100、空きが 0、未知が −1 |

`map_saver_cli` は、`/map` を、2つのファイルに保存する（6-4節）。

- **画像**（PGM の形式。`.pgm`）: 1マスを1画素にした、白黒の画像。占有が黒（値 0）、空きが白（254）、未知が灰色（205）になる。画像の一番上の行は、地図の一番上（y が一番大きい行）である。
- **YAML**（`.yaml`）: 画像のファイルの名前、解像度、原点（画像の左下の画素の角の位置 x・y と向き）、画素の値を占有・空きに読み替えるしきい値（`occupied_thresh`・`free_thresh`）。

列 `col`・行 `row`（上から数える）の画素の中心の位置は、高さを `height` 画素、原点を $(o_x, o_y)$ 、解像度を $r$ とすると、次の式で求める。

$$x = o_x + (col + 0.5) r, \qquad y = o_y + (height - 1 - row + 0.5) r$$

フェーズ6の Nav2 は、この2つのファイルを読んで、地図として使う。

### 2-5. `slam_toolbox` の設定

`slam_toolbox` で、走りながら地図を作る形には、計算が追いつかないときでも、台車の位置の推定が遅れないようにする形（`online_async`。非同期）と、遅れても、届いた走査をすべて処理する形（`online_sync`。同期）がある。このページでは、PC が遅くても台車の位置が遅れない `online_async` を使う（追いつかない間の走査は、地図に使われずに捨てられることがある）。設定は、YAML のファイルに書き、起動したときに1回だけ読まれる（設定を変えたら、`slam_toolbox` を起動し直す）。このページの設定で書く項目は、次のとおりである（書かない項目は、`slam_toolbox` の既定値になる）。

| 項目 | このページの値 | 意味 |
|---|---|---|
| `odom_frame`・`map_frame`・`base_frame` | `odom`・`map`・`base_footprint` | 2-3節のフレームの名前 |
| `scan_topic` | `/scan` | LiDAR のトピック（フェーズ4-1） |
| `mode` | `mapping` | 地図を作る（作った地図の上で位置だけを求める形もある） |
| `resolution` | 0.05 | 地図の1マスの大きさ [m] |
| `max_laser_range` | 8.0 | 地図に使う距離の上限 [m]。LiDAR の上限（フェーズ4-1）に合わせた |
| `map_update_interval` | 1.0 | 地図を作り直して `/map` に出す間隔 [s] |
| `minimum_travel_distance`・`minimum_travel_heading` | 0.2・0.2 | 前に地図に足した走査から、この距離 [m] か向き [rad] だけ動いたら、次の走査を足す。既定値（0.5・0.5）は、このページの狭い部屋には粗いので、小さくした |

`use_sim_time` は、YAML ではなく launch で `true` を渡す（5-3節）。`/scan` と、オドメトリの TF の時刻は、Gazebo のシミュレーションの時刻（フェーズ1-2の2-5節）なので、`slam_toolbox` にも同じ時刻を使わせる。

### 2-6. 導入した版で、地図の端の壁が欠けることがある

作成時に導入した `slam_toolbox` の 2.8.5 では、地図の +x の端（前の壁）と +y の端（左の壁）の占有のマスが、欠けることがあった。地図の大きさ（マスの数）は、地図に足した走査の点の範囲を、解像度で割って四捨五入した数で決まる。一方、それぞれの点を置くマスの番号も、四捨五入で決まる。そのため、範囲の一番端（+x・+y の側）の点は、マスの番号が、マスの数と同じ（地図の外）になることがあり、地図に入らずに捨てられる。どれだけの幅の点が捨てられるかは、範囲を解像度で割った数の端数で決まり、実行ごとに変わる。作成時は、保存した5つの地図のうち3つで、前か左の壁の一部か全部が欠けた。

この不具合は、`slam_toolbox` の開発のブランチ（jazzy）で、地図の大きさに1マス足す形に直された（出典の「不具合と直し」）。直しを含む版が導入されていれば、欠けは起きないと考えられる（作成時には、その版を試していない）。導入した版は、次のコマンドで分かる。

```bash
ros2 pkg xml slam_toolbox --tag version
```

**期待する結果**（版は、導入した時期によって変わる）:

```text
2.8.5
```

欠けた壁は、地図の上では、壁の内側の帯が空き（白）のまま、地図の端で終わる。このページでは、4-3節の判定のクラスで、壁ごとに、見つかった長さの割合を確かめ、欠けていたら、地図を作り直す（6-4節）。

## 3. 仕様

| パッケージ | ファイル | 中身 |
|---|---|---|
| `ackermann_gazebo` | `worlds/room_boxes.sdf`（足す） | フェーズ4-1の部屋に、箱を2つ置いたワールド |
| `ackermann_navigation`（新しく作る） | `config/slam.yaml` | 2-5節の `slam_toolbox` の設定 |
| `ackermann_navigation` | `launch/slam.launch.py` | 設定のファイルと `use_sim_time` を渡して、`slam_toolbox` を起動する |
| `ackermann_navigation` | `ackermann_navigation/map_checker.py` | 判定のクラス `MapChecker`。**ROS 2 を使わない**。実行ファイル `map_checker` |

`ackermann_navigation` は、地図を作る・地図の上を走る（フェーズ6）ための設定とプログラムをまとめるパッケージである。保存した地図は、パッケージの外の `~/ros2_ws/maps/` に置く（地図は、走らせるたびに作り直すもので、ビルドするソースではないため）。

- **箱を置いた部屋**: 部屋は、フェーズ4-1と同じ（内側が x −1.5〜2.5 m、y −1.5〜1.5 m）。箱は、0.4 m 角・高さ 0.4 m の2つで、A は中心 (1.4, 0.7)、B は中心 (−0.4, −0.8) に置く。箱を左右・前後に非対称に置くのは、地図の形が、向きを変えても同じに見えないようにするためである（形が対称だと、走査の重ね合わせが、違う向きでも重なってしまうことがある）。台車は、原点に、x の正の向きで出る（フェーズ4-1と同じ）。
- `MapChecker(features, tolerance, bin_size)`: 面（名前 → 線分の並び）と、ずれの許容（既定値 0.10 m）、覆った割合を数える区間の長さ（既定値 0.05 m）を受け取る。`check(points)` は、占有のマスの中心の並びを受け取り、面ごとに、マスの数・一番大きいずれ・覆った割合を返す。
  - それぞれのマスを、一番近い面（線分）に割り当て、その距離を、マスのずれとする。
  - 面を、決めた長さの区間に分け、ずれが許容の中のマスが割り当てられた区間の数を、すべての区間の数で割った値を、**覆った割合**とする。壁が欠けていると、覆った割合が小さくなる。
- `map_checker`（実行ファイル）: 地図の YAML のパスを受け取り（無ければ、作り物の点で）、ずれの許容を解像度の2倍にして判定し、面ごとの結果と `result: OK`／`NG` を表示する。壁は覆った割合 0.9 以上、箱は 0.5 以上で、ずれが許容の中なら `OK` とする。箱を 0.5 にしたのは、箱の壁に近い側の面は、台車が回り込めず、LiDAR から見えないことがあるためである（作成時の地図では、箱の覆った割合は 0.56〜0.75 だった）。

## 4. パッケージと判定のクラス

### 4-1. 使うパッケージを確かめる

```bash
dpkg-query -W -f='${db:Status-Abbrev} ${Package} ${Version}\n' ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-teleop-twist-keyboard
```

**期待する結果**（版と日付は、導入した時期によって変わる）:

```text
ii  ros-jazzy-nav2-map-server 1.3.14-1noble.20261105.140934
ii  ros-jazzy-slam-toolbox 2.8.5-1noble.20261105.115130
ii  ros-jazzy-teleop-twist-keyboard 2.4.1-1noble.20261105.090256
```

3行とも先頭が `ii`（導入済み）なら、準備ができている。`ros-jazzy-slam-toolbox` は地図を作るパッケージ、`ros-jazzy-nav2-map-server` は地図を保存する `map_saver_cli` を含む Nav2 の部品（フェーズ6では、保存した地図を読むのにも使う）、`ros-jazzy-teleop-twist-keyboard` は、キーボードで `cmd_vel` を送るパッケージ（6-3節。任意）である。入っていないパッケージは、`no packages found matching` と表示される。入っていなければ、次のコマンドで導入する（`sudo` のパスワードを聞かれる）。

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-teleop-twist-keyboard
```

### 4-2. パッケージを作る

```bash
cd ~/ros2_ws/src

ros2 pkg create --build-type ament_python --license Apache-2.0 ackermann_navigation

mkdir -p ackermann_navigation/launch ackermann_navigation/config
```

**期待する結果**（`ros2 pkg create` の表示の抜粋）:

```text
going to create a new package
package name: ackermann_navigation
destination directory: /home/<ユーザー名>/ros2_ws/src
package format: 3
version: 0.0.0
description: TODO: Package description
maintainer: ['<ユーザー名> <<ユーザー名>@todo.todo>']
licenses: ['Apache-2.0']
build type: ament_python
dependencies: []
creating folder ./ackermann_navigation
creating ./ackermann_navigation/package.xml
```

この後に、フェーズ1-1の `ackermann_description` と同じ並びで、`creating` の行が続く。

### 4-3. 判定のクラスを書いて、作り物の点で確かめる

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/map_checker.py`

```python
import math
import os
import sys

import yaml

# 箱を置いた部屋（room_boxes.sdf）の壁の内側の面と、箱の4つの面。名前 → 線分（(x0, y0), (x1, y1)）の並び
ROOM_BOXES = {
    'wall_back': [((-1.5, -1.5), (-1.5, 1.5))],
    'wall_front': [((2.5, -1.5), (2.5, 1.5))],
    'wall_right': [((-1.5, -1.5), (2.5, -1.5))],
    'wall_left': [((-1.5, 1.5), (2.5, 1.5))],
    'box_a': [((1.2, 0.5), (1.6, 0.5)), ((1.6, 0.5), (1.6, 0.9)),
              ((1.6, 0.9), (1.2, 0.9)), ((1.2, 0.9), (1.2, 0.5))],
    'box_b': [((-0.6, -1.0), (-0.2, -1.0)), ((-0.2, -1.0), (-0.2, -0.6)),
              ((-0.2, -0.6), (-0.6, -0.6)), ((-0.6, -0.6), (-0.6, -1.0))],
}


# 地図の YAML と画像を読み、解像度と、占有のマスの中心の座標 [m] の並びを返す。
def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    image = os.path.join(os.path.dirname(yaml_path), meta['image'])
    width, height, pixels = read_pgm(image)
    resolution = meta['resolution']
    origin_x, origin_y = meta['origin'][0], meta['origin'][1]
    points = []
    for row in range(height):
        for col in range(width):
            occupancy = (255 - pixels[row * width + col]) / 255.0
            if occupancy >= meta['occupied_thresh']:
                x = origin_x + (col + 0.5) * resolution
                y = origin_y + (height - 1 - row + 0.5) * resolution
                points.append((x, y))
    return resolution, points


# PGM の画像（P5 の形式）を読み、幅・高さ・画素の値の並び（上の行から）を返す。
def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    fields = []
    pos = 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] != b'\n':
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        fields.append(data[start:pos])
    width, height = int(fields[1]), int(fields[2])
    return width, height, data[pos + 1:pos + 1 + width * height]


# 点 p から線分 a-b への距離と、線分の上で一番近い位置（a からの長さ [m]）を返す。
def project(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (length * length)
    t = min(max(t, 0.0), 1.0)
    qx, qy = a[0] + t * dx, a[1] + t * dy
    return math.hypot(p[0] - qx, p[1] - qy), t * length


# 地図の占有のマスを、本当の壁・箱の面と比べる（ずれと、面のうち見つかった割合を求める）。
class MapChecker:
    # 面（名前 → 線分の並び）と、ずれの許容 [m]、覆った割合を数える区間の長さ [m] を受け取る。
    def __init__(self, features, tolerance=0.10, bin_size=0.05):
        self.features = features
        self.tolerance = tolerance
        self.bin_size = bin_size
        # 線分ごとの区間の数（線分の長さを区間の長さで割り、切り上げる）
        self.bins = {name: [math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / bin_size - 1e-9)
                            for a, b in segments] for name, segments in features.items()}

    # 占有のマスの中心の並びから、面ごとのマスの数・一番大きいずれ・覆った割合を求めて返す。
    def check(self, points):
        result = {name: {'cells': 0, 'max_error': 0.0, 'found': set()} for name in self.features}
        for p in points:
            best = None
            for name, segments in self.features.items():
                for i, (a, b) in enumerate(segments):
                    d, s = project(p, a, b)
                    if best is None or d < best[0]:
                        best = (d, name, i, s)
            d, name, i, s = best
            r = result[name]
            r['cells'] += 1
            r['max_error'] = max(r['max_error'], d)
            if d <= self.tolerance:
                r['found'].add((i, min(int(s / self.bin_size), self.bins[name][i] - 1)))
        for name in self.features:
            result[name]['coverage'] = len(result[name].pop('found')) / sum(self.bins[name])
        return result


# 作り物の点: 面に沿って 0.05 m ごとに置き、x と y を 0.03 m ずらす。左の壁は、x が 0.5 m より小さい所だけに置く。
def demo_points(features):
    points = []
    for name, segments in features.items():
        for a, b in segments:
            n = round(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05)
            for k in range(n):
                x = a[0] + (b[0] - a[0]) * (k + 0.5) / n + 0.03
                y = a[1] + (b[1] - a[1]) * (k + 0.5) / n + 0.03
                if name != 'wall_left' or x < 0.5:
                    points.append((x, y))
    return points


# 地図の YAML のパスを受け取り（無ければ作り物の点で）、面ごとの結果と、完了条件を満たすかを表示する。
def main():
    if len(sys.argv) > 1:
        resolution, points = load_map(sys.argv[1])
    else:
        resolution, points = 0.05, demo_points(ROOM_BOXES)
    checker = MapChecker(ROOM_BOXES, tolerance=2 * resolution)
    result = checker.check(points)
    print(f'resolution={resolution:.3f} m, occupied cells={len(points)}, '
          f'tolerance={checker.tolerance:.3f} m')
    print('feature     cells  max_error  coverage')
    ok = True
    for name, r in result.items():
        need = 0.9 if name.startswith('wall') else 0.5
        good = r['max_error'] <= checker.tolerance and r['coverage'] >= need
        ok = ok and good
        print(f'{name:10s} {r["cells"]:6d} {r["max_error"]:9.3f} {r["coverage"]:9.2f}'
              f'  {"OK" if good else "NG"}')
    print('result:', 'OK' if ok else 'NG')


if __name__ == '__main__':
    main()
```

**`map_checker.py` の解説**

- **`ROOM_BOXES`**: 3節の部屋の、4つの壁の内側の面と、2つの箱の4つの面を、線分で書いた。LiDAR が当たるのは、壁の内側の面と、箱の外側の面なので、その面を線分にする。ほかのワールドの地図を確かめるときは、ここを書き換える。
- **`load_map`**: YAML を [PyYAML](https://pyyaml.org/wiki/PyYAMLDocumentation)（`yaml`。ROS 2 と一緒に入っている）で読み、画像の画素ごとに、占有かどうかを決めて、マスの中心の座標（2-4節の式）を集める。画素の値 $p$ を、 $(255 - p) / 255$ で「物がある度合い」に直し、YAML の `occupied_thresh`（0.65）以上なら占有とする（Nav2 が地図のファイルを読むときの読み替えと同じ。占有の黒 0 は 1.0、空きの白 254 は約 0.004、未知の灰色 205 は約 0.2 になる）。
- **`read_pgm`**: PGM の画像は、先頭に、文字で、形式（`P5`）・幅・高さ・画素の値の最大（`255`）が空白で区切って書かれ、その後に、画素の値が1画素1バイトで、上の行から並ぶ。`#` で始まる行は、注記として飛ばす。画像を読むほかのライブラリを入れずに済むように、自分で読んだ。
- **`project`**: 点から線分に下ろした垂線の足（線分の外なら、近いほうの端）までの距離と、線分の始まりからの長さを返す。
- **`check`**: マスごとに、すべての線分との距離を求め、一番近い線分に割り当てる。ずれが許容の中なら、その線分の、何番目の区間（`bin_size` ごと）に入るかを記録する。最後に、記録した区間の数を、すべての区間の数で割って、覆った割合にする。区間の番号は、線分の端ちょうどの点が外にはみ出さないように、最後の区間の番号までに収める。
- **`demo_points`**: 地図が無くても判定を試せるように、面に沿って点を並べた、作り物の点を作る。マスの中心がずれる様子をまねて、x と y を 0.03 m ずらし、左の壁だけ、半分（x が 0.5 m より大きい所）を欠けさせる。
- **`main`**: 引数があれば地図を読み、無ければ作り物の点を使う。ずれの許容を、解像度の2倍にする（学習計画の完了条件の案）。

まず、引数を付けずに実行して、作り物の点で確かめる。

```bash
python3 ~/ros2_ws/src/ackermann_navigation/ackermann_navigation/map_checker.py
```

**期待する結果**:

```text
resolution=0.050 m, occupied cells=303, tolerance=0.100 m
feature     cells  max_error  coverage
wall_back      59     0.030      0.98  OK
wall_front     61     0.030      1.00  OK
wall_right     79     0.030      0.99  OK
wall_left      40     0.030      0.50  NG
box_a          32     0.030      0.94  OK
box_b          32     0.030      0.94  OK
result: NG
```

- **`cells`**: その面に割り当てたマスの数。点は、壁の長さ 3 m・4 m と箱の周り 1.6 m に、0.05 m ごとに 60・80・32 個ずつ置いた（左の壁は、半分を欠けさせた）が、ずらしたことで、角の近くの点の一部が隣の面に割り当てられ、置いた数と少し違う数になった。
- **`max_error`**: どの面も 0.030 m で、ずらした 0.03 m が、面と垂直な向きのずれとして出ている。
- **`coverage`**: 左の壁だけが 0.50 で、半分を欠けさせたことが分かる（完了条件）。ほかの面のいくつかが 1.00 に少し届かないのは、ずらしたことで、面の端の区間に点が入らなかったためである。

> 課題: `demo_points` の2か所の `0.03` を `0.12` に変えて実行し、すべての面が `NG` になることを確かめる（ずれが許容の 0.10 m を超えるので、`max_error` が 0.10 を超え、許容の中の点がほとんど無くなって、`coverage` も0に近くなる。作成時は、0.00〜0.06 になった）。確かめたら、元に戻す。

## 5. ワールドと設定を書く

### 5-1. 箱を置いた部屋のワールド

フェーズ4-1の部屋のワールドに、箱を2つ置いたワールドを、別のファイルとして書く（フェーズ4-1・4-2の部屋は、そのまま残す）。フェーズ4-1の `room.sdf` から変えたのは、先頭の注記、`<world>` の名前、最後の `boxes` の模型である。

ファイル: `~/ros2_ws/src/ackermann_gazebo/worlds/room_boxes.sdf`

```xml
<?xml version="1.0"?>
<!-- 部屋のワールドに、箱を2つ置いたもの（フェーズ5で地図を作る。台車は原点に、x の正の向きで出る） -->
<sdf version="1.9">
  <world name="room_boxes">
    <!-- 物理の計算の刻み（0.001秒）と、実時間との速さの比 -->
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <!-- LiDAR 等のセンサの値を計算する（LiDAR は、描画エンジン ogre2 で計算する） -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- 地面 -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- 部屋の4つの壁（厚さ 0.1 m、高さ 0.4 m）。内側は x が −1.5〜2.5 m、y が −1.5〜1.5 m -->
    <model name="room_walls">
      <static>true</static>
      <link name="link">
        <collision name="front_collision"><pose>2.55 0 0.2 0 0 0</pose><geometry><box><size>0.1 3.2 0.4</size></box></geometry></collision>
        <visual name="front_visual"><pose>2.55 0 0.2 0 0 0</pose><geometry><box><size>0.1 3.2 0.4</size></box></geometry></visual>
        <collision name="back_collision"><pose>-1.55 0 0.2 0 0 0</pose><geometry><box><size>0.1 3.2 0.4</size></box></geometry></collision>
        <visual name="back_visual"><pose>-1.55 0 0.2 0 0 0</pose><geometry><box><size>0.1 3.2 0.4</size></box></geometry></visual>
        <collision name="left_collision"><pose>0.5 1.55 0.2 0 0 0</pose><geometry><box><size>4.2 0.1 0.4</size></box></geometry></collision>
        <visual name="left_visual"><pose>0.5 1.55 0.2 0 0 0</pose><geometry><box><size>4.2 0.1 0.4</size></box></geometry></visual>
        <collision name="right_collision"><pose>0.5 -1.55 0.2 0 0 0</pose><geometry><box><size>4.2 0.1 0.4</size></box></geometry></collision>
        <visual name="right_visual"><pose>0.5 -1.55 0.2 0 0 0</pose><geometry><box><size>4.2 0.1 0.4</size></box></geometry></visual>
      </link>
    </model>
    <!-- 障害物の箱（0.4 m 角、高さ 0.4 m）。A は中心 (1.4, 0.7)、B は中心 (-0.4, -0.8) -->
    <model name="boxes">
      <static>true</static>
      <link name="link">
        <collision name="a_collision"><pose>1.4 0.7 0.2 0 0 0</pose><geometry><box><size>0.4 0.4 0.4</size></box></geometry></collision>
        <visual name="a_visual"><pose>1.4 0.7 0.2 0 0 0</pose><geometry><box><size>0.4 0.4 0.4</size></box></geometry></visual>
        <collision name="b_collision"><pose>-0.4 -0.8 0.2 0 0 0</pose><geometry><box><size>0.4 0.4 0.4</size></box></geometry></collision>
        <visual name="b_visual"><pose>-0.4 -0.8 0.2 0 0 0</pose><geometry><box><size>0.4 0.4 0.4</size></box></geometry></visual>
      </link>
    </model>
  </world>
</sdf>
```

- **`<world name="room_boxes">`**: ワールドの名前を、フェーズ4-1の `room` と分けた。
- **`boxes`**: 2つの箱を、1つの動かない模型（`<static>true</static>`）の中の、2組の当たりの形（`collision`）と見た目（`visual`）として置いた。`<pose>` は箱の中心の位置で、高さ 0.4 m の箱の中心は、地面から 0.2 m の高さにある。LiDAR（地面から 0.10 m。フェーズ4-1）の光線は、箱の側面に当たる。

`ackermann_gazebo` の `setup.py` は、直さない（フェーズ4-1で、`worlds/` の `.sdf` のファイルを、すべて `install/` へコピーするように書いた）。

### 5-2. `slam_toolbox` の設定

ファイル: `~/ros2_ws/src/ackermann_navigation/config/slam.yaml`

```yaml
# slam_toolbox の設定（ここに書かない項目は、slam_toolbox の既定値になる）
slam_toolbox:
  ros__parameters:
    # 座標の名前と、LiDAR のトピック
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: /scan
    # 地図を作る（mapping）
    mode: mapping
    # 地図の1マスの大きさ [m] と、地図に使う距離の上限 [m]（LiDAR の上限に合わせる）
    resolution: 0.05
    max_laser_range: 8.0
    # 地図を作り直して配る間隔 [s]
    map_update_interval: 1.0
    # 前の走査から、この距離 [m] か向き [rad] だけ動いたら、次の走査を地図に足す
    minimum_travel_distance: 0.2
    minimum_travel_heading: 0.2
```

一番上の `slam_toolbox:` は、設定を渡すノードの名前である（`slam_toolbox` の launch が、ノードにこの名前を付ける）。その下の `ros__parameters:`（`_` が2つ）の下に、2-5節の項目を書く。

### 5-3. `slam_toolbox` を起動する launch のファイル

`slam_toolbox` は、`online_async` の形で起動する launch のファイル `online_async_launch.py` を用意している。このページの launch のファイルは、それを読み込み、設定のファイルのパスと `use_sim_time` を渡すだけにする。

ファイル: `~/ros2_ws/src/ackermann_navigation/launch/slam.launch.py`

```python
"""この教材の設定で、slam_toolbox（走りながら地図を作る）を起動する。"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """slam_toolbox の launch を、設定のファイルとシミュレーションの時刻を渡して読み込む。"""
    slam_launch = PathJoinSubstitution(
        [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])
    params = PathJoinSubstitution(
        [FindPackageShare('ackermann_navigation'), 'config', 'slam.yaml'])
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={'slam_params_file': params,
                              'use_sim_time': 'true'}.items()),
    ])
```

- **`IncludeLaunchDescription`**: ほかのパッケージの launch のファイルを読み込む（フェーズ1-2で、Gazebo の launch を読み込んだのと同じ）。`online_async_launch.py` の引数 `slam_params_file`（設定のファイル）と `use_sim_time` に、値を渡す。
- `online_async_launch.py` は、`slam_toolbox` を、ライフサイクルを持つノード（起動した後に、設定 → 動作の順に状態を移すノード）として起動し、自動で動作の状態まで進める（6-1節のログの `Configuring`・`Activating`）。ライフサイクルは、フェーズ6の Nav2 で詳しく扱う。

### 5-4. パッケージの設定と、ビルド

`launch/` と `config/` のファイルが `install/` へコピーされ、`map_checker` を `ros2 run` で起動できるように、`setup.py` を直す。足したのは、`from glob import glob` の行と、`data_files` の最後の2行と、`console_scripts` の1行である。

ファイル: `~/ros2_ws/src/ackermann_navigation/setup.py`

```python
from glob import glob

from setuptools import find_packages, setup

package_name = 'ackermann_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='<ユーザー名>',
    maintainer_email='<ユーザー名>@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'map_checker = ackermann_navigation.map_checker:main',
        ],
    },
)
```

`maintainer` と `maintainer_email` は、`ros2 pkg create` が書いた値のままでよい。

`package.xml` には、実行するときに使うパッケージを足す（`<license>` の行の後、`<test_depend>` の行の前）。`python3-yaml` は、`map_checker.py` が使う PyYAML である。

ファイル: `~/ros2_ws/src/ackermann_navigation/package.xml`（足す行）

```xml
  <exec_depend>slam_toolbox</exec_depend>
  <exec_depend>nav2_map_server</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>python3-yaml</exec_depend>
```

ワールドの書き方を確かめてから、2つのパッケージをビルドする。

```bash
gz sdf -k ~/ros2_ws/src/ackermann_gazebo/worlds/room_boxes.sdf

cd ~/ros2_ws

colcon build --symlink-install --packages-select ackermann_gazebo ackermann_navigation

source ~/ros2_ws/install/setup.bash

ros2 pkg executables ackermann_navigation
```

**期待する結果**（`colcon build` の表示は省いた）:

```text
Valid.
ackermann_navigation map_checker
```

`Valid.` は、`gz sdf -k` が、ワールドのファイルに書き方の誤りを見つけなかったことを表す。2行目は、`map_checker` が、`ackermann_navigation` の実行ファイルとして登録されたことを表す。

## 6. 動かす

### 6-1. 起動する

T1 で、箱を置いた部屋のワールドを開いてシミュレーションを起動する。`world:=` には、ワールドのファイルのパスを渡す（フェーズ4-1の5-3節）。`ros2 pkg prefix --share ackermann_gazebo` は、`install/` の中の `ackermann_gazebo` の `share` のフォルダのパスを表示するので、`$( … )` で、その後に `/worlds/room_boxes.sdf` をつなぐ。T2 でフェーズ2-2の駆動のノードを、T3 でフェーズ3-1のオドメトリのノードを、T4 で `slam_toolbox` を起動する。

```bash
# T1
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_gazebo sim.launch.py world:=$(ros2 pkg prefix --share ackermann_gazebo)/worlds/room_boxes.sdf

# T2
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive ackermann_drive

# T3
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive ackermann_odometry

# T4
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_navigation slam.launch.py
```

**期待する結果**（T4 の表示の抜粋。時刻・pid は実行ごとに変わる。T1〜T3 の表示は、フェーズ4-1の6-1節・フェーズ2-2の6-1節・フェーズ3-1の6-1節と同じ）:

```text
[INFO] [async_slam_toolbox_node-1]: process started with pid [14085]
[async_slam_toolbox_node-1] [INFO] [1795787224.991072696] [slam_toolbox]: Configuring
[async_slam_toolbox_node-1] [INFO] [1795787225.498594990] [slam_toolbox]: Using solver plugin solver_plugins::CeresSolver
[INFO] [launch.user]: [LifecycleLaunch] Slamtoolbox node is activating.
[async_slam_toolbox_node-1] [INFO] [1795787225.733892979] [slam_toolbox]: Activating
[async_slam_toolbox_node-1] Info: clipped range threshold to be within minimum and maximum range!
[async_slam_toolbox_node-1] Registering sensor: [Custom Described Lidar]
```

- **`Configuring`・`Activating`**: ライフサイクルのノードが、設定の状態から、動作の状態へ進んだ（5-3節）。
- **`Using solver plugin solver_plugins::CeresSolver`**: 2-2節の、まとめて直す計算に使う部品の名前。
- **`clipped range threshold ...`**: 地図に使う距離の上限を、LiDAR の測れる範囲の中に収めた、という知らせで、誤りではない。
- **`Registering sensor: [Custom Described Lidar]`**: 最初の `/scan` を受けて、LiDAR を登録した。この行が出れば、`/scan` と TF が `slam_toolbox` に届いている。

別のターミナル（T6）で、ノードの一覧と、`map` から台車までの TF を見る。

```bash
# T6
source ~/ros2_ws/install/setup.bash

ros2 node list

ros2 run tf2_ros tf2_echo map base_footprint
```

**期待する結果**（`tf2_echo` の表示は抜粋。`launch_ros`・`transform_listener_impl` の後の数字は、実行ごとに変わる）:

```text
$ ros2 node list
/ackermann_drive
/ackermann_odometry
/launch_ros_14057
/robot_state_publisher
/ros_gz_bridge
/slam_toolbox
/transform_listener_impl_5902feff5350
$ ros2 run tf2_ros tf2_echo map base_footprint
At time 4.700000000
- Translation: [-0.000, -0.000, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
```

- `/slam_toolbox` が、一覧に加わった。`/launch_ros_…` は、T4 の launch が、`slam_toolbox` の状態を移す（5-3節）ために作るノード、`/transform_listener_impl_…` は、TF を受けるノード（この中では `slam_toolbox`）が、TF を受けるために作る付き添いのノードである。
- **`map → base_footprint`**: 台車は、まだ原点に止まっているので、位置も向きも0である。`map` と `odom` と台車が、同じ場所にある（2-3節）。`At time` は、シミュレーションの時刻 [s] である。

確かめたら、T6 の `tf2_echo` を `Ctrl+C` で止める。

### 6-2. 回避のノードで走らせる

T5 で、フェーズ4-2の回避のノードを起動する。

```bash
# T5
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive obstacle_avoider
```

台車は、壁や箱の手前で切り返しながら、部屋の中を走り続ける。約3分走らせてから、T5 を `Ctrl+C` で止める（台車は、1.0秒後に、駆動のノードの時間切れで止まる）。

**期待する結果**（T5 の表示の抜粋。時刻・距離・切り返しの場所は、実行ごとに変わる）:

```text
[INFO] [1795787261.988606747] [obstacle_avoider]: forward -> stop (front=0.50 m, back=2.28 m)
[INFO] [1795787262.449243875] [obstacle_avoider]: stop -> reverse (front=0.48 m, back=2.29 m)
[INFO] [1795787264.949446850] [obstacle_avoider]: reverse -> turn (front=0.92 m, back=1.44 m)
[INFO] [1795787265.649505858] [obstacle_avoider]: turn -> forward (front=1.02 m, back=1.51 m)
[INFO] [1795787270.949651824] [obstacle_avoider]: forward -> stop (front=0.49 m, back=0.63 m)
[INFO] [1795787271.449523651] [obstacle_avoider]: stop -> reverse (front=0.49 m, back=0.64 m)
```

フェーズ4-2の6-2節と同じく、壁や箱の手前で止まり、直進・停止・切り返しを繰り返す。作成時は、約3分の間に、切り返し（`forward -> stop`）が14回あった。

T5 を止めたら、T6 で、`map` から `odom` への TF を見る。

```bash
# T6
ros2 run tf2_ros tf2_echo map odom
```

**期待する結果**（抜粋。値は実行ごとに変わる）:

```text
At time 202.300000000
- Translation: [0.248, 0.407, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, -0.221, 0.975]
- Rotation: in RPY (radian) [0.000, 0.000, -0.446]
- Rotation: in RPY (degree) [0.000, 0.000, -25.562]
```

`map → odom` の向きが −25.6° で、大きさが 5° 以上になった（完了条件）。オドメトリ（`odom` の上の台車の位置）は、約3分の間に向きが約26° ずれていて、`slam_toolbox` が、そのずれを `map → odom` で打ち消している（2-3節）。作成時の3回の記録では、向きのずれは約21〜26° だった。確かめたら、T6 の `tf2_echo` を `Ctrl+C` で止める。

6-3節を試さないときは、6-4節へ進む（T1〜T4 は止めない）。

### 6-3. キーボードで走らせる（任意）

6-2節の回避のノードの代わりに、キーボードで台車を運転して地図を作ることもできる。走る道を自分で選べるので、箱の裏側や部屋の隅を、狙って見せられる。6-2節で回避のノードを走らせた後なら、地図を始めから作るため、T5・T4・T3・T2・T1 をすべて `Ctrl+C` で止めてから、6-1節のとおり T1〜T4 を起動し直す。T5 で、`teleop_twist_keyboard` を起動する。

```bash
# T5
source ~/ros2_ws/install/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.5
```

`teleop_twist_keyboard` は、押したキーに応じた `cmd_vel` を送るノードである。`speed`（既定値 0.5 m/s）と `turn`（既定値 1.0 rad/s）は、送る `v` と `ω` の大きさで、ここでは、フェーズ4-2の切り返しと同じ曲がり方（ $0.5 / 0.2 = 2.5$ 。曲がれる上限 2.686 より少し小さい。フェーズ2-1の2-4節）になるように小さくした。

| キー | `v` | `ω` | 台車の動き |
|---|---|---|---|
| `i` | 0.2 | 0 | まっすぐ進む |
| `u`・`o` | 0.2 | 0.5・−0.5 | 進みながら、左・右へ曲がる |
| `,` | −0.2 | 0 | まっすぐ下がる |
| `.`・`m` | −0.2 | 0.5・−0.5 | 下がりながら、向きを左回り・右回りに変える（舵は、それぞれ右・左に切る。フェーズ4-2の2-2節） |
| `j`・`l` | 0 | 0.5・−0.5 | 動かない（`v` が0なので、駆動のノードは曲率を0にし、T2 に `cannot turn as commanded` の警告を出す。アッカーマン式の台車は、その場で向きを変えられない。フェーズ2-1の2-5節） |
| `k` など | 0 | 0 | 止まる |

**期待する結果**: T5 に、キーの割り当ての説明と、`currently:` の後に `speed 0.20` と `turn 0.50` がタブで区切られた行が出る。T5 のターミナルを選んだ状態で、キーを押し続ける間、台車が動く。`teleop_twist_keyboard` は、キーを1回押すたびに `cmd_vel` を1回送り、押していない間は送らないので、キーを放すと、駆動のノードの時間切れ（1.0秒。フェーズ2-2の2-2節）で止まる。部屋を一回りし、2つの箱の周りも通るように、約3分走らせたら、`Ctrl+C` で止める。

### 6-4. 地図を保存して確かめる

T6 で、地図を保存するフォルダを作り、`map_saver_cli` で、`/map` を `~/ros2_ws/maps/room_boxes`（`.pgm` と `.yaml`）に保存する。

```bash
# T6
mkdir -p ~/ros2_ws/maps

ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/maps/room_boxes --ros-args -p use_sim_time:=true -p save_map_timeout:=5.0
```

- **`-f`**: 保存するファイルの名前（拡張子を除く）。
- **`use_sim_time:=true`**: `map_saver_cli` も、シミュレーションの時刻を使う。
- **`save_map_timeout:=5.0`**: `/map` を待つ時間 [s]。既定値（2秒）では、PC が重いと間に合わずに失敗することがある（8節）。

**期待する結果**（抜粋。時刻は実行ごとに変わる。`<ユーザー名>` の部分は、PC のユーザー名になる）:

```text
[INFO] [1795787467.033819623] [map_saver]: Saving map from 'map' topic to '/home/<ユーザー名>/ros2_ws/maps/room_boxes' file
[WARN] [1795787467.033879946] [map_saver]: Free threshold unspecified. Setting it to default value: 0.250000
[WARN] [1795787467.033887875] [map_saver]: Occupied threshold unspecified. Setting it to default value: 0.650000
[WARN] [1795787468.957109591] [map_io]: Image format unspecified. Setting it to: pgm
[INFO] [1795787468.957223437] [map_io]: Received a 81 X 61 map @ 0.05 m/pix
[INFO] [1795787469.003074597] [map_io]: Map saved
[INFO] [1795787469.003093323] [map_saver]: Map saved successfully
```

- **`WARN` の3行**: しきい値と画像の形式を指定しなかったので、既定値を使った、という知らせで、誤りではない。このしきい値（空き 0.25・占有 0.65）は、`/map` のマスの値（0〜100）を、空き・占有・未知の画素に振り分けるためのものである（`slam_toolbox` の地図のマスは、0・100・−1 のどれかなので、そのまま白・黒・灰色になる）。
- **`Received a 81 X 61 map @ 0.05 m/pix`**: 横 81・縦 61 マス、1マス 0.05 m の地図を受け取った。地図の大きさは、LiDAR が当たった点の範囲（壁の内側の面から面まで、約 4 m × 3 m）を、解像度で割って四捨五入した数（2-6節）で、 $4 / 0.05 = 80$ ・ $3 / 0.05 = 60$ に近い。点の位置のばらつきで、範囲が少し広くなると、1つ多くなる。
- **`Map saved successfully`**: 保存できた。

保存した YAML を見て、判定のクラスで確かめる。

```bash
# T6
source ~/ros2_ws/install/setup.bash

cat ~/ros2_ws/maps/room_boxes.yaml

ros2 run ackermann_navigation map_checker ~/ros2_ws/maps/room_boxes.yaml
```

**期待する結果**（`cat` の表示。原点の値は実行ごとに変わる）:

```text
image: room_boxes.pgm
mode: trinary
resolution: 0.050
origin: [-1.517, -1.543, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

2-4節の YAML である。`mode: trinary` は、画像を、占有・空き・未知の3つの値で保存したことを表す。`occupied_thresh` と `free_thresh` は、地図を読む側（4-3節の判定のクラスや、フェーズ6の Nav2）が画素の値を読み替えるためのしきい値で、`trinary` の形では、保存のときの表示のしきい値とは関係なく、黒・白・灰色を正しく読み分けられる決まった値（0.65・0.196）が書かれる。原点 (−1.517, −1.543) は、地図の左下の角で、部屋の後ろの壁（x＝−1.5）と右の壁（y＝−1.5）の、少し外側にある。

**期待する結果**（`map_checker` の表示。欠けが無かったときの例。値は実行ごとに変わる）:

```text
resolution=0.050 m, occupied cells=495, tolerance=0.100 m
feature     cells  max_error  coverage
wall_back     116     0.052      0.98  OK
wall_front     61     0.048      0.98  OK
wall_right    157     0.051      0.99  OK
wall_left      81     0.049      1.00  OK
box_a          44     0.052      0.69  OK
box_b          36     0.052      0.56  OK
result: OK
```

- **`max_error`**: どの面も、ずれが 0.05 m ほどで、解像度の2倍 0.10 m より小さい（完了条件）。ずれには、マスの大きさ（0.05 m。マスの中心と面の間に、最大で半マスの差が出る）と、走査の位置の推定の誤差が含まれる。
- **`coverage`**: 4つの壁は 0.98 以上で、欠けが無い。箱は 0.56 と 0.69 で、壁に近い側の面の一部が見えていない（3節）。
- **`result: OK`**: 完了条件を満たした。

**期待する結果**（`map_checker` の表示。左の壁が欠けたときの例）:

```text
resolution=0.050 m, occupied cells=386, tolerance=0.100 m
feature     cells  max_error  coverage
wall_back     118     0.058      1.00  OK
wall_front     61     0.020      1.00  OK
wall_right    136     0.032      0.99  OK
wall_left       2     0.018      0.03  NG
box_a          40     0.058      0.75  OK
box_b          29     0.058      0.59  OK
result: NG
```

左の壁（`wall_left`）の覆った割合が 0.03 で、ほとんど欠けている（2-6節）。このときは、地図を作り直す。T4・T3・T2・T1 の順に `Ctrl+C` で止めて、6-1節のとおり起動し直し、6-2節（または6-3節）で走らせてから、もう一度保存して確かめる。T4 の `slam_toolbox` だけを起動し直すと、`map` が、ずれたままの `odom` に重なり（2-3節）、地図が部屋の座標から回ってしまうので、T1 から起動し直す。作成時は、保存した5つの地図のうち2つが `result: OK` だった。保存のたびに、同じファイル名に上書きされる。

確かめ終わったら、6-5節を試さないときは、T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

### 6-5. RViz2 で地図を見る（任意）

RViz2 で、地図ができていく様子を見る。6-4節まで終えた後なら、T4・T3・T2・T1 を `Ctrl+C` で止め、6-1節のとおり T1〜T4 を起動し直す。T5 で台車を走らせる（6-2節・6-3節）前に、T7 で RViz2 を起動しておく。

```bash
# T7
source ~/ros2_ws/install/setup.bash

rviz2 --ros-args -p use_sim_time:=true
```

左の「Global Options」の「Fixed Frame」を `map` にする。左下の「Add」から「TF」を足す。もう一度「Add」を押し、「By topic」のタブで `/map` の下の「Map」を選んで「OK」を押す。同じように、`/scan` の下の「LaserScan」も足す。

**期待する結果**: 地図の未知のマスが灰色、空きが白っぽい色、占有が黒で描かれる。LiDAR の点が、地図の黒い壁と箱の線に重なり、TF の `map`・`odom`・`base_footprint` 等の座標の印が見える。この後、T5 で台車を走らせると、白い範囲が広がり、`odom` の印が `map` の印から離れていく（オドメトリのずれ。2-3節）。確かめ終わったら、T7・T5・T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

## 7. まとめ

- オドメトリの位置だけで LiDAR の点を打つと、オドメトリのずれで地図がゆがむ。SLAM は、走査の重ね合わせと、ループの閉じで、地図と、地図の上の台車の位置を同時に直す。
- TF の木は `map → odom → base_footprint` になる。`slam_toolbox` は、オドメトリのずれを打ち消す `map → odom` を出す。作成時は、約3分走らせると、`map → odom` の向きが約21〜26° になった。
- 占有格子の地図は、マスごとに占有・空き・未知を持ち、`map_saver_cli` で、画像（PGM）と YAML に保存する。マスの位置は、YAML の原点と解像度から求める。
- 保存した地図の壁と箱を、ROS 2 を使わないクラスで本当の位置と比べ、ずれが解像度の2倍以内で、壁が欠けていないことを確かめた。導入した `slam_toolbox`（2.8.5）では、+x・+y の端の壁が欠けることがあり、そのときは地図を作り直す。

## 8. つまずきやすい点

- **T4 に `Registering sensor` の行が出ず、地図ができない**: `/scan` か、TF の `odom → base_footprint` が届いていない。T3 のオドメトリのノードを起動しているか、`ros2 topic hz /scan` で LiDAR の値が届いているか（フェーズ4-1の8節）を確かめる。
- **`tf2_echo map …` が `Invalid frame ID "map" passed to canTransform argument target_frame - frame does not exist` を出し続ける**: `slam_toolbox` が `map` をまだ出していない。起動の直後は、最初の走査を受けるまで、この表示が数回出るのは正常である。出続けるときは、上の項目と同じく、`/scan` と TF を確かめる。
- **`slam_toolbox` が、TF の時刻が古い・新しすぎるという警告を出す**: `use_sim_time` が、ノードによって違う。5-3節の launch のとおり、`slam_toolbox` に `use_sim_time` を `true` で渡しているかを確かめる。
- **地図が二重になる、壁が何本も描かれる**: 走査の重ね合わせが、オドメトリのずれを直しきれていない。台車を速く走らせすぎる（6-3節で、`speed` を大きくした等）と起きやすい。地図を作り直し、ゆっくり走らせる。
- **`map_saver_cli` が `Failed to spin map subscription` で終わる**: 決めた時間の間に `/map` を受け取れなかった。`slam_toolbox`（T4）が動いているかを確かめ、6-4節のとおり `save_map_timeout` を付けて（PC が重いときは、10.0 等に延ばして）、もう一度保存する。
- **`map_checker` が、前の壁か左の壁の `coverage` を小さく出して `NG` になる**: 2-6節の不具合で、地図の +x・+y の端の壁が欠けた。6-4節のとおり、T1 から起動し直して、地図を作り直す。
- **`map_checker` が、箱（`box_a`・`box_b`）の面だけを `NG` にする**: 地図に箱が写っていない。T1 で `world:=` を付け忘れると、フェーズ4-1の部屋（箱が無い）が開く。`/scan` と TF は届くので、地図はできるが、箱の無い地図になる。T1 を `world:=` を付けて起動し直し、地図を作り直す。
- **`map_checker` の `max_error` が、すべての面で大きい**: 地図の `map` が、部屋の座標とずれている。`map` は、`slam_toolbox` を起動した時点の `odom` に重なる（2-3節）ので、台車を走らせてから `slam_toolbox` を起動した、`slam_toolbox` だけを起動し直した、などで、その時点のオドメトリのずれが、そのまま地図のずれになる。T1 から起動し直し、台車を走らせる前に T4 を起動する。
- **`map_checker` が `FileNotFoundError` で終わる**: YAML のパスか、YAML の `image` に書かれた画像のファイルが無い。画像は、YAML と同じフォルダから探すので、YAML と画像を、別々のフォルダに動かさない。

## 次へ

[フェーズ6-1](phase6_1_nav2_setup.md) で、Nav2 を導入して台車に合わせて設定し、このページで保存した地図の上で、経路を計画させる。[フェーズ6-2](phase6_2_navigate.md)（ゴール）で、台車を目的地まで自律で走らせる。

## 出典

このページの技術的な記述は、次の文書とソースを読んで、自分の言葉でまとめたもの（逐語の転載ではない）。サンプルのコードと設定とワールドは、この教材で書いたもの（ワールドの物理・光・地面の書き方は、フェーズ4-1と同じく、gz-sim の `empty.sdf` の既定値に合わせた）。

- SLAM と `slam_toolbox` の設定: [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)（jazzy のブランチの README と、`config/mapper_params_online_async.yaml`・`launch/online_async_launch.py`）
- 占有の判定と、地図の大きさの決め方: `slam_toolbox` の `lib/karto_sdk/include/karto_sdk/Karto.h`（作成時に導入した 2.8.5 と、jazzy のブランチ）
- 不具合と直し: jazzy のブランチのコミット「Fix walls on the +x/+y edge of the map showing as free space (#911) (#912)」（[`Karto.h` の履歴](https://github.com/SteveMacenski/slam_toolbox/commits/jazzy/lib/karto_sdk/include/karto_sdk/Karto.h)）
- フレームのつながり: [REP 105](https://www.ros.org/reps/rep-0105.html)
- 地図の保存と形式: [nav2_map_server](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_map_server)（jazzy のブランチの README と、ソースの `src/map_io.cpp`・`src/map_saver/map_saver.cpp`）
- キーボードの操作: [teleop_twist_keyboard](https://github.com/ros2/teleop_twist_keyboard)（作成時に導入した 2.4.1 のソース）
- メッセージの型: [`nav_msgs/msg/OccupancyGrid`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)
- 図（`img/phase5_flow.svg`）は、この教材で作ったもの。
