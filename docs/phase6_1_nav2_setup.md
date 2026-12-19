# フェーズ6-1: Nav2 を台車に合わせて設定し、経路を計画させる

[学習計画](learning_plan.md) のフェーズ6-1。[フェーズ5](phase5_slam.md) で保存した地図の上で、ROS 2 の自律移動のパッケージ群 **Nav2** を、この教材のアッカーマンの台車に合わせて設定して起動する。このページでは、台車はまだ走らせず、Nav2 に「ここからあそこまでの経路」の計画だけを頼む。台車はその場で回れないので、計画される経路は、台車の曲がれる半径より急に曲がってはいけない。そこで、ROS 2 を使わないクラスで、計画された経路の曲がりの最小の半径を測り、設定した最小の回転半径を下回らないことを数値で確かめる。ここで書いた設定と launch は、[フェーズ6-2](phase6_2_navigate.md) で、目的地を与えて台車を走らせるときに、そのまま使う。新しい概念は、**曲がれる半径を考えた経路の計画**の1つである。

- 想定環境: Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic（Gazebo の画面を開かなくても進められる）。Nav2（`ros-jazzy-navigation2`）を使う（4-1節で、入っているかを確かめる）
- 前提: [フェーズ5](phase5_slam.md)（箱を置いた部屋のワールドと、保存した地図 `~/ros2_ws/maps/room_boxes.yaml`。パッケージ `ackermann_navigation`）。[フェーズ4-2](phase4_2_avoid.md)（台車の外形の長方形）。[フェーズ3-1](phase3_1_odometry.md)（オドメトリのノード `ackermann_odometry` と、TF の `odom`）。[フェーズ2-1](phase2_1_kinematics.md)（最小の回転半径 0.372 m）。親プロジェクトの節は、フェーズ3-1と同じ
- 所要の目安: 2コマ
- 言語: Python

> **このページの位置づけ**: 経路を探す計算そのものは、Nav2 の計画器に任せ、このページでは、Nav2 の部品の役割と、アッカーマンの台車に合わせる設定と、計画された経路の確かめ方を学ぶ。Nav2 には、計画器と追従器の種類がいくつもある。この教材は、台車の曲がれる半径を守る計画器（Smac Hybrid-A\*）と、後退も追える追従器（Regulated Pure Pursuit）を使う。追従器の設定もこのページで書くが、働きは、台車を走らせるフェーズ6-2で学ぶ。
>
> **期待する結果の出どころ**: 4-1節の `dpkg-query` の表示、4-2節の `python3` の表示、5-4節の `colcon build`・`ros2 pkg executables`・`ros2 launch --show-args` の表示、6節の launch とノードのログ・`tf2_echo`・`ros2 action send_goal` の表示は、作成時に使い捨てのワークスペースで実際に実行して確かめたものである（Gazebo は、画面なしで起動した。launch の引数 `gz_args:='-r -s'`）。地図は、作成時にフェーズ5の手順どおりに作り直したもので、地図の原点・大きさは、作るたびに少し変わる。時刻・pid・ID・秒数・パス・ユーザー名・座標の値の細かな桁は、実行ごとに変わる。計画された経路（点の数・長さ・前後の切り替わりの回数・最小の半径）は、同じ地図なら起動し直しても同じだったが、地図を作り直すと、変わることがある（作成時は、区間3だけが変わった）。6節の T5 以外の表示は、5-1節の `nav2.yaml` に `max_obstacle_height` を足す前の設定で実行したときのもので、6-3節の T5 の表示は、足した後の設定で、地図を作り直して実行したときのものである（足した後の設定でも、6-3節の3つの計画が成功し、6-4節の `error_code` が 208 になることを確かめた）。8節の誤りのときの表示は、作成時には起こしておらず、ツールの振る舞いから想定した要旨である。

## 0. 学習目標と完了条件

1. Nav2 の部品（地図の読み込み・自己位置の推定・計画・追従・回復・行動ツリー・ライフサイクルの管理）が、それぞれ何を受け取り、何を出すかを説明できる（2-1節）。
2. ライフサイクルのノードとアクションが、ふつうのノードとトピックとどう違うかを説明できる（2-2節）。
3. コストマップの層と、台車の外形が、計画にどう効くかを説明できる（2-3節）。
4. 計画器 Smac Hybrid-A\* が、最小の回転半径を守り、前後の切り返しを含む経路を作るしくみを説明できる（2-4節）。
5. 経路の点の並びから、曲がりの最小の半径を、ROS 2 を使わないクラスで求められる（2-6節・4-2節）。
6. Nav2 を自分の設定で起動し、計画だけを頼んで、経路が最小の回転半径を守ることを確かめられる（5節・6節）。

**完了条件**:

- 4-2節の表示で、作り物の3つの経路のうち、半径 0.30 m の円弧だけが `NG` になる。
- 6-1節で、T4 に `Managed nodes are active` が出る（Nav2 のノードが、すべて動き始めた）。
- 6-3節で、3つの区間の計画が、すべて `Goal finished with status: SUCCEEDED` になり、T5 の3行が、すべて `OK`（曲がりの最小の半径が 0.39 m 以上）になる。

## 1. 全体像

T1 でシミュレーション（箱を置いた部屋）を、T3 でフェーズ3-1のオドメトリのノードを、T4 で Nav2 を起動し、T5 で経路を見張るノード（このページで書く）を起動する。T6 から、計画だけを頼むアクションを送る。T2（フェーズ2-2の駆動のノード）は、このページでは起動しない。このページでは追従を頼まないので、`/cmd_vel` は出ず、台車は止まったままでよいからである（T2 は、台車を走らせるフェーズ6-2で使う。ターミナルの番号は、フェーズ5とフェーズ6-2にそろえた。T1〜T3 はフェーズ5と同じで、T4 は、フェーズ5の `slam_toolbox` の代わりに Nav2 を、T5 は、そのページで書くノードを起動する）。

![フェーズ6-1で動かすものと、データの流れ。T1 の Gazebo は、箱を置いた部屋に台車を置き（台車は止まったまま）、LiDAR の距離と関節の状態を出す。T1 の ros_gz_bridge が、それを /scan と /joint_states として ROS 2 へ中継する。T3 の ackermann_odometry（フェーズ3-1）は、/joint_states から TF の odom → base_footprint を出す。T4 の map_server は、フェーズ5で保存した地図を読んで /map に出す。T4 の amcl は、/map と /scan と odom → base_footprint から、地図の上の台車の位置を推定し、TF の map → odom を出す。T4 の planner_server は、/map と /scan からコストマップを作り、TF で台車の位置を知って、曲がれる経路を計画する。T6 の ros2 action send_goal は、planner_server に compute_path_to_pose のアクションで始点と目的地を送り、結果を受け取る。planner_server は、計画した経路を /plan にも出し、T5 の plan_monitor（このページで書く）が、経路の曲がりの最小の半径を判定する](img/phase6_1_flow.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart LR
    GZ["Gazebo（T1）<br/>箱を置いた部屋。<br/>台車は止まったまま"] -- "センサの値" --> BR["ros_gz_bridge（T1）<br/>Gazebo と ROS 2 の間で<br/>トピックを中継する"]
    BR -- "/joint_states" --> OD["ackermann_odometry（T3）<br/>関節の状態から位置と<br/>向きを積算する（フェーズ3-1）"]
    BR -- "/scan" --> PL["planner_server（T4）<br/>コストマップの上で、<br/>曲がれる経路を計画する"]
    BR -- "/scan" --> AM["amcl（T4）<br/>地図と走査を照らし合わせ、<br/>map → odom を出す"]
    OD -- "TF odom → base_footprint" --> AM
    AM -- "TF map → odom" --> PL
    MS["map_server（T4）<br/>保存した地図を読み、<br/>/map に出す"] -- "/map" --> PL
    MS -- "/map" --> AM
    SG["ros2 action send_goal（T6）<br/>始点と目的地を送り、<br/>計画の結果を受け取る"] <-- "compute_path_to_pose" --> PL
    PL -- "/plan" --> PM["plan_monitor（T5）<br/>経路の曲がりの<br/>最小の半径を判定する"]
```

</details>

## 2. Nav2 のしくみ

### 2-1. Nav2 の部品

フェーズ4-2の回避のノードは、目の前の距離だけを見て、止まるか切り返すかを決めた。どこへ行くかという目的は持たず、部屋の中をさまよい続ける。目的地まで行くには、地図の上で自分がどこにいるかを知り、目的地までの道を前もって決め、その道を外れないように舵と速さを決め続け、うまくいかないときに立て直す、という仕事が要る。Nav2 は、この仕事を、次の部品（ノード）に分けて受け持つ。

| ノード | 受け取るもの | 出すもの | このページ |
|---|---|---|---|
| `map_server` | 保存した地図（YAML と画像） | `/map`（[`nav_msgs/msg/OccupancyGrid`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)） | 使う |
| `amcl` | `/map`・`/scan`・TF の `odom → base_footprint` | TF の `map → odom`（地図の上の台車の位置。2-5節） | 使う |
| `planner_server`（計画器） | `/map`・`/scan`・TF・目的地 | 目的地までの経路（[`nav_msgs/msg/Path`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Path.msg)） | 使う |
| `controller_server`（追従器） | 経路・`/scan`・TF | `/cmd_vel`（経路をたどる速さと曲がり方） | 起動だけ（フェーズ6-2） |
| `behavior_server` | 頼まれた回復の動作 | `/cmd_vel`（その場で回る・下がる・待つ） | 起動だけ（フェーズ6-2） |
| `bt_navigator` | 目的地 | 計画・追従・回復を、決めた順で呼ぶ（行動ツリー） | 起動だけ（フェーズ6-2） |
| `lifecycle_manager` | 管理するノードの名前の並び | 各ノードを、順に動き始めさせる（2-2節） | 使う |

`map_server` から `lifecycle_manager` までの7つを、このページで書く1つの launch で起動する。Nav2 には、すべてをまとめて起動する標準の起動ファイル（`nav2_bringup` のパッケージ）もある。この教材では使わない。標準の起動ファイルは、この教材で使わないサーバー（経路のなめらか化・経路網・速度のなめらか化・衝突の監視・通過点の巡回・ドッキング）も起動し、その設定まで要るからである。必要な部品だけを自分の launch で起動すると、設定のファイルも、使う部品の分だけになる。

### 2-2. ライフサイクルとアクション

Nav2 のノードは、2つの点で、これまで書いてきたノードと違う。

**ライフサイクルのノード**: これまでのノードは、起動するとすぐに動き始めた。Nav2 のノードは、起動しただけでは何もしない。状態を持ち、外から順に「設定せよ」（configure）・「動き始めよ」（activate）と頼まれて、はじめて動く。

| 状態 | 意味 |
|---|---|
| unconfigured | 起動しただけ。パラメータも読んでいない |
| inactive | パラメータを読み、トピックや地図の準備ができた。まだ処理はしない |
| active | 処理をしている |

（ほかに、ノードを終わらせる直前の finalized がある。）

こうするのは、部品どうしが互いを当てにしているからである。たとえば、`amcl` は地図が無いと位置を推定できない。`lifecycle_manager` は、パラメータ `node_names` に並べた順に、各ノードを inactive にし、次に同じ順で active にする。並べる順は、当てにされる側（`map_server`）を先にする。すべてが active になると、`Managed nodes are active` を出す。その後も、各ノードと「生きているか」の合図（bond）を送り合い、どれかが落ちると、それを知らせる。

**アクション**: トピックは、送りっぱなしの知らせだった。経路の計画や、目的地までの移動のように、頼んでから終わるまで時間がかかる仕事は、**アクション**で頼む。アクションは、頼む側が「目的（goal）」を送り、引き受けた側が、途中の様子（feedback）を返しながら仕事をし、終わると「結果（result）」と、成功か失敗か（status）を返す。途中で取り消すこともできる。このページでは、計画器の `compute_path_to_pose` のアクションを使う（型は [`nav2_msgs/action/ComputePathToPose`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/ComputePathToPose.action)）。目的は、目的地 `goal` と、始点 `start` と、始点を使うかどうか `use_start` である。`use_start` が `false` なら、台車の今の位置（TF で求める）を始点にする。結果は、経路 `path` と、失敗したときの理由の番号 `error_code`（0 は失敗なし）である。フェーズ6-2では、目的地まで移動させる `navigate_to_pose` のアクションを使う。

### 2-3. コストマップ

計画器は、`/map` をそのまま使わず、**コストマップ**に直して使う。コストマップは、地図と同じマス目に、そこを通る「コスト」（0〜254 の数。大きいほど避けたい）を入れたものである。いくつかの**層**を重ねて作る。

| 層 | 中身 | この教材での設定 |
|---|---|---|
| 静的の層（`static_layer`） | `/map` の占有のマスを、通れない所にする | `/map` をそのまま使う |
| 障害物の層（`obstacle_layer`） | `/scan` で見えた障害物を書き込み、光線が通り抜けた所を消す | 地図に無い物（後から置かれた物）にも反応する |
| 膨らませる層（`inflation_layer`） | 通れない所の周り 0.3 m に、離れるほど小さくなるコストを付ける | 壁の際を避け、余裕のある道を選ばせる |

台車の**外形**は、フェーズ4-2の `clearance_meter` と同じ長方形（`base_footprint` から前へ 0.24 m、後ろへ 0.04 m、左右へ 0.095 m）にする。計画器は、経路の各点で、この長方形をその点の向きに回して置き、通れないマスに重ならないかを調べる。長方形が前に長いので、同じ点でも、向きによって通れたり通れなかったりする。

コストマップは2つある。計画器が使う**全体のコストマップ**（`global_costmap`）は、地図の全体を `map` の座標で持つ。追従器が使う**局所のコストマップ**（`local_costmap`）は、台車の周りの 2 m 四方だけを `odom` の座標で持ち、台車と一緒に動く（フェーズ6-2で使う）。

### 2-4. 曲がれる半径を考えた計画

マス目の上で経路を探すよく知られた方法に、A\*（エースター）がある。マスからマスへ、上下左右・斜めに進む候補を広げ、これまでに進んだ長さと、目的地までの距離の見積もりの和が小さい候補から先に調べる。ただし、A\* の経路は、角でいきなり向きを変える。差動二輪の台車なら、角でその場で回ればよいが、アッカーマンの台車は、その場で回れない（フェーズ0の2-3節）。

**Hybrid-A\*** は、A\* の候補の広げ方を、台車が実際にできる動きに変えたものである。

- 状態を、マスの位置だけでなく、位置と向き $(x, y, \theta)$ で持つ。向きは、決めた数の区間に分ける（この教材は72。 $360^\circ / 72 = 5^\circ$ 刻み）。
- 1つの状態から広げる候補は、まっすぐ進む・最小の回転半径の円弧で左へ曲がる・右へ曲がる、の3つの短い動きである。**Reeds-Shepp** の動きのモデルでは、この3つを後ろ向きにも行い、前進と後退を切り替えられる（切り返し）。前進だけの **Dubins** の動きのモデルもある。
- 探している途中で、ときどき、今の状態から目的地の位置と向きまでを、動きのモデルの曲線（最小の回転半径の円弧と直線の組み合わせ）で一気につないでみて、障害物にぶつからなければ、それを経路の終わりに使う。
- 経路を探す前に、障害物を考えないときの、ある状態から別の状態までの最短の長さ（距離の見積もりに使う）を、決めた広さの分だけ表にして作っておく。表の広さ（`lookup_table_size`）を広くすると、起動の時間がかかる。

どの動きも、最小の回転半径の円弧より急には曲がらないので、計画された経路は、台車が実際に曲がれる。この教材の台車の最小の回転半径は、フェーズ2-1で求めた 0.372 m である。計画器には、少し余裕を足した 0.40 m を渡す（追従器が経路をぴったりはたどれないため）。後退には、前進の2倍のコストを付けて（`reverse_penalty`）、切り返しは、要るときだけにする。

経路には、前進だけでも行けそうな所に、短い切り返しが入ることがある。作成時は、出発点から右前の目的地への経路（6-3節の区間1）の始めと終わりに、短い切り返しが1回ずつ入った（作成時の予備の実験で経路の点を見ると、出発点で約 0.07 m 下がり、目的地の手前で約 0.07 m 行き過ぎて戻る動きだった）。なぜ入るのかは、計画器のソースでは確かめていない。

### 2-5. 地図の上の自己位置

台車を走らせるには、計画の始点となる、地図の上の台車の位置が要る。フェーズ5では、`slam_toolbox` が、地図を作りながら `map → odom` を出した。地図ができた後は、地図はもう直さず、地図の上の位置だけを推定すればよい。これを受け持つのが、**AMCL**（適応モンテカルロ自己位置推定）の `amcl` である。`slam_toolbox` にも、地図を直さずに位置だけを推定する使い方（フェーズ5の2-5節の表の `mode`）があるが、この教材では、Nav2 に含まれ、Nav2 の標準の起動の一式でも地図の上の位置の推定に使われている AMCL を使う。

- 台車の位置の候補（粒子）を、たくさんばらまく。
- 台車が動くと、オドメトリの変化に合わせて、各粒子を動かす（少しずつばらつかせる）。
- `/scan` の距離を、各粒子の位置から地図の壁までの距離と比べ、合う粒子ほど重みを大きくし、重みに応じて粒子を選び直す。
- 粒子の集まりから位置を決め、`map → odom` を出す（フェーズ5と同じ形の TF の木 `map → odom → base_footprint` になる）。

AMCL の動きのモデルは、差動（`DifferentialMotionModel`）を使う。導入した版の AMCL が持つ動きのモデルは、差動と全方向の2つだけで、前後と向きの変化だけで動き、横には動かないアッカーマンの台車に近いのは差動のほうである。初めの位置は、 $(0, 0)$ ・向き 0 にする。フェーズ5の地図の座標は、`slam_toolbox` を起動した時点の `odom`、つまり、シミュレーションを起動したときの台車の位置に重なっている（フェーズ5の2-3節）ので、シミュレーションを起動し直した直後の台車は、地図の原点にいる。

台車が少し動くたびに推定し直すように、更新の間隔を、0.1 m 進むか 0.1 rad 向きを変えるごととした。作成時の予備の実験では、既定の間隔からこの値に変えると（追従器の設定も同時に変えた）、着いたときの推定と真の向きの差が、最大 14° から数度に小さくなった（作成時の2回の実行では最大 2.9°、フェーズ6-2の確かめで測った8つの区間では最大 6.4°。フェーズ6-2で効く）。

### 2-6. 経路の曲がりの半径を測る

計画された経路は、点の並び（各点が位置と向きを持つ）で届く。点は、短い間隔（作成時は約 0.07 m）で並ぶ。隣り合う3つの点 A・B・C を通る円（外接円）の半径は、

$$R = \frac{|AB| \cdot |BC| \cdot |CA|}{2 |\vec{AB} \times \vec{BC}|}$$

で求まる。分母の $\vec{AB} \times \vec{BC}$ は、2つの向きのベクトルの外積（ $x_1 y_2 - y_1 x_2$ ）で、3点がまっすぐ並ぶと0になる（半径は無限大）。経路のすべての3点の組で $R$ を求め、その最小を、経路の**曲がりの最小の半径**とする。

ただし、前進と後退が切り替わる点（切り返しの点。**cusp**）では、経路が折り返すので、その点を含む3点の組は、曲がりではない。舵を反対に切って下がると、折り返した2つの区間は、ちょうど逆向きにはならず、少しだけ角度がずれるので、外接円の半径は、とても小さく出てしまう。そこで、各区間（隣り合う2点の間）が前進か後退かを、区間の向きと、始めの点の台車の向きの内積の符号で決め、前進と後退が切り替わる組を除く。切り替わる回数も数える。

もう1つ、とても短い区間を含む組も除く。計画器が経路を整えるとき、切り返しのすぐ隣に、0.01 m に満たない短い区間ができることがある。区間が短いと、点の位置が数 mm ずれただけで、区間の向きが大きく変わり、台車がたどる曲がりとは関係なく、半径が小さく出る。そこで、長さが 0.02 m（ふつうの間隔 0.07 m の3分の1より短い）に満たない区間を含む組は、半径の計算に使わない。その代わり、そこに本当に急な折れ曲がりがあっても、この判定では見つからない。

計画器は、探した経路を最後になめらかに整える。その処理などで、経路の点の位置が円弧から少しずれ、求めた半径が 0.40 m をわずかに下回ることもありうる（作成時の経路では、下回らなかった）。そこで、判定は、0.01 m の余裕を見て、0.39 m 以上を `OK` とする。

## 3. 仕様

| パッケージ | ファイル | 中身 |
|---|---|---|
| `ackermann_navigation` | `ackermann_navigation/path_checker.py` | 判定のクラス `PathChecker`。**ROS 2 を使わない** |
| `ackermann_navigation` | `config/nav2.yaml` | 2節の Nav2 の設定 |
| `ackermann_navigation` | `launch/nav2.launch.py` | 地図と設定を渡して、2-1節の7つのノードを起動する |
| `ackermann_navigation` | `ackermann_navigation/plan_monitor.py` | `/plan` を受けるたびに、`PathChecker` で調べてログに出すノード。実行ファイル `plan_monitor` |

- `PathChecker(min_radius, margin, min_step)`: 守らせたい最小の回転半径（既定値 0.40 m）と、丸めの余裕（既定値 0.01 m）と、半径の計算に使う区間の最小の長さ（既定値 0.02 m）を受け取る。`check(poses)` は、点の並び `[(x, y, 向き [rad])]` を受け取り、経路の長さ・前後の切り替わりの回数・曲がりの最小の半径・判定（最小の半径が `min_radius - margin` 以上なら真）を返す。曲がりが無い（直線だけ）なら、半径は `inf` になる。
- `plan_monitor`:
  - 受ける: `/plan`（`nav_msgs/msg/Path`。計画器が、計画するたびに出す経路）。
  - 経路の各点の位置と、向き（四元数から求めたヨー）を並べて `PathChecker` に渡し、点の数・長さ・切り替わりの回数・最小の半径・`OK`／`NG` を1行のログに出す。
  - パラメータ: `min_radius`（0.40）。
- 目的地（地図の座標。単位は m と度）: 区間1は、出発点 (0, 0, 0°) から 目的地1 (1.8, −0.9, 0°)。区間2は、目的地1 から 目的地2 (0.3, 0.9, 180°)（向きが逆）。区間3は、目的地2 から 出発点 (0, 0, 0°)。フェーズ6-2で、この順に走らせる。どれも、壁と箱から 0.5 m 以上離れた所に置いた。

## 4. パッケージと判定のクラス

### 4-1. Nav2 を確かめる・導入する

```bash
dpkg-query -W -f='${db:Status-Abbrev} ${Package} ${Version}\n' ros-jazzy-navigation2 ros-jazzy-nav2-smac-planner ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-nav2-amcl
```

**期待する結果**（版と日付は、導入した時期によって変わる）:

```text
ii  ros-jazzy-nav2-amcl 1.3.14-1noble.20261105.140844
ii  ros-jazzy-nav2-regulated-pure-pursuit-controller 1.3.14-1noble.20261109.090520
ii  ros-jazzy-nav2-smac-planner 1.3.14-1noble.20261109.090634
ii  ros-jazzy-navigation2 1.3.14-1noble.20261109.092756
```

4行とも先頭が `ii`（導入済み）なら、準備ができている。`ros-jazzy-navigation2` は、Nav2 の部品をまとめて導入するパッケージで、残りの3つ（計画器 Smac・追従器 Regulated Pure Pursuit・AMCL）も、その中に含まれる。入っていないパッケージは、`no packages found matching` と表示される。入っていなければ、次のコマンドで導入する（`sudo` のパスワードを聞かれる）。

```bash
sudo apt install ros-jazzy-navigation2
```

### 4-2. 判定のクラスを書いて、作り物の経路で確かめる

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/path_checker.py`

```python
import math


# 経路の点の並びから、長さ・前後の切り替わりの回数・曲がりの最小の半径を求め、最小の回転半径と比べる。
class PathChecker:
    # 守らせたい最小の回転半径 [m]・丸めの誤差を見込む余裕 [m]・半径の計算に使う区間の最小の長さ [m] を受け取る。
    def __init__(self, min_radius=0.40, margin=0.01, min_step=0.02):
        self.min_radius = min_radius
        self.margin = margin
        self.min_step = min_step

    # 点の並び [(x, y, 向き [rad])] を調べ、(長さ [m], 切り替わりの回数, 最小の半径 [m], 判定) を返す。
    def check(self, poses):
        steps = []
        for (x0, y0, yaw0), (x1, y1, _) in zip(poses, poses[1:]):
            dx, dy = x1 - x0, y1 - y0
            if math.hypot(dx, dy) < 1e-6:
                continue
            forward = math.cos(yaw0) * dx + math.sin(yaw0) * dy >= 0.0
            steps.append((dx, dy, forward))
        length = sum(math.hypot(dx, dy) for dx, dy, _ in steps)
        cusps = sum(1 for a, b in zip(steps, steps[1:]) if a[2] != b[2])
        radius = math.inf
        for (ux, uy, uf), (wx, wy, wf) in zip(steps, steps[1:]):
            cross = abs(ux * wy - uy * wx)
            if uf != wf or cross < 1e-9:
                continue
            a, b, c = math.hypot(ux, uy), math.hypot(wx, wy), math.hypot(ux + wx, uy + wy)
            if min(a, b) < self.min_step:
                continue
            radius = min(radius, a * b * c / (2.0 * cross))
        ok = radius >= self.min_radius - self.margin
        return length, cusps, radius, ok


# (x, y, 向き) から、曲率 k [1/m] の円弧を、符号つきの長さ s [m]（負なら後退）だけ進んだ点の並びを返す。
def arc(start, k, s, step=0.05):
    x, y, yaw = start
    n = max(1, round(abs(s) / step))
    ds = s / n
    poses = []
    for _ in range(n):
        if k == 0.0:
            x, y = x + ds * math.cos(yaw), y + ds * math.sin(yaw)
        else:
            x += (math.sin(yaw + k * ds) - math.sin(yaw)) / k
            y -= (math.cos(yaw + k * ds) - math.cos(yaw)) / k
            yaw += k * ds
        poses.append((x, y, yaw))
    return poses


# ROS 2 を使わずに、作り物の経路3つを調べて表示する。
def main():
    checker = PathChecker()
    start = (0.0, 0.0, 0.0)
    a = arc(start, 1 / 0.5, math.pi / 2 * 0.5)
    cases = {
        'r0.50 fwd+rev': [start] + a + arc(a[-1], -1 / 0.5, -math.pi / 2 * 0.5),
        'r0.30 fwd': [start] + arc(start, 1 / 0.3, math.pi / 2 * 0.3),
        'straight': [start] + arc(start, 0.0, 1.0),
    }
    print('path            length  cusps  min_radius')
    for name, poses in cases.items():
        length, cusps, radius, ok = checker.check(poses)
        print(f'{name:14s} {length:6.2f}  {cusps:5d}  {radius:10.3f}  {"OK" if ok else "NG"}')


if __name__ == '__main__':
    main()
```

**`path_checker.py` の解説**

- **`steps`**: 隣り合う2点ごとに、進んだ量 `(dx, dy)` と、前進かどうかを並べる。前進かどうかは、始めの点の台車の向き $(\cos\theta, \sin\theta)$ と、進んだ向きの内積が0以上かで決める（2-6節）。同じ位置の点が続くとき（長さが0の区間）は、向きが決まらないので除く。
- **`cusps`**: 隣り合う区間で、前進かどうかが変わった回数。
- **半径**: 隣り合う2つの区間（3つの点）ごとに、2-6節の式で外接円の半径を求める。前進と後退が切り替わる組と、まっすぐな組（外積がほぼ0）と、`min_step` より短い区間を含む組（2-6節）は除く。3辺の長さのうち `c` は、A から C までなので、2つの区間を足したベクトルの長さになる。
- **`arc`**: 作り物の経路を作る。曲率 `k`（半径の逆数）の円弧の上を、`step` ごとに進んだ点を、円の式で正確に求める。`s` を負にすると、台車の向きを保ったまま後ろへ進む（後退）。
- **`main`**: 3つの作り物の経路を調べる。`r0.50 fwd+rev` は、半径 0.5 m で左へ曲がりながら 90° 前進してから、半径 0.5 m で右へ曲がりながら 90° 後退する（切り返し1回。舵を反対に切って下がる、ふつうの切り返しの形）。`r0.30 fwd` は、半径 0.3 m で左へ 90° 前進する（最小の回転半径より急）。`straight` は、1 m まっすぐ進む。

```bash
python3 ~/ros2_ws/src/ackermann_navigation/ackermann_navigation/path_checker.py
```

**期待する結果**:

```text
path            length  cusps  min_radius
r0.50 fwd+rev    1.57      1       0.500  OK
r0.30 fwd        0.47      0       0.300  NG
straight         1.00      0         inf  OK
```

- **`r0.50 fwd+rev`**: 長さは、半径 0.5 m の 90° の円弧2つ分で、 $2 \times 0.5 \times \pi / 2 \approx 1.57$ m。切り返しの点を除いたので、曲がりの最小の半径は、円弧の半径 0.500 m のまま、`OK` になる。切り返しの点を除かないと、折り返す3点の組が、とても小さな半径に数えられてしまう。
- **`r0.30 fwd`**: 0.300 m が 0.39 m より小さいので `NG`（完了条件）。
- **`straight`**: 曲がりが無いので `inf`。

> 課題: `PathChecker` の `check` の中の `if uf != wf or cross < 1e-9:` を、`if cross < 1e-9:` に変えて実行し、`r0.50 fwd+rev` の最小の半径を確かめる（切り返しの点の組も数えるので、とても小さくなり、`NG` になる。作成時は `0.025` になった）。確かめたら、元に戻す。

## 5. 設定と launch とノードを書く

### 5-1. Nav2 の設定

ファイル: `~/ros2_ws/src/ackermann_navigation/config/nav2.yaml`

```yaml
# この教材の台車（アッカーマン式）に合わせた Nav2 の設定。書いていない値は、各ノードの既定値を使う。
map_server:
  ros__parameters:
    use_sim_time: true

amcl:
  ros__parameters:
    use_sim_time: true
    global_frame_id: map
    odom_frame_id: odom
    base_frame_id: base_footprint
    scan_topic: scan
    robot_model_type: nav2_amcl::DifferentialMotionModel
    laser_max_range: 8.0
    update_min_d: 0.1
    update_min_a: 0.1
    set_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0

planner_server:
  ros__parameters:
    use_sim_time: true
    planner_plugins: [GridBased]
    GridBased:
      plugin: nav2_smac_planner::SmacPlannerHybrid
      motion_model_for_search: REEDS_SHEPP
      minimum_turning_radius: 0.40
      reverse_penalty: 2.0
      angle_quantization_bins: 72
      allow_unknown: false
      tolerance: 0.1
      max_planning_time: 2.0
      lookup_table_size: 5.0

controller_server:
  ros__parameters:
    use_sim_time: true
    controller_frequency: 20.0
    progress_checker_plugins: [progress_checker]
    goal_checker_plugins: [goal_checker]
    controller_plugins: [FollowPath]
    progress_checker:
      plugin: nav2_controller::SimpleProgressChecker
      required_movement_radius: 0.2
      movement_time_allowance: 10.0
    goal_checker:
      plugin: nav2_controller::SimpleGoalChecker
      xy_goal_tolerance: 0.15
      yaw_goal_tolerance: 0.35
    FollowPath:
      plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
      desired_linear_vel: 0.2
      lookahead_dist: 0.3
      min_lookahead_dist: 0.25
      max_lookahead_dist: 0.6
      use_velocity_scaled_lookahead_dist: false
      allow_reversing: true
      use_rotate_to_heading: false
      regulated_linear_scaling_min_radius: 0.6
      min_approach_linear_velocity: 0.05

behavior_server:
  ros__parameters:
    use_sim_time: true
    local_frame: odom
    global_frame: map
    robot_base_frame: base_footprint

bt_navigator:
  ros__parameters:
    use_sim_time: true
    global_frame: map
    robot_base_frame: base_footprint
    odom_topic: odom

global_costmap:
  global_costmap:
    ros__parameters:
      use_sim_time: true
      global_frame: map
      robot_base_frame: base_footprint
      footprint: "[[0.24, 0.095], [0.24, -0.095], [-0.04, -0.095], [-0.04, 0.095]]"
      resolution: 0.05
      update_frequency: 1.0
      publish_frequency: 1.0
      plugins: [static_layer, obstacle_layer, inflation_layer]
      static_layer:
        plugin: nav2_costmap_2d::StaticLayer
      obstacle_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        observation_sources: scan
        scan:
          topic: /scan
          data_type: LaserScan
          clearing: true
          marking: true
          max_obstacle_height: 2.0
          raytrace_max_range: 8.0
          obstacle_max_range: 7.5
      inflation_layer:
        plugin: nav2_costmap_2d::InflationLayer
        inflation_radius: 0.3
        cost_scaling_factor: 5.0

local_costmap:
  local_costmap:
    ros__parameters:
      use_sim_time: true
      global_frame: odom
      robot_base_frame: base_footprint
      footprint: "[[0.24, 0.095], [0.24, -0.095], [-0.04, -0.095], [-0.04, 0.095]]"
      rolling_window: true
      width: 2
      height: 2
      resolution: 0.05
      update_frequency: 5.0
      publish_frequency: 2.0
      plugins: [obstacle_layer, inflation_layer]
      obstacle_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        observation_sources: scan
        scan:
          topic: /scan
          data_type: LaserScan
          clearing: true
          marking: true
          max_obstacle_height: 2.0
          raytrace_max_range: 3.0
          obstacle_max_range: 2.5
      inflation_layer:
        plugin: nav2_costmap_2d::InflationLayer
        inflation_radius: 0.3
        cost_scaling_factor: 5.0
```

**`nav2.yaml` の解説**

ノードの名前ごとに、`ros__parameters` の下にパラメータを書く（フェーズ5の `slam.yaml` と同じ形）。2つのコストマップは、計画器・追従器の中で、`global_costmap`・`local_costmap` という名前のノードとして動くので、名前を2回重ねて書く。すべてのノードに `use_sim_time: true` を書き、シミュレーションの時刻を使う。

- **`amcl`**: TF のフレームの名前（`map`・`odom`・`base_footprint`）と、走査のトピック `scan` を書く。`robot_model_type` と、更新の間隔 `update_min_d`・`update_min_a`、初めの位置 `set_initial_pose`・`initial_pose` は、2-5節のとおり。`laser_max_range` は、フェーズ4-1の LiDAR の測れる距離の上限 8.0 m である。
- **`planner_server`**: 計画器の名前 `GridBased` に、Smac Hybrid-A\* のプラグインを割り当てる。
  - `motion_model_for_search: REEDS_SHEPP`・`minimum_turning_radius: 0.40`・`reverse_penalty: 2.0`・`angle_quantization_bins: 72` は、2-4節のとおり。`reverse_penalty` のように既定値と同じものもあるが、どれも台車に合わせて決めた値なので、書いて明示した。
  - `allow_unknown: false`: 地図の未知のマス（灰色）は通らない。
  - `tolerance: 0.1`: 目的地ちょうどに行けないとき、0.1 m 以内の近くの点までの経路でもよいとする。
  - `max_planning_time: 2.0`: 計画にかける時間の上限 [s]。
  - `lookup_table_size: 5.0`: 2-4節の表の広さ [m]。部屋（4 m × 3 m）の広さ程度にした。表の範囲の外は、その都度計算するので、表を小さくしても経路の正しさは変わらず、起動が速くなる。作成時は、この行を書かない（既定の広さで、ログによると 20 m 四方）と、起動のときに表を作るのに数十秒かかり、5 m では数秒に縮んだ。計画された経路は、同じだった。
- **`controller_server`**: 追従器（Regulated Pure Pursuit。後退を許す `allow_reversing: true`、その場で回らない `use_rotate_to_heading: false`）と、目的地に着いたかの判定（位置 0.15 m・向き 0.35 rad 以内）と、進んでいるかの判定。働きと値の決め方は、フェーズ6-2で学ぶ。
- **`behavior_server`・`bt_navigator`**: TF のフレームの名前と、オドメトリのトピックだけを書き、ほかは既定値（フェーズ6-2で学ぶ）。
- **`global_costmap`**: 2-3節のとおり。`footprint` は、台車の外形の長方形の四隅（`base_footprint` から見た x・y）で、文字列で書く。障害物の層の `raytrace_max_range`（光線が通り抜けた所を消す距離）は LiDAR の上限 8.0 m、`obstacle_max_range`（障害物を書き込む距離）は、少し短い 7.5 m にした。`max_obstacle_height`（使う点の高さの上限）は、必ず書く。`scan` の下に書かないと、既定値の 0.0 m になり、地面から 0.10 m の高さにある LiDAR の点が、すべて捨てられる（`ERROR` は出ず、障害物の層が空のままになる）。この教材では、LiDAR の高さより十分に高い 2.0 m にした。
- **`local_costmap`**: 台車の周り 2 m 四方（`rolling_window: true`・`width`・`height`）を `odom` の座標で持つ。台車の近くだけを見るので、障害物の層の距離も短くした。`max_obstacle_height` は、こちらの `scan` の下にも書く。

### 5-2. launch のファイル

ファイル: `~/ros2_ws/src/ackermann_navigation/launch/nav2.launch.py`

```python
"""この教材の設定で、保存した地図の上の自己位置の推定と、Nav2 の計画・追従を起動する。"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# 起動して、ライフサイクルの管理に任せるノード（パッケージ, 実行ファイル）
NODES = [
    ('nav2_map_server', 'map_server'),
    ('nav2_amcl', 'amcl'),
    ('nav2_planner', 'planner_server'),
    ('nav2_controller', 'controller_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
]


def generate_launch_description():
    """設定のファイルと地図を渡して Nav2 のノードを起動し、ライフサイクルの管理で動かし始める。"""
    params = PathJoinSubstitution(
        [FindPackageShare('ackermann_navigation'), 'config', 'nav2.yaml'])
    map_yaml = LaunchConfiguration('map')
    actions = [DeclareLaunchArgument(
        'map', default_value=os.path.expanduser('~/ros2_ws/maps/room_boxes.yaml'))]
    for package, name in NODES:
        overrides = {'yaml_filename': map_yaml} if name == 'map_server' else {}
        actions.append(Node(package=package, executable=name, name=name,
                            output='screen', parameters=[params, overrides]))
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': [name for _, name in NODES]}]))
    return LaunchDescription(actions)
```

**`nav2.launch.py` の解説**

- **`NODES`**: 2-1節の表の、`lifecycle_manager` を除く6つのノード。並べた順に、`lifecycle_manager` が動き始めさせる（2-2節）。地図を出す `map_server` を先頭に、それを使う `amcl` を2番目にした。
- **`map` の引数**: 地図の YAML のパス。既定値は、フェーズ5で保存した `~/ros2_ws/maps/room_boxes.yaml` で、`os.path.expanduser` で `~` を自分のホームのフォルダに直す。別の地図を使うときは、`map:=<パス>` で渡す。
- **ノードを作るループ**: 6つのノードに、同じ設定のファイル `nav2.yaml` を渡す。各ノードは、ファイルの中の自分の名前の所だけを読む。`map_server` にだけ、地図のパス（パラメータ `yaml_filename`）を、2つ目の辞書で足す（後に書いた辞書が、前の値を上書きする）。
- **`lifecycle_manager`**: `autostart: True` で、起動したらすぐに、`node_names` のノードを動き始めさせる。

### 5-3. 経路を見張るノード

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/plan_monitor.py`

```python
import math

from ackermann_navigation.path_checker import PathChecker
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node


# 姿勢の四元数から、向き（z 軸まわりの角度 [rad]）を求める。
def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# /plan を受けるたびに、経路の曲がり方を調べて、ログに出すノード。
class PlanMonitor(Node):
    # パラメータを宣言し、判定のクラスと Subscriber を作る。
    def __init__(self):
        super().__init__('plan_monitor')
        self.checker = PathChecker(min_radius=self.declare_parameter('min_radius', 0.40).value)
        self.create_subscription(Path, '/plan', self.on_plan, 10)

    # 経路の点を (x, y, 向き) の並びに直し、判定のクラスに渡して、結果を1行で出す。
    def on_plan(self, msg):
        poses = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation))
                 for p in msg.poses]
        length, cusps, radius, ok = self.checker.check(poses)
        self.get_logger().info(
            f'poses={len(poses)} length={length:.2f} m cusps={cusps} '
            f'min_radius={radius:.3f} m {"OK" if ok else "NG"}')


def main():
    rclpy.init()
    node = PlanMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

**`plan_monitor.py` の解説**

- **`/plan`**: 計画器は、計画するたびに、その経路を `/plan` にも出す。経路の各点は、位置と向きを持つ [`geometry_msgs/msg/PoseStamped`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg) で、`msg.poses` に並ぶ。
- **`yaw_of`**: 四元数からヨーを求める式（フェーズ2-2の5-2節と同じ）。経路の点は、後退の区間でも、台車の向き（前の向き）を持つ。
- **`on_plan`**: 判定のクラスを呼んで、結果を1行で出すだけで、計算はクラスに任せる。

### 5-4. パッケージの設定と、ビルド

`plan_monitor` を `ros2 run` で起動できるように、`setup.py` の `console_scripts` に1行を足す（最後の行）。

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
            'plan_monitor = ackermann_navigation.plan_monitor:main',
        ],
    },
)
```

`launch/` と `config/` のファイルは、フェーズ5で足した `data_files` の2行で、そのまま `install/` へコピーされる。

`package.xml` には、実行するときに使うパッケージを足す（フェーズ5で足した行の後）。

ファイル: `~/ros2_ws/src/ackermann_navigation/package.xml`（足す行）

```xml
  <exec_depend>rclpy</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>nav2_amcl</exec_depend>
  <exec_depend>nav2_planner</exec_depend>
  <exec_depend>nav2_smac_planner</exec_depend>
  <exec_depend>nav2_controller</exec_depend>
  <exec_depend>nav2_regulated_pure_pursuit_controller</exec_depend>
  <exec_depend>nav2_behaviors</exec_depend>
  <exec_depend>nav2_bt_navigator</exec_depend>
  <exec_depend>nav2_lifecycle_manager</exec_depend>
```

ビルドして、実行ファイルと launch の引数を確かめる。

```bash
cd ~/ros2_ws

colcon build --symlink-install --packages-select ackermann_navigation

source ~/ros2_ws/install/setup.bash

ros2 pkg executables ackermann_navigation

ros2 launch ackermann_navigation nav2.launch.py --show-args
```

**期待する結果**（`colcon build` の表示は省いた。`<ユーザー名>` の部分は、PC のユーザー名になる）:

```text
ackermann_navigation map_checker
ackermann_navigation plan_monitor
Arguments (pass arguments as '<name>:=<value>'):

    'map':
        no description given
        (default: '/home/<ユーザー名>/ros2_ws/maps/room_boxes.yaml')
```

`plan_monitor` が実行ファイルとして登録され、launch が `map` の引数を持ち、既定値が、フェーズ5で保存した地図のパスになっていることを表す。

## 6. 動かす

### 6-1. 起動する

T1 で、箱を置いた部屋のワールドを開いてシミュレーションを起動し（フェーズ5の6-1節と同じ）、T3 でオドメトリのノードを、T4 で Nav2 を起動する。T2（駆動のノード）は起動しない（1節）。

```bash
# T1
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_gazebo sim.launch.py world:=$(ros2 pkg prefix --share ackermann_gazebo)/worlds/room_boxes.sdf

# T3
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive ackermann_odometry

# T4
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_navigation nav2.launch.py
```

**期待する結果**（T4 の表示の抜粋。時刻・pid は実行ごとに変わる。T1・T3 の表示は、フェーズ5の6-1節と同じ）:

```text
[lifecycle_manager-7] [INFO] [1796519774.028723696] [lifecycle_manager_navigation]: Configuring map_server
[lifecycle_manager-7] [INFO] [1796519774.053983063] [lifecycle_manager_navigation]: Configuring amcl
[lifecycle_manager-7] [INFO] [1796519774.113661214] [lifecycle_manager_navigation]: Configuring planner_server
[amcl-2] [INFO] [1796519775.100459685] [amcl]: Message Filter dropping message: frame 'lidar_link' at time 5.400 for reason 'discarding message because the queue is full'
[planner_server-3] [INFO] [1796519775.804833100] [planner_server]: Configured plugin GridBased of type SmacPlannerHybrid with maximum iterations 1000000, max on approach iterations 1000, and not allowing unknown traversal. Tolerance 0.10.Using motion model: Reeds-Shepp.
[lifecycle_manager-7] [INFO] [1796519776.078635753] [lifecycle_manager_navigation]: Configuring bt_navigator
[bt_navigator-6] [WARN] [1796519776.109146923] [bt_navigator]: Error_code parameters were not set. Using default values of: follow_path_error_code compute_path_error_code
[lifecycle_manager-7] [INFO] [1796519776.348550227] [lifecycle_manager_navigation]: Activating map_server
[amcl-2] [INFO] [1796519776.349938841] [amcl]: Received a 81 X 61 map @ 0.050 m/pix
[amcl-2] [INFO] [1796519776.464655945] [amcl]: Setting pose (7.768000): 0.000 0.000 0.000
[lifecycle_manager-7] [INFO] [1796519779.636116681] [lifecycle_manager_navigation]: Activating bt_navigator
[lifecycle_manager-7] [INFO] [1796519779.934680384] [lifecycle_manager_navigation]: Managed nodes are active
```

- **`Configuring …`・`Activating …`**: `lifecycle_manager` が、`NODES` の順に、すべてのノードを inactive にし（configure）、次に同じ順で active にした（2-2節）。
- **`Received a 81 X 61 map`**: `amcl` が、`map_server` の地図を受け取った（大きさは、フェーズ5で作った地図による）。
- **`Setting pose (…): 0.000 0.000 0.000`**: `amcl` が、設定の初めの位置 (0, 0)・向き 0 から推定を始めた。括弧の中は、そのときのシミュレーションの時刻 [s] である。
- **`Configured plugin GridBased … Using motion model: Reeds-Shepp.`**: 計画器が、前後に進む動きのモデルで準備できた。
- **`Managed nodes are active`**: すべてのノードが active になった（完了条件）。
- **`WARN` の行**: `bt_navigator` の `Error_code parameters were not set` は、行動ツリーが失敗の理由を集める設定を書いていないので、既定の名前を使う、という知らせで、誤りではない。
- **`Message Filter dropping message`**: `amcl` が処理を始める前に届いた走査があふれて捨てられた（`queue is full`）、などの知らせ（`INFO`）で、起動の直後に数回出るのは正常である。

### 6-2. 地図の上の位置を確かめる

T5 で、経路を見張るノードを起動する。T6 で、地図の上の台車の位置（`map` から見た `base_footprint`）を見る。

```bash
# T5
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_navigation plan_monitor

# T6
ros2 run tf2_ros tf2_echo map base_footprint
```

**期待する結果**（T6 の表示の抜粋。時刻は実行ごとに変わる。T5 は、経路を受けるまで何も表示しない）:

```text
[INFO] [1796519793.113416977] [tf2_echo]: Waiting for transform map ->  base_footprint: Invalid frame ID "map" passed to canTransform argument target_frame - frame does not exist
At time 26.300000000
- Translation: [-0.000, -0.000, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
- Rotation: in RPY (radian) [0.000, -0.000, 0.000]
- Rotation: in RPY (degree) [0.000, -0.000, 0.000]
```

`Translation` が、地図の上の台車の位置で、ほぼ $(0, 0)$ 、`RPY (degree)` の3つ目（向き）もほぼ 0 である。`amcl` が、初めの位置から推定を始め、台車が止まっているので、そのままになっている。TF の木は、`map → odom`（`amcl`）と `odom → base_footprint`（T3 のオドメトリ）がつながっている。確かめたら、T6 を `Ctrl+C` で止める。

### 6-3. 経路の計画を頼む

T6 から、3節の3つの区間の計画を、`compute_path_to_pose` のアクションで頼む。`ros2 action send_goal` は、アクションの名前・型・目的（YAML の形）を受け取って送り、結果を表示する。台車は出発点から動かないので、区間2と区間3は、`start` に始点を書き、`use_start: true` にする。向きは四元数で書く。平面の向き θ は $(x, y, z, w) = (0, 0, \sin(\theta/2), \cos(\theta/2))$ （フェーズ3-1の5-1節）なので、0° は `w: 1.0`、180° は `z: 1.0, w: 0.0` になる（書かない値は0）。

```bash
# T6
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, pose: {position: {x: 1.8, y: -0.9}, orientation: {w: 1.0}}}}"

ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, pose: {position: {x: 0.3, y: 0.9}, orientation: {z: 1.0, w: 0.0}}}, start: {header: {frame_id: map}, pose: {position: {x: 1.8, y: -0.9}, orientation: {w: 1.0}}}, use_start: true}"

ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}, start: {header: {frame_id: map}, pose: {position: {x: 0.3, y: 0.9}, orientation: {z: 1.0, w: 0.0}}}, use_start: true}"
```

**期待する結果**（T6 の1つ目のコマンドの表示の抜粋。1回の表示は数百行（作成時は約580行）あり、経路の点の座標が並ぶ。`（中略）` の所を省いた。ID と座標の細かな桁は、実行ごとに変わる）:

```text
Waiting for an action server to become available...
Sending goal:
     goal:
  header:
    stamp:
      sec: 0
      nanosec: 0
    frame_id: map
  pose:
    position:
      x: 1.8
      y: -0.9
      z: 0.0
（中略）
use_start: false

Goal accepted with ID: bbd61c1d1ae64327a09a9a1fbce1a580

Result:
    path:
  header:
    stamp:
      sec: 35
      nanosec: 860000000
    frame_id: map
  poses:
  - header:
      stamp:
        sec: 35
        nanosec: 860000000
      frame_id: map
    pose:
      position:
        x: -2.509355567781313e-08
        y: 4.667043640438351e-08
        z: 0.0
（中略）
planning_time:
  sec: 0
  nanosec: 13000000
error_code: 0
error_msg: ''

Goal finished with status: SUCCEEDED
```

- **`Sending goal:`**: 送った目的。書かなかった値（`start`・`planner_id` 等）は、0 や空になる。
- **`Goal accepted with ID: …`**: 計画器が、目的を引き受けた。
- **`Result:` の `path`**: 計画された経路。`poses` に、点が始点から順に並ぶ。
- **`error_code: 0`**: 失敗なし。
- **`Goal finished with status: SUCCEEDED`**: 計画が成功した（完了条件）。

2つ目と3つ目のコマンドも、最後が `SUCCEEDED` になる。最初の計画のとき、T4 に、計画器の `WARN` の行（`No planners specified in action call. Server will use only plugin GridBased`）が1回出る。目的で計画器の名前 `planner_id` を書かなかったので、ただ1つの `GridBased` を使う、という知らせで、誤りではない。T5 には、計画のたびに1行が出る。

**期待する結果**（T5 の表示。時刻は実行ごとに変わる）:

```text
[INFO] [1797640497.045820429] [plan_monitor]: poses=35 length=2.33 m cusps=2 min_radius=1.575 m OK
[INFO] [1797640503.045823680] [plan_monitor]: poses=40 length=2.78 m cusps=1 min_radius=0.400 m OK
[INFO] [1797640508.973030734] [plan_monitor]: poses=24 length=1.54 m cusps=2 min_radius=0.525 m OK
```

- **区間1**（出発点 → 目的地1）: 長さ 2.33 m、前後の切り替わり2回。始めと終わりに、短い切り返しが入った（2-4節の終わり）。曲がりの最小の半径は 1.575 m で、0.40 m よりずっと緩い（切り返しの隣の、約 0.01 m の短い区間は、2-6節のとおり除いた）。
- **区間2**（目的地1 → 目的地2）: 向きが逆の目的地なので、作成時は、途中で1回切り返した。最小の半径は 0.400 m で、計画器に渡した `minimum_turning_radius` ちょうどの円弧を使っている。
- **区間3**（目的地2 → 出発点）: これも向きが逆になり、上の表示では2回切り返した。切り返しの回数・長さ・最小の半径は、地図や始点によって変わる（作成時の別の地図では、切り返しが1回、長さが 1.37 m、最小の半径が 0.400 m だった）。
- 3行とも `OK`（完了条件）。どの区間も、最小の回転半径より急には曲がらない経路が計画された。

### 6-4. 計画できない目的地（任意）

箱 A（中心 (1.4, 0.7)。フェーズ5の3節）の中を目的地にして、計画を頼む。

```bash
# T6
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, pose: {position: {x: 1.4, y: 0.7}, orientation: {w: 1.0}}}}"
```

**期待する結果**（T6 の表示の最後の部分）:

```text
Result:
    path:
  header:
    stamp:
      sec: 0
      nanosec: 0
    frame_id: ''
  poses: []
planning_time:
  sec: 0
  nanosec: 0
error_code: 208
error_msg: ''

Goal finished with status: ABORTED
```

経路は空（`poses: []`）で、`error_code: 208` は、アクションの型の定義で `NO_VALID_PATH`（通れる経路が無い）である。`status` は `ABORTED`（引き受けた側が、途中でやめた）になる。T4 には、計画器の `WARN` の行（`failed to plan from (-0.00, -0.00) to (1.40, 0.70): "no valid path found"`）が出る。T5 には、何も出ない（経路が無いので、`/plan` を出さない）。目的地が箱の中だと、台車の外形が箱に重なるので、どの向きでも置けない。

確かめたら、T5・T4・T3・T1 の順に、`Ctrl+C` で止める。

## 7. まとめ

- Nav2 は、地図の読み込み・自己位置の推定（AMCL）・計画・追従・回復・行動ツリーの部品に分かれ、ライフサイクルの管理が、決めた順に動き始めさせる。時間のかかる仕事は、アクションで頼む。
- 計画器は、地図と走査から作ったコストマップの上で、台車の外形を各点の向きに回して置き、通れる経路を探す。
- Smac Hybrid-A\* は、位置と向きを状態にして、最小の回転半径の円弧と直線の動き（Reeds-Shepp では後退も）だけで候補を広げるので、台車が曲がれる経路を作る。向きが逆の目的地には、切り返しを含む経路を作る。
- 経路の隣り合う3点の外接円の半径の最小を、切り返しの点と、とても短い区間を除いて求めると、計画された経路が、設定した最小の回転半径（0.40 m）を下回らないことを確かめられた。

## 8. つまずきやすい点

- **T4 が `Managed nodes are active` を出さずに止まる**: どれかのノードが、設定の途中で失敗した。T4 の表示を上へたどり、最初の `ERROR` の行を探す。多いのは、設定のファイルの書き間違い（字下げ・名前の綴り）と、地図のパスの誤り（次の項目）である。
- **`map_server` が、地図のファイルを開けないという `ERROR` を出す**: `~/ros2_ws/maps/room_boxes.yaml` が無い。フェーズ5の6-4節で、地図を保存したかを確かめる。別の場所に保存したときは、`map:=<パス>` で渡す。
- **`tf2_echo map base_footprint` が、`map` が無いという表示を出し続ける**: `amcl` が `map → odom` を出していない。T3 のオドメトリのノードを起動しているか、`/scan` が届いているか（`ros2 topic hz /scan`）を確かめる。`amcl` は、走査とオドメトリを受けるまで、`map → odom` を出さない。
- **`tf2_echo` の位置が (0, 0) から大きく外れている**: シミュレーションを起動し直さずに、前に走らせた後の台車のまま Nav2 を起動すると、台車は原点にいないのに、`amcl` は原点から推定を始める。T1 から起動し直す。
- **`send_goal` が `Waiting for an action server to become available...` のまま進まない**: 計画器が、まだ active になっていない（T4 に `Managed nodes are active` が出るまで待つ）か、アクションの名前の綴りが違う。
- **YAML の目的が受け付けられない**: `send_goal` の最後の引数は、全体を `"` で囲み、`{` と `}` の対応と、`:` の後の空白を確かめる。
- **T5 の行が `NG` になる**: 計画器の `minimum_turning_radius` が、0.40 より小さい値になっていないかを確かめる。0.40 のままなら、`path_checker.py` に、`min_step` より短い区間を除く行（4-2節）があるかを確かめる。この行が無いと、切り返しの隣の短い区間のために、地図によっては半径が小さく出る（2-6節）。直したらビルドし、設定を直したときは T4 を、`path_checker.py` を直したときは T5 を起動し直す。
- **地図に無い物を置いても、Nav2 が避けない**: 2つのコストマップの `scan` の下に、`max_obstacle_height` を書いたかを確かめる（5-1節）。T4 を起動したまま `ros2 param get /local_costmap/local_costmap obstacle_layer.scan.max_obstacle_height` を実行し、`Double value is: 2.0` と出れば効いている。`0.0` なら、書かれていない（`Node not found` と出るときは、`param get` の後に `--no-daemon` を付ける）。ただし、LiDAR の高さ（地面から 0.10 m）より低い物は、この設定でも見えない（フェーズ4-1）。

## 次へ

[フェーズ6-2](phase6_2_navigate.md)（目的地を与え、自律で移動させる）で、このページの設定のまま、RViz2 から目的地を与え、計画・追従・回復の流れで、台車を3つの目的地まで自律で走らせる。

## 出典

このページの技術的な記述は、次の文書とソースを読んで、自分の言葉でまとめたもの（逐語の転載ではない）。サンプルのコードと設定は、この教材で書いたもの。

- Nav2 の部品: [navigation2](https://github.com/ros-navigation/navigation2)（jazzy のブランチ）と、作成時に導入した 1.3.14 の各パッケージ。標準の起動ファイルが起動するノードは、`nav2_bringup` の `launch/navigation_launch.py`
- 計画器 Smac Hybrid-A\*: [`nav2_smac_planner` の README](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smac_planner/README.md)（jazzy のブランチ。パラメータの意味）と、導入した 1.3.14 のヘッダ `types.hpp`（動きの向きの種類）・`node_hybrid.hpp`（距離の表）・`analytic_expansion.hpp`（目的地へ一気につなぐ処理）・`collision_checker.hpp`（向きごとの外形）
- AMCL の動きのモデル: `nav2_amcl` の `plugins.xml`（作成時に導入した 1.3.14）
- ライフサイクルのノード: [Managed nodes](https://design.ros2.org/articles/node_lifecycle.html)（ROS 2 の設計の文書）と、`nav2_lifecycle_manager` のヘッダ `lifecycle_manager.hpp`（bond）
- アクションの目的と結果: `nav2_msgs` の `ComputePathToPose.action`（下のメッセージの型）
- メッセージの型: [`nav_msgs/msg/OccupancyGrid`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)・[`nav_msgs/msg/Path`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Path.msg)・[`geometry_msgs/msg/PoseStamped`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg)・[`nav2_msgs/action/ComputePathToPose`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/ComputePathToPose.action)
- 図（`img/phase6_1_flow.svg`）は、この教材で作ったもの。
