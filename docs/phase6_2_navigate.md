# フェーズ6-2: 目的地を与え、自律で移動させる（ゴール）

[学習計画](learning_plan.md) のフェーズ6-2で、この教材のゴールである。[フェーズ6-1](phase6_1_nav2_setup.md) で書いた Nav2 の設定のまま、RViz2 の地図の上で目的地を与え、台車を自律で走らせる。Nav2 の中では、行動ツリーが、経路の計画・経路の追従・うまく進めないときの回復の動作を、順に頼んでいる。このページでは、その流れと、追従器がアッカーマンの台車を経路に沿って動かすしくみを学ぶ。着いたかどうかは、Nav2 の判定（推定した位置で判定する）とは別に、Gazebo の台車の真の位置で、ROS 2 を使わないクラスで数値で確かめる。新しい概念は、**計画・追従・回復の流れ**の1つである。

- 想定環境: Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、Nav2。目的地を与えるのに、RViz2 の画面を使う（画面を使わずに、コマンドで同じ目的地を与える方法も、6-3節に書く）
- 前提: [フェーズ6-1](phase6_1_nav2_setup.md)（Nav2 の設定 `nav2.yaml`・launch `nav2.launch.py`・3つの目的地）。[フェーズ5](phase5_slam.md)（箱を置いた部屋のワールドと、保存した地図 `~/ros2_ws/maps/room_boxes.yaml`）。[フェーズ4-2](phase4_2_avoid.md)（台車の外形の長方形と、真の位置で壁との隙間を測る考え方）。[フェーズ3-1](phase3_1_odometry.md)（オドメトリのノード `ackermann_odometry`。フェーズ6-1と同じく T3 で起動する）。[フェーズ2-2](phase2_2_drive_node.md)（駆動のノード `ackermann_drive`）。親プロジェクトの節は、フェーズ3-1と同じ
- 所要の目安: 2コマ
- 言語: Python

> **このページの位置づけ**: 計画・追従・回復のそれぞれの計算は、Nav2 の部品に任せ、このページでは、その部品を行動ツリーがどうつなぐかと、着いた結果の確かめ方を学ぶ。フェーズ6-1で書いた設定は、変えない（6-4節の任意の確かめで、1つの値を一時的に変えるだけ）。
>
> **期待する結果の出どころ**: 4節の `python3` の表示、5-2節の `colcon build`・`ros2 pkg executables` の表示、6節の launch とノードのログ・`ros2 topic info`・`ros2 topic pub`・`ros2 param set` の表示は（`ros2 param set` は、作成時の環境では、ROS 2 のデーモンがノードを見つけられずに `Node not found` になったので、`--no-daemon` を付けて実行した）、作成時に使い捨てのワークスペースで実際に実行して確かめたものである（Gazebo は、画面なしで起動した。launch の引数 `gz_args:='-r -s'`。目的地は、6-3節の後半のコマンドの形で、RViz2 と同じトピックに出した）。地図は、作成時にフェーズ5の手順どおりに作り直したものである。時刻・pid・秒数・座標と誤差と隙間の値・警告の回数は、実行ごとに変わる（作成時に、3つの目的地を続けて走らせた15回の結果を、6-3節に範囲で書いた。うち9回と、6節に載せた表示〈6-4節の T5 の表示を除く〉は、フェーズ6-1の `nav2.yaml` に `max_obstacle_height` を足す前の設定のものである。足した後の6回でも、3つの目的地にすべて着いた。6-4節の任意の確かめは、足した後の設定でも1回やり直し、T4 の回復の流れは、載せた表示と同じ順番だった）。6-2節・6-3節の RViz2 の画面の見え方と操作は、作成時には画面を開いて確かめておらず、ツールの既定の設定とノードの出すトピックから想定したものである。RViz2 で与えたときの目的地の座標と向きは、クリックした位置とドラッグした向きで変わる。8節の誤りのときの表示のうち、`RuntimeError: Unable to convert call argument '0' to Python object` は、作成時の確かめの実行で1回起きたものである。8節のほかの誤りのときの表示は、作成時には起こしておらず、ツールの振る舞いから想定した要旨である。

## 0. 学習目標と完了条件

1. 目的地を受けた `bt_navigator` が、行動ツリーで、計画・追従・回復を、どの順に頼むかを説明できる（2-1節）。
2. 追従器 Regulated Pure Pursuit が、経路の先の点から曲がり方と速さを決め、後退と切り返しを扱うしくみを説明できる（2-2節）。
3. 着いたかの判定と、進んでいるかの判定が、何を見て決めるかと、その場で回れない台車で向きの許容を大きくする理由を説明できる（2-3節）。
4. Nav2 が着いたと判定した位置と、台車の真の位置がずれる理由と、真の位置で着いた誤差と隙間を判定する方法を説明できる（2-5節・4節）。
5. RViz2 で目的地を与え、台車を3つの目的地まで自律で走らせられる（6節）。

**完了条件**:

- 4節の表示で、出発点の隙間が 0.530 m、箱 A に重なる位置と壁にはみ出す位置の隙間が 0.000 m になり、3つの着いた位置のうち、1つ目だけが `OK` になる。
- 6-1節で、T4 に `Managed nodes are active` が出て、`ros2 topic info /goal_pose` の `Subscription count` が 2 になる。
- 6-3節で、3つの目的地のそれぞれで、T5 に `SUCCEEDED: … OK` の行が出る（Nav2 が着いたと判定し、真の位置で、目的地との差が位置 0.25 m 以内・向き 35° 以内で、走った間の外形と壁・箱との隙間の最小が 0 より大きい）。

計画された経路の曲がりの最小の半径が、設定した最小の回転半径を下回らないことは、フェーズ6-1で確かめた（このページでは測らない。8節の最後の項目）。

## 1. 全体像

T1 でシミュレーション（箱を置いた部屋）を、T2 でフェーズ2-2の駆動のノードを、T3 でフェーズ3-1のオドメトリのノードを、T4 で Nav2 を起動し、T5 で判定のノード（このページで書く）を起動する。T6 の RViz2 から目的地を与える。T7 は、確かめのコマンドに使う。T1・T3・T4 は、フェーズ6-1と同じ役割で、フェーズ6-1で使わなかった T2 を、このページで使う。T5 は、フェーズ6-1の `plan_monitor` の代わりに、このページの判定のノードにする。フェーズ6-1でコマンドに使った T6 は、このページでは RViz2 にし、コマンドは T7 で実行する。

![フェーズ6-2で動かすものと、データの流れ。T1 の Gazebo と ros_gz_bridge は、箱を置いた部屋で台車を動かし、/joint_states・/scan・/ground_truth/odom を ROS 2 へ中継する。T3 の ackermann_odometry は、/joint_states から TF の odom → base_footprint を出す。T4 の map_server と amcl は、保存した地図を /map に出し、/scan と odom → base_footprint から地図の上の台車の位置を推定して、TF の map → odom を出す。T6 の RViz2 で目的地を与えると、/goal_pose に出る。T4 の Nav2 の bt_navigator が、それを受けて、計画・追従・回復を順に頼み、追従器と回復の動作が /cmd_vel を出す。T2 の ackermann_drive は、/cmd_vel を舵の角度と後輪の速さに直して、Gazebo の台車を動かす。Nav2 は、/scan と TF・/map も受けて、コストマップを作る。T5 の goal_monitor（このページで書く）は、/goal_pose と、/ground_truth/odom と、Nav2 のアクションの状態を受け、目的が終わるたびに、着いた誤差と、壁・箱との隙間を判定する。また、3つの目的地の目印を /nav_targets に出し、RViz2 が表示する。RViz2 が表示に受ける /map・/scan・/plan の矢印は、図を簡単にするため描いていない](img/phase6_2_flow.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart LR
    SIM["Gazebo・ros_gz_bridge（T1）<br/>箱を置いた部屋で台車を<br/>動かし、値を中継する"] -- "/joint_states" --> OD["ackermann_odometry（T3）<br/>関節の状態から位置と<br/>向きを積算する（フェーズ3-1）"]
    SIM -- "/ground_truth/odom" --> GM["goal_monitor（T5）<br/>着いた誤差と、壁・箱との<br/>隙間を判定する"]
    SIM -- "/scan" --> LOC["map_server・amcl（T4）<br/>地図を出し、地図の上の<br/>台車の位置を推定する"]
    SIM -- "/scan" --> NAV["Nav2（T4）<br/>bt_navigator が、計画・<br/>追従・回復を順に頼む"]
    OD -- "TF odom → base_footprint" --> LOC
    LOC -- "TF map → odom・/map" --> NAV
    RV["RViz2（T6）<br/>地図と経路を表示し、<br/>目的地を与える"] -- "/goal_pose" --> NAV
    RV -- "/goal_pose" --> GM
    GM -- "/nav_targets" --> RV
    NAV -- "アクションの状態" --> GM
    NAV -- "/cmd_vel" --> DR["ackermann_drive（T2）<br/>(v, ω) を舵の角度と<br/>後輪の速さに直す（フェーズ2-2）"]
    DR -- "舵と後輪の指令" --> SIM
```

</details>

- **goal_monitor**: このページで書く、答え合わせのためのノード。RViz2 が出した目的地と、Gazebo の台車の真の位置を比べる。Nav2 は、真の位置を使わない（実機には真の位置が無いので、推定した位置だけで走る）。

## 2. 目的地まで走らせるしくみ

### 2-1. 目的地の受け取りと、行動ツリー

フェーズ6-1では、計画器に、計画だけを `compute_path_to_pose` のアクションで頼んだ。台車を目的地まで走らせるときは、`bt_navigator` に、`navigate_to_pose` のアクション（[`nav2_msgs/action/NavigateToPose`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/NavigateToPose.action)）で頼む。`bt_navigator` は、`/goal_pose` のトピック（[`geometry_msgs/msg/PoseStamped`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg)）も受けていて、ここに目的地が届くと、自分で自分に `navigate_to_pose` を頼む。RViz2 の「2D Goal Pose」の道具は、地図の上でクリックした位置とドラッグした向きを、`/goal_pose` に出す。

`bt_navigator` は、頼まれた仕事を、**行動ツリー**（behavior tree）に沿って進める。行動ツリーは、「計画する」「追従する」のような小さな仕事（葉）を、「順に行う」「失敗したら別の手を試す」のような進め方（枝）でつないだ木で、XML のファイルに書く。フェーズ6-1の設定では、行動ツリーのファイルを書いていないので、Nav2 に付いてくる既定のツリー（`nav2_bt_navigator` の `behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`）を使う。その中身を、短く言い換えると、次のとおりである。

| 層 | 枝・葉 | 働き |
|---|---|---|
| 外側 | 回復の枝（6回まで） | 内側が失敗したら、回復の動作を1つ行ってから、内側をやり直す。6回やり直しても失敗したら、目的を失敗（`ABORTED`）にする |
| 内側 | 計画（1秒に1回） | 今の位置から目的地までの経路を、計画器に頼む（`compute_path_to_pose`）。走りながら、1秒ごとに計画し直す |
| 内側 | 追従 | 最新の経路を、追従器に渡して追わせる（`follow_path`）。追従器が「着いた」と返したら、目的は成功（`SUCCEEDED`）になる |
| 内側 | それぞれの小さな回復 | 計画か追従が失敗したら、そのコストマップを消して、もう1回だけ試す |
| 回復 | 4つの手を順番に | 失敗するたびに、次の手を使う。コストマップを消す → その場で回る（`Spin`）→ 待つ（`Wait`）→ 下がる（`BackUp`）→ 最初に戻る |

小さな回復と外側の回復は、どれも、回復の動作で直りうる種類の失敗のときだけ行う（行動ツリーの中で、失敗の理由の番号で見分ける）。

計画と追従は、同時に進む。追従器が経路を追っている間も、計画が1秒ごとに新しい経路を作り、追従器に渡す（T4 のログの `Passing new path to controller.` の行）。走るにつれて、台車の位置から目的地までの経路に置き換わっていく。

### 2-2. 経路の追従（Regulated Pure Pursuit）

追従器 Regulated Pure Pursuit は、純追跡（pure pursuit）という古くからの方法に、速さを調整する工夫を足したものである。純追跡は、次のように曲がり方を決める。

1. 経路の上で、台車から先読みの距離だけ離れた点（先読みの点）を見つける。
2. 台車の今の向きのまま、その点を通る円弧を考える。台車の座標で先読みの点が $(x, y)$ にあるとき、その円弧の曲率（半径の逆数）は $\kappa = 2y / (x^2 + y^2)$ である（台車の位置で台車の向きに接し、先読みの点を通る円から求まる）。
3. 速さ $v$ と、角速度 $\omega = v\kappa$ を出す（[`geometry_msgs/msg/Twist`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/Twist.msg) の `linear.x` と `angular.z`）。

この教材の設定（フェーズ6-1の5-1節）では、先読みの距離を一定の 0.3 m にした（`lookahead_dist`。`use_velocity_scaled_lookahead_dist: false` なので、速さで変えない）。先読みの距離が短いと、経路にぴったり沿うが、ふらつきやすく、長いと、なめらかだが、曲がり角の内側を通る。台車が着く直前の追い方が、着いたときの向きを決める（2-3節）。フェーズ6-1の作成の前の予備の実験で、先読みの距離を 0.4 m から 0.3 m に縮め、同時に、向きの許容と、AMCL の更新の間隔も変えたところ、着いたときの向きの誤差が小さくなったので、その組み合わせを採った（先読みの距離だけの効果は、分けて確かめていない）。

「Regulated」の部分は、速さの調整である。

- **曲がりで減速する**: 円弧の半径が `regulated_linear_scaling_min_radius`（0.6 m）より小さいときは、速さを落とす。急な曲がりで、経路から外れにくくするためである。
- **目的地の手前で減速する**: 経路の残りが短くなると、速さを落とし、最後は `min_approach_linear_velocity`（0.05 m/s）まで下げる。
- 速さの上限は、`desired_linear_vel`（0.2 m/s）である。

後退と切り返しは、次のように扱う（`allow_reversing: true`）。

- **後ろの点を追う**: 先読みの点が、台車の後ろ（台車の座標で $x < 0$）にあるときは、速さを負にして、後ろ向きに進む。
- **切り返しの点の先は見ない**: 経路の中で、前進と後退が入れ替わる点（切り返しの点）までの距離が先読みの距離より短いときは、先読みの距離を、その点までに縮める。台車は、切り返しの点まで進んでから、向きを変えて次の区間を追う。

この教材の台車は、その場で回れないので、`use_rotate_to_heading: false` にした（`true` にすると、経路の向きと台車の向きが大きく違うとき、その場で回ってから追い始める。公式の文書でも、アッカーマンの台車では切るよう勧めている）。

追従器は、曲率 $\kappa$ が、台車の曲がれる範囲（最小の回転半径 0.372 m。曲率の上限は $1/R_{min} \approx 2.686$ である。フェーズ2-1の2-4節）を超える指令も出しうる。そのときは、T2 の駆動のノードが、フェーズ2-2のとおり、曲がれる範囲に丸めて、`cannot turn as commanded` の `WARN` を出す。計画された経路は、最小の回転半径 0.40 m を守るので、丸めが起きても、経路から大きく外れることは少ない。

### 2-3. 着いたかと、進んでいるかの判定

追従器のサーバー（`controller_server`）は、追従の間、2つの判定器を使う（フェーズ6-1の5-1節の設定）。

- **着いたかの判定**（`goal_checker`）: 台車の位置と目的地の差が `xy_goal_tolerance`（0.15 m）以内で、向きの差が `yaw_goal_tolerance`（0.35 rad＝約 20°）以内なら、着いたとする。台車の位置は、地図の上の推定（TF の `map → base_footprint`。AMCL とオドメトリ）である。この判定器は、既定で、位置の許容に一度入ったら、その後は位置を見直さず、向きだけを見る。
- **進んでいるかの判定**（`progress_checker`）: `movement_time_allowance`（10秒）の間に、`required_movement_radius`（0.2 m）以上動かなければ、進んでいないとして、追従を失敗にする（T4 のログの `Failed to make progress`）。行動ツリーは、2-1節の回復に進む。

その場で回れない台車では、着いたときの向きの誤差を、着いた後に直す手が無い。位置の許容に入った後に向きだけがずれていると、追従器は、前後に小さく動く指令を出すだけで、向きはほとんど変わらない。やがて、進んでいるかの判定で失敗になり、回復の動作に入る。向きの許容を、追い方で決まる誤差より大きくしておくのは、このためである（6-4節で、許容を絞って、この流れを起こしてみる）。

### 2-4. 回復の動作

回復の動作は、`behavior_server` が受け持つ。既定の行動ツリーが使う4つの手は、この台車では、次のように働く。

| 手 | 中身 | この台車では |
|---|---|---|
| コストマップを消す | 2つのコストマップのすべての層を、いったん消す（地図の層は、次の更新で、地図から書き直される） | 働く（古い障害物の跡で、通れない経路になっていたときに効く） |
| `Spin` | その場で 1.57 rad 回る | 働かない。速さ0・角速度だけの指令を、駆動のノードは「止まれ」と扱う（フェーズ2-1の、`v` が0のときの扱い）。時間の上限（作成時のログでは約10秒）で失敗し、すぐ次の手（`Wait`）へ進む |
| `Wait` | 5秒待つ | 働く（動く障害物が去るのを待つ手） |
| `BackUp` | 0.15 m/s で 0.30 m 下がる | 働く。下がった所から、追従をやり直すので、目的地の手前で向きを合わせ直す余地ができる |

この台車で役に立つのは、主に `BackUp` である。その場で回れない台車に合わせて、行動ツリーから `Spin` を除くこともできるが、この教材では、既定のツリーのまま使う（`Spin` は失敗しても、次の手に進むだけで、害は無い）。

### 2-5. 真の位置で確かめる

Nav2 の「着いた」は、推定した位置での判定である。推定（AMCL）が真の位置から少しずれていれば、真の位置では、許容より外れていることがある。作成時の確かめでは、着いた後の推定と真の位置の差は、このページの設定で、位置で最大約 0.09 m、向きで最大約 6° だった（6-4節のように向きの許容を絞り、回復を繰り返した後では、位置が約 0.11 m になったことがある）。フェーズ6-1で AMCL の更新の間隔を決める前の予備の実験では、向きで最大約 14° になったことがある。

そこで、このページの判定は、Gazebo の真の位置（`/ground_truth/odom`。フェーズ2-2で中継した）と、与えた目的地の差を、Nav2 の許容に推定のずれの見込みを足した基準で判定する。

- 位置の差: 0.25 m 以内（許容 0.15 m＋推定のずれの見込み 0.1 m）
- 向きの差: 35° 以内（許容の約 20°＋推定の向きのずれの見込み 15°。見込みは、このページの設定で測った約 6° ではなく、設定を決める前の最大約 14° を、安全側に丸めて使った）

あわせて、走っている間ずっと、台車の外形（フェーズ4-2の長方形）と、部屋の壁・2つの箱との隙間を測り、最小が 0 より大きい（ぶつからなかった）ことを確かめる。フェーズ4-2の `clearance_meter` は、外形の四隅と壁の距離を測った。箱は四隅の間の辺にも当たりうるので、このページでは、外形の4つの辺の上に 0.01 m おきに点を取り、各点と、壁・箱との距離の最小を求める。点 $(p_x, p_y)$ と、中心 $(c_x, c_y)$・一辺の半分 $h$ の正方形の箱との距離は、次の式で求まる（点が箱の中なら 0）。

$$d_x = \max(|p_x - c_x| - h, 0), \qquad d_y = \max(|p_y - c_y| - h, 0), \qquad d = \sqrt{d_x^2 + d_y^2}$$

真の位置の原点と向きは、Gazebo の世界の原点で、`map` の座標系の原点は、フェーズ5で地図を作り始めた台車の位置（世界の原点、x の正の向き）なので（地図の YAML の `origin` は、地図の画像の左下の角の座標で、これとは別）、2つの座標は、地図の作り方の誤差の範囲で重なる。

## 3. 仕様

| パッケージ | ファイル | 中身 |
|---|---|---|
| `ackermann_navigation` | `ackermann_navigation/goal_judge.py` | 判定のクラス `GoalJudge`。**ROS 2 を使わない** |
| `ackermann_navigation` | `ackermann_navigation/goal_monitor.py` | 目的地と真の位置を見張り、目的が終わるたびに判定してログに出すノード。実行ファイル `goal_monitor` |

- `GoalJudge(xy_limit, yaw_limit_deg, step)`: 位置の差の上限（既定値 0.25 m）・向きの差の上限（既定値 35°）・外形の辺の上に点を取る間隔（既定値 0.01 m）を受け取る。
  - `clearance(x, y, yaw)`: 台車の位置と向き [rad] から、外形と、壁・箱との隙間の最小 [m] を返す（重なっていれば 0）。
  - `judge(goal, pose, min_gap)`: 目的地 `(x, y, 向き [rad])` と着いた位置 `(x, y, 向き [rad])` と隙間の最小から、位置の差 [m]・向きの差 [度]・判定（3つの条件をすべて満たせば真）を返す。
  - 部屋の壁（フェーズ4-1。内側は x が −1.5〜2.5 m、y が −1.5〜1.5 m）と、2つの箱（フェーズ5。中心 (1.4, 0.7) と (−0.4, −0.8)、一辺 0.4 m）と、外形（フェーズ4-2。`base_footprint` から前へ 0.24 m、後ろへ 0.04 m、左右へ 0.095 m）は、ファイルの中に定数で書く。
- `goal_monitor`:
  - 受ける: `/goal_pose`（`geometry_msgs/msg/PoseStamped`）、`/ground_truth/odom`（[`nav_msgs/msg/Odometry`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg)）、`/navigate_to_pose/_action/status`（[`action_msgs/msg/GoalStatusArray`](https://github.com/ros2/rcl_interfaces/blob/jazzy/action_msgs/msg/GoalStatusArray.msg)。アクションのサーバーが、目的ごとの状態を出すトピック）。
  - 目的地を受けたら、その座標と、近い目的地の番号（3つの目的地のどれから 0.5 m 以内か）を1行で出し、隙間の最小を測り直す。
  - 目的が終わったら（状態が成功・取り消し・失敗のどれかになったら）、その時点の真の位置で `GoalJudge.judge` を呼び、状態・位置の差・向きの差・隙間の最小・`OK`／`NG` を1行で出す（`OK` は、状態が成功のときだけ）。
  - 送る: `/nav_targets`（[`visualization_msgs/msg/MarkerArray`](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/MarkerArray.msg)）に、3つの目的地の目印（矢印と番号）を1秒ごとに出す。RViz2 で目的地を与えるときの目安にする。
  - パラメータ: `xy_limit`（0.25）・`yaw_limit_deg`（35.0）。
- 目的地（フェーズ6-1の3節と同じ。地図の座標）: 目的地1 (1.8, −0.9, 0°)、目的地2 (0.3, 0.9, 180°)、目的地3 (0.0, 0.0, 0°)（出発点へ戻る）。この順に与える。

## 4. 判定のクラスを書いて、ROS 2 を使わずに確かめる

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/goal_judge.py`

```python
import math

# 台車を上から見た外形の四隅（base_footprint の座標 [m]。フェーズ4-2の外形と同じ。周りを順にたどる順）
FOOTPRINT = ((0.24, 0.095), (0.24, -0.095), (-0.04, -0.095), (-0.04, 0.095))
# 部屋の壁の内側の面（x の最小・最大、y の最小・最大 [m]。フェーズ4-1）
ROOM = (-1.5, 2.5, -1.5, 1.5)
# 箱の中心と、一辺の半分の長さ [m]（フェーズ5の箱 A と箱 B）
BOXES = (((1.4, 0.7), 0.2), ((-0.4, -0.8), 0.2))


# 向きの差を、−180°〜180° の範囲の度で返す。
def angle_diff_deg(a, b):
    return math.degrees(math.atan2(math.sin(a - b), math.cos(a - b)))


# 着いた位置と、壁・箱との隙間から、目的地に着いたかを判定するクラス（ROS 2 を使わない）。
class GoalJudge:
    # 位置の誤差の上限 [m]・向きの誤差の上限 [度]・外形の辺の上に点を取る間隔 [m] を受け取る。
    def __init__(self, xy_limit=0.25, yaw_limit_deg=35.0, step=0.01):
        self.xy_limit = xy_limit
        self.yaw_limit_deg = yaw_limit_deg
        self.step = step

    # 外形の4つの辺の上に、間隔 step で点を取り、地図の座標に直して返す。
    def outline(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        points = []
        for (ax, ay), (bx, by) in zip(FOOTPRINT, FOOTPRINT[1:] + FOOTPRINT[:1]):
            n = max(1, math.ceil(math.hypot(bx - ax, by - ay) / self.step))
            for i in range(n):
                px = ax + (bx - ax) * i / n
                py = ay + (by - ay) * i / n
                points.append((x + px * c - py * s, y + px * s + py * c))
        return points

    # 外形と、壁・箱との隙間の最小 [m] を返す。0 なら、外形が壁か箱に触れている（重なっている）。
    def clearance(self, x, y, yaw):
        xmin, xmax, ymin, ymax = ROOM
        gap = math.inf
        for px, py in self.outline(x, y, yaw):
            gap = min(gap, px - xmin, xmax - px, py - ymin, ymax - py)
            for (cx, cy), h in BOXES:
                dx = max(abs(px - cx) - h, 0.0)
                dy = max(abs(py - cy) - h, 0.0)
                gap = min(gap, math.hypot(dx, dy))
        return max(gap, 0.0)

    # 目的地 (x, y, 向き) と着いた位置 (x, y, 向き) と隙間の最小から、位置と向きの誤差と、判定を返す。
    def judge(self, goal, pose, min_gap):
        error = math.hypot(pose[0] - goal[0], pose[1] - goal[1])
        yaw_error = abs(angle_diff_deg(pose[2], goal[2]))
        ok = error <= self.xy_limit and yaw_error <= self.yaw_limit_deg and min_gap > 0.0
        return error, yaw_error, ok


if __name__ == '__main__':
    judge = GoalJudge()
    print(f'start      clearance={judge.clearance(0.0, 0.0, 0.0):.3f} m')
    print(f'near box A clearance={judge.clearance(1.0, 0.7, 0.0):.3f} m')
    print(f'touch wall clearance={judge.clearance(2.3, 0.0, 0.0):.3f} m')
    goal = (1.8, -0.9, 0.0)
    for pose in [(1.75, -0.85, math.radians(-10)), (1.8, -0.6, 0.0), (1.8, -0.9, math.radians(40))]:
        error, yaw_error, ok = judge.judge(goal, pose, 0.3)
        print(f'pose=({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg) '
              f'error={error:.3f} m yaw_error={yaw_error:.1f} deg {"OK" if ok else "NG"}')
```

**`goal_judge.py` の解説**

- **`FOOTPRINT`**: 外形の四隅を、左前 → 右前 → 右後ろ → 左後ろの、長方形の周りをたどる順に並べた（y の正が左）。`outline` が、隣り合う2つの角を辺としてつなぐためである。フェーズ4-2の `CORNERS` は、左前・右前・左後ろ・右後ろの順で、そのまま隣どうしをつなぐと対角線ができるので、並べ替えた。最後の角と最初の角も、`FOOTPRINT[1:] + FOOTPRINT[:1]`（1つずらした並び）と組にして、4つ目の辺にする。
- **`outline`**: 1つの辺を `n` 等分した点を取る（辺の長さを `step` で割って切り上げた数）。終わりの角は、次の辺の始めの角として取るので、`range(n)` で、終わりを含めない。点を、向き `yaw` だけ回して台車の位置に足し、地図の座標に直す（フェーズ4-2の5-2節の式）。
- **`clearance`**: 壁との距離は、フェーズ4-2と同じく、x と y の差で求める。箱との距離は、2-5節の式である。外形が壁の外へはみ出すと、壁との差は負になるので、最後に `max(gap, 0.0)` で 0 にそろえる。
- **`angle_diff_deg`**: 2つの向きの差を、`atan2` で −180°〜180° に直す。目的地が 180° で、着いた向きが −175° なら、差は 5° になる（ただ引くと 355° になる）。
- **`judge`**: 位置の差・向きの差・隙間の、3つの条件をすべて満たすときだけ、真を返す。

ROS 2 を使わずに、このファイルだけを実行して確かめる。

```bash
cd ~/ros2_ws/src/ackermann_navigation

python3 -m ackermann_navigation.goal_judge
```

**期待する結果**:

```text
start      clearance=0.530 m
near box A clearance=0.000 m
touch wall clearance=0.000 m
pose=(1.75, -0.85, -10 deg) error=0.071 m yaw_error=10.0 deg OK
pose=(1.80, -0.60, 0 deg) error=0.300 m yaw_error=0.0 deg NG
pose=(1.80, -0.90, 40 deg) error=0.000 m yaw_error=40.0 deg NG
```

- **`start`**: 出発点 (0, 0, 0°) では、一番近いのは、箱 B（中心 (−0.4, −0.8)）の右上の角と、外形の右後ろの角 (−0.04, −0.095) で、 $d_x = 0.16$ 、 $d_y = 0.505$ 、 $d = \sqrt{0.16^2 + 0.505^2} \approx 0.530$ m になる（完了条件）。壁までは、どれも 1.4 m 以上ある。
- **`near box A`**: 台車を (1.0, 0.7) に置くと、前の端（x＝1.24）が、箱 A（x が 1.2〜1.6）に入るので、0 になる。
- **`touch wall`**: 台車を (2.3, 0) に置くと、前の端（x＝2.54）が、正面の壁（x＝2.5）の外へはみ出すので、0 になる。
- **3つの着いた位置**: 1つ目は、差が 0.071 m・10.0° で、どちらも基準の中なので `OK`。2つ目は、位置の差が 0.300 m で 0.25 m を超えるので `NG`。3つ目は、向きの差が 40.0° で 35° を超えるので `NG`（完了条件）。

## 5. ノードを書く

### 5-1. 判定のノード

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/goal_monitor.py`

```python
import math

from ackermann_navigation.goal_judge import GoalJudge
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

# 走らせる3つの目的地（地図の座標 x [m]・y [m]・向き [度]。フェーズ6-1の3節）
TARGETS = ((1.8, -0.9, 0.0), (0.3, 0.9, 180.0), (0.0, 0.0, 0.0))
# 終わった目的の状態と、その名前
DONE = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED',
        GoalStatus.STATUS_ABORTED: 'ABORTED'}


# 姿勢の四元数から、向き（z 軸まわりの角度 [rad]）を求める。
def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# 与えた目的地と、台車の真の位置を見張り、目的が終わるたびに、着いた誤差と隙間を判定するノード。
class GoalMonitor(Node):
    # 判定のクラス・Subscriber・目印の Publisher を作る。
    def __init__(self):
        super().__init__('goal_monitor')
        self.judge = GoalJudge(
            xy_limit=self.declare_parameter('xy_limit', 0.25).value,
            yaw_limit_deg=self.declare_parameter('yaw_limit_deg', 35.0).value)
        self.pose = None
        self.goal = None
        self.min_gap = math.inf
        self.reported = set()
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self.on_status, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/nav_targets', 10)
        self.create_timer(1.0, self.publish_targets)

    # 真の位置を覚え、外形と壁・箱との隙間の最小を更新する。
    def on_truth(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.min_gap = min(self.min_gap, self.judge.clearance(*self.pose))

    # 与えられた目的地を覚え、隙間の最小を測り直す。近い目的地の番号も出す。
    def on_goal(self, msg):
        p = msg.pose
        self.goal = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.min_gap = math.inf
        near = [i + 1 for i, (x, y, _) in enumerate(TARGETS)
                if math.hypot(x - self.goal[0], y - self.goal[1]) < 0.5]
        self.get_logger().info(
            f'goal: x={self.goal[0]:.2f} y={self.goal[1]:.2f} '
            f'yaw={math.degrees(self.goal[2]):.0f} deg (target {near[0] if near else "-"})')

    # 目的の状態の一覧から、新しく終わったものを見つけて、判定を出す。
    def on_status(self, msg):
        for s in msg.status_list:
            key = bytes(s.goal_info.goal_id.uuid)
            if s.status in DONE and key not in self.reported:
                self.reported.add(key)
                self.report(DONE[s.status])

    # 着いた位置の誤差と、走った間の隙間の最小を、判定とともに1行で出す。
    def report(self, status):
        if self.goal is None or self.pose is None:
            return
        error, yaw_error, ok = self.judge.judge(self.goal, self.pose, self.min_gap)
        ok = ok and status == 'SUCCEEDED'
        self.get_logger().info(
            f'{status}: error={error:.3f} m yaw_error={yaw_error:.1f} deg '
            f'min_clearance={self.min_gap:.3f} m {"OK" if ok else "NG"}')

    # 3つの目的地に、矢印と番号の目印を出す（RViz2 で、目的地を与える場所の目安にする）。
    def publish_targets(self):
        markers = MarkerArray()
        for i, (x, y, yaw_deg) in enumerate(TARGETS):
            for kind in (Marker.ARROW, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns = 'targets'
                m.id = 2 * i + (kind == Marker.TEXT_VIEW_FACING)
                m.type = kind
                m.pose.position.x = x
                m.pose.position.y = y
                m.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
                m.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 1.0
                if kind == Marker.ARROW:
                    m.scale.x, m.scale.y, m.scale.z = 0.3, 0.05, 0.05
                else:
                    m.pose.position.z = 0.3
                    m.scale.z = 0.2
                    m.text = str(i + 1)
                markers.markers.append(m)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = GoalMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

**`goal_monitor.py` の解説**

- **`/navigate_to_pose/_action/status`**: アクションのサーバーは、受けた目的ごとの状態（[`action_msgs/msg/GoalStatus`](https://github.com/ros2/rcl_interfaces/blob/jazzy/action_msgs/msg/GoalStatus.msg)。受け付けた・実行中・成功・取り消し・失敗 等）の一覧を、このトピックに出す。名前に `_action` を含むトピックは、`ros2 topic list` では既定で表示されない（隠れたトピック）が、ふつうのトピックと同じく受けられる。このノードは、アクションを頼む側ではないので、結果を受け取る代わりに、この一覧を見て、目的が終わったことを知る。
- **`on_status`**: 一覧には、終わった目的も、しばらく残る。目的ごとの ID（`goal_id.uuid`。16バイト）を `bytes` にして `reported` の集合に入れ、同じ目的を2回判定しないようにする。
- **`on_goal`**: 目的地を受けるたびに、隙間の最小を測り直す（区間ごとの最小にする）。`near` は、3つの目的地のうち、受けた目的地から 0.5 m 以内のものの番号の並びで、無ければ `-` を出す。RViz2 でクリックした位置が、どの目的地のつもりかを、ログで分かるようにするためである。
- **`report`**: 判定のときの「着いた位置」は、目的が終わったと知った時点の真の位置である。台車は止まっているので、その時点の位置でよい。
- **`publish_targets`**: 矢印（`Marker.ARROW`）は、目的地の位置から、目的地の向きへ 0.3 m 伸びる。番号（`Marker.TEXT_VIEW_FACING`。いつも画面の正面を向く文字）は、矢印の上 0.3 m に置く。1つの `MarkerArray` の中の目印は、`ns` と `id` の組で区別するので、矢印を偶数、番号を奇数の `id` にした（`kind == Marker.TEXT_VIEW_FACING` は、真なら 1、偽なら 0 として足される）。目印の型は [`visualization_msgs/msg/Marker`](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg)。

### 5-2. パッケージの設定と、ビルド

`goal_monitor` を `ros2 run` で起動できるように、`setup.py` の `console_scripts` に1行を足す（最後の行）。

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
            'goal_monitor = ackermann_navigation.goal_monitor:main',
        ],
    },
)
```

`package.xml` には、このノードが使うメッセージのパッケージを足す（フェーズ6-1で足した行の後）。

ファイル: `~/ros2_ws/src/ackermann_navigation/package.xml`（足す行）

```xml
  <exec_depend>action_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>visualization_msgs</exec_depend>
```

ビルドして、実行ファイルを確かめる。

```bash
cd ~/ros2_ws

colcon build --symlink-install --packages-select ackermann_navigation

source ~/ros2_ws/install/setup.bash

ros2 pkg executables ackermann_navigation
```

**期待する結果**（`colcon build` の表示は省いた）:

```text
ackermann_navigation goal_monitor
ackermann_navigation map_checker
ackermann_navigation plan_monitor
```

`goal_monitor` が、実行ファイルとして登録された。

## 6. 動かす

### 6-1. 起動する

T1 で、箱を置いた部屋のワールドを開いてシミュレーションを起動し、T2 で駆動のノードを、T3 でオドメトリのノードを、T4 で Nav2 を起動する（T1・T3・T4 は、フェーズ6-1の6-1節と同じ）。T4 に `Managed nodes are active` が出たら、T5 で判定のノードを起動する。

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

ros2 launch ackermann_navigation nav2.launch.py

# T5
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_navigation goal_monitor
```

**期待する結果**: T4 の表示は、フェーズ6-1の6-1節と同じで、最後に `Managed nodes are active` が出る（完了条件）。T2 は、フェーズ2-2と同じく、起動の1行（`min_radius=0.372 m, cmd_timeout=1.0 s`）を出し、`/cmd_vel` が届かない間は、何も出さない。T5 は、目的地を受けるまで、何も表示しない。

T7 で、`/goal_pose` を誰が受けているかを確かめる。

```bash
# T7
ros2 topic info /goal_pose
```

**期待する結果**:

```text
Type: geometry_msgs/msg/PoseStamped
Publisher count: 0
Subscription count: 2
```

`Subscription count: 2` の2つは、T4 の `bt_navigator` と、T5 の `goal_monitor` である（完了条件）。出す側（`Publisher count`）は、まだ無い。次の6-2節で RViz2 を起動すると、RViz2 が出す側になる。

### 6-2. RViz2 で地図と目的地の目印を表示する

T6 で RViz2 を起動し、表示の項目を足す。

```bash
# T6
source ~/ros2_ws/install/setup.bash

rviz2 --ros-args -p use_sim_time:=true
```

1. 左の「Global Options」の「Fixed Frame」を `map` にする。この後の「2D Goal Pose」は、Fixed Frame の座標で目的地を出すので、`map` にしておく必要がある。
2. 左下の「Add」を押し、「By topic」のタブで、`/map` の下の「Map」を選んで「OK」を押す。
3. 同じように、`/global_costmap/costmap` の下の「Map」を足し、その項目の「Color Scheme」を `costmap` にする。
4. 同じように、`/scan` の下の「LaserScan」、`/plan` の下の「Path」、`/nav_targets` の下の「MarkerArray」を足す。
5. 「Add」の「By display type」のタブで「RobotModel」を足し、その項目の「Description Topic」を `/robot_description` にする（フェーズ1-1の8-1節）。

**期待する結果**（作成時には画面を開いて確かめておらず、想定したもの）: フェーズ5の地図（灰色の未知・白っぽい空き・黒い壁と箱）の上に、コストマップの色（壁と箱の周りに、外形が触れる所と、膨らませた 0.3 m の範囲）が重なる。原点に台車の形が描かれ、LiDAR の点が、地図の壁と箱の線に重なる。オレンジの矢印と番号 1〜3 が、3つの目的地に描かれる（矢印の向きが、目的地の向き）。目的地2の矢印だけ、左（x の負の向き）を向く。表示の項目を足した状態は、「File」→「Save Config As」で保存しておくと、次からは、`rviz2 -d <保存したファイル> --ros-args -p use_sim_time:=true` で同じ表示で開ける。

### 6-3. 3つの目的地へ走らせる

RViz2 の上の道具の並びから「2D Goal Pose」を選び、目的地1の矢印の根元の所で、左のボタンを押したまま、矢印の向きへドラッグして離す。台車が走り始める。T5 に、着いた判定の行が出たら、目的地2、目的地3の順に、同じように与える。前の目的地に着く前に次を与えると、前の目的は失敗（`ABORTED`）として打ち切られ、新しい目的地へ向かう。このとき T5 に、`ABORTED: … NG` の行が1行出る。打ち切られた目的の行だが、`goal_monitor` は、すでに新しい目的地を覚えているので、誤差は新しい目的地との差になっていて、意味が無い。無視して、新しい目的地の判定の行を待つ。

**期待する結果**（RViz2 の画面は、想定したもの）: 目的地を与えると、`/plan` の経路（緑の線）が描かれ、台車がそれをたどる。目的地1では、出発点と目的地の手前で、短い前後の切り返しが入ることがある。目的地2と目的地3は、前の目的地と向きが逆なので、途中で切り返して、後ろ向きに進む区間がある（フェーズ6-1の6-3節）。走る間、経路は1秒ごとに計画し直され、台車の位置から始まる線に置き換わる。1つの目的地に着くまでの時間は、作成時は、十数秒から数十秒だった（PC の速さで変わる）。

**期待する結果**（T5 の表示。目的地の座標と向きは、クリックした位置とドラッグした向きになり、誤差・隙間の値は実行ごとに変わる）:

```text
[INFO] [1796522483.659743388] [goal_monitor]: goal: x=1.80 y=-0.90 yaw=0 deg (target 1)
[INFO] [1796522495.794795372] [goal_monitor]: SUCCEEDED: error=0.080 m yaw_error=21.2 deg min_clearance=0.425 m OK
[INFO] [1796522497.531142413] [goal_monitor]: goal: x=0.30 y=0.90 yaw=180 deg (target 2)
[INFO] [1796522517.531748733] [goal_monitor]: SUCCEEDED: error=0.151 m yaw_error=8.5 deg min_clearance=0.425 m OK
[INFO] [1796522519.466149748] [goal_monitor]: goal: x=0.00 y=0.00 yaw=0 deg (target 3)
[INFO] [1796522528.817479928] [goal_monitor]: SUCCEEDED: error=0.124 m yaw_error=16.4 deg min_clearance=0.333 m OK
```

- **`goal: … (target 1)`**: 受けた目的地が、目的地1から 0.5 m 以内だった。`target -` なら、どの目的地からも離れた所に与えている。
- **`SUCCEEDED: … OK`**: Nav2 が着いたと判定し（`SUCCEEDED`）、真の位置で、2-5節の基準を満たした。3つの目的地のすべてで、この行が出れば完了である（完了条件）。
- **`error`・`yaw_error`**: 真の位置と目的地の差。作成時の15回の実行（うち1回は、8節の `Lookup would require extrapolation` の項目の誤りで、目的地2・3を走れなかった）で、着いた43の区間は、位置が 0.021〜0.183 m、向きが 0.2〜30.1° だった。Nav2 の許容（0.15 m・約 20°）を、真の位置では少し超えることがある（上の目的地2の 0.151 m、目的地1の 21.2°）。2-5節の、推定のずれのためである。
- **`min_clearance`**: その区間を走った間の、外形と壁・箱との隙間の最小。作成時は、着いた43の区間で 0.324〜0.501 m で、ぶつからなかった。コストマップが、壁と箱の周りを 0.3 m 膨らませて、経路を遠ざけたためである（フェーズ6-1の2-3節）。

**期待する結果**（T4 の表示の抜粋。目的地1のとき。時刻は実行ごとに変わる。`Passing new path to controller.` の行は、1秒に1行ずつ続くので、間を省いた）:

```text
[bt_navigator-6] [INFO] [1796522483.631269997] [bt_navigator]: Begin navigating from current location (-0.00, -0.00) to (1.80, -0.90)
[controller_server-4] [INFO] [1796522483.663335954] [controller_server]: Received a goal, begin computing control effort.
[controller_server-4] [WARN] [1796522483.663579372] [controller_server]: No goal checker was specified in parameter 'current_goal_checker'. Server will use only plugin loaded goal_checker . This warning will appear once.
[controller_server-4] [WARN] [1796522483.663617733] [controller_server]: No progress checker was specified in parameter 'current_progress_checker'. Server will use only plugin loaded progress_checker . This warning will appear once.
[controller_server-4] [INFO] [1796522484.713747607] [controller_server]: Passing new path to controller.
[controller_server-4] [INFO] [1796522485.763753507] [controller_server]: Passing new path to controller.
[controller_server-4] [INFO] [1796522495.763785232] [controller_server]: Reached the goal!
[bt_navigator-6] [INFO] [1796522495.792830554] [bt_navigator]: Goal succeeded
```

- **`Begin navigating from current location … to …`**: `bt_navigator` が、`/goal_pose` から目的地を受け、推定した今の位置から走り始めた（2-1節）。
- **`Received a goal, begin computing control effort.`**: 行動ツリーの追従の葉が、追従器のサーバーに経路を渡した。
- **`Passing new path to controller.`**: 1秒ごとに計画し直した経路を、追従器に渡し直した（2-1節）。
- **`Reached the goal!`・`Goal succeeded`**: 着いたかの判定器が、推定の位置で着いたと判定し、目的が成功になった。
- **`WARN` の2行**: 判定器を、目的ごとに選ぶ設定を書いていないので、1つだけ読み込んだものを使う、という知らせで、誤りではない（最初の目的地のときに1回ずつ出る）。

T2 には、走っている間に、次のような `WARN` の行が、目的地3つで合わせて数行〜十数行出る（作成時は0〜14行）。

```text
[WARN] [1796523733.481350738] [ackermann_drive]: cannot turn as commanded: omega -0.230 -> -0.213 rad/s
```

追従器が求めた角速度が、その速さで曲がれる範囲を超えたので、駆動のノードが、最小の回転半径で曲がれる角速度に丸めた（2-2節の終わり）。

**画面を使わずに目的地を与えるとき**: RViz2 の代わりに、T7 から、同じ `/goal_pose` に目的地を出せる。`--once` は1回だけ出して終わる指定、`-w 2` は、受ける側が2つ（`bt_navigator` と `goal_monitor`）そろうまで待ってから出す指定である（そろう前に出すと、出したものが届かないことがある）。向きは四元数で、0° は `w: 1.0`、180° は `z: 1.0, w: 0.0` である（フェーズ6-1の6-3節）。T5 に判定の行が出てから、次のコマンドを実行する。

```bash
# T7
ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 1.8, y: -0.9}, orientation: {w: 1.0}}}"

ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 0.3, y: 0.9}, orientation: {z: 1.0, w: 0.0}}}"

ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}"
```

**期待する結果**（T7 の1つ目のコマンドの表示。`Waiting for …` の行の数は、実行ごとに変わる）:

```text
Waiting for at least 2 matching subscription(s)...
publisher: beginning loop
publishing #1: geometry_msgs.msg.PoseStamped(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=0, nanosec=0), frame_id='map'), pose=geometry_msgs.msg.Pose(position=geometry_msgs.msg.Point(x=1.8, y=-0.9, z=0.0), orientation=geometry_msgs.msg.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)))
```

`publishing #1` の1行が、出した目的地である。T5 と T4 の表示は、RViz2 で与えたときと同じ形で、目的地の座標は、上の T5 の表示のとおり、ちょうど 1.80・−0.90 等になる。

3つの目的地を確かめたら、T6 の RViz2 を閉じ、T5・T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

### 6-4. 回復の流れを見る（任意）

向きの許容を小さくして、2-3節の「位置の許容の中で止まったまま進まない」状態を起こし、行動ツリーの回復の流れを、T4 のログで見る。6-1節のとおり T1〜T5 を起動し直す（台車を出発点に戻すため）。T6 の RViz2 も、6-2節のとおり起動しておく。T4 に `Managed nodes are active` が出たら、T7 で、追従器のサーバーの向きの許容を、0.35 rad から 0.1 rad（約 5.7°）に変える。

```bash
# T7
ros2 param set /controller_server goal_checker.yaw_goal_tolerance 0.1
```

**期待する結果**:

```text
Set parameter successful
```

`ros2 param set` は、動いているノードのパラメータを変える。この変更は、T4 を止めるまでの間だけ効く（`nav2.yaml` は変わらない）。

続けて、6-3節のとおり、目的地1だけを与え、T4 の表示を見る。数分かかる。

**期待する結果**（T4 の表示の抜粋。作成時の実行のもの。`Passing new path to controller.` の行と、時刻を省き、同じ形の繰り返しを `（中略）` にした。回復の手の順番と回数は、作成時のもので、実行ごとに変わりうる）:

```text
[bt_navigator]: Begin navigating from current location (-0.00, -0.00) to (1.80, -0.90)
[controller_server]: Received a goal, begin computing control effort.
[controller_server]: Failed to make progress
[controller_server]: [follow_path] [ActionServer] Aborting handle.
[local_costmap.local_costmap]: Received request to clear entirely the local_costmap
[controller_server]: Received a goal, begin computing control effort.
[controller_server]: Failed to make progress
[controller_server]: [follow_path] [ActionServer] Aborting handle.
[local_costmap.local_costmap]: Received request to clear entirely the local_costmap
[global_costmap.global_costmap]: Received request to clear entirely the global_costmap
[controller_server]: Received a goal, begin computing control effort.
（中略）
[behavior_server]: Running spin
[behavior_server]: Turning 1.57 for spin behavior.
[behavior_server]: Exceeded time allowance before reaching the Spin goal - Exiting Spin
[behavior_server]: spin failed
[behavior_server]: Running wait
[behavior_server]: wait completed successfully
（中略）
[behavior_server]: Running backup
[behavior_server]: backup completed successfully
（中略）
[behavior_server]: Running backup
[behavior_server]: backup completed successfully
[controller_server]: Received a goal, begin computing control effort.
[controller_server]: Reached the goal!
[bt_navigator]: Goal succeeded
```

- **`Failed to make progress`**: 台車が、位置の許容に入った後、向きが合わずに前後に小さく動くだけになり、進んでいるかの判定（10秒で 0.2 m）で、追従が失敗になった（2-3節）。
- **1回目の `clear entirely the local_costmap`**: 追従の葉の小さな回復（局所のコストマップを消して、もう1回だけ追従を試す）。もう1回も失敗すると、外側の回復の枝に進む。
- **2つのコストマップを消す行**: 外側の回復の1つ目の手。
- **`Running spin` から `spin failed`**: 2つ目の手の `Spin`。この台車は回れないので、時間の上限で失敗し（`Exceeded time allowance`）、同じ回のうちに、次の `Wait` を行った（2-4節）。
- **`Running backup`・`backup completed successfully`**: 3つ目の手の `BackUp`。0.3 m 下がってから、追従をやり直す。
- **T2 の表示**: `Spin` の間、T2 には、`cannot turn as commanded: omega … -> 0.000 rad/s` の `WARN` の行が出る。速さ0の指令では曲がれないので、駆動のノードが角速度を0にした（フェーズ2-1の、`v` が0のときの扱い）。
- 作成時は、2回の実行のどちらでも、外側の回復の手を、コストマップを消す → `Spin` と `Wait` → `BackUp` の順に2巡（6回）使い、2回目の `BackUp` で下がった後に、向きが許容に入って着いた（目的地を与えてから数分）。

最後は、作成時のように着く（T5 に `SUCCEEDED: … OK`）こともあれば、6回の回復の後も着けずに、目的が失敗になる（T4 に `Goal failed`、T5 に `ABORTED: … NG`）こともある。どちらでも、計画・追従・回復の流れは、ログで同じように読める。作成時の T5 の表示は、次のとおりだった。向きの許容を 0.1 rad に絞ったので、推定の向きが許容に入るまで、着いたとしなかった。そのため、6-3節より向きの誤差が小さい（下がって追い直したことで、許容に入る向きで着けた）。

```text
[INFO] [1797641231.306112971] [goal_monitor]: SUCCEEDED: error=0.063 m yaw_error=4.3 deg min_clearance=0.341 m OK
```

確かめたら、T6 の RViz2 を閉じ、T5・T4・T3・T2・T1 の順に、`Ctrl+C` で止める。次に T4 を起動すると、向きの許容は、`nav2.yaml` の 0.35 rad に戻る。

## 7. まとめ

- RViz2 の「2D Goal Pose」は、目的地を `/goal_pose` に出し、`bt_navigator` が受けて、`navigate_to_pose` の仕事を始める。
- 既定の行動ツリーは、1秒ごとの計画と、経路の追従を同時に進め、失敗すると、回復の動作（コストマップを消す・`Spin`・`Wait`・`BackUp`）を1つ行ってやり直す。6回やり直しても失敗したら、目的を失敗にする。
- 追従器 Regulated Pure Pursuit は、経路の上の先読みの点を通る円弧の曲率から角速度を決め、曲がりと目的地の手前で速さを落とす。先読みの点が後ろにあれば後退し、切り返しの点の先は見ない。
- 着いたかの判定は、推定した位置で行う。その場で回れない台車では、着いた後に向きを直せないので、向きの許容を、追い方で決まる誤差より大きくする。回復の動作では、`BackUp` が役に立ち、`Spin` は働かない。
- 真の位置で確かめると、Nav2 の許容を推定のずれの分だけ超えることがあった。許容に推定のずれの見込みを足した基準で、3つの目的地に、壁と箱にぶつからずに着いた。

## 8. つまずきやすい点

- **RViz2 で与えた目的地が思った所にならない、または台車が動かない**: 「Fixed Frame」が `map` 以外（例: `odom`・`base_footprint`）だと、目的地がそのフレームの座標で出て、`bt_navigator` が `map` に直した所へ走り出すか、直せずに T4 に誤りが出る。`goal_monitor` はフレームを見ないので、判定も狂う。6-2節の手順1で `map` にする。T4 に `Managed nodes are active` が出る前に与えた目的地も、受け付けられない。
- **T4 に `Begin navigating` が出るのに、台車が動かない**: T2 の駆動のノードを起動していない（このページでは T2 を使う）。`ros2 topic echo /cmd_vel` で、指令が出ているかを確かめる。
- **T5 に何も出ない、または判定の行だけが出ない**: T5 を、目的地を与えた後に起動すると、その目的地を知らないので、判定の行を出さない（`report` が何もしない）。T5 を先に起動してから、目的地を与え直す。
- **T5 が `target -` を出す**: RViz2 でクリックした位置が、3つの目的地のどれからも 0.5 m 以上離れている。目印の矢印の根元をクリックし直す。
- **T5 が `SUCCEEDED: … NG` を出す**: Nav2 は着いたと判定したが、真の位置で基準を超えた。誤差は、与えた目的地（RViz2 でクリックした位置とドラッグした向き）との差なので、目印からずれた所に与えても、そのために大きくなることはない。基準を超えるのは、推定のずれが大きかったときである（2-5節）。もう一度、同じ目的地を与えて確かめる。
- **目的地に着かずに数分かかり、T4 に `Failed to make progress` が続く**: 6-4節の流れが起きている。向きの許容（`yaw_goal_tolerance`）を、6-4節で変えたままにしていないかを確かめる（T4 を起動し直すと戻る）。
- **途中から、T4 に `Lookup would require extrapolation` の `ERROR` が続き、目的が、すぐに `ABORTED` になる**: TF の `odom → base_footprint` が止まった。T3 のオドメトリのノードが止まっていないかを確かめる。作成時に1回、T3 と T5 が、rclpy がメッセージを取り出す所で `RuntimeError: Unable to convert call argument '0' to Python object` を出して終了した（自作のコードの行ではなく、原因は確かめていない。このページの確かめで、目的地へ走らせた19回の起動で1回）。このときは、T5〜T1 をすべて止め、6-1節から起動し直す（T3 だけを起動し直すと、オドメトリが 0 から始まり、台車の真の位置と食い違う）。
- **`ros2 param set` が `Node not found` を出す**: ROS 2 のデーモン（ノードの一覧を覚えておく裏方のプロセス）が、`controller_server` をまだ知らない。少し待ってからやり直すか、`--no-daemon` を付けて、`ros2 param set --no-daemon /controller_server goal_checker.yaw_goal_tolerance 0.1` のように実行する。
- **`ros2 topic pub` が `Waiting for at least 2 matching subscription(s)...` のまま進まない**: T4（`bt_navigator`）か T5（`goal_monitor`）が、起動していない。6-1節の `ros2 topic info /goal_pose` で、`Subscription count` を確かめる。
- **経路の曲がりの半径を確かめたい**: フェーズ6-1の `plan_monitor` は、走っている間は、1秒ごとの計画し直しのたびに1行を出し、台車の近くの短い経路では、曲がりの半径を小さく測ることがある（フェーズ6-1の作成の前の予備の実験。`PathChecker` でとても短い区間を除く前の観察で、除いた後は確かめていない）。曲がりの半径は、フェーズ6-1のとおり、台車を止めたまま計画だけを頼んで確かめる。

## 次へ

これで、Gazebo の中のアッカーマンの台車が、Nav2 で目的地まで自律で移動する、という教材のゴールに着いた。この先の発展（フェーズ7の深度カメラ、フェーズ8の実機への移植、フェーズ9のプログラムからの Nav2 の操作）の予定は、[学習計画](learning_plan.md) の「発展（フェーズ7〜9）」に書いた。

## 出典

このページの技術的な記述は、次の文書とソースを読んで、自分の言葉でまとめたもの（逐語の転載ではない）。サンプルのコードは、この教材で書いたもの。

- 行動ツリー: `nav2_bt_navigator` の [`behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)（jazzy のブランチ。作成時に導入した 1.3.14 のものと同じ形）。`/goal_pose` を受けることは、導入した `nav2_bt_navigator` のヘッダ `navigators/navigate_to_pose.hpp`（目的地のトピックの購読）で確かめ、作成時の実行で、受ける側の数とログで確かめた
- 追従器 Regulated Pure Pursuit: [`nav2_regulated_pure_pursuit_controller` の README](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_regulated_pure_pursuit_controller/README.md)（jazzy のブランチ。パラメータの意味と、アッカーマンの台車では `use_rotate_to_heading` を切る勧め）と、同じブランチの `src/regulated_pure_pursuit_controller.cpp`（曲率の式、後退の向きの決め方、切り返しの点までの距離で先読みを縮める処理）
- 着いたかの判定器が、位置が一度合えば位置を見直さないこと: 導入した `nav2_controller` のヘッダ `plugins/simple_goal_checker.hpp`
- 回復の動作の振る舞い: 作成時に導入した 1.3.14 の各パッケージのログ（`Exceeded time allowance`・`Turning 1.57`）と、上の行動ツリーのファイル（`Spin` の角度・`Wait` の秒数・`BackUp` の距離と速さ）
- メッセージの型: [`geometry_msgs/msg/PoseStamped`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg)・[`nav_msgs/msg/Odometry`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg)・[`action_msgs/msg/GoalStatusArray`](https://github.com/ros2/rcl_interfaces/blob/jazzy/action_msgs/msg/GoalStatusArray.msg)・[`action_msgs/msg/GoalStatus`](https://github.com/ros2/rcl_interfaces/blob/jazzy/action_msgs/msg/GoalStatus.msg)・[`visualization_msgs/msg/Marker`](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg)・[`visualization_msgs/msg/MarkerArray`](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/MarkerArray.msg)・[`nav2_msgs/action/NavigateToPose`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/NavigateToPose.action)
- RViz2 の使い方: [RViz の User Guide（Jazzy）](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/RViz/RViz-User-Guide/RViz-User-Guide.html)
- 図（`img/phase6_2_flow.svg`）は、この教材で作ったもの。
