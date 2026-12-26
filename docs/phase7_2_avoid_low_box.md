# フェーズ7-2: 点群を Nav2 のコストマップに足して、低い箱を避ける

[学習計画](learning_plan.md) の発展の章（フェーズ7）の2つ目の部分。[フェーズ7-1](phase7_1_depth_camera.md) で、台車の前の深度カメラの点群（[`sensor_msgs/msg/PointCloud2`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)）に、LiDAR に写らない低い箱が写ることを確かめた。このページでは、その点群を、[フェーズ6-2](phase6_2_navigate.md) で台車を走らせた Nav2 の **コストマップ**（障害物の近さを表す地図）に足して、低い箱を避けて目的地まで走らせる。点群は、LiDAR の走査とは別の層に書き込む。比べるために、点群を足さずに、同じ目的地へも走らせる。新しい概念は、**複数のセンサを、コストマップの別の層に入れる**ことの1つである。

- 想定環境: Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、Nav2（Gazebo の画面を開かなくても進められる。7-4節の RViz2 は、画面を開く）
- 前提: [フェーズ7-1](phase7_1_depth_camera.md)（深度カメラを足した台車の模型・中継の設定・低い箱を足した部屋のワールド `room_low_box.sdf`）。[フェーズ6-2](phase6_2_navigate.md)（目的地へ走らせる手順と、判定のクラス `GoalJudge`・ノード `goal_monitor`）。[フェーズ6-1](phase6_1_nav2_setup.md)（Nav2 の設定 `nav2.yaml`・launch `nav2.launch.py`）。[フェーズ5](phase5_slam.md)（保存した地図 `~/ros2_ws/maps/room_boxes.yaml`）。親プロジェクトの節は、フェーズ3-1と同じ
- 所要の目安: 1〜2コマ
- 言語: YAML（コストマップの設定）、Python（launch・クラス・ノード）

> **このページの位置づけ**: このページは、ゴール（フェーズ6-2）の後に任意で進む発展の章である。フェーズ6-1の `nav2.yaml` は書き換えず、点群の層を足す設定を別のファイルにして、launch の引数で重ねる。引数を渡さなければ、Nav2 の設定は、フェーズ6-2までと同じになる。地図は、フェーズ5で保存したものをそのまま使う。低い箱は LiDAR に写らないので、地図には無い。
>
> **期待する結果の出どころ**: 5節の `python3` の表示、6-3節の `ros2 pkg executables`・`ros2 launch --show-args` の表示、7-3節の `gz service` の表示、8節の `ros2 param get` の表示、7節の `low_box_monitor` のログの表示は、作成時に使い捨てのワークスペースで実際に実行して確かめたものである（Gazebo は、画面なしで起動した。launch の引数 `gz_args:='-r -s'`）。2節・7節・8節・10節に書いた走行の結果（隙間・誤差・回数）と、コストマップの振る舞いは、作成時に、同じように起動して測ったものである。先に、ワールドの寸法から直接作った地図（低い箱は入れていない）で、確認用のプログラムで測り、次に、フェーズ5の手順で作った地図で、このページの手順のとおりに走らせた（LiDAR だけを1回、点群の層を足して3回、箱を取り除くのを1回、8節の設定を1回）。7節の表示の例は、後の方のものである。回数は、条件ごとに1〜8回と少なく、値は実行ごとに変わる。時刻・パス・ユーザー名は、実行ごと・環境ごとに変わる。Gazebo の画面の見え方と、7-4節の RViz2 の画面の見え方は、作成時には開いて確かめておらず、設定とツールの振る舞いから想定したものである。10節の誤りのときの様子は、走行の結果として書いたもののほかは、作成時には起こしておらず、ツールの振る舞いから想定したものである。実機では、確かめていない。

## 0. 学習目標と完了条件

1. LiDAR だけのコストマップでは、低い箱に対して何が起きるかを説明できる（2-1節）。
2. 障害物の層が、点を書き込む処理と跡を消す処理を持つことと、2つのセンサを別の層に分ける理由を説明できる（2-2節・2-3節）。
3. 点群の層を足す設定を、別のファイルにして、launch の引数で重ねられる（4節）。
4. 低い箱との隙間と、コストマップの中の低い箱のマスの数を表示して、避けて着いたかを判定するノードを書ける（5節・6節）。

**完了条件**:

- 点群の層を足して起動すると、走り出す前に、`low_box_monitor` の行の `cells local` と `global` が、どちらも 0 でない（7-2節）。
- 同じ起動で、目的地 (1.8, 0)、向き 0° へ走らせると、`SUCCEEDED: … OK` の行が出て、`min_clearance` が 0 より大きい（7-2節）。
- 比べるために、点群の層を足さずに同じ目的地へ走らせると、`cells` は 0 のままで、`low_box_gap` が 0.000 になり、判定は `NG` になる（7-1節）。

## 1. 全体像

T1 で、低い箱を足した部屋のシミュレーションを起動し、T2 で駆動のノード、T3 でオドメトリのノード、T4 で Nav2 を起動する。T5 で、このページで書く `low_box_monitor` を起動し、T7 から目的地を出す。T6 は、RViz2（任意）に使う。ターミナルの役割は、フェーズ6-2と同じで、T5 の `goal_monitor` を `low_box_monitor` に置き換える。

![フェーズ7-2で動かすものと、データの流れ。T1 の Gazebo と ros_gz_bridge は、低い箱を足した部屋で台車を動かし、LiDAR の走査 /scan、深度カメラの点群 /camera/points、真の位置 /ground_truth/odom を ROS 2 へ中継する。T4 の Nav2 の2つのコストマップは、/scan を障害物の層 obstacle_layer に、/camera/points を別の障害物の層 camera_layer（このページで足す）に書き込み、層を重ねる。T4 の計画器と追従器は、重ねたコストマップを使って /cmd_vel を出し、T2 の ackermann_drive が、舵の角度と後輪の速さに直して台車を動かす。T7 から目的地を /goal_pose に出すと、T4 の Nav2 と、T5 の low_box_monitor（このページで書く）が受ける。low_box_monitor は、真の位置と、2つのコストマップも受けて、低い箱との隙間と、低い箱のマスの数を表示し、着いた結果を判定する。T3 の ackermann_odometry、T4 の map_server と amcl、TF、任意の RViz2 は、図を簡単にするため描いていない](img/phase7_2_flow.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart LR
    SIM["Gazebo・bridge（T1）<br/>低い箱のある部屋で<br/>台車を動かす"] -- "/scan" --> SL["obstacle_layer（T4）<br/>LiDAR の走査を<br/>書き込む層"]
    SIM -- "/camera/points" --> CL["camera_layer（T4）<br/>深度カメラの点群を<br/>書き込む層"]
    SL -- "重ねる" --> NAV["Nav2（T4）<br/>層を重ねたコストマップで<br/>計画して追従する"]
    CL -- "重ねる" --> NAV
    NAV -- "/cmd_vel" --> DR["ackermann_drive（T2）<br/>指令を舵の角度と<br/>後輪の速さに直す"]
    DR -- "舵と後輪の指令" --> SIM
    GOAL["ros2 topic pub（T7）<br/>目的地を出す"] -- "/goal_pose" --> NAV
    GOAL -- "/goal_pose" --> MON["low_box_monitor（T5）<br/>箱との隙間とマスの数を<br/>表示し、結果を判定する"]
    SIM -- "/ground_truth/odom" --> MON
    NAV -- "2つのコストマップ" --> MON
    classDef pkg fill:#f3eefa,stroke:#7a5aa6
    classDef own fill:#fff4e5,stroke:#c77d1a
    classDef gz fill:#eef7ee,stroke:#3a8a3a
    class SL,NAV,DR,GOAL pkg
    class CL,MON own
    class SIM gz
```

紫の箱は ROS 2 のノード・層・コマンド、橙の箱はこのページで足すもの、緑の箱は Gazebo（シミュレータ）である。T3 の `ackermann_odometry`、T4 の `map_server` と `amcl`、TF、任意の RViz2 は描いていない。

</details>

- **層**: コストマップの中の、情報の出どころごとの部分（フェーズ6-1の2-3節）。`obstacle_layer` と `camera_layer` は、同じ種類（障害物の層）の部品を2つ使う。
- **`low_box_monitor`**: フェーズ6-2の `goal_monitor` に、低い箱についての表示を足した、答え合わせのためのノード。Nav2 は、このノードの値を使わない。

## 2. 低い箱を、コストマップに入れる

### 2-1. LiDAR だけだと何が起きるか

フェーズ6-2までのコストマップが受けるセンサは、地面から 0.10 m の高さを見る LiDAR だけである。高さ 0.06 m の箱は、地図にも障害物の層にも出ないので、計画器は、箱の上をまっすぐ通る経路を作る。

作成時の走行（この条件で2回。条件の違う以前の実験の2回でも、同じ結果だった）では、台車はまっすぐ進み、箱に当たって x＝0.51 m で止まった。車輪は空転し続けたので、車輪の回転から積算するオドメトリは（測った1回では）1.77 m まで進み、Nav2 は `SUCCEEDED`（着いた）を返した。台車の真の位置は、目的地から 1.291 m 手前だった。**Nav2 の「着いた」は、推定した位置での判定**（フェーズ6-2の2-5節）なので、真の位置で確かめないと、この失敗は見えない。地図の上の位置を推定する AMCL が、このずれに気づかない理由は、確かめていない。

### 2-2. 障害物の層の、書き込みと消す処理

点群を受ける層は、フェーズ6-1の `obstacle_layer` と同じ部品（`nav2_costmap_2d::ObstacleLayer`）で、2つの処理を持つ。

- **書き込み**（`marking`）: 高さが決めた範囲にある点の所のマスを、障害物にする。
- **消す処理**（`clearing`）: センサの位置から点までの直線が通るマスを、「何も無い」に戻す。動いた物や、無くなった物の跡を残さないためである。

消す処理は、上から見た2次元の直線で行い、直線の高さは考えない。1つの層の中では、消した後に書き込むので、今見えている点のマスは残る。

### 2-3. なぜ別の層にするか

点群を、LiDAR の走査と同じ `obstacle_layer` に足すこともできる。しかし、LiDAR の光線は、低い箱の **上を通り抜けて**、その先の壁に当たる。上から見た2次元の直線で消すので、箱のマスは「光線が通り抜けた所」とみなされ、消される。カメラに箱が写っている間は書き直されるが、箱がカメラの視野から外れると、消えたままになる。

作成時に、同じ層に足して走らせたところ（1回）、目的地には着いた（低い箱との隙間の最小 0.072 m、位置の誤差 0.105 m）が、箱を避けるために向きを変え始めた所で、局所のコストマップの箱が消えた。

層を分けると、LiDAR の光線が消すのは、LiDAR の層だけになる。カメラの層に書いた箱は残り、層を重ねたコストマップに出る。

### 2-4. 高さの下限と、距離

点群の層では、次の値を使う。

| 項目 | 値 | 理由 |
|---|---|---|
| `min_obstacle_height` | 0.03 m | これより低い点は使わない。地面を障害物にしないため（フェーズ7-1の2-5節と8節と同じ値） |
| `max_obstacle_height` | 0.5 m | この部屋の壁と箱のうち、台車（約 0.1 m）に関わる高さを十分に含む |
| `obstacle_max_range` | 2.0 m | 書き込む距離の上限。カメラの上限 3.0 m より短くした。遠い点ほど、位置と高さの誤差が大きくなるため |
| `raytrace_max_range` | 2.5 m | 消す距離の上限。書き込む距離より長くして、書き込んだ一番遠いマスまで、消す直線が届くようにした |

`max_obstacle_height` は、必ず書く。層の下のセンサごとの既定値は 0.0 m なので、書かないと、地面より上の点が使われない（フェーズ6-1の5-1節と同じ注意）。

フェーズ7-1の8節では、走るときの台車の傾きで、同じ下限で足りるかが残っていた。作成時に、走行中の点群のうち、カメラから 2.0 m（書き込む距離の上限）以内の点を、7回の走行で調べた（1回の走行あたり53〜66個の点群）ところ、下限を超え、壁と箱から 0.15 m より離れた点は、0個だった。

下限には、もう1つの働きがある。下限より低い点は、書き込みだけでなく、**消す処理にも使われない**（点を受ける所で、先に捨てられる）。Nav2 のソースのこの順番からは、跡が消えるのは、その奥に、高さが 0.03〜0.5 m の物が見えるときだけで、奥に地面しか見えない方向では残る、と読める。奥に物が見えない場合は、走らせて確かめてはいない。

### 2-5. 回復の動作は、すべての層を消す

計画や追従に失敗すると、行動ツリーは、コストマップを消してやり直す（フェーズ6-2の2-1節・2-4節）。はじめの小さな回復では、計画の失敗なら全体のコストマップを、追従の失敗なら局所のコストマップを消し、それでも直らなければ、外側の回復で両方を消す。この「消す」は、層を分けていても、**すべての層** に働く。地図の層（`static_layer`）は、次の更新で地図から書き直されるので、壁と高い箱は戻る。カメラの層は、箱がまだカメラに写っていれば書き直されるが、視野の外なら、消えたままになる。

作成時に、点群の層を足して8回走らせたうち、1回（隙間の最小が、8回で一番小さい 0.031 m だった回）で、これが起きた。T4 に、追従器の `RegulatedPurePursuitController detected collision ahead!`（この先でぶつかる）が2回出て、`Received request to clear entirely the local_costmap` で、局所のコストマップが丸ごと消えた。箱はもうカメラの視野の外だったので書き直されず、台車は、全体のコストマップに残っていた箱を避ける経路で、通り抜けた。層を分けても、この消え方は防げない。

## 3. 仕様

| パッケージ | ファイル | 中身 |
|---|---|---|
| `ackermann_navigation` | `config/nav2_camera.yaml`（足す） | `nav2.yaml` に重ねて、2つのコストマップに `camera_layer` を足す設定 |
| `ackermann_navigation` | `launch/nav2.launch.py`（直す） | 重ねる設定を渡す引数 `extra` を足す |
| `ackermann_navigation` | `ackermann_navigation/low_box_judge.py`（足す） | 判定のクラス `LowBoxJudge` と、マスを数える関数。**ROS 2 を使わない** |
| `ackermann_navigation` | `ackermann_navigation/low_box_monitor.py`（足す） | 判定のノード。実行ファイル `low_box_monitor` |
| `ackermann_navigation` | `setup.py`・`package.xml`（直す） | 実行ファイルの登録と、使うパッケージ |

- **低い箱**: フェーズ7-1のワールドの箱。中心 (0.9, 0)、0.3 m 角、高さ 0.06 m（x が 0.75〜1.05 m、y が −0.15〜0.15 m）。
- **目的地**: (1.8, 0)、向き 0°。出発点 (0, 0) との間に、低い箱がある。
- `LowBoxJudge`: フェーズ6-2の `GoalJudge` を継承する。
  - `low_box_gap(x, y, yaw)`: 台車の外形と、低い箱との隙間 [m] を返す（触れていれば 0）。
  - `clearance(x, y, yaw)`: 壁と高い箱との隙間と、低い箱との隙間の、小さい方を返す。判定の基準（位置 0.25 m 以内・向き 35° 以内・隙間が 0 より大きい）は、フェーズ6-2の2-5節と同じになる。
- `count_low_box_cells(data, width, height, resolution, origin_x, origin_y)`: コストマップのマスの並びから、低い箱の所（周り 0.05 m を含む）の、値が 100（障害物）のマスを数える。
- `low_box_monitor`:
  - 受ける: フェーズ6-2の `goal_monitor` が受けるものに加えて、`/local_costmap/costmap`・`/global_costmap/costmap`（[`nav_msgs/msg/OccupancyGrid`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)）と、それぞれの名前に `_updates` を付けたトピック（[`map_msgs/msg/OccupancyGridUpdate`](https://github.com/ros-planning/navigation_msgs/blob/jazzy/map_msgs/msg/OccupancyGridUpdate.msg)）。
  - 出す行: 台車の真の位置と向き、低い箱との隙間、2つのコストマップの低い箱のマスの数。走っている間は1秒ごと、止まっている間は、マスの数が変わったときに出す。目的が終わると、フェーズ6-2と同じ判定の行を出す。

## 4. 点群の層を足す設定と launch

### 4-1. 重ねる設定のファイル

ファイル: `~/ros2_ws/src/ackermann_navigation/config/nav2_camera.yaml`

```yaml
# nav2.yaml に重ねる設定。深度カメラの点群だけを書き込む層 camera_layer を、2つのコストマップに足す。
global_costmap:
  global_costmap:
    ros__parameters:
      plugins: [static_layer, obstacle_layer, camera_layer, inflation_layer]
      camera_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        observation_sources: points
        points:
          topic: /camera/points
          data_type: PointCloud2
          clearing: true
          marking: true
          min_obstacle_height: 0.03
          max_obstacle_height: 0.5
          raytrace_max_range: 2.5
          obstacle_max_range: 2.0

local_costmap:
  local_costmap:
    ros__parameters:
      plugins: [obstacle_layer, camera_layer, inflation_layer]
      camera_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        observation_sources: points
        points:
          topic: /camera/points
          data_type: PointCloud2
          clearing: true
          marking: true
          min_obstacle_height: 0.03
          max_obstacle_height: 0.5
          raytrace_max_range: 2.5
          obstacle_max_range: 2.0
```

**`nav2_camera.yaml` の解説**

- **`plugins`**: 使う層の名前の並び。全体のコストマップは `static_layer`・`obstacle_layer` の後に、局所のコストマップは `obstacle_layer` の後に、`camera_layer` を足した。`inflation_layer` は、障害物のマスの周りを膨らませるので、最後のままにする。同じ名前の値は、後に渡したファイルのものに **丸ごと置き換わる**。並びに1つだけを書き足すことはできないので、全部の名前を書き直す。
- **`camera_layer`**: `plugin` は、`obstacle_layer` と同じ障害物の層の部品。名前を変えて、2つ目の層として使う。
- **`observation_sources: points`** と **`points:`**: この層が受けるセンサの名前と、その設定。`topic` はカメラの点群、`data_type` は `PointCloud2`。
- **`clearing`・`marking`・高さと距離の4つの値**: 2-2節・2-4節のとおり。
- 書いていない値（`obstacle_layer`・`inflation_layer` の中身など）は、`nav2.yaml` のままになる。

### 4-2. launch に、重ねる設定の引数を足す

フェーズ6-1の `nav2.launch.py` を、次の内容に置き換える。変わるのは、`extra` に関する3か所だけである。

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
    # 重ねる設定。渡さなければ nav2.yaml をもう一度渡すだけなので、何も変わらない
    extra = LaunchConfiguration('extra')
    actions = [DeclareLaunchArgument(
        'map', default_value=os.path.expanduser('~/ros2_ws/maps/room_boxes.yaml')),
        DeclareLaunchArgument('extra', default_value=params)]
    for package, name in NODES:
        overrides = {'yaml_filename': map_yaml} if name == 'map_server' else {}
        actions.append(Node(package=package, executable=name, name=name,
                            output='screen', parameters=[params, extra, overrides]))
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': [name for _, name in NODES]}]))
    return LaunchDescription(actions)
```

**変えた所の解説**

- **`extra = LaunchConfiguration('extra')`**: 重ねる設定のファイルのパスを受ける変数。
- **`DeclareLaunchArgument('extra', default_value=params)`**: 引数 `extra` の既定値は、`nav2.yaml` 自身にした。引数を渡さなければ、同じファイルを2回渡すだけなので、何も変わらない。フェーズ6-1・6-2の手順は、そのまま使える。
- **`parameters=[params, extra, overrides]`**: ノードには、後に渡したものの値が勝つ順で渡る（フェーズ6-1の5-2節の `overrides` と同じしくみ）。`nav2.yaml` の次に `extra` を置くと、`extra` に書いた値だけが置き換わる。

## 5. 判定のクラスを書いて、ROS 2 を使わずに確かめる

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/low_box_judge.py`

```python
import math

from ackermann_navigation.goal_judge import GoalJudge

# 低い箱の中心と、一辺の半分の長さ [m]（フェーズ7-1のワールド）
LOW_BOX = ((0.9, 0.0), 0.15)


# フェーズ6-2の判定に、低い箱との隙間を足したクラス（ROS 2 を使わない）。
class LowBoxJudge(GoalJudge):
    # 外形と低い箱との隙間 [m] を返す。0 なら、触れている（重なっている）。
    def low_box_gap(self, x, y, yaw):
        (cx, cy), h = LOW_BOX
        return min(math.hypot(max(abs(px - cx) - h, 0.0), max(abs(py - cy) - h, 0.0))
                   for px, py in self.outline(x, y, yaw))

    # 壁と高い箱との隙間（フェーズ6-2）と、低い箱との隙間の、小さい方を返す。
    def clearance(self, x, y, yaw):
        return min(super().clearance(x, y, yaw), self.low_box_gap(x, y, yaw))


# コストマップのマスの並びから、低い箱の所（周り 0.05 m を含む）にある、障害物のマス（値 100）を数える。
def count_low_box_cells(data, width, height, resolution, origin_x, origin_y):
    (cx, cy), h = LOW_BOX
    reach = h + 0.05
    count = 0
    for row in range(height):
        if abs(origin_y + (row + 0.5) * resolution - cy) > reach:
            continue
        for col in range(width):
            if abs(origin_x + (col + 0.5) * resolution - cx) <= reach:
                count += data[row * width + col] == 100
    return count


if __name__ == '__main__':
    judge = LowBoxJudge()
    for name, pose in [('start', (0.0, 0.0, 0.0)), ('touch', (0.51, 0.0, 0.0)),
                       ('beside', (0.9, -0.4, 0.0))]:
        print(f'{name:6s} low_box_gap={judge.low_box_gap(*pose):.3f} m '
              f'clearance={judge.clearance(*pose):.3f} m')
    # 2 m 四方・0.05 m のマスの作り物のコストマップ（左下の角が (0, -1)）に、箱の前の面の1列だけを書く
    grid = [0] * (40 * 40)
    for row in range(17, 23):
        grid[row * 40 + 15] = 100
    print('cells =', count_low_box_cells(grid, 40, 40, 0.05, 0.0, -1.0))
```

**`low_box_judge.py` の解説**

- **`LowBoxJudge(GoalJudge)`**: フェーズ6-2の `GoalJudge` の、外形の点を取る `outline` と、判定の `judge` をそのまま使う。
- **`low_box_gap`**: 外形の辺の上の各点と、低い箱（正方形）との距離の最小を求める。距離の式は、フェーズ6-2の2-5節と同じである。
- **`clearance`**: 親のクラスの値（壁と高い箱との隙間）と、`low_box_gap` の小さい方を返す。`goal_monitor` は `clearance` で隙間の最小を更新するので、このクラスに差し替えると、判定の `min_clearance` に低い箱も入る。
- **`count_low_box_cells`**: コストマップのマスは、左下の角から、1行ずつ並んでいる。マスの中心の座標を求め、低い箱の中心から、x と y のそれぞれで「箱の半分の幅＋0.05 m」以内にある、値が 100 のマスを数える。周りの 0.05 m は、マス1つ分の余裕である。局所のコストマップは `odom`、全体のコストマップは `map` の座標だが、出発点ではどちらの原点もワールドの原点とほぼ重なるので、同じ箱の位置で数える。オドメトリや位置の推定のずれが大きくなると、数が減ることがある。
- **最後の確かめ**: 3つの位置の隙間と、作り物のコストマップのマスの数を表示する。

ROS 2 を使わずに、このファイルを実行して確かめる。

```bash
cd ~/ros2_ws/src/ackermann_navigation

python3 -m ackermann_navigation.low_box_judge
```

**期待する結果**:

```text
start  low_box_gap=0.510 m clearance=0.510 m
touch  low_box_gap=0.000 m clearance=0.000 m
beside low_box_gap=0.155 m clearance=0.155 m
cells = 6
```

- **`start`**: 出発点では、外形の前の端（x＝0.24）から、箱の前の面（x＝0.75）まで 0.51 m ある。
- **`touch`**: x＝0.51 に置くと、前の端が x＝0.75 になり、箱に触れる。2-1節で台車が止まった位置である。
- **`beside`**: 箱の右の横 (0.9, −0.4) に置いたもの。外形の左の辺（y＝−0.305）から、箱の右の面（y＝−0.15）まで 0.155 m である。
- **`cells`**: 作り物のコストマップに書いた6マスが、すべて数えられた。

## 6. ノードで包んで、ビルドする

### 6-1. 低い箱の様子を表示するノード

ファイル: `~/ros2_ws/src/ackermann_navigation/ackermann_navigation/low_box_monitor.py`

```python
import math

from ackermann_navigation.goal_monitor import GoalMonitor
from ackermann_navigation.low_box_judge import LowBoxJudge, count_low_box_cells
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile


# フェーズ6-2の判定のノードに、低い箱との隙間と、2つのコストマップの低い箱のマスの数を足したノード。
class LowBoxMonitor(GoalMonitor):
    # 判定のクラスを差し替え、2つのコストマップの Subscriber と、1秒ごとのタイマーを足す。
    def __init__(self):
        super().__init__()
        self.judge = LowBoxJudge(self.judge.xy_limit, self.judge.yaw_limit_deg)
        self.grids = {}
        self.shown = None
        self.running = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in ('local', 'global'):
            topic = f'/{name}_costmap/costmap'
            self.create_subscription(
                OccupancyGrid, topic, lambda msg, n=name: self.on_grid(n, msg), latched)
            self.create_subscription(
                OccupancyGridUpdate, topic + '_updates',
                lambda msg, n=name: self.on_update(n, msg), 10)
        self.create_timer(1.0, self.show)

    # コストマップの全体を受けて、覚える。
    def on_grid(self, name, msg):
        self.grids[name] = (msg.info, list(msg.data))

    # コストマップの変わった部分だけを受けて、覚えた全体に当てる。
    def on_update(self, name, msg):
        if name not in self.grids:
            return
        info, data = self.grids[name]
        for row in range(msg.height):
            start = (msg.y + row) * info.width + msg.x
            data[start:start + msg.width] = msg.data[row * msg.width:(row + 1) * msg.width]

    # 目的地を受けたら、走っている印を付ける。
    def on_goal(self, msg):
        super().on_goal(msg)
        self.running = True

    # 目的が終わったら、走っている印を外して、フェーズ6-2の判定の行を出す。
    def report(self, status):
        self.running = False
        super().report(status)

    # 走っている間は1秒ごとに、止まっている間は数が変わったときだけ、低い箱の様子を1行で出す。
    def show(self):
        if self.pose is None:
            return
        cells = {}
        for name in ('local', 'global'):
            if name in self.grids:
                info, data = self.grids[name]
                cells[name] = count_low_box_cells(
                    data, info.width, info.height, info.resolution,
                    info.origin.position.x, info.origin.position.y)
        if not self.running and cells == self.shown:
            return
        self.shown = cells
        x, y, yaw = self.pose
        self.get_logger().info(
            f'x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f} deg '
            f'low_box_gap={self.judge.low_box_gap(x, y, yaw):.3f} m '
            f'cells local={cells.get("local", "-")} global={cells.get("global", "-")}')


def main():
    rclpy.init()
    node = LowBoxMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

**`low_box_monitor.py` の解説**

- **`LowBoxMonitor(GoalMonitor)`**: フェーズ6-2の `goal_monitor` のノードを継承する。目的地と真の位置を受ける処理と、判定の行は、そのまま使う。ノードの名前も引き継ぐので、ログの角括弧には、`goal_monitor` と出る。
- **判定のクラスの差し替え**: 親のクラスが作った `GoalJudge` の上限の値を引き継いで、`LowBoxJudge` に置き換える。
- **コストマップの全体**: `/…_costmap/costmap` は、後から受け始めても最後の1つが届く配り方（`TRANSIENT_LOCAL`）なので、受ける側も同じ指定にする。全体のコストマップは、作成時の版（1.3.14）では、最初の1回だけ全体が届く（新しい版では、受ける側が増えたときにも届く）。
- **変わった部分**: その後は、変わった長方形の部分だけが `_updates` のトピックに届く。`on_update` は、覚えておいた全体の、同じ場所を置き換える。全体のトピックだけを読むと、後からの変化（箱が書き込まれた・消えた）が分からない。
- **`show`**: 1秒ごとに呼ばれる。走っている間（目的地を受けてから、目的が終わるまで）は毎回、止まっている間はマスの数が変わったときだけ、1行を出す。コストマップをまだ受けていなければ、数の代わりに `-` を出す。着く前に次の目的地を出すと、前の目的の `ABORTED` で走っている印が外れ、1秒ごとの行は止まる。このページでは、目的地を1つずつ出す。

### 6-2. 実行ファイルと、使うパッケージを登録する

`console_scripts` に `low_box_monitor` を足す（最後の行）。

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
            'low_box_monitor = ackermann_navigation.low_box_monitor:main',
        ],
    },
)
```

`package.xml` には、`map_msgs` を足す（フェーズ6-2で足した行の後）。

ファイル: `~/ros2_ws/src/ackermann_navigation/package.xml`（足す行）

```xml
  <exec_depend>map_msgs</exec_depend>
```

### 6-3. ビルドして確かめる

```bash
cd ~/ros2_ws

colcon build --symlink-install --packages-select ackermann_navigation

source ~/ros2_ws/install/setup.bash

ros2 pkg executables ackermann_navigation

ros2 launch ackermann_navigation nav2.launch.py --show-args
```

**期待する結果**（`colcon build` の表示は省いた。`<ユーザー名>` の部分は、PC のユーザー名になる）:

```text
ackermann_navigation goal_monitor
ackermann_navigation low_box_monitor
ackermann_navigation map_checker
ackermann_navigation plan_monitor
Arguments (pass arguments as '<name>:=<value>'):

    'map':
        no description given
        (default: '/home/<ユーザー名>/ros2_ws/maps/room_boxes.yaml')

    'extra':
        no description given
        (default: PathJoinSubstitution('FindPackageShare(pkg='ackermann_navigation'), 'config', 'nav2.yaml''))
```

`low_box_monitor` が実行ファイルとして登録され、launch に引数 `extra` が加わった。`extra` の既定値は、`nav2.yaml` を指す式の形で、そのまま表示される。

## 7. 動かす

### 7-1. LiDAR だけで走らせて、箱に当たることを見る

まず、点群の層を足さずに走らせる。T1 は、フェーズ7-1の7-1節と同じく、低い箱を足した部屋のワールドで起動する。T2〜T4 は、フェーズ6-2の6-1節と同じで、T5 は `goal_monitor` の代わりに `low_box_monitor` にする。`goal_monitor` は起動しない。T4 に `Managed nodes are active` が出てから、T5 を起動する。

```bash
# T1
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_gazebo sim.launch.py world:=$(ros2 pkg prefix --share ackermann_gazebo)/worlds/room_low_box.sdf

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

ros2 run ackermann_navigation low_box_monitor
```

T5 にコストマップのマスの数の行が出たら、T7 から、目的地を出す。`-w 2` は、受ける側の2つ（Nav2 の `bt_navigator` と、`low_box_monitor`）がそろうまで待つ指定である（フェーズ6-2の6-3節）。

```bash
# T7
ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 1.8, y: 0.0}, orientation: {w: 1.0}}}"
```

（目的地の型は [`geometry_msgs/msg/PoseStamped`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg)。）

**期待する結果**（T5 の表示の抜粋。時刻と値は、実行ごとに変わる）:

```text
[INFO] [1798294711.722911947] [goal_monitor]: x=-0.00 y=0.00 yaw=-0 deg low_box_gap=0.510 m cells local=0 global=0
[INFO] [1798294713.808132023] [goal_monitor]: goal: x=1.80 y=0.00 yaw=0 deg (target -)
[INFO] [1798294715.701230942] [goal_monitor]: x=0.36 y=-0.00 yaw=-0 deg low_box_gap=0.149 m cells local=0 global=0
[INFO] [1798294716.701410684] [goal_monitor]: x=0.51 y=-0.00 yaw=0 deg low_box_gap=0.000 m cells local=0 global=0
[INFO] [1798294723.760510861] [goal_monitor]: SUCCEEDED: error=1.291 m yaw_error=0.2 deg min_clearance=0.000 m NG
```

- **`cells local=0 global=0`**: 低い箱は、どちらのコストマップにも書かれていない。走る間も 0 のままである。
- **`target -`**: この目的地は、フェーズ6-2の3つの目的地のどれからも 0.5 m 以上離れているので、番号が付かない。
- **`low_box_gap=0.000`**: 台車が箱に当たった。x は 0.51 m の辺りで進まなくなる。
- **`SUCCEEDED: … NG`**: Nav2 は着いたと判定したが、真の位置は目的地の手前で、箱に触れている（2-1節。完了条件）。

Gazebo の画面を開くと、低い箱に突き当たったままの台車が見える。確かめたら、T5・T4・T3・T2・T1 の順に、`Ctrl+C` で止める。**次の節の前に、全部を止める**（台車を出発点に戻すため）。

### 7-2. 点群の層を足して、避ける

7-1節の T1・T2・T3・T5 は同じコマンドで、T4 だけを、`extra` を渡して起動する。

```bash
# T1
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_gazebo sim.launch.py world:=$(ros2 pkg prefix --share ackermann_gazebo)/worlds/room_low_box.sdf

# T2
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive ackermann_drive

# T3
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive ackermann_odometry

# T4
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_navigation nav2.launch.py extra:=$(ros2 pkg prefix --share ackermann_navigation)/config/nav2_camera.yaml

# T5
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_navigation low_box_monitor
```

走り出す前に、T5 の行を見る。

**期待する結果**（T5 の表示の抜粋。時刻とマスの数は、実行ごとに変わる）:

```text
[INFO] [1798294744.976981840] [goal_monitor]: x=-0.00 y=0.00 yaw=-0 deg low_box_gap=0.510 m cells local=20 global=14
```

止まっていても、ノイズで箱の縁のマスが入れ替わるので、数の変わった行が、ときどき続けて出る。`cells local` と `global` が、どちらも 0 でなければ、点群の層に低い箱が書き込まれている（完了条件）。起動の直後は、コストマップをまだ受けていない `-` や、0 の行が先に出ることがある。0 のままなら、10節を見る。確かめたら、目的地を出す。

```bash
# T7
ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 1.8, y: 0.0}, orientation: {w: 1.0}}}"
```

**期待する結果**（T5 の表示の抜粋。時刻と値は、実行ごとに変わる）:

```text
[INFO] [1798294749.731779725] [goal_monitor]: goal: x=1.80 y=0.00 yaw=0 deg (target -)
[INFO] [1798294751.956493033] [goal_monitor]: x=0.35 y=-0.20 yaw=-58 deg low_box_gap=0.272 m cells local=20 global=24
[INFO] [1798294754.956172867] [goal_monitor]: x=0.65 y=-0.47 yaw=-7 deg low_box_gap=0.234 m cells local=20 global=25
[INFO] [1798294756.956016603] [goal_monitor]: x=0.92 y=-0.41 yaw=21 deg low_box_gap=0.098 m cells local=20 global=25
[INFO] [1798294757.956007166] [goal_monitor]: x=1.10 y=-0.33 yaw=26 deg low_box_gap=0.085 m cells local=20 global=25
[INFO] [1798294759.956530310] [goal_monitor]: x=1.45 y=-0.16 yaw=25 deg low_box_gap=0.321 m cells local=20 global=25
[INFO] [1798294762.594060454] [goal_monitor]: SUCCEEDED: error=0.102 m yaw_error=15.9 deg min_clearance=0.085 m OK
```

- **走っている間の行**: 台車は、箱の右側（y が負の側）へ回り込む。箱がカメラの視野から外れた後も、`cells` は 0 にならず、箱が2つのコストマップに残っている。
- **`SUCCEEDED: … OK`**: 目的地に着き、箱にも壁にも当たらなかった（完了条件）。

作成時に、この設定で8回（直接作った地図で5回、フェーズ5の手順で作った地図で3回）走らせた結果は、次のとおりだった（8回とも `SUCCEEDED` で、箱に当たらず、箱の右側を通った）。

| 項目 | 8回の範囲 |
|---|---|
| 低い箱との隙間の最小 | 0.031〜0.139 m |
| 壁と高い箱との隙間（直接作った地図の5回だけで測った） | 0.41 m 以上 |
| 着いた位置の誤差（真の位置） | 0.048〜0.128 m |
| 向きの誤差（真の位置） | 13.9〜20.7° |
| 走行の時間 | 十数秒 |

低い箱との隙間は、小さい回（8回のうち2回）で約 3 cm しかない。8回で当たらなかったことは、いつも当たらないことを意味しない。隙間が一番小さかった回では、途中で局所のコストマップが丸ごと消えた（2-5節）。その後の T5 の行は、`cells local=0` になる（`global` は 0 でない）。

確かめたら、T5・T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

### 7-3. 箱を取り除く（任意）

無くなった物の跡が消えることを、台車を止めたまま確かめる。7-2節の T1〜T5 を起動し直し（コマンドは7-2節と同じ）、目的地は出さない。T5 の `cells` が 0 でないことを確かめてから、T7 で、Gazebo のワールドから低い箱を取り除く。

```bash
# T7
gz service -s /world/room_low_box/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "low_box" type: MODEL'
```

**期待する結果**:

```text
data: true
```

`data: true` は、取り除く頼みが受け付けられたことを表す。T5 には、マスの数が変わった行が出る。局所のコストマップの方が更新の周期が短いので（フェーズ6-1の5-1節）、先に 0 になることがある。

**期待する結果**（T5 の表示の抜粋。時刻は実行ごとに変わる）:

```text
[INFO] [1798294864.204508391] [goal_monitor]: x=-0.00 y=0.00 yaw=-0 deg low_box_gap=0.510 m cells local=20 global=14
[INFO] [1798294865.204598665] [goal_monitor]: x=-0.00 y=0.00 yaw=-0 deg low_box_gap=0.510 m cells local=0 global=14
[INFO] [1798294866.204856208] [goal_monitor]: x=-0.00 y=0.00 yaw=-0 deg low_box_gap=0.510 m cells local=0 global=0
```

作成時（2回）は、取り除くとすぐに、2つのコストマップの箱のマスが 0 になった。箱の奥の正面には壁が見えるので、壁の点までの直線が、箱のマスを消したと考えられる（2-4節）。`low_box_gap` は、ノードに書いた箱の位置から計算するので、箱を取り除いても変わらない。確かめたら、T5〜T1 を止める。

### 7-4. RViz2 で見る（任意）

7-2節の起動で、目的地を出す前に、T6 で RViz2 を起動する。

```bash
# T6
source ~/ros2_ws/install/setup.bash

rviz2 --ros-args -p use_sim_time:=true
```

左の「Global Options」の「Fixed Frame」を `map` にする。左下の「Add」を押し、「By topic」のタブで、`/local_costmap/costmap` の下の「Map」を足して、その項目の「Color Scheme」を `costmap` にする。同じように、`/camera/points` の下の「PointCloud2」、`/scan` の下の「LaserScan」、`/plan` の下の「Path」を足す。「By display type」のタブで「RobotModel」を足し、「Description Topic」を `/robot_description` にする。

**期待する結果**（作成時には画面を開いて確かめておらず、想定したもの）: 台車の前の、低い箱の所に、点群の盛り上がりと、コストマップの障害物の色が出る。LiDAR の点は、その位置には出ない。目的地を出すと、`/plan` の経路が、箱の右側へ回り込む。

`/global_costmap/costmap` の「Map」を代わりに足すと、部屋の全体で、低い箱の所を見られる。T5 の起動で出る目印（`/nav_targets`）は、フェーズ6-2の3つの目的地のもので、このページの目的地ではない。確かめたら、T6 の RViz2 を閉じ、T5・T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

## 8. 課題: 膨らませる範囲を広げる

2-5節の回の隙間は小さかった。膨らませる層の範囲を広げると、経路が箱から離れて、隙間が大きくなるかを確かめる。`nav2_camera.yaml` の、2つのコストマップのそれぞれの `ros__parameters:` の下（`camera_layer:` と同じ字下げ）に `inflation_layer:` を足し、その下に `inflation_radius: 0.45` と `cost_scaling_factor: 3.0` を書く（`nav2.yaml` では、0.3 と 5.0。`cost_scaling_factor` は、小さいほど、離れた所まで高いコストが残る）。

ファイル: `~/ros2_ws/src/ackermann_navigation/config/nav2_camera.yaml`（課題で、2か所に足す行）

```yaml
      inflation_layer:
        inflation_radius: 0.45
        cost_scaling_factor: 3.0
```

ビルドして、7-2節と同じように起動し、値が効いたかを確かめる。

```bash
# T7
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius

ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
```

**期待する結果**（`Node not found` と出るときは、`param get` の後に `--no-daemon` を付ける）:

```text
Double value is: 0.45
Double value is: 0.45
```

作成時に、この値で6回起動した結果は、次のとおりだった。

- 走った5回は、すべて着き、低い箱との隙間の最小は 0.084〜0.195 m だった。走行の時間は、広げる前より少し長かった。
- 1回は、走り出す前に `Goal failed` になった（T4 の `Timed out while waiting for action server to acknowledge goal request for compute_path_to_pose`。計画の頼みへの返事を待つ時間を超えた）。理由は分からない。
- 走った5回のうち1回で、局所と全体の2つのコストマップが消えた。低い箱のマスがほとんど無くなったまま、通り抜けた。

隙間の最小の値は大きくなった回があるが、回数が少なく、広げる前の範囲と重なるので、**改善したとは言い切れない**。コストマップが丸ごと消えることは、どちらの設定でも起きた。確かめたら、足した行を消して、ビルドし直す。

## 9. まとめ

- LiDAR より低い物は、地図にも LiDAR の層にも出ず、Nav2 は、その上を通る経路を作る。作成時は、箱に当たって車輪が空転し、Nav2 は `SUCCEEDED` を返した。
- 障害物の層は、点を書き込み、光線が通った所を消す。LiDAR と点群を同じ層に入れると、低い箱の上を通る LiDAR の光線が、箱のマスを消す。センサごとに層を分けると、互いの書き込みを消さない。
- 設定は、別のファイルにして、launch の引数で後から重ねられる。層の並び（`plugins`）は、丸ごと置き換わる。
- 層を分けても、回復の動作は、すべての層を消す。視野の外の物は、書き直されない。

## 10. つまずきやすい点

- **`cells local=0 global=0` のまま**: T4 に `extra:=…` を付けて起動したかを確かめる。付けたのに 0 なら、T4 の始めの方に、下の項目の警告が無いか、`nav2_camera.yaml` の `max_obstacle_height` を書いたか、`/camera/points` が届いているか（`ros2 topic hz /camera/points`）、T1 の `world:=` が `room_low_box.sdf` かを確かめる。`ros2 param get /local_costmap/local_costmap plugins` の並びに `camera_layer` があるかでも、重ねた設定が効いたかが分かる（`Node not found` と出るときは、`--no-daemon` を付ける）。
- **T4 に `Parameter file path is not a file: …/nav2_camera.yaml` の警告が出る**: ファイルを足した後に、ビルドしたかを確かめる。launch は止まらず、重ねる設定が無いまま起動するので、`cells` は 0 のままになる。
- **点群の層を足したのに、`min_clearance=0.000 m NG` になる**: 走り出す前の `cells` が、どちらも 0 でなかったかを確かめる。0 でなかったなら、設定は効いている。低い箱との隙間は、作成時も約 3 cm の回があり、余裕が小さい（7-2節）。T4 の `clear entirely` の行の有無を見てから、T5〜T1 を止めて起動し直し、もう一度走らせる。
- **LiDAR の層や膨らませる層が効かなくなった**: `nav2_camera.yaml` の `plugins` の並びは、丸ごと置き換わる。4-1節の名前がすべてあるかを確かめる。
- **`cells` の数が `-` のまま**: コストマップを受けていない。T4 に `Managed nodes are active` が出たかを確かめる。
- **`ros2 topic pub` が `Waiting for at least 2 matching subscription(s)...` のまま**: T4 か T5 が起動していない。
- **`goal_monitor` も起動している**: `low_box_monitor` は、同じ名前（`goal_monitor`）のノードになる。また、`-w 2` は受ける側の数だけを見るので、`low_box_monitor` がそろう前に目的地が出ることがある。`low_box_monitor` が判定も兼ねるので、`goal_monitor` は止める。
- **走っている途中で、`cells local` が 0 になる**: 回復の動作で、コストマップが消された（2-5節）。T4 の `clear entirely` の行を確かめる。
- **走り出さずに、T4 に `Goal failed` が出る**: 作成時は、膨らませる範囲を広げた設定で1回起き、理由は分からない（8節）。T5〜T1 を止めて、起動し直す。

## 次へ

深度カメラの章（フェーズ7）は、ここまでである。この先の発展（フェーズ8の実機への移植、フェーズ9のプログラムからの Nav2 の操作）の予定は、[学習計画](learning_plan.md) の「発展（フェーズ7〜9）」に書いた。

## 出典

このページの技術的な記述は、次の文書とソースを読み、作成時に実行して確かめたことと合わせて、自分の言葉でまとめたもの（逐語の転載ではない）。サンプルの設定とコードは、この教材で書いたもの。

- 障害物の層の書き込みと消す処理: [`obstacle_layer.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/obstacle_layer.cpp)（`jazzy` ブランチの `nav2_costmap_2d`。`updateBounds`・`raytraceFreespace`）
- 高さの範囲の外の点を、先に捨てること: [`observation_buffer.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/src/observation_buffer.cpp)（`bufferCloud`）
- コストマップを消すサービス: [`clear_costmap_service.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/src/clear_costmap_service.cpp)（`clearEntirely`）と、それが呼ぶ [`costmap_2d_ros.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/src/costmap_2d_ros.cpp)（`resetLayers`）・[`static_layer.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/static_layer.cpp)（`reset`）
- メッセージの型: [`sensor_msgs/msg/PointCloud2`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)・[`nav_msgs/msg/OccupancyGrid`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)・[`map_msgs/msg/OccupancyGridUpdate`](https://github.com/ros-planning/navigation_msgs/blob/jazzy/map_msgs/msg/OccupancyGridUpdate.msg)・[`geometry_msgs/msg/PoseStamped`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg)
- 図（`img/phase7_2_flow.svg`）は、この教材で作ったもの。
