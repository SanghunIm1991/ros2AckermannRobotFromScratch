# フェーズ7-1: 深度カメラを載せて、LiDAR に写らない低い箱を見る

[学習計画](learning_plan.md) の発展の章（フェーズ7）の最初の部分。フェーズ4-1で載せた LiDAR は、地面から 0.10 m の高さの水平の面しか見ないので、それより低い箱には気づけない。このページでは、台車の前に **深度カメラ**（画素ごとに、物までの奥行きを測るカメラ）を載せ、高さ 0.06 m の箱を置いた部屋で、奥行きの画像と **点群**（3次元の点の集まり）を ROS 2 へ中継する。画素から点を求める式を学び、点の集まりから低い箱までの距離と高さを求めるノードを書いて、LiDAR の値と並べて比べる。ここで載せたカメラと中継は、[フェーズ7-2](phase7_2_avoid_low_box.md) で、点群を Nav2 のコストマップ（障害物の近さを表す地図）に足すときに使う。新しい概念は、**深度の画像と点群**の1つである。

- 想定環境: Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic（Gazebo の画面を開かなくても進められる。7-4節の RViz2 は、画面を開く）
- 前提: [フェーズ4-1](phase4_1_lidar.md)（このページは、フェーズ4-1の台車の模型・中継の設定・`sim.launch.py` の引数 `world` に足す）。フェーズ4-2〜6-2は、読んでいてもいなくてもよい。親プロジェクトの節は、フェーズ3-1と同じ
- 所要の目安: 1〜2コマ
- 言語: xacro（XML。台車の模型）、SDF（XML。ワールド）、YAML（中継の設定）、Python（クラスとノード）

> **このページの位置づけ**: このページは、ゴール（フェーズ6-2）の後に任意で進む発展の章である。台車を止めたまま、深度カメラの値を読む。箱を避けて走るのは、フェーズ7-2で扱う。このページで台車の模型と中継の設定を直すと、前のフェーズの手順で T1 を起動したときにも、カメラの計算と `/camera` の3つのトピックが加わり、台車はカメラの分（0.03 kg）だけ重くなる。前のフェーズの期待する結果とは、`check_urdf` の木のリンクが9つから10に増え（`camera_link`）、`gz sdf` の `base_footprint` の質量が 1.55 から 1.58 になり（計算値）、T1 のログに、カメラの中継の3行と `gz_frame_id` の `Warning` の行が加わるところが違って見えるが、誤りではない。
>
> **期待する結果の出どころ**: 4-3節の `check_urdf`・`gz sdf` の表示、4-4節の `gz sdf -k` の表示、5-1節の `ros2 pkg create` の表示、5-3節の `python3` の表示、6-3節の `ros2 pkg executables` の表示、7節の launch のログ・`ros2 topic`・`tf2_echo`・`box_viewer` のログの表示は、作成時に使い捨てのワークスペースで実際に実行して確かめたものである（Gazebo は、画面なしで起動した。launch の引数 `gz_args:='-r -s'`）。3-1節の `k` の値は、作成時に、確認用のプログラムで読んだものである。8節の「自分で確かめる」の表示も、同じように実行して確かめた。8節の表と、その下の距離の値は、作成時に、深度カメラのメッセージを集めて測る別の確認用のプログラムで得たもので、台車は止めたままである。時刻・パス・ユーザー名・ノイズで揺れる値は、実行ごと・環境ごとに変わる。7-4節の RViz2 の画面の見え方と、Gazebo の画面の見え方は、作成時には開いて確かめておらず、設定とツールの振る舞い（7-4節の「Image」の明るさは、RViz2 のソース）から想定したものである。10節の誤りのときの様子も、8節の値、起動の直後のこと、低い箱の無い部屋での `no box`（フェーズ5の箱の部屋で確かめた）を除き、作成時には起こしておらず、ツールの振る舞いから想定したものである。実物の深度カメラでは、確かめていない。

## 0. 学習目標と完了条件

1. 深度カメラが測る奥行きと、ピンホールの式で画素を3次元の点に直す方法を説明できる（2-1節・2-2節）。
2. 台車の模型に深度カメラを足し、奥行きの画像・レンズの情報・点群を ROS 2 へ中継できる（4節）。
3. 点の集まりから、地面を除いて、低い箱までの距離と高さを求めるノードを書ける（5節・6節）。

**完了条件**:

- `box_viewer` が表示する `cloud` の `front`（点群から求めた箱の前の面までの距離）が 0.75 m と 0.02 m 以内で一致し、`height` が 0.06 m と 0.01 m 以内で一致する（7-2節）。
- 同じときの `lidar front` が、箱（LiDAR から 0.65 m）ではなく、正面の壁までの距離 2.40 m と 0.05 m 以内で一致する（7-2節）。
- `/camera/points` の `header.frame_id` が `camera_link` で、`tf2_echo base_footprint camera_link` が、カメラの取り付け位置（x 0.150、z 0.075）を表示する（7-3節）。

## 1. 全体像

T1 で、低い箱を足した部屋のワールドと台車のシミュレーションを起動し、T2 で、このページで書く `box_viewer` を起動して、T3 で確かめる。T4 は、7-4節の RViz2（任意）に使う。

![フェーズ7-1で動かすものと、トピックの流れ。T1 の Gazebo は、低い箱を足した部屋のワールドの中で、台車に載せた深度カメラと LiDAR の値を計算する。T1 の ros_gz_bridge が、それを /camera/depth（Image）・/camera/camera_info（CameraInfo）・/camera/points（PointCloud2）・/scan（LaserScan）として ROS 2 へ中継する。T2 の box_viewer（このページで書くノード）は、この4つと TF から、低い箱までの距離と高さを求め、LiDAR の正面の距離と並べて表示する。T1 の robot_state_publisher は、模型から、base_footprint から camera_link までの TF を /tf_static で配る。T3 の ros2 topic と tf2_echo、T4 の RViz2（任意）は、中継されたトピックと TF を見る](img/phase7_1_flow.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart LR
    GZ["Gazebo（T1）<br/>深度カメラと LiDAR の<br/>値を計算する"] -- "カメラと LiDAR の値" --> BR["ros_gz_bridge（T1）<br/>Gazebo と ROS 2 の間で<br/>トピックを中継する"]
    BR -- "/camera の3つと /scan" --> BV["box_viewer（T2）<br/>低い箱の距離と高さを<br/>求めて表示する"]
    BR -- "/camera の3つと /scan" --> RV["ros2 topic・tf2_echo（T3）<br/>RViz2（T4）<br/>トピックと TF を見る"]
    RSP["robot_state_publisher（T1）<br/>模型から、カメラの<br/>取り付け位置の TF を配る"] -- "/tf_static" --> BV
    RSP -- "/tf_static" --> RV
    classDef pkg fill:#f3eefa,stroke:#7a5aa6
    classDef own fill:#fff4e5,stroke:#c77d1a
    classDef gz fill:#eef7ee,stroke:#3a8a3a
    class BR,RSP,RV pkg
    class BV own
    class GZ gz
```

紫の箱は ROS 2 のノード・コマンド、橙の箱はこのページで書くノード、緑の箱は Gazebo（シミュレータ）である。

</details>

- **Gazebo の深度カメラ**: 模型に書いたセンサ（4-1節）を、ワールドのシステム `Sensors`（フェーズ4-1の5-1節と同じもの）が、1秒に5回計算する。
- **`/camera` の3つのトピック**: 奥行きの画像 `/camera/depth`、レンズの情報 `/camera/camera_info`、点群 `/camera/points`。
- **TF**: カメラのフレームの点を、地面を基準にした `base_footprint` の座標に直すのに使う。

## 2. 深度カメラと点群

### 2-1. 深度カメラが測るもの

普通のカメラの写真は、それぞれの画素が「どんな色か」を持つ。写真を見ても、写っている箱が手前の小さな箱なのか、遠くの大きな箱なのかは、色だけでは決まらない。深度カメラは、それぞれの画素が「どれだけ奥にあるか」を持つ画像を出す。画素の並びの中の位置が向きを、値が奥行きを表すので、1枚の画像から、見えている物の表面の3次元の形が分かる。

ここでの **奥行き** は、光がたどった斜めの長さではなく、カメラの正面の向き（前）に沿って測った距離である。正面を向いて置いた平らな壁は、画像の中央でも端でも、同じ奥行きになる。

2D の LiDAR（フェーズ4-1の2-1節）が水平の1つの面の上だけを測るのに対して、深度カメラは、上下左右に広がった範囲を一度に測る。その代わり、見える向きは前の限られた範囲（このページのカメラでは、左右 60°・上下 約47°）で、カメラより後ろや横は見えない。

測れない画素（近すぎる・遠すぎる・何にも当たらない）の値は、`inf` 等の、有限でない値になる。

### 2-2. 画素から点へ（ピンホールの式）

レンズを、小さな穴が1つ開いた板（**ピンホール**）とみなすと、画像の中の画素の位置と、空間の点の向きが、比例の関係になる。画像の左上の画素を `u`＝0、`v`＝0 とし、`u` は列（右へ増える）、`v` は行（下へ増える）とする。奥行きを `d` とすると、その画素に写った点の、カメラのフレーム（x が前、y が左、z が上）の座標は、次のとおりである。

$$x = d$$

$$y = -\frac{(u + 0.5 - c_x) d}{f_x}$$

$$z = -\frac{(v + 0.5 - c_y) d}{f_y}$$

- $f_x$ と $f_y$ は **焦点距離**（画素の単位）。値が大きいほど、視野が狭い。
- $c_x$ と $c_y$ は画像の **中心** の位置（画素の単位）。
- 0.5 は、画素の番号を、画素の中心の位置に直すための値である。このページのカメラでは、この形で計算した点が、届いた点群と一致する（作成時に、ノイズなしで確かめた）。実物のカメラの校正の値では、画素の番号そのものを中心とみなし、0.5 を足さない約束が多い。
- `u` は右へ、`v` は下へ増えるが、y は左、z は上が正なので、式の先頭に負の符号が付く。

4つの値は、`sensor_msgs/msg/CameraInfo` の型のメッセージ（[`CameraInfo`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg)）の `k` に、3行3列の行列を1行ずつ並べた9個の数として入っている。

$$k = [f_x, 0, c_x, 0, f_y, c_y, 0, 0, 1]$$

焦点距離は、画像の幅 $W$ と、横の視野の角度 $\theta_h$ から、 $f_x = \frac{W / 2}{\tan(\theta_h / 2)}$ で求まる（このページのカメラでは、 $W$ が 160、 $\theta_h$ が 1.047 rad で、約 138.6）。

### 2-3. 点群の中身

奥行きの画像は、`sensor_msgs/msg/Image` の型（[`Image`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Image.msg)）で届く。このカメラでは、`encoding` が `32FC1`（1つの画素が、32ビットの小数1個）で、値は m の単位の奥行きである。

点群は、`sensor_msgs/msg/PointCloud2` の型（[`PointCloud2`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)）で届く。点を1つずつの数の並びではなく、ひとかたまりのバイト列にまとめて運ぶ型で、並び方の説明が一緒に付く。

| 項目 | 意味 | このページのカメラ |
|---|---|---|
| `header.frame_id` | 点の座標が、どのフレームのものか | `camera_link` |
| `height`・`width` | 点の並びの縦と横の数 | 120・160（画素と同じ並び。全部で 19200 点） |
| `fields` | 1つの点の中の項目の名前・位置・型 | 4個（`x`・`y`・`z` と、このページでは使わないもう1つ） |
| `point_step` | 1つの点のバイト数 | 24 |
| `row_step` | 1行のバイト数 | 3840（24×160） |
| `data` | 点のバイト列 | 460800 バイト |
| `is_dense` | 有限でない値の点が無いか | `false`（測れなかった点を含む） |

自分でバイト列を読み解かなくても、`sensor_msgs_py` の `read_points_numpy` で、`x`・`y`・`z` を NumPy の配列として取り出せる（6-1節）。

### 2-4. 軸の向き（カメラのフレームと光学フレーム）

このページの点群の座標は、`camera_link` の向き（x が前、y が左、z が上）で、台車のほかのフレームと同じである。

一方、ROS の画像の約束では、画像の `frame_id` は **光学フレーム**（z が前、x が右、y が下）にする。名前の末尾に `_optical` を付けて区別し（REP 103）、実物のカメラのドライバは、光学フレームで点群を出すことが多い。このページの `/camera/depth` と `/camera/camera_info` の `frame_id` は `camera_link` のままなので、画像を3次元の空間に重ねて表示するツールには向かない。画素から点を求めるときは、2-2節の式で、軸を入れ替えている。実物のカメラを使うときは、届いたメッセージの `frame_id` がどちらの向きのフレームかを、まず確かめる。

### 2-5. 地面と物を分ける

深度カメラには、箱だけでなく地面も写る。台車の前の地面の点は、高さがほぼ 0 なので、**高さが下限より低い点を捨てる**と、地面を除いて、物の点だけが残る。このページでは、下限を 0.03 m にする。

下限を 0 にできないのは、測定値に **ノイズ**（実物のセンサのような、値の揺れ）があるからである。地面の点の高さは、0 のまわりにばらつき、下限が低すぎると、地面の一部を物と取り違える。下限が高すぎると、低い物を見落とす。ノイズの大きさと下限の関係は、8節で、値を比べる。

## 3. 仕様

### 3-1. 深度カメラ

この教材で決めた値である。

| 項目 | 値 |
|---|---|
| 取り付け位置 | `base_link` から前へ 0.15 m、上へ 0.035 m（地面からの高さ 0.075 m）。水平で、前向き |
| 画像の大きさ | 160×120 画素 |
| 視野 | 横 1.047 rad（60°）。縦は約 47° |
| 頻度 | 1秒に5回 |
| 測れる奥行き | 0.05〜3.0 m |
| ノイズ | 平均0、標準偏差 0.005 m の正規分布（LiDAR と同じ） |
| 部品の形と重さ | 0.02×0.05×0.02 m の箱、0.03 kg |

この値から決まるレンズの情報は、 $f_x = f_y = 138.6$、 $c_x = 80$、 $c_y = 60$ である（`k` は `[138.596, 0, 80, 0, 138.596, 60, 0, 0, 1]`）。

視野の下の端の光線は、カメラの約 0.17 m 先で地面に当たる（一番下の行の奥行きの計算値は 0.175 m）。それより手前の床は見えない。

### 3-2. 低い箱を足した部屋のワールド

- フェーズ4-1の部屋（内側は、x が −1.5〜2.5 m、y が −1.5〜1.5 m）に、フェーズ5と同じ2つの高い箱と、低い箱を1つ置く。フェーズ5を読んでいなくてもよいように、ワールドのファイルは全文を載せる。
- **低い箱**: 中心 (0.9, 0)、0.3 m 角、高さ 0.06 m。車輪の半径 0.04 m より高いので、台車は乗り越えられない。
- 台車は、原点に x の正の向き（正面）を向いて出る。箱の前の面は x＝0.75 m なので、カメラ（x＝0.15）から 0.60 m、LiDAR（x＝0.10）から 0.65 m である。
- LiDAR の面（地面から 0.10 m）は箱の上を通るので、LiDAR の正面の距離は、正面の壁までの $2.5 - 0.10 = 2.40$ m になる。

### 3-3. ファイル

| パッケージ | ファイル | 中身 |
|---|---|---|
| `ackermann_description` | `urdf/ackermann_car.camera.xacro`（足す） | カメラの部品・取り付けの関節・Gazebo のセンサ |
| `ackermann_description` | `urdf/ackermann_car.urdf.xacro`（直す） | 上のファイルを読み込む行を足す |
| `ackermann_gazebo` | `worlds/room_low_box.sdf`（足す） | 低い箱を足した部屋のワールド |
| `ackermann_gazebo` | `config/bridge.yaml`（直す） | カメラの3つのトピックの中継を足す |
| `ackermann_perception`（新しいパッケージ） | `ackermann_perception/depth_points.py`（足す） | 画素を点に直す関数と、低い箱を探すクラス |
| `ackermann_perception` | `ackermann_perception/box_viewer.py`（足す） | 箱までの距離と高さを表示するノード `box_viewer` |
| `ackermann_perception` | `setup.py`・`package.xml`（直す） | 実行ファイルの登録と、使うパッケージ |

`ackermann_gazebo` の `setup.py` は、フェーズ4-1で `worlds/*.sdf` をコピーするようにしたので、直さない（ビルドは要る）。ノードは、新しいパッケージ `ackermann_perception` に置き、任意のフェーズを進めたかどうかに関係なく、同じ手順になるようにする。

## 4. 台車の模型・ワールド・中継

### 4-1. 深度カメラの部品とセンサ

ファイル: `~/ros2_ws/src/ackermann_description/urdf/ackermann_car.camera.xacro`

```xml
<?xml version="1.0"?>
<!-- 台車に載せる深度カメラ（ackermann_car.urdf.xacro から読み込む） -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <!-- 深度カメラの寸法と取り付け位置（この教材で決めた値。単位は m・kg） -->
  <xacro:property name="camera_x" value="0.15"/>
  <xacro:property name="camera_z" value="0.035"/>
  <xacro:property name="camera_mass" value="0.03"/>

  <!-- カメラの部品。原点は、レンズの面の中心（部品の前の面） -->
  <link name="camera_link">
    <visual>
      <origin xyz="-0.01 0 0"/>
      <geometry><box size="0.02 0.05 0.02"/></geometry>
      <material name="tire_black"/>
    </visual>
    <xacro:box_inertial m="${camera_mass}" x="0.02" y="0.05" z="0.02">
      <origin xyz="-0.01 0 0"/>
    </xacro:box_inertial>
  </link>

  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <origin xyz="${camera_x} 0 ${camera_z}"/>
  </joint>

  <!-- Gazebo の深度カメラのセンサ（描画の仕組みで、画素ごとの奥行きを求める） -->
  <gazebo reference="camera_link">
    <sensor name="depth_camera" type="depth_camera">
      <topic>/camera</topic>
      <gz_frame_id>camera_link</gz_frame_id>
      <update_rate>5</update_rate>
      <always_on>true</always_on>
      <camera>
        <horizontal_fov>1.047</horizontal_fov>
        <image>
          <width>160</width>
          <height>120</height>
          <format>R_FLOAT32</format>
        </image>
        <clip>
          <near>0.05</near>
          <far>3.0</far>
        </clip>
        <noise>
          <type>gaussian</type>
          <mean>0.0</mean>
          <stddev>0.005</stddev>
        </noise>
      </camera>
    </sensor>
  </gazebo>

</robot>
```

- **`camera_link` と `camera_joint`**: カメラの部品を、固定の関節で `base_link` につなぐ。部品の原点はレンズの面の中心で、見た目の箱は、原点から後ろへ 0.02 m の範囲にある。
- **`box_inertial`**: フェーズ1-2で、`ackermann_car.urdf.xacro` に書いたマクロ。読み込む側で先に定義したマクロは、読み込まれたファイルの中でも使える。
- **`type="depth_camera"`**: Gazebo の深度カメラのセンサ。LiDAR と同じく、描画の仕組みで値を求めるので、ワールドにシステム `Sensors` が要る。
- **`<topic>`**: `/camera` と書くと、Gazebo の中では、奥行きの画像が `/camera`、レンズの情報が `/camera_info`、点群が `/camera/points` に出る。
- **`<gz_frame_id>`**: メッセージの `header.frame_id` に入れる名前（フェーズ4-1の4-1節と同じ）。
- **`<horizontal_fov>`・`<image>`・`<clip>`・`<noise>`**: 3-1節の、横の視野の角度（rad）、画像の大きさと画素の型（`R_FLOAT32` は32ビットの小数）、測れる奥行きの範囲、ノイズ。

### 4-2. 模型から、カメラのファイルを読み込む

模型のファイルの、フェーズ4-1で足した LiDAR の `xacro:include` の行の後に、次の2行を足す。

ファイル: `~/ros2_ws/src/ackermann_description/urdf/ackermann_car.urdf.xacro`（LiDAR の include の行の後に足す行）

```xml
  <!-- 深度カメラ（フェーズ7-1） -->
  <xacro:include filename="ackermann_car.camera.xacro"/>
```

### 4-3. 展開して確かめる

```bash
cd ~/ros2_ws

colcon build --symlink-install --packages-select ackermann_description

xacro ~/ros2_ws/src/ackermann_description/urdf/ackermann_car.urdf.xacro > /tmp/ackermann_car.urdf

check_urdf /tmp/ackermann_car.urdf | tail -10

gz sdf -p /tmp/ackermann_car.urdf | grep -B1 '<gz_frame_id>'
```

**期待する結果**（`check_urdf` の木と、`gz sdf` の表示の抜粋）:

```text
$ check_urdf /tmp/ackermann_car.urdf | tail -10
root Link: base_footprint has 1 child(ren)
    child(1):  base_link
        child(1):  camera_link
        child(2):  front_left_steer_link
            child(1):  front_left_wheel
        child(3):  front_right_steer_link
            child(1):  front_right_wheel
        child(4):  lidar_link
        child(5):  rear_left_wheel
        child(6):  rear_right_wheel
$ gz sdf -p /tmp/ackermann_car.urdf | grep -B1 '<gz_frame_id>'
        <pose>0.14999999999999999 0 0.074999999999999997 0 0 0</pose>
        <gz_frame_id>camera_link</gz_frame_id>
--
        <pose>0.10000000000000001 0 0.10000000000000001 0 0 0</pose>
        <gz_frame_id>lidar_link</gz_frame_id>
```

- **`check_urdf`**: `base_link` の子に、`camera_link` が加わった。
- **`gz sdf`**: カメラのセンサの位置は、`base_footprint` から前へ 0.15 m、上へ 0.075 m（末尾の桁は、計算の丸めの誤差）。`gz_frame_id` についての `Warning` の行も出るが、フェーズ4-1の4-4節のとおり、問題ない。

### 4-4. 低い箱を足した部屋のワールド

ファイル: `~/ros2_ws/src/ackermann_gazebo/worlds/room_low_box.sdf`

```xml
<?xml version="1.0"?>
<!-- 箱を2つ置いた部屋に、LiDAR に写らない低い箱を足したもの（台車は原点に、x の正の向きで出る） -->
<sdf version="1.9">
  <world name="room_low_box">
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
    <!-- 低い箱（0.3 m 角、高さ 0.06 m）。中心 (0.9, 0) で、前の面は x が 0.75 m -->
    <model name="low_box">
      <static>true</static>
      <link name="link">
        <collision name="collision"><pose>0.9 0 0.03 0 0 0</pose><geometry><box><size>0.3 0.3 0.06</size></box></geometry></collision>
        <visual name="visual"><pose>0.9 0 0.03 0 0 0</pose><geometry><box><size>0.3 0.3 0.06</size></box></geometry></visual>
      </link>
    </model>
  </world>
</sdf>
```

システム・光・地面・壁は、フェーズ4-1の `room.sdf` と同じである。`boxes` は高さ 0.4 m の2つの箱、`low_box` が、このページの主役の低い箱である。ワールドの形式を点検する。

```bash
gz sdf -k ~/ros2_ws/src/ackermann_gazebo/worlds/room_low_box.sdf
```

**期待する結果**:

```text
Valid.
```

### 4-5. 中継の設定に、カメラの3つのトピックを足す

ファイル: `~/ros2_ws/src/ackermann_gazebo/config/bridge.yaml`（最後に足す行）

```yaml
# 深度カメラの奥行きの画像・レンズの情報・点群 → ROS 2
- ros_topic_name: /camera/depth
  gz_topic_name: /camera
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS
- ros_topic_name: /camera/camera_info
  gz_topic_name: /camera_info
  ros_type_name: sensor_msgs/msg/CameraInfo
  gz_type_name: gz.msgs.CameraInfo
  direction: GZ_TO_ROS
- ros_topic_name: /camera/points
  gz_topic_name: /camera/points
  ros_type_name: sensor_msgs/msg/PointCloud2
  gz_type_name: gz.msgs.PointCloudPacked
  direction: GZ_TO_ROS
```

奥行きの画像は、Gazebo の中の名前 `/camera` を、ROS 2 では中身が分かる `/camera/depth` に変えて中継する。レンズの情報の `/camera_info` は、`/camera/camera_info` にまとめる。

## 5. ROS 2 を使わないクラスで確かめる

### 5-1. パッケージを作る

```bash
cd ~/ros2_ws/src

ros2 pkg create --build-type ament_python --license Apache-2.0 ackermann_perception
```

**期待する結果**（表示の抜粋）:

```text
going to create a new package
package name: ackermann_perception
build type: ament_python
dependencies: []
creating folder ./ackermann_perception
creating ./ackermann_perception/package.xml
creating source folder
creating folder ./ackermann_perception/ackermann_perception
creating ./ackermann_perception/setup.py
```

### 5-2. 画素を点に直し、低い箱を探す

ファイル: `~/ros2_ws/src/ackermann_perception/ackermann_perception/depth_points.py`

```python
import numpy as np


# 奥行きの画像（縦 × 横。単位は m）を、カメラのフレーム（x が前、y が左、z が上）の点の並びに直す。
def depth_to_points(depth, fx, fy, cx, cy):
    rows, cols = np.indices(depth.shape)
    x = depth
    y = -(cols + 0.5 - cx) * depth / fx
    z = -(rows + 0.5 - cy) * depth / fy
    return np.stack([x, y, z], axis=-1).reshape(-1, 3)


# 点の並び（base_footprint の座標）から、台車の前にある低い箱の、前の面までの距離と高さを求めるクラス。
class LowBoxFinder:
    # 見る範囲（左右の幅の半分・高さの下限と上限・遠さの上限 [m]）と、最小の点の数を決める。
    def __init__(self, half_width=0.12, z_min=0.03, z_max=0.10, x_max=1.5, min_points=20):
        self.half_width = half_width
        self.z_min = z_min
        self.z_max = z_max
        self.x_max = x_max
        self.min_points = min_points

    # (前の面までの距離, 高さ, 使った点の数) を返す。点が足りなければ None を返す。
    def find(self, points):
        p = points[np.isfinite(points).all(axis=1)]
        p = p[(np.abs(p[:, 1]) < self.half_width) & (p[:, 0] < self.x_max)
              & (p[:, 2] > self.z_min) & (p[:, 2] < self.z_max)]
        if len(p) < self.min_points:
            return None
        near = np.percentile(p[:, 0], 5)
        front = p[p[:, 0] < near + 0.05]
        return float(np.median(front[:, 0])), float(np.percentile(p[:, 2], 95)), len(p)


# 平らな地面と低い箱を、高さ 0.075 m の水平なカメラで見たときの、ノイズの無い奥行きの画像を作る（確かめる用）。
def demo_depth(fx, fy, cx, cy, width=160, height=120, camera_z=0.075, far=3.0):
    rows, cols = np.indices((height, width))
    dy, dz = -(cols + 0.5 - cx) / fx, -(rows + 0.5 - cy) / fy   # 1 m 前へ進む間に、左・上へ動く量
    depth = np.full((height, width), np.inf)
    ground = dz < 0
    depth[ground] = camera_z / -dz[ground]
    top = np.full((height, width), np.inf)
    top[ground] = (camera_z - 0.06) / -dz[ground]               # 箱の上の面（高さ 0.06 m）
    on_top = (top > 0.6) & (top < 0.9) & (np.abs(dy * top) < 0.15)
    depth[on_top] = top[on_top]
    front_z = camera_z + dz * 0.6                               # 箱の前の面（カメラから 0.6 m）
    on_front = (front_z > 0) & (front_z < 0.06) & (np.abs(dy * 0.6) < 0.15)
    depth[on_front] = 0.6
    depth[depth > far] = np.inf
    return depth


# 作り物の画像で、画素から点への変換と、箱までの距離・高さを確かめる。
def main():
    fx = fy = 138.6
    cx, cy = 80.0, 60.0
    depth = demo_depth(fx, fy, cx, cy)
    points = depth_to_points(depth, fx, fy, cx, cy)
    for row, col in ((119, 80), (75, 80), (75, 20), (30, 80)):
        x, y, z = points[row * depth.shape[1] + col]
        print(f'row={row} col={col}: depth={depth[row, col]:.3f} -> x={x:.3f} y={y:.3f} z={z:.3f}')
    distance, height, n = LowBoxFinder().find(points + [0.15, 0.0, 0.075])
    print(f'box: front={distance:.3f} height={height:.3f} points={n}')


if __name__ == '__main__':
    main()
```

**`depth_points.py` の解説**

- **`depth_to_points`**: 2-2節の式を、画像の全部の画素に一度に適用する。`np.indices` は、各画素の行と列の番号の配列を作る。結果は、点の数×3 の配列で、`row * 160 + col` 番目が、`row` 行 `col` 列の画素の点である。
- **`LowBoxFinder.find`**: まず、有限でない値の点を除く。次に、左右 0.12 m より内側、前は 1.5 m より近く、高さが 0.03 m（`z_min`）より高く 0.10 m（`z_max`）より低い点だけを残す。`z_min` が地面を除き（2-5節）、`z_max` が壁や高い箱の上の方を除く。壁の下の方は、`x_max`（1.5 m）で除く。左右の幅を箱の半分の幅（0.15 m）より狭くしたのは、箱の横の端と、横にある物を含めないためである。
- **距離と高さ**: 一番近い点そのものではなく、残った点の x の下から 5% の値を「手前の端」とし、そこから 0.05 m 以内の点の x の中央値を、前の面までの距離とする。数個の外れた点があっても、結果が引きずられない。高さは、z の下から 95% の値にする。点が 20 個より少なければ、箱は無いとする。
- **`demo_depth` と `main`**: Gazebo を使わずに確かめるための、作り物の画像。ノイズが無く、平らな地面の上に、カメラから 0.6 m の所に高さ 0.06 m の箱がある。

### 5-3. 作り物の画像で確かめる

```bash
cd ~/ros2_ws/src/ackermann_perception/ackermann_perception

python3 depth_points.py
```

**期待する結果**:

```text
row=119 col=80: depth=0.175 -> x=0.175 y=-0.001 z=-0.075
row=75 col=80: depth=0.600 -> x=0.600 y=-0.002 z=-0.067
row=75 col=20: depth=0.671 -> x=0.671 y=0.288 z=-0.075
row=30 col=80: depth=inf -> x=inf y=-inf z=inf
box: front=0.750 height=0.060 points=432
```

- **`row=119`**: 一番下の行は、0.175 m 先の地面（z がカメラの高さ分の −0.075）。
- **`row=75 col=80`**: 中央の列の少し下は、0.600 m 先の箱の前の面（地面から 0.008 m の高さ）。
- **`row=75 col=20`**: 同じ行の左の方は、箱の外の地面。y が正なので、左にある。
- **`row=30`**: 中央より上の行は、何にも当たらないので、奥行きが `inf` になる（この作り物の画像には、壁が無い）。
- **`box`**: 前の面までの距離は `base_footprint` から 0.750 m（`main` で、カメラの取り付け位置を足してから探している）、高さは 0.060 m で、作り物の箱の値と一致する。

## 6. ノードで包んで、ビルドする

### 6-1. 箱までの距離を表示するノード

ファイル: `~/ros2_ws/src/ackermann_perception/ackermann_perception/box_viewer.py`

```python
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_sensor_msgs import transform_points

from ackermann_perception.depth_points import LowBoxFinder, depth_to_points


# 点群と奥行きの画像のそれぞれから低い箱を探し、LiDAR の正面の距離と並べて、1秒ごとに表示するノード。
class BoxViewer(Node):
    # 4つの Subscriber と、TF の受け手、表示のタイマーを作る。
    def __init__(self):
        super().__init__('box_viewer')
        self.finder = LowBoxFinder()
        self.last = {}
        for key, msg_type, topic in (('cloud', PointCloud2, '/camera/points'),
                                     ('depth', Image, '/camera/depth'),
                                     ('info', CameraInfo, '/camera/camera_info'),
                                     ('scan', LaserScan, '/scan')):
            self.create_subscription(
                msg_type, topic, lambda msg, k=key: self.last.update({k: msg}),
                qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0, self.report)

    # カメラのフレームの点を base_footprint の座標に直してから箱を探し、表示する文字を返す。
    def describe(self, points, transform):
        found = self.finder.find(transform_points(points, transform))
        if found is None:
            return 'no box'
        return f'front={found[0]:.3f} height={found[1]:.3f} points={found[2]}'

    # 最後に受けた4つのメッセージから、箱と、LiDAR の正面の距離を表示する。
    def report(self):
        if len(self.last) < 4:
            self.get_logger().info(f'waiting (received: {sorted(self.last)})')
            return
        cloud, depth, info, scan = (self.last[k] for k in ('cloud', 'depth', 'info', 'scan'))
        try:
            tf = self.tf_buffer.lookup_transform('base_footprint', cloud.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warning(str(e))
            return
        from_cloud = read_points_numpy(cloud, field_names=['x', 'y', 'z']).astype(float)
        image = np.frombuffer(depth.data, dtype=np.float32).reshape(depth.height, depth.width)
        k = info.k
        from_image = depth_to_points(image.astype(float), k[0], k[4], k[2], k[5])
        ahead = scan.ranges[round(-scan.angle_min / scan.angle_increment)]
        self.get_logger().info(
            f'cloud: {self.describe(from_cloud, tf.transform)} | '
            f'image: {self.describe(from_image, tf.transform)} | lidar front={ahead:.3f} [m]')


def main():
    rclpy.init()
    node = BoxViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

**`box_viewer.py` の解説**

- **4つの Subscriber**: 点群・奥行きの画像・レンズの情報・`/scan` を受け、それぞれ最後の1つを `self.last` に覚える。`qos_profile_sensor_data` は、届かなかったメッセージを送り直させない、センサのデータ向けの通信の設定である（フェーズ4-1の5-4節）。`lambda msg, k=key:` の `k=key` は、ループの中のその時の `key` を、関数ごとに固定する書き方である。
- **`report`**: 1秒ごとに呼ばれる。4つがそろうまでは `waiting` と表示する。
- **TF**: `lookup_transform` で、`base_footprint` から見たカメラのフレーム（点群の `frame_id`）の位置と向きを調べ、`transform_points` で、点をまとめて `base_footprint` の座標に直す。地面が z＝0 になるので、高さで地面を除ける。
- **2つの経路**: `cloud` は、届いた点群から `read_points_numpy` で点を取り出したもの。`image` は、奥行きの画像のバイト列を `np.frombuffer` で配列にし、`CameraInfo` の `k` を使って `depth_to_points` で点にしたもの。同じ箱を、2つの方法で求めて比べる。
- **`lidar front`**: `/scan` の正面（角度0）の光線の距離（フェーズ4-1の2-2節の式の、角度が0の場合）。

### 6-2. 実行ファイルと、使うパッケージを登録する

`console_scripts` に `box_viewer` を足す。

ファイル: `~/ros2_ws/src/ackermann_perception/setup.py`

```python
from setuptools import find_packages, setup

package_name = 'ackermann_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
            'box_viewer = ackermann_perception.box_viewer:main',
        ],
    },
)
```

`maintainer` と `maintainer_email` は、`ros2 pkg create` が書いた値のままでよい。

`package.xml` には、`<license>` の行の後に、次の行を足す。

ファイル: `~/ros2_ws/src/ackermann_perception/package.xml`（足す行）

```xml
  <exec_depend>rclpy</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>sensor_msgs_py</exec_depend>
  <exec_depend>tf2_ros_py</exec_depend>
  <exec_depend>tf2_sensor_msgs</exec_depend>
  <exec_depend>python3-numpy</exec_depend>
```

### 6-3. ビルドして、実行ファイルを確かめる

```bash
cd ~/ros2_ws

colcon build --symlink-install

source ~/ros2_ws/install/setup.bash

ros2 pkg executables ackermann_perception
```

**期待する結果**（`colcon build` の表示は省いた）:

```text
ackermann_perception box_viewer
```

## 7. 動かす

### 7-1. 起動する

T1 で、低い箱を足した部屋のワールドを開いて、シミュレーションを起動する。`world:=` の渡し方は、フェーズ4-1の5-3節のとおりで、`ros2 pkg prefix --share ackermann_gazebo` が表示するフォルダの下の、4-4節のファイルを指定する。

```bash
# T1
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_gazebo sim.launch.py world:=$(ros2 pkg prefix --share ackermann_gazebo)/worlds/room_low_box.sdf
```

**期待する結果**（T1 の表示の抜粋。色の指定の文字は除いた。時刻は実行ごとに変わる）:

```text
[parameter_bridge-4] [INFO] [1798291703.551773797] [ros_gz_bridge]: Creating GZ->ROS Bridge: [/camera (gz.msgs.Image) -> /camera/depth (sensor_msgs/msg/Image)] (Lazy 0)
[parameter_bridge-4] [INFO] [1798291703.552375747] [ros_gz_bridge]: Creating GZ->ROS Bridge: [/camera_info (gz.msgs.CameraInfo) -> /camera/camera_info (sensor_msgs/msg/CameraInfo)] (Lazy 0)
[parameter_bridge-4] [INFO] [1798291703.553927433] [ros_gz_bridge]: Creating GZ->ROS Bridge: [/camera/points (gz.msgs.PointCloudPacked) -> /camera/points (sensor_msgs/msg/PointCloud2)] (Lazy 0)
[gazebo-1] Warning [Utils.cc:132] [/sdf/model[@name="ackermann_car"]/link[@name="base_footprint"]/sensor[@name="depth_camera"]/gz_frame_id:<urdf-string>:L0]: XML Element[gz_frame_id], child of element[sensor], not defined in SDF. Copying[gz_frame_id] as children of [sensor].
```

- **`Creating GZ->ROS Bridge`**: 4-5節の3つの中継が始まった。
- **`Warning ... gz_frame_id`**: 問題ない警告である（LiDAR についても、同じ行が出る）。

Gazebo の画面では、部屋の中の台車の正面に、平たい低い箱が見える。

### 7-2. 箱までの距離と高さを見る

T2 で、`box_viewer` を起動する。

```bash
# T2
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_perception box_viewer
```

**期待する結果**（抜粋。時刻と、ノイズで揺れる値は、実行ごとに変わる）:

```text
[INFO] [1798291709.900813496] [box_viewer]: cloud: front=0.750 height=0.063 points=456 | image: front=0.749 height=0.060 points=437 | lidar front=2.404 [m]
[INFO] [1798291710.874058741] [box_viewer]: cloud: front=0.751 height=0.063 points=447 | image: front=0.750 height=0.060 points=439 | lidar front=2.405 [m]
[INFO] [1798291711.876525298] [box_viewer]: cloud: front=0.750 height=0.065 points=451 | image: front=0.749 height=0.060 points=437 | lidar front=2.399 [m]
```

- **`cloud: front`**: 約 0.75 m で、置いた位置と 0.02 m 以内で一致する（完了条件）。
- **`cloud: height`**: 0.063〜0.066 m で、置いた高さ 0.06 m より少し高いが、0.01 m 以内である（完了条件）。高めに出る理由は、8節で説明する。
- **`image`**: 奥行きの画像から2-2節の式で求めた値。距離は `cloud` とほぼ同じで、高さは 0.060 m になる。
- **`lidar front`**: 約 2.40 m。0.65 m 先の箱ではなく、その向こうの正面の壁を測っている（完了条件）。LiDAR には、箱が写っていない。
- **`points`**: 箱とみなした点の数。

T1 の起動の直後（台車が 0.01 m の高さから落ちる途中）の画像では、`height` がずれることがある。T1 の起動が落ち着いてからの表示で判定する。

### 7-3. トピックと TF を見る

T3 で、トピックの一覧と、3つのメッセージの配列を除いた中身、点群の頻度、カメラの取り付け位置の TF を見る。

```bash
# T3
source ~/ros2_ws/install/setup.bash

ros2 topic list

ros2 topic echo --once /camera/depth sensor_msgs/msg/Image --no-arr

ros2 topic echo --once /camera/camera_info sensor_msgs/msg/CameraInfo --no-arr

ros2 topic echo --once /camera/points sensor_msgs/msg/PointCloud2 --no-arr

ros2 topic hz /camera/points
```

`ros2 topic hz` は、`Ctrl+C` で止めるまで表示を続ける。止めてから、TF を見る。

```bash
# T3
ros2 run tf2_ros tf2_echo base_footprint camera_link
```

**期待する結果**（`ros2 topic echo` の時刻は実行ごとに変わる。`ros2 topic hz` と `tf2_echo` は、最初の部分の抜粋）:

```text
$ ros2 topic list
/camera/camera_info
/camera/depth
/camera/points
/clock
/front_left_steer_cmd
/front_right_steer_cmd
/ground_truth/odom
/joint_states
/parameter_events
/rear_left_wheel_cmd
/rear_right_wheel_cmd
/robot_description
/rosout
/scan
/tf
/tf_static
$ ros2 topic echo --once /camera/depth sensor_msgs/msg/Image --no-arr
header:
  stamp:
    sec: 12
    nanosec: 200000000
  frame_id: camera_link
height: 120
width: 160
encoding: 32FC1
is_bigendian: 0
step: 640
data: '<sequence type: uint8, length: 76800>'
---
$ ros2 topic echo --once /camera/camera_info sensor_msgs/msg/CameraInfo --no-arr
header:
  stamp:
    sec: 15
    nanosec: 200000000
  frame_id: camera_link
height: 120
width: 160
distortion_model: plumb_bob
d: '<sequence type: double, length: 5>'
k: '<array type: double[9]>'
r: '<array type: double[9]>'
p: '<array type: double[12]>'
binning_x: 0
binning_y: 0
roi:
  x_offset: 0
  y_offset: 0
  height: 0
  width: 0
  do_rectify: false
---
$ ros2 topic echo --once /camera/points sensor_msgs/msg/PointCloud2 --no-arr
header:
  stamp:
    sec: 18
    nanosec: 0
  frame_id: camera_link
height: 120
width: 160
fields: '<sequence type: sensor_msgs/msg/PointField, length: 4>'
is_bigendian: false
point_step: 24
row_step: 3840
data: '<sequence type: uint8, length: 460800>'
is_dense: false
---
$ ros2 topic hz /camera/points
WARNING: topic [/camera/points] does not appear to be published yet
average rate: 4.935
	min: 0.196s max: 0.206s std dev: 0.00354s window: 6
$ ros2 run tf2_ros tf2_echo base_footprint camera_link
[INFO] [1798291731.105404285] [tf2_echo]: Waiting for transform base_footprint ->  camera_link: Invalid frame ID "base_footprint" passed to canTransform argument target_frame - frame does not exist
At time 0.0
- Translation: [0.150, 0.000, 0.075]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
```

- **`ros2 topic list`**: `/camera` で始まる3つが加わった。ほかのトピックは、どのフェーズまで進めたかで違うことがある。
- **`Image`**: 160×120 の、32ビットの小数の画像。`step`（1行のバイト数）は 4×160＝640。
- **`CameraInfo`**: 画像の大きさは 160×120。`--no-arr` を付けたので、`k` 等の配列は、型と長さだけが表示される。`k` の中身は、次のコマンドで見る。
- **`PointCloud2`**: 2-3節の表の値。`frame_id` は `camera_link`（完了条件）。
- **`ros2 topic hz`**: 約 5 Hz で、3-1節の頻度。最初の `WARNING` の行は、相手を見つける前に出ることがある。
- **`tf2_echo`**: `base_footprint` から見た `camera_link` は、前へ 0.150 m、上へ 0.075 m で、回転は無い（完了条件）。最初の `Waiting for transform` の行は、TF を受け取る前に出る。

`Ctrl+C` で `tf2_echo` を止め、`k` の中身を見る。

```bash
# T3
ros2 topic echo --once /camera/camera_info sensor_msgs/msg/CameraInfo --field k
```

**期待する結果**:

```text
[138.59567821   0.          80.           0.         138.59567821
  60.           0.           0.           1.        ]
---
```

3-1節の値（138.6 前後の焦点距離と、中心の 80・60）が、2-2節の順に並ぶ。

### 7-4. RViz2 で見る（任意）

T4 で、RViz2 を起動する。

```bash
# T4
source ~/ros2_ws/install/setup.bash

rviz2 --ros-args -p use_sim_time:=true
```

左の「Global Options」の「Fixed Frame」を `base_footprint` にする。左下の「Add」から「RobotModel」を足し、「Description Topic」を `/robot_description` にする。もう一度「Add」を押し、「By topic」のタブで、`/camera/points` の下の「PointCloud2」と、`/scan` の下の「LaserScan」を足す。奥行きの画像を見るには、同じタブで `/camera/depth` の下の「Image」を足し、その項目の「Normalize Range」のチェックを外して、「Min Value」を 0、「Max Value」を 3 にする。チェックを付けたままだと、RViz2 は画像の中の最大の値で明るさを決めるが、この画像には `inf`（壁より上の、何にも当たらない画素）があるので、画像の全体が黒くなる。

**期待する結果**: 台車の前に、地面の点が扇の形に広がり、その中に、低い箱の形の盛り上がりが見える。その奥には、正面の壁と、左側の高い箱の一部も、点群として見える。LiDAR の点は、低い箱の位置には無く、壁と、2つの高い箱の所に出る。「Image」には、近い所ほど暗い灰色の画像が出て、`inf` の画素は白くなる。

確かめ終わったら、T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

## 8. ノイズと、高さの下限

`box_viewer` の `cloud` の `height` が 0.06 m より高く出る理由と、下限 0.03 m の意味を、ノイズの大きさを変えて比べる。

**ノイズの足され方**: このカメラの点群では、画素ごとに1つのノイズの値が、x・y・z のすべてに同じように足されている（作成時に測って確かめた。Gazebo の描画の部品 gz-rendering のソース `gaussian_noise_depth_fs.glsl` でも、1つの乱数を x・y・z に足している。仕様の文書に書かれた動作ではない）。画像の奥行きに足された値は、x に足された値と同じである。そのため、点群の高さ z には、奥行きと同じ大きさの揺れが乗り、95% の値で求める `height` は、高めに出る。一方、画像から式で計算した点では、z は奥行きに小さい係数を掛けた値なので、高さの揺れは小さい。実物の深度カメラでは、奥行きの値に誤差が乗り、その値から点を計算する形が多い。その場合は、画像から計算した点のように、水平に近いカメラでは、奥行きの誤差が高さに与える影響は小さくなる。ただし、実物の誤差には、距離で変わる分や、取り付けの傾きによる分もあり、このページでは確かめていない。

**地面の取り違え**: 箱の手前（x が 0.65 m より小さい）の地面の点（約 6270 点）のうち、下限を超えて、物と取り違える点の数は、次のとおりだった（点群の場合。1回の測定あたりの、23回の平均）。

| ノイズの標準偏差 | 下限 0.02 m | 下限 0.03 m | 下限 0.04 m |
|---|---|---|---|
| 0.005 m | 0 | 0 | 0 |
| 0.01 m | 142.7 | 9.8 | 0 |

画像から計算した点では、どの組でも 0 だった。ノイズ 0.005 m のとき、地面の点の高さの最大は 0.019 m で、下限 0.03 m には余裕がある（下限は、ノイズの標準偏差の6倍にした）。これは、台車を止めて測った値である。走行中に台車が前後に傾くと、遠くの地面ほど高さがずれる（1° の傾きで、1.5 m 先では約 0.026 m）ので、同じ下限で足りるかは、[フェーズ7-2](phase7_2_avoid_low_box.md) の2-4節で確かめる。

取り違えた点は、手前にあるので、距離を大きく狂わせる。

- ノイズ 0.01 m・下限 0.02 m: 箱までの距離が、0.75 m ではなく 0.37〜0.40 m と出た（手前の地面を箱と取り違えた）。
- ノイズ 0.01 m・下限 0.03 m: 0.752〜0.755 m。取り違えは残るが、距離を決める 5% の値より少ないので、影響しなかった。

**自分で確かめる**: 4-1節の xacro の `<stddev>` を `0.01` に、`depth_points.py` の `LowBoxFinder` の `z_min` の既定値を `0.02` に変え、T1 と T2 を起動し直す（`cd ~/ros2_ws` で `colcon build --symlink-install` をしてから起動すると、変更が確実に反映される）。`cloud` の `front` が手前にずれ、`image` の `front` は 0.75 m のまま変わらない、という違いになる。

**期待する結果**（T2 の表示の抜粋。時刻と、ノイズで揺れる値は、実行ごとに変わる）:

```text
[INFO] [1798292119.994817394] [box_viewer]: cloud: front=0.370 height=0.069 points=692 | image: front=0.750 height=0.060 points=592 | lidar front=2.400 [m]
[INFO] [1798292120.997004236] [box_viewer]: cloud: front=0.381 height=0.066 points=709 | image: front=0.749 height=0.060 points=585 | lidar front=2.400 [m]
```

`cloud` の `front` は、手前の地面を箱と取り違えた値である。`image` の側は、地面の高さの揺れが小さいので、下限を下げても取り違えない。

確かめたら、`<stddev>` を `0.005`、`z_min` を `0.03` に戻して、ビルドし直す。

## 9. まとめ

- 深度カメラは、画素ごとに奥行きを持つ画像を出す。ピンホールの式と `CameraInfo` の `k` で、画素を3次元の点に直せる。
- 点群（`PointCloud2`）は、点の集まりを、並び方の説明と一緒にバイト列で運ぶ。`read_points_numpy` で配列にし、TF で地面を基準にした座標に直すと、高さで地面と物を分けられる。
- 地面を除く高さの下限は、ノイズ（と、走るときの台車の傾き）より十分に大きくする。小さすぎると、地面を物と取り違える。
- 地面から 0.06 m の箱は、LiDAR には写らないが、深度カメラの点群には写り、距離と高さを求められた。

## 10. つまずきやすい点

- **`box_viewer` が `waiting (received: [...])` のまま**: 表示の角括弧の中に無いものが、届いていない。`cloud`・`depth`・`info` が無いときは、4-5節の中継の行と、T1 を起動し直したかを確かめる。`info` だけが無いときは、`gz_topic_name` が `/camera_info` になっているかを確かめる。
- **`/camera` のトピックが一覧に出るが、値が来ない**: ワールドに `Sensors` のシステムがあるかと、T1 の `world:=` を確かめる。
- **T1 が、ワールドのファイルが見つからない旨を出して止まる**: `room_low_box.sdf` を足した後に、ビルドしたかを確かめる（`--symlink-install` でも、新しいファイルは、ビルドするまでコピーされない）。
- **`box_viewer` が `no box` と表示する**: T1 で、`world:=` を付けずに起動すると、低い箱の無い部屋が開く。
- **`cloud` の `front` が、0.75 m よりずっと手前になる**: 地面を取り違えている。`z_min` とノイズを確かめる（8節）。
- **起動の直後だけ、`height` がずれる**: 台車が落ちる途中の値である（7-2節）。作成時には、確認用のプログラムで受けた最初の1回だけ、0.05 と出た。

## 次へ

[フェーズ7-2](phase7_2_avoid_low_box.md) で、このページの点群を Nav2 のコストマップに足し、LiDAR だけのときと比べて、低い箱を避けて目的地に着くことを確かめる。

## 出典

このページの技術的な記述は、次の文書を読み、作成時に実行して確かめたことと合わせて、自分の言葉でまとめたもの（逐語の転載ではない）。サンプルの模型・ワールド・設定・コードは、この教材で書いたもの（ワールドの一部の既定値は、下の注記のとおり）。

- メッセージの型: [`sensor_msgs/msg/Image`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Image.msg)・[`sensor_msgs/msg/CameraInfo`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg)・[`sensor_msgs/msg/PointCloud2`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)
- フレームの軸の向き（`_optical`）: [REP 103](https://www.ros.org/reps/rep-0103.html)

次は、使う部品のもとの文書とソースである。

- Gazebo のセンサ: [Sensors — Gazebo Harmonic](https://gazebosim.org/docs/harmonic/sensors/)、[SDFormat の仕様（1.9）の `sensor`](http://sdformat.org/spec?ver=1.9&elem=sensor)
- 深度のノイズの足され方: [gz-rendering の `gaussian_noise_depth_fs.glsl`（`gz-rendering8` ブランチ）](https://github.com/gazebosim/gz-rendering/blob/gz-rendering8/ogre2/src/media/materials/programs/GLSL/gaussian_noise_depth_fs.glsl)
- 点群の読み出し: [`sensor_msgs_py` の `point_cloud2.py`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs_py/sensor_msgs_py/point_cloud2.py)
- RViz2 の「Image」の明るさの決め方: [`ros_image_texture.cpp`（`jazzy` ブランチ）](https://github.com/ros2/rviz/blob/jazzy/rviz_default_plugins/src/rviz_default_plugins/displays/image/ros_image_texture.cpp)
- 点の座標の変換: [`tf2_sensor_msgs`（`jazzy` ブランチ）](https://github.com/ros2/geometry2/blob/jazzy/tf2_sensor_msgs/tf2_sensor_msgs/tf2_sensor_msgs.py)
- 中継: [ros_gz のリポジトリ（`jazzy` ブランチ）](https://github.com/gazebosim/ros_gz/tree/jazzy)
- ワールドのうち、物理の設定・最初の3つのシステム・光・地面の書き方は、Gazebo に付属する `empty.sdf`（[gz-sim](https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/empty.sdf)、Apache-2.0）の既定値に合わせた。
- 図（`img/phase7_1_flow.svg`）は、この教材で作ったもの。
