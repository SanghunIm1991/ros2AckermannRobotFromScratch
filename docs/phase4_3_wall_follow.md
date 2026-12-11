# フェーズ4-3: 右の壁から一定の距離を保って走る（任意）

[学習計画](learning_plan.md) のフェーズ4の3つ目で、任意の手順書である。[フェーズ4-2](phase4_2_avoid.md) では、正面の壁が近づいたら止まって切り返す、という「近づいたら動きを切り替える」書き方で台車を走らせた。このページでは、台車を、右の壁から 0.5 m の距離を保って、部屋の壁に沿って走らせ続ける。LiDAR の2本の光線から、右の壁までの距離と、壁に対する台車の向きを求め、目標の距離との差（誤差）に応じて、舵の曲がり具合を少しずつ変える。新しい概念は、**誤差を舵に返す制御（フィードバックの制御）**の1つである。距離の誤差だけを返すと、台車は壁に近づいたり離れたりを繰り返すので、壁に対する向きも一緒に返して、揺れを抑える。速度の指令は、[フェーズ2-2](phase2_2_drive_node.md) の駆動のノードに `cmd_vel` で送る。舵の決め方は、ROS 2 を使わないクラスに書いて確かめてから、ノードで包む。

- 想定環境: Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic（Gazebo の画面を開かなくても進められる。台車の動きを目で見たいときは、画面を開いて起動する）
- 前提: [フェーズ4-2](phase4_2_avoid.md)（このページは、フェーズ4-2の5-1節の扇形の最短距離の関数 `sector_min` を使い回し、パッケージ `ackermann_drive` に足す）。[フェーズ4-1](phase4_1_lidar.md)（部屋のワールドと、5-4節の角度から光線の番号を求める関数 `index_at` を使い回す）。[フェーズ2-2](phase2_2_drive_node.md)（駆動のノード `ackermann_drive` と真の位置 `/ground_truth/odom` を使う）。親プロジェクトの節は、フェーズ3-1と同じ
- 所要の目安: 1〜2コマ
- 言語: Python

> **このページの位置づけ**: フェーズ4-2と同じく、台車の位置は使わず、LiDAR の距離だけで舵を決める。必須の流れ（フェーズ5・6）は、このページを使わない。台車の今の位置から見て、目標との差を測って舵を直し続ける考え方は、フェーズ6の Nav2 の追従器（Regulated Pure Pursuit。今の位置から見た経路の先の点に向かう曲がり方を、繰り返し決め直す。フェーズ6-2の2-2節）でも同じである。このページの右の壁までの真の距離を測るノードは、Gazebo の真の位置を使う答え合わせのためのもので、シミュレーションでだけ使える（フェーズ4-2の `clearance_meter` と同じ）。
>
> **期待する結果の出どころ**: 4節の `python3` の表示、5-3節の `colcon build`・`ros2 pkg executables` の表示、6節のノードのログは、作成時に使い捨てのワークスペースで実際に実行して確かめたものである（Gazebo は、画面なしで起動した。launch の引数 `gz_args:='-r -s'`）。時刻・秒数・距離と角度の小数点以下の値・誤差の最大の値・数えた点の数は、実行ごと・PC の速さで変わる。6-2節の Gazebo の画面での台車の動きは、作成時には開いて確かめておらず、ログと真の位置から想定したものである。8節のうち、走っている途中に `cmd_vel timeout: stop` が出ることは、作成時の実行で起きたものである。8節のほかの誤りのときの表示は、作成時には起こしておらず、2節の考え方とツールの振る舞いから想定した要旨である。

## 0. 学習目標と完了条件

1. 右の真横と、そこから 45° 前寄りの2本の光線の距離から、右の壁までの距離と、壁に対する台車の向きを求められる（2-2節）。
2. 距離の誤差だけを舵に返すと揺れ続け、壁に対する向きも返すと揺れが収まる理由を、走った距離に対する式で説明できる（2-3節）。
3. 舵の決め方を ROS 2 を使わないクラスに書いて確かめ、[`sensor_msgs/msg/LaserScan`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg) から3つの距離を読んで `cmd_vel` を送るノードで包める（4節・5-1節）。

**完了条件**:

- 4節の表示で、壁までの距離（`distance`）が、14秒の行から後は、目標の 0.5 m と 0.005 m 以内に収まる。
- 部屋の中で、壁の追従のノードを走らせ、`wall_gap_meter` の表示の `elapsed`（台車が走り出してからのシミュレーションの時間）が 90 s を超えた行で、`max_err`（走り出して30秒より後の、壁と平行に走っている間の、右の壁までの真の距離と 0.5 m の差の最大）が 0.05 m 以下である（6-2節）。

## 1. 全体像

T1 でシミュレーションを、T2 でフェーズ2-2の駆動のノードを、T3 で右の壁までの真の距離を測るノードを起動し、T4 で壁の追従のノードを起動して、台車を走らせる。ターミナルの割り当ては、フェーズ4-2と同じである。

![フェーズ4-3で動かすものと、トピックの流れ。T1 の Gazebo は、部屋の中で台車を動かし、LiDAR の距離と台車の真の位置を出す。T1 の ros_gz_bridge が、それを /scan と /ground_truth/odom として ROS 2 へ中継する。T4 の wall_follower（このページで書くノード）は、/scan の右と右前と正面の距離から、右の壁までの距離と向きを求め、目標の距離との差から舵の曲がり具合を決めて、/cmd_vel を送る。T2 の ackermann_drive（フェーズ2-2）は、/cmd_vel を舵の角度と後輪の速さの指令に直し、中継を通して Gazebo へ送る。T3 の wall_gap_meter（このページで書くノード）は、真の位置から、LiDAR と右の壁の距離と、目標との差の最大を表示する](img/phase4_3_flow.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart LR
    GZ["Gazebo（T1）<br/>部屋の中で台車を動かし、<br/>LiDAR の距離を計算する"] <-- "センサの値・指令" --> BR["ros_gz_bridge（T1）<br/>Gazebo と ROS 2 の間で<br/>トピックを中継する"]
    BR -- "/scan" --> WF["wall_follower（T4）<br/>右の壁までの距離と向きから<br/>舵の曲がり具合を決める"]
    WF -- "/cmd_vel" --> DR["ackermann_drive（T2）<br/>cmd_vel を、舵と後輪の<br/>指令に直す（フェーズ2-2）"]
    DR -- "舵と後輪の指令" --> BR
    BR -- "/ground_truth/odom" --> GM["wall_gap_meter（T3）<br/>右の壁までの真の距離と<br/>目標との差を表示する"]
    classDef pkg fill:#f3eefa,stroke:#7a5aa6
    classDef own fill:#fff4e5,stroke:#c77d1a
    classDef gz fill:#eef7ee,stroke:#3a8a3a
    class BR pkg
    class WF,DR,GM own
    class GZ gz
```

紫の箱は ROS 2 のノード、橙の箱は自作のノード、緑の箱は Gazebo（シミュレータ）である。

</details>

- **wall_follower**: このページで書く壁の追従のノード。`/scan` を受け、0.1秒ごとに、舵の曲がり具合を決めて `cmd_vel` を送る。決めるのは、ROS 2 を使わないクラス `WallFollowPlanner`（4節）である。
- **ackermann_drive**: フェーズ2-2の駆動のノードを、そのまま使う。
- **wall_gap_meter**: このページで書く、答え合わせのためのノード。

## 2. 壁までの距離と向きを、舵に返す

### 2-1. 決めた距離を保って走る

廊下の右の壁から、手の幅ほど離れて歩き続けるとき、人は、壁に近づきすぎたと感じたら少し左へ、離れすぎたと感じたら少し右へ、進む向きを直す。近づいたかどうかを見て、直す向きと量を決める。この「目標との差を測って、差を小さくする向きに動きを直す」ことを繰り返すのが、**フィードバックの制御**である。差のことを、**誤差**と呼ぶ。

フェーズ4-2の回避のノードは、正面の距離がしきい値を下回ったかどうかで、動きを丸ごと切り替えた。このページでは、誤差の大きさに応じて、舵の曲がり具合（曲率 $\kappa$）を連続に変える。誤差が小さければ少しだけ、大きければ大きく曲がる。

このページの台車は、右の壁に沿って、上から見て左回りに部屋を回る。目標の距離は、LiDAR から右の壁まで 0.5 m とした。部屋は 4 m × 3 m（フェーズ4-1の3-2節）なので、壁から 0.5 m の内側には、3 m × 2 m の長方形の道ができる。

### 2-2. 2本の光線から、壁までの距離と向きを求める

右の真横（台車の正面から −90°）の光線だけで距離を測ると、台車が壁に対して斜めを向いているときに、壁までの最短の距離より長く読んでしまう。そこで、右の真横の光線の距離 $b$ と、そこから $\gamma$ だけ前寄り（−90° + $\gamma$）の光線の距離 $a$ の2本を使う。このページでは $\gamma$ を 45° とした。

台車の座標（LiDAR を原点に、前を x、左を y とする）で、2本の光線が壁に当たった点は、

$$P_b = (0, -b), \qquad P_a = (a \sin\gamma, -a \cos\gamma)$$

である。壁は、この2点を通る直線なので、壁の向きは $P_a - P_b = (a \sin\gamma, b - a \cos\gamma)$ で決まる。台車の正面が、壁の向きから左へ何度回っているか（**壁に対する向き** $\alpha$。壁から離れる向きが正）は、

$$\alpha = \arctan\frac{a \cos\gamma - b}{a \sin\gamma}$$

である。壁が台車と平行（ $\alpha = 0$ ）なら、 $a \cos 45^{\circ} = b$ になる。右の真横の光線は、壁に垂直な線から $\alpha$ だけ傾いているので、LiDAR から壁までの最短の距離は、

$$h = b \cos\alpha$$

である。コードでは、 $\alpha$ を `atan2` で求める。

### 2-3. 距離の誤差と、向きを、舵に返す

距離の誤差を $e = h - h_{target}$（ $h_{target}$ は目標の 0.5 m。遠すぎると正）とする。いちばん素直な返し方は、遠すぎたら右へ、近すぎたら左へ、誤差に比例して曲がることである。

$$\kappa = -k_d e$$

ところが、これだけでは、台車は目標の線のまわりで揺れ続ける。遠すぎるあいだは右へ曲がり続けるので、目標の距離に戻ったときには、壁へ向かって斜めに進んでいて、そのまま目標を通り過ぎる。

台車が走った距離を $s$ とすると、壁に対する向きが $\alpha$ のとき、壁までの距離は1 m 進むごとに $\sin\alpha$ だけ変わり、向きは1 m 進むごとに曲率 $\kappa$ だけ変わる（フェーズ2-1の2-1節の、曲率の意味）。 $\alpha$ が小さいときは $\sin\alpha \approx \alpha$ なので、

$$\frac{de}{ds} = \alpha, \qquad \frac{d\alpha}{ds} = \kappa$$

となる。 $\kappa = -k_d e$ を入れると、 $\frac{d^2 e}{ds^2} = -k_d e$ で、これはばねにつながれたおもりと同じ形の式であり、誤差は、走った距離 $2\pi / \sqrt{k_d}$ ごとに同じ大きさで揺れ続ける。

揺れを抑えるには、壁に対する向きも返す。壁へ向かって斜めに進んでいるあいだは、まだ遠くても、早めに曲がり戻す。

$$\kappa = -k_d e - k_a \alpha$$

とすると、

$$\frac{d^2 e}{ds^2} + k_a \frac{de}{ds} + k_d e = 0$$

になる。 $k_a$ の項は、ばねのおもりに付けた、動きを鈍らせる仕組み（ダンパ）と同じ働きをし、揺れが走るにつれて小さくなる。このページでは、距離の利得 $k_d$ を 4.0、向きの利得 $k_a$ を 3.2 とした。このとき、揺れの減り方を表す値（減衰比） $k_a / (2\sqrt{k_d})$ は 0.8 で、1より小さいので、目標を少しだけ行き過ぎてから、ほぼ揺れずに収まる。収まるまでに走る距離の目安は、 $1/\sqrt{k_d} = 0.5$ m の数倍である。

- **曲率で書く理由**: 式は、時間ではなく走った距離で書いた。曲率 $\kappa$ で舵を決めると、走る速さを変えても、同じ距離で同じように収まる。`cmd_vel` に入れる `ω` は、フェーズ4-2の2-2節と同じく $\omega = v \kappa$ で求める。
- **曲率の上限**: 誤差が大きいと、式の曲率が、台車が曲がれる上限（2.686。フェーズ2-1の2-4節）を超える。フェーズ4-2と同じく、2.5 で切る。
- **LiDAR の位置**: 舵で向きが変わるのは後車軸の中心のまわりで、距離を測るのは、そこから 0.10 m 前の LiDAR である（フェーズ4-1の3-1節）。この違いは、上の式では無視した。ただし、LiDAR が前にあるので、台車の向きが変わると LiDAR が横へ動き、測る距離も変わる。この分は、向きの利得に $0.10 k_d$（ $k_d$ = 4.0 なら 0.4）を足したのと同じ働きをするので、向きの利得を0にしても、揺れは少しずつ小さくなる（4節の課題）。

### 2-4. 角では、曲がれるだけ曲がる

右の壁だけを見ていると、部屋の角で、正面の壁にぶつかる。そこで、正面（中心から左右に15°、幅 30° の扇形。フェーズ4-2の2-4節の扇形の最短距離）が 0.9 m より近いあいだは、2-3節の式を使わずに、曲率の上限の 2.5（半径 0.4 m）で左へ曲がる。0.9 m は、目標の距離 0.5 m と、曲がる円の半径 0.4 m の和を目安にした値である（後車軸が半径 0.4 m で 90° 回ると、0.4 m 前へ進むので、新しい右の壁〈それまでの正面の壁〉までの距離は、曲がり始めの正面の距離から 0.4 m 減る。LiDAR が後車軸より 0.10 m 前にあることや、舵が切れるまでの遅れは無視した概算である）。ずれた分は、2-3節の式が直す。作成時に、運動学の計算で 0.8・0.9・1.0 m を比べたところ、0.9 m で、直線の区間の誤差が一番小さかった。

正面の扇形の幅を、フェーズ4-2の 60° より狭くしたのは、右の壁から 0.5 m の所で、扇形の右の端の光線が、右の壁を正面の壁と取り違えないようにするためである（幅 30° なら、右の端の光線が右の壁に当たるのは $0.5 / \sin 15^{\circ} \approx 1.9$ m 先で、0.9 m より遠い。幅 60° では 0.5 / sin 30° = 1.0 m で、0.9 m との差が 0.1 m しかなく、壁へ少し近づくか、壁へ向かって斜めに進むだけで、右の壁を正面の壁と取り違える）。

角を曲がっているあいだは、2本の光線が、右の壁と正面の壁の別々の壁に当たることがあり、2-2節の式で求めた距離と向きは、本当の値と合わない。角を抜けると、また正しい値になる。

### 2-5. 速度の指令は、送り続ける

フェーズ4-2の2-5節と同じく、駆動のノードは、`cmd_vel` が1.0秒より長く届かないと止まるので、壁の追従のノードは、0.1秒ごとのタイマーで、毎回 `cmd_vel` を送る。2-3節の式は、走った距離で書いたので、タイマーが PC の時計で動いても、舵の決め方は変わらない。

## 3. 仕様

| ファイル | 中身 |
|---|---|
| `wall_follow_planner.py` | 2-2節〜2-4節の舵の決め方のクラス `WallFollowPlanner`。**ROS 2 を使わない** |
| `wall_follower.py` | `WallFollowPlanner` を包むノード `wall_follower`（実行ファイルの名前も同じ） |
| `wall_gap_meter.py` | 答え合わせのノード `wall_gap_meter`（実行ファイルの名前も同じ） |

- `WallFollowPlanner(speed, target, k_distance, k_angle, max_curvature, corner_distance, beam_gap)`: 2節の値を受け取る（既定値は 0.2・0.5・4.0・3.2・2.5・0.9・π/4）。`update(right, diagonal, front)` に、右の真横・右前（`beam_gap` だけ前寄り）・正面の距離を渡すと、速度の指令 `(v, omega)` を返す。最後に求めた壁までの距離と向きは、`distance`・`angle` で読める。
- `wall_follower`:
  - 受ける: `/scan`（`sensor_msgs/msg/LaserScan`。フェーズ4-1と同じく、センサのデータ向けの QoS）。
  - 送る: `cmd_vel`（[`geometry_msgs/msg/Twist`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/Twist.msg)）を0.1秒ごとに。1秒ごとに、ログに、壁までの距離・壁に対する向き・正面の距離・曲率を出す。
  - パラメータ: `speed`（0.2）・`target`（0.5）・`k_distance`（4.0）・`k_angle`（3.2）。
- `wall_gap_meter`:
  - 受ける: `/ground_truth/odom`（[`nav_msgs/msg/Odometry`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg)。フェーズ2-2で中継した、台車の真の位置）。
  - 真の位置から LiDAR の位置を求め、台車の向きに一番近い部屋の壁の向き（4つのどれか）から、右の壁を決めて、LiDAR から右の壁の内側の面（フェーズ4-1の3-2節）までの距離を求める。台車が走り出してから `settle_time`（30.0秒。シミュレーションの時間）より後で、向きが壁と `straight_deg`（5.0°）以内のあいだ、距離と `target`（0.5）の差の最大を記録する。2秒ごとに、今の距離・走り出してからの時間・差の最大・記録した点の数を表示する。

## 4. 舵の決め方のクラスを、ROS 2 を使わずに確かめる

ファイル: `~/ros2_ws/src/ackermann_drive/ackermann_drive/wall_follow_planner.py`

```python
import math


# 右の壁までの距離と、壁に対する向きを、2本の光線から求め、舵の曲率を決める（右の壁に沿って走る）。
class WallFollowPlanner:
    # 速さ [m/s]・目標の距離 [m]・2つの利得・曲率の上限 [1/m]・角とみなす正面の距離 [m]・光線の間の角度 [rad] を受け取る。
    def __init__(self, speed=0.2, target=0.5, k_distance=4.0, k_angle=3.2,
                 max_curvature=2.5, corner_distance=0.9, beam_gap=math.pi / 4):
        self.speed = speed
        self.target = target
        self.k_distance = k_distance
        self.k_angle = k_angle
        self.max_curvature = max_curvature
        self.corner_distance = corner_distance
        self.beam_gap = beam_gap
        self.distance = math.nan
        self.angle = math.nan

    # 真右の距離 right・右前（beam_gap だけ前寄り）の距離 diagonal・正面の距離 front [m] から、(v, omega) を返す。
    def update(self, right, diagonal, front):
        if not (math.isfinite(right) and math.isfinite(diagonal)):
            return self.speed, 0.0
        g = self.beam_gap
        self.angle = math.atan2(diagonal * math.cos(g) - right, diagonal * math.sin(g))
        self.distance = right * math.cos(self.angle)
        if front < self.corner_distance:
            curvature = self.max_curvature
        else:
            curvature = (self.k_distance * (self.target - self.distance)
                         - self.k_angle * self.angle)
            curvature = max(-self.max_curvature, min(self.max_curvature, curvature))
        return self.speed, self.speed * curvature


# ROS 2 を使わずに、まっすぐな壁の右に沿って走らせ、壁までの距離が目標に近づく様子を表示する。
def main():
    planner = WallFollowPlanner()
    dt = 0.1
    lidar_x = 0.10
    # 後車軸の中心の、壁からの距離 [m] と、壁に対する向き [rad]（左へ向くと正）
    y, yaw = 0.9, 0.0
    print('    t  distance  angle[deg]  curvature')
    for step in range(181):
        h = y + lidar_x * math.sin(yaw)
        right = h / math.cos(yaw)
        diagonal = h / math.cos(yaw + planner.beam_gap)
        v, omega = planner.update(right, diagonal, math.inf)
        if step % 20 == 0:
            print(f'{step * dt:5.1f}  {planner.distance:8.3f}  {math.degrees(planner.angle):10.1f}  {omega / v:9.3f}')
        y += v * math.sin(yaw) * dt
        yaw += omega * dt


if __name__ == '__main__':
    main()
```

**`wall_follow_planner.py` の解説**

- **`update`**: 2-2節の式で、壁に対する向き（`angle`）と距離（`distance`）を求める。正面が `corner_distance` より近ければ、曲率の上限で左へ曲がる（2-4節）。そうでなければ、2-3節の $\kappa = k_d (h_{target} - h) - k_a \alpha$ で曲率を求め、上限で切る。返すのは、`v` と、 $\omega = v \kappa$ である。
- **光線が測れなかったとき**: 右か右前の距離が `inf`（測れなかった。フェーズ4-1の2-2節）なら、壁が見えないので、まっすぐ進む。
- **`main`**: 右に、x の向きにまっすぐ延びる壁がある場面を作る。台車は、壁から 0.9 m の所に、壁と平行に置く（目標より 0.4 m 遠い）。0.1秒ごとに、2-2節の $P_a$・ $P_b$ の逆で、壁までの距離 $h$ と向きから2本の光線の距離を作り（ $b = h / \cos\alpha$、 $a = h / \cos(\alpha + \gamma)$ ）、`update` に渡して、返った速度で台車を動かす（フェーズ3-1の4節の課題の、始めの向きのまま進める形。曲がり方がゆるく、0.1秒ごとの1歩で向きがほとんど変わらないので、この確かめには十分である）。正面には壁が無いので、正面の距離は `math.inf` にした。2秒ごとに1行を表示する。

```bash
python3 ~/ros2_ws/src/ackermann_drive/ackermann_drive/wall_follow_planner.py
```

**期待する結果**:

```text
    t  distance  angle[deg]  curvature
  0.0     0.900         0.0     -1.600
  2.0     0.791       -18.0     -0.161
  4.0     0.671       -16.3      0.226
  6.0     0.587       -10.6      0.244
  8.0     0.538        -5.8      0.168
 10.0     0.514        -2.7      0.095
 12.0     0.504        -1.1      0.047
 14.0     0.500        -0.4      0.020
 16.0     0.499        -0.1      0.007
 18.0     0.499         0.0      0.002
```

- **0秒の行**: 距離の誤差が +0.4 m（遠すぎる）なので、曲率は $-4.0 \times 0.4 = -1.6$（右へ曲がる）である。
- **2秒〜4秒の行**: 向きが −18° 前後（壁へ向かって斜め）になり、向きの項が、右へ曲がるのを打ち消す。4秒の行では、まだ遠いのに、曲率が正（左へ曲がる）になって、壁へ向かう角度を小さくしている。これが、2-3節の「早めに曲がり戻す」である。
- **14秒の行から後**: 距離が 0.5 m と 0.005 m 以内に収まり、向きも曲率も0に近づく（完了条件）。

> 課題: `main` の1行目を `planner = WallFollowPlanner(k_angle=0.0)` に変えて実行し、向きを返さないと、距離が目標のまわりで揺れ続けることを確かめる（作成時は、距離が 0.183 m まで近づいてから 0.749 m まで離れ、18秒の行でも 0.658 m だった。振れ幅は、2-3節の LiDAR の位置の項のとおり少しずつ小さくなるが、0.005 m 以内に収まるには程遠い。揺れの1回りは、走った距離 $2\pi / \sqrt{4.0} \approx 3.1$ m、0.2 m/s で約16秒で、2-3節の式と合う）。確かめたら、元に戻す。

## 5. ノードを書く

### 5-1. 壁の追従のノード

ファイル: `~/ros2_ws/src/ackermann_drive/ackermann_drive/wall_follower.py`

```python
import math

from ackermann_drive.obstacle_avoider import sector_min
from ackermann_drive.scan_reader import index_at
from ackermann_drive.wall_follow_planner import WallFollowPlanner
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# 角度 angle [rad] の光線の距離を返す（測れなかった値なら inf）。
def range_at(msg, angle):
    r = msg.ranges[index_at(msg, angle)]
    return r if msg.range_min <= r <= msg.range_max else math.inf


# /scan の右と右前と正面の距離から、右の壁に沿って走る cmd_vel を送るノード。
class WallFollower(Node):
    # パラメータを宣言し、判断のクラスと、Subscriber・Publisher・タイマーを作る。
    def __init__(self):
        super().__init__('wall_follower')
        self.planner = WallFollowPlanner(
            speed=self.declare_parameter('speed', 0.2).value,
            target=self.declare_parameter('target', 0.5).value,
            k_distance=self.declare_parameter('k_distance', 4.0).value,
            k_angle=self.declare_parameter('k_angle', 3.2).value)
        self.front_sector = math.radians(30.0)
        self.period = 0.1
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(self.period, self.on_timer)
        self.scan = None
        self.count = 0

    # 最後に受けた LaserScan を覚える。
    def on_scan(self, msg):
        self.scan = msg

    # 0.1秒ごとに、3つの距離から速度の指令を決めて送る。1秒ごとに、壁までの距離と向きをログに出す。
    def on_timer(self):
        if self.scan is None:
            return
        right = range_at(self.scan, -math.pi / 2)
        diagonal = range_at(self.scan, -math.pi / 2 + self.planner.beam_gap)
        front = sector_min(self.scan, 0.0, self.front_sector)
        v, omega = self.planner.update(right, diagonal, front)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = omega
        self.pub.publish(cmd)
        self.count += 1
        if self.count % 10 == 0:
            self.get_logger().info(
                f'distance={self.planner.distance:.3f} m, '
                f'angle={math.degrees(self.planner.angle):.1f} deg, '
                f'front={front:.2f} m, curvature={omega / v:.2f}')


def main():
    rclpy.init()
    node = WallFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

**`wall_follower.py` の解説**

- **使い回す関数**: 正面の距離は、フェーズ4-2の `obstacle_avoider.py` の `sector_min`（扇形の中の最短距離）で、右と右前の光線の番号は、フェーズ4-1の `scan_reader.py` の `index_at`（角度に一番近い光線の番号）で求める。どちらも、同じパッケージのモジュールの関数なので、`import` で使える。
- **`range_at`**: 1本の光線の距離を読む。測れなかった値（`range_min`〜`range_max` の外）は `inf` にして、`WallFollowPlanner` の「壁が見えない」の扱いに渡す。
- **`on_timer`**: 0.1秒ごとに、右の真横（−π/2）・右前（−π/2 + π/4）・正面の扇形（幅 30°）の3つの距離を求めて、`update` に渡し、返った `v`・`ω` を `cmd_vel` で送る。`/scan` をまだ受けていない間は、何も送らない。10回に1回（1秒ごと）、ログを出す。ログの `curvature` は、 $\omega / v$ で、`update` が決めた曲率である。
- **パラメータ**: 速さ・目標の距離・2つの利得は、`--ros-args -p` で変えられる（6-3節）。角とみなす距離と、光線の間の角度は、クラスの既定値のままにした。

### 5-2. 右の壁までの真の距離を測るノード

ファイル: `~/ros2_ws/src/ackermann_drive/ackermann_drive/wall_gap_meter.py`

```python
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.time import Time

# LiDAR の取り付け位置（base_footprint から前へ）[m] と、部屋の壁の内側の面の位置（フェーズ4-1の部屋）[m]
LIDAR_X = 0.10
ROOM = (-1.5, 2.5, -1.5, 1.5)


# 真の位置から、LiDAR と右の壁の距離を求め、走り出して一定の時間の後の、壁と平行な間の誤差の最大を表示するノード。
class WallGapMeter(Node):
    # パラメータ（目標の距離・待つ時間・平行とみなす角度）と、Subscriber と、表示のタイマーを作る。
    def __init__(self):
        super().__init__('wall_gap_meter')
        self.target = self.declare_parameter('target', 0.5).value
        self.settle = self.declare_parameter('settle_time', 30.0).value
        self.straight = math.radians(self.declare_parameter('straight_deg', 5.0).value)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_timer(2.0, self.report)
        self.origin = None
        self.start = None
        self.elapsed = 0.0
        self.gap = None
        self.max_err = 0.0
        self.samples = 0

    # LiDAR の位置と、向きに一番近い壁の向き（4つのどれか）から、右の壁までの距離を求めて、誤差を記録する。
    def on_truth(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        stamp = Time.from_msg(msg.header.stamp)
        if self.origin is None:
            self.origin = (p.x, p.y)
        if self.start is None and math.hypot(p.x - self.origin[0], p.y - self.origin[1]) > 0.01:
            self.start = stamp
        x = p.x + LIDAR_X * math.cos(yaw)
        y = p.y + LIDAR_X * math.sin(yaw)
        xmin, xmax, ymin, ymax = ROOM
        k = round(yaw / (math.pi / 2)) % 4
        diff = yaw - k * math.pi / 2
        off = abs(math.atan2(math.sin(diff), math.cos(diff)))
        self.gap = (y - ymin, xmax - x, ymax - y, x - xmin)[k]
        if self.start is None:
            return
        self.elapsed = (stamp - self.start).nanoseconds * 1e-9
        if self.elapsed >= self.settle and off <= self.straight:
            self.max_err = max(self.max_err, abs(self.gap - self.target))
            self.samples += 1

    # 今の右の壁までの距離と、記録した誤差の最大を表示する。
    def report(self):
        if self.gap is not None:
            self.get_logger().info(
                f'right_gap={self.gap:.3f} m, elapsed={self.elapsed:.0f} s, '
                f'max_err={self.max_err:.3f} m ({self.samples} samples)')


def main():
    rclpy.init()
    node = WallGapMeter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

**`wall_gap_meter.py` の解説**

- **向きと LiDAR の位置**: 向きは、フェーズ4-2の `clearance_meter` と同じく、四元数の z と w から $\theta = 2 \arctan(z / w)$ で求めた。LiDAR の位置は、台車の位置から、向きの方へ 0.10 m 進めた点である。
- **右の壁を決める**: 向きを 90°（π/2）で割って丸めた `k` で、台車が4つの向き（x の正・y の正・x の負・y の負）のどれに一番近いかを決める。x の正の向きなら、右の壁は y＝−1.5 の壁、y の正の向きなら x＝2.5 の壁、のように、向きごとに右の壁が決まる（このページの台車は、左回りに回るので、この右の壁に沿って走る）。`off` は、その向きからのずれの大きさである。
- **走り出した時刻**: 最初の位置から 0.01 m 動いたときの、メッセージの時刻（シミュレーションの時刻。フェーズ3-1の2-3節）を、走り出した時刻にする。`elapsed` は、そこからのシミュレーションの時間である。
- **記録する点**: 走り出して `settle_time` より後で、`off` が `straight_deg` 以内（壁とほぼ平行。角を曲がっている最中は外れる）のときだけ、誤差の最大を更新し、点の数を数える。

### 5-3. 実行ファイルとして登録し、ビルドする

`setup.py` の `console_scripts` に、最後の2行を足す。

ファイル: `~/ros2_ws/src/ackermann_drive/setup.py`

```python
from setuptools import find_packages, setup

package_name = 'ackermann_drive'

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
            'ackermann_drive = ackermann_drive.drive_node:main',
            'circle_meter = ackermann_drive.circle_meter:main',
            'ackermann_odometry = ackermann_drive.odometry_node:main',
            'odom_error = ackermann_drive.odom_error:main',
            'scan_reader = ackermann_drive.scan_reader:main',
            'obstacle_avoider = ackermann_drive.obstacle_avoider:main',
            'clearance_meter = ackermann_drive.clearance_meter:main',
            'wall_follower = ackermann_drive.wall_follower:main',
            'wall_gap_meter = ackermann_drive.wall_gap_meter:main',
        ],
    },
)
```

`package.xml` は、直さない（`geometry_msgs`・`nav_msgs`・`sensor_msgs` は、フェーズ2-2と3-1で足した）。

```bash
cd ~/ros2_ws

colcon build --symlink-install --packages-select ackermann_drive

source ~/ros2_ws/install/setup.bash

ros2 pkg executables ackermann_drive
```

**期待する結果**（`colcon build` の表示は省いた）:

```text
ackermann_drive ackermann_drive
ackermann_drive ackermann_odometry
ackermann_drive circle_meter
ackermann_drive clearance_meter
ackermann_drive obstacle_avoider
ackermann_drive odom_error
ackermann_drive scan_reader
ackermann_drive wall_follower
ackermann_drive wall_gap_meter
```

このページの `wall_follower` と `wall_gap_meter` が加わった（名前の順に並ぶ）。

## 6. 動かす

### 6-1. 起動する

T1 でシミュレーションを、T2 でフェーズ2-2の駆動のノードを、T3 で右の壁までの真の距離を測るノードを起動する。ワールドは、`sim.launch.py` の既定の部屋（箱を置いていない部屋）を使う。

```bash
# T1
source ~/ros2_ws/install/setup.bash

ros2 launch ackermann_gazebo sim.launch.py

# T2
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive ackermann_drive

# T3
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive wall_gap_meter
```

**期待する結果**（T3 の表示。6-2節とは別の実行の表示。時刻は実行ごとに変わる。T1 と T2 の表示は、フェーズ4-1の6-1節とフェーズ2-2の6-1節と同じ）:

```text
[INFO] [1797000306.765615189] [wall_gap_meter]: right_gap=1.500 m, elapsed=0 s, max_err=0.000 m (0 samples)
[INFO] [1797000308.745241762] [wall_gap_meter]: right_gap=1.500 m, elapsed=0 s, max_err=0.000 m (0 samples)
```

台車は、原点に、x の正の向きで止まっている。右の壁は y＝−1.5 の壁で、LiDAR（y＝0）からの距離は 1.500 m である。まだ走り出していないので、`elapsed` は0のままで、誤差は記録していない。

### 6-2. 壁の追従のノードで走らせる

T4 で、壁の追従のノードを起動する。

```bash
# T4
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive wall_follower
```

台車は、右へ曲がって右の壁に近づき、壁から 0.5 m の所で壁と平行になって進む。角の手前で左へ曲がり、次の壁に沿って進む。これを繰り返して、部屋を左回りに回り続ける。T3 の `elapsed` が 90 s を超えるまで走らせてから、T4 を `Ctrl+C` で止める（台車は、1.0秒後に、駆動のノードの時間切れで止まる）。

**期待する結果**（T4 の表示の、走り出してからの21行。時刻・距離・角度は、実行ごとに変わる）:

```text
[INFO] [1797000183.977037009] [wall_follower]: distance=1.445 m, angle=-21.7 deg, front=2.26 m, curvature=-2.50
[INFO] [1797000184.948109450] [wall_follower]: distance=1.292 m, angle=-41.9 deg, front=1.59 m, curvature=-0.82
[INFO] [1797000185.947961400] [wall_follower]: distance=1.152 m, angle=-47.0 deg, front=1.32 m, curvature=0.02
[INFO] [1797000186.948026101] [wall_follower]: distance=1.009 m, angle=-44.5 deg, front=1.19 m, curvature=0.45
[INFO] [1797000187.948130160] [wall_follower]: distance=0.886 m, angle=-39.3 deg, front=1.12 m, curvature=0.65
[INFO] [1797000188.947893597] [wall_follower]: distance=0.783 m, angle=-31.3 deg, front=1.12 m, curvature=0.62
[INFO] [1797000189.947862942] [wall_follower]: distance=0.697 m, angle=-24.6 deg, front=1.14 m, curvature=0.59
[INFO] [1797000190.948106967] [wall_follower]: distance=0.635 m, angle=-17.9 deg, front=1.13 m, curvature=0.46
[INFO] [1797000191.947904165] [wall_follower]: distance=0.599 m, angle=-14.4 deg, front=0.93 m, curvature=0.41
[INFO] [1797000192.947920189] [wall_follower]: distance=0.612 m, angle=3.6 deg, front=0.73 m, curvature=2.50
[INFO] [1797000193.948008209] [wall_follower]: distance=0.585 m, angle=-48.6 deg, front=0.61 m, curvature=2.50
[INFO] [1797000194.947876006] [wall_follower]: distance=0.489 m, angle=-28.6 deg, front=0.73 m, curvature=2.50
[INFO] [1797000195.947781214] [wall_follower]: distance=0.467 m, angle=-9.8 deg, front=1.20 m, curvature=0.68
[INFO] [1797000196.948288753] [wall_follower]: distance=0.454 m, angle=-2.6 deg, front=1.59 m, curvature=0.33
[INFO] [1797000197.948734690] [wall_follower]: distance=0.450 m, angle=0.2 deg, front=1.48 m, curvature=0.19
[INFO] [1797000198.949284406] [wall_follower]: distance=0.461 m, angle=0.5 deg, front=1.29 m, curvature=0.13
[INFO] [1797000199.947996625] [wall_follower]: distance=0.476 m, angle=1.2 deg, front=1.08 m, curvature=0.03
[INFO] [1797000200.947747486] [wall_follower]: distance=0.476 m, angle=2.6 deg, front=0.89 m, curvature=2.50
[INFO] [1797000201.947949596] [wall_follower]: distance=0.632 m, angle=-11.4 deg, front=0.74 m, curvature=2.50
[INFO] [1797000202.947728809] [wall_follower]: distance=0.608 m, angle=-35.4 deg, front=0.80 m, curvature=2.50
[INFO] [1797000203.947854219] [wall_follower]: distance=0.550 m, angle=-17.1 deg, front=1.05 m, curvature=0.76
```

- **1行目〜9行目（右の壁に近づく）**: 距離の誤差が約 +1 m なので、始めは曲率の上限の −2.5 で右へ曲がる。壁へ向かう角度が −45° 前後まで大きくなると、向きの項が距離の項を打ち消し、曲率が正（左）に変わって、壁へ向かう角度を小さくしながら近づく（4節の表示と同じ動き）。
- **10行目〜12行目（1つ目の角）**: 正面が 0.9 m を下回ったので、曲率 2.5 で左へ曲がる（2-4節）。曲がっている最中の `distance`・`angle` は、2本の光線が別々の壁に当たるので、本当の値ではない。
- **13行目〜17行目**: 角を抜けて、次の壁（x＝2.5 の壁）に沿う。最初の短い区間では、まだ収まりきらず、距離は 0.45〜0.48 m である。
- **18行目〜21行目（2つ目の角）**: 2つ目の角を曲がり、y＝1.5 の壁に沿い始める。この後の長い区間で、距離はおおむね 0.48〜0.50 m に収まり、角を曲がるたびに少しずれては、また戻る。部屋を1周するのは、1分弱である。

**期待する結果**（T4 を止めた後の、T3 の表示の抜粋）:

```text
[INFO] [1797000288.245966472] [wall_gap_meter]: right_gap=0.599 m, elapsed=102 s, max_err=0.013 m (2065 samples)
[INFO] [1797000290.246507600] [wall_gap_meter]: right_gap=0.599 m, elapsed=104 s, max_err=0.013 m (2065 samples)
```

- **`max_err`**: 走り出して30秒より後の、壁と平行に走っている間の、右の壁までの真の距離と 0.5 m の差の最大である。作成時は 0.013 m（もう1回の実行では、`elapsed` が 122 s で 0.018 m）で、0.05 m 以下だった（完了条件）。
- **`right_gap`**: 止まった位置での、今の右の壁までの距離。この実行では、角を曲がっている途中で止めたので、0.5 m から離れている。
- **`elapsed`**: 台車が止まった後も、シミュレーションの時間は進むので、増え続ける。止まった位置が壁と平行なら、`samples` も増え続けるが、距離は変わらないので、`max_err` は変わらない。

6-3節を試さないときは、ここで、T3・T2・T1 の順に、`Ctrl+C` で止める。

### 6-3. 向きの利得を0にして試す（任意）

4節の課題を、Gazebo の台車でも確かめる。台車の位置と、T3 の記録を始めからにするため、T4・T3・T2・T1 をすべて `Ctrl+C` で止めてから、6-1節のとおり T1・T2・T3 を起動し直し、T4 で、向きの利得を0にして壁の追従のノードを起動する。

```bash
# T4
source ~/ros2_ws/install/setup.bash

ros2 run ackermann_drive wall_follower --ros-args -p k_angle:=0.0
```

**期待する結果**（T3 の表示の抜粋。T3 の `elapsed` が約60秒のとき）:

```text
[INFO] [1797000518.942490485] [wall_gap_meter]: right_gap=0.598 m, elapsed=60 s, max_err=0.122 m (247 samples)
[INFO] [1797000520.942597664] [wall_gap_meter]: right_gap=0.598 m, elapsed=61 s, max_err=0.122 m (344 samples)
```

台車は、壁に沿ってはいるが、壁に近づいたり離れたりを繰り返す。T4 のログの `distance` は、直線の区間でも 0.37〜0.59 m の間を行き来し、`max_err` は 0.122 m で、0.05 m を超えた。壁と平行に走る時間が短くなるので、`samples` も、6-2節より少ない（作成時は、`elapsed` が 47 s になるまで0だった）。確かめ終わったら、T4・T3・T2・T1 の順に、`Ctrl+C` で止める。

## 7. まとめ

- 右の真横と、45° 前寄りの2本の光線の距離から、右の壁までの最短の距離 $h = b \cos\alpha$ と、壁に対する向き $\alpha$ を求めた。
- 距離の誤差だけを舵に返すと、走った距離に対して揺れ続ける。壁に対する向きも返す（ $\kappa = -k_d e - k_a \alpha$ ）と、揺れが走るにつれて小さくなる。式を曲率で書いたので、速さによらず、同じ距離で収まる。
- 部屋の角では、正面が 0.9 m（目標の距離と曲がる円の半径の和）より近いあいだ、曲がれるだけ左へ曲がった。
- 部屋の中で走らせると、走り出して30秒より後の、壁と平行に走っている間の誤差の最大は、2回の実行で 0.013 m と 0.018 m だった。向きの利得を0にすると、0.122 m になった。

## 8. つまずきやすい点

- **台車が少し動いては止まる、`cmd_vel timeout: stop` が出る**: 壁の追従のノード（T4）を起動していない、または止めた。T4 が動いている間にも、PC が一時的に重くなると、時間切れにかかることがある（作成時も、走っている途中で、1回の実行につき1〜2回出た）。次の指令が届けば、すぐに走り出す。頻繁に出るときは、フェーズ4-2の8節のとおり、T2 の駆動のノードを、時間切れを延ばして起動し直す。

  ```bash
  # T2
  source ~/ros2_ws/install/setup.bash

  ros2 run ackermann_drive ackermann_drive --ros-args -p cmd_timeout:=2.0
  ```

- **台車がまったく動かない、T4 にログが出ない**: 壁の追従のノードは、`/scan` を1つも受けていない間は、指令を送らない。`ros2 topic hz /scan` で、LiDAR の値が届いているかを確かめる（フェーズ4-1の8節）。
- **`ImportError` で、`sector_min` か `index_at` が見つからない**: このページのノードは、フェーズ4-2の `obstacle_avoider.py` と、フェーズ4-1の `scan_reader.py` の関数を使い回す。2つのファイルが、同じ `ackermann_drive/ackermann_drive/` のフォルダにあるかを確かめる。
- **台車が、壁から離れていく、または同じ所で円を描き続ける**: 曲率の符号を誤ると、遠すぎるときに左へ曲がり、壁から離れていく。2-3節のとおり、距離の項は $k_d (h_{target} - h)$ で、遠すぎると負（右）になる。右の光線を `+math.pi / 2`（左）で読むと、左の壁までの距離で右の壁を追うことになり、近づこうとして右へ曲がり続ける。
- **台車が、壁のまわりで揺れ続ける**: `k_angle` を小さくしすぎた（6-3節）。`k_distance` を大きくしすぎても、揺れが収まりにくくなる。2-3節の減衰比 $k_a / (2\sqrt{k_d})$ が 0.7〜1 ほどになるように、2つの利得を組み合わせる。
- **角で、正面の壁にぶつかる、または角を大回りする**: `WallFollowPlanner` の `corner_distance`（0.9 m）を小さくしすぎると、曲がり始めるのが遅れ、正面の壁に近づきすぎる。大きくしすぎると、早く曲がりすぎて、次の壁から遠い所に出る。2-4節のとおり、目標の距離と曲がる円の半径の和を目安にする。
- **`wall_gap_meter` の `samples` が0のまま**: 台車が走り出していない（最初の位置から 0.01 m 動いていない）、走り出してから `settle_time`（30秒）たっていない、または、壁と平行（5° 以内）に走っていない。
- **ほかのワールドで、思った壁に沿わない**: このページの追従は、右に壁がずっと続く場所を前提にしている。箱を置いた部屋（フェーズ5）では、右の光線が箱に当たると、箱を壁とみなして沿おうとする。`wall_gap_meter` も、フェーズ4-1の部屋の壁の位置を決め打ちにしているので、ほかのワールドでは意味の無い値になる。

## 次へ

必須の流れは、[フェーズ5](phase5_slam.md) で、フェーズ4-2の回避のノードで台車を走らせながら、SLAM で部屋の地図を作る。

## 出典

このページの技術的な記述は、次の文書を読んで、自分の言葉でまとめたもの（逐語の転載ではない）。サンプルのコードは、この教材で書いたもの。

- メッセージの型: [`sensor_msgs/msg/LaserScan`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg)、[`geometry_msgs/msg/Twist`](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/Twist.msg)、[`nav_msgs/msg/Odometry`](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg)
- 壁に沿った追従とフィードバックの制御: 一般的な制御の考え方（比例の制御・ばねとダンパの2次の式・減衰比）を、筆者の言葉で書いたもの。2本の光線から壁の向きを求める式は、この教材の台車の座標で筆者が導いたもの。数値は、この教材の台車の寸法から計算した値と、使い捨ての環境で測った値
- 図（`img/phase4_3_flow.svg`）は、この教材で作ったもの。
