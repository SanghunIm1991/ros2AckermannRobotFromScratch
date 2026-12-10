# 環境構築: ROS 2 Jazzy と Gazebo Harmonic を用意する

[学習計画](learning_plan.md) の、フェーズ1の前の段階。この教材で使う環境（WSL2 の上の Ubuntu 24.04・ROS 2 Jazzy・シミュレータの Gazebo Harmonic）をそろえ、入ったことを確かめる。WSL2・Ubuntu・ROS 2 本体の導入は、親プロジェクトの [環境構築の手順書](https://github.com/SanghunIm1991/ros2MinimalPhysicalAi/blob/main/docs/setup_wsl2_ros2.md) に従い、このページでは入ったかを確かめる。Gazebo と、ROS 2 から Gazebo を使うパッケージ（`ros_gz`）は、このページで導入する。ここでそろえた環境の上で、フェーズ1-1から台車を組み立てていく。

- 想定環境: Windows 11 の WSL2 の上の Ubuntu 24.04（この教材は、この環境で作った。Ubuntu 24.04 を直接入れた PC でも、同じ手順で進められる見込みだが、確かめていない）
- 前提: なし（[フェーズ0](phase0_overview.md) の読み物と並行して進められる）。導入には、親プロジェクトの [環境構築の手順書](https://github.com/SanghunIm1991/ros2MinimalPhysicalAi/blob/main/docs/setup_wsl2_ros2.md) の1〜6節（2b節は任意）を使う（2-1節）
- 所要の目安: 1〜2コマ（WSL2 から入れる場合。ROS 2 本体の導入は、回線によって数十分かかる。ROS 2 Jazzy が入っている PC では、3節の Gazebo の導入だけなので短い）
- 言語: なし（ターミナルのコマンドだけ）

> **期待する結果の出どころ**: `lsb_release`・`printenv`・`ls`・`command -v`・`gz sim --version`・`ros2 pkg prefix`・`ros2 pkg list` の表示は、作成時に、導入済みの環境で実際に実行して確かめたものである（ホームのフォルダを使い捨ての場所に向けて実行した）。版の数字（Ubuntu の `24.04.5`・Gazebo の `8.15.0`）は、導入・更新した時期によって変わる。4節の、どのパッケージが `ros-jazzy-desktop`・`ros-jazzy-ros-gz` と一緒に入るかは、作成時に apt のパッケージの依存をたどって確かめた。6節の、Gazebo の配布元の `gz-harmonic` も入れた PC で vendor パッケージの `gz` が先に使われることは、両方が入っている作成時の環境で、`which -a gz` の順で確かめた。`sudo apt install` の表示は、作成時には実行しておらず（作成に使った環境には導入済みだった）、apt の振る舞いから想定した要旨である。

## 0. 学習目標と完了条件

1. この教材で使う環境が、どの順に重なっているか（Ubuntu → ROS 2 → Gazebo と `ros_gz` → 各フェーズのパッケージ）と、それぞれをどこで導入するかを説明できる（1節）。
2. ROS 2 Jazzy が入り、新しいターミナルで読み込まれていることを、コマンドで確かめられる（2節）。
3. ROS 2 Jazzy と組み合わせる Gazebo Harmonic を導入し、版を確かめられる（3節）。

**完了条件**:

- 新しいターミナルで、`printenv ROS_DISTRO` が `jazzy` を表示する（2節）。
- `gz sim --version` が、8 で始まる版（Gazebo Harmonic）を表示する（3節）。
- `ros2 pkg list` に、`ros_gz_sim` と `ros_gz_bridge` が出る（3節）。

## 1. 全体像

この教材の環境は、下の図のように、上から順に重ねて入れる。各箱のいちばん下の色の付いた行は、それを導入する場所である。箱の色は、ほかのページの図とそろえて、OS を灰色、ROS 2 のパッケージを紫、Gazebo を緑にした。この図の箱は導入の単位なので、Gazebo と、その中継（`ros_gz`）は、`ros-jazzy-ros-gz` の1つのコマンドで一緒に入るものとして、緑の1つの箱にまとめた。`ros_gz` も ROS 2 のパッケージで、フェーズ1-2以降の、動いている仕組みの図では、中継のノード（`ros_gz_bridge`）を、ROS 2 のノードとして紫で描く。

![この教材で使う環境の重なりと、それぞれを導入する場所。上から順に入れる。WSL2 と Ubuntu 24.04（Windows 11 の上で Linux を動かす）は、親プロジェクトの環境構築の手順書の1〜3節で入れる。その上の ROS 2 Jazzy（ros-dev-tools・ros-jazzy-desktop。ROS 2 の本体・RViz2・colcon 等）は、同じ手順書の4・5節で入れ、このページの2節で確かめる。その上の Gazebo Harmonic と ros_gz（シミュレータと、ROS 2 との中継）は、このページの3節で ros-jazzy-ros-gz を入れる。その上の、各フェーズで足すパッケージ（xacro・slam_toolbox・Nav2 等）は、各フェーズの4-1節で入れる（一覧はこのページの4節）。箱の色は、OS が灰色、ROS 2 のパッケージが紫、Gazebo とその中継が緑](img/setup_stack.svg)

<details>
<summary>同じ図（mermaid版）</summary>

```mermaid
flowchart TB
    OS["WSL2 と Ubuntu 24.04<br/>Windows 11 の上で Linux を動かす<br/>（親プロジェクトの環境構築の手順書の1〜3節）"]
    ROS["ROS 2 Jazzy（ros-dev-tools・ros-jazzy-desktop）<br/>ROS 2 の本体・RViz2・colcon 等<br/>（同じ手順書の4・5節。このページの2節で確かめる）"]
    GZ["Gazebo Harmonic と ros_gz<br/>シミュレータと、ROS 2 との中継<br/>（このページの3節。ros-jazzy-ros-gz）"]
    PH["各フェーズで足すパッケージ<br/>xacro・slam_toolbox・Nav2 等<br/>（各フェーズの4-1節。一覧はこのページの4節）"]
    OS --> ROS --> GZ --> PH
    classDef os fill:#f1f3f5,stroke:#6b7280
    classDef pkg fill:#f3eefa,stroke:#7a5aa6
    classDef gz fill:#eef7ee,stroke:#3a8a3a
    class OS os
    class ROS,PH pkg
    class GZ gz
```

</details>

最初から全部を入れる必要はない。フェーズ1-1で要るのは ROS 2 まで、フェーズ1-2から Gazebo と `ros_gz` が要る。地図を作る `slam_toolbox` や Nav2 は、使うフェーズの4-1節で、入っているかを確かめてから導入する。

## 2. WSL2・Ubuntu 24.04・ROS 2 Jazzy を入れて、確かめる

### 2-1. 導入する

親プロジェクトの [環境構築の手順書](https://github.com/SanghunIm1991/ros2MinimalPhysicalAi/blob/main/docs/setup_wsl2_ros2.md) の、次の節に従う。ROS 2 の導入は、公式の手順（[Ubuntu (deb packages)](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)）に沿っている。

| 親プロジェクトの節 | すること | この教材で |
|---|---|---|
| 1節・2節 | Windows 側の確認と、WSL2 と Ubuntu 24.04 の導入 | 必須（Ubuntu 24.04 を直接入れた PC では不要） |
| 2b節 | Ubuntu の保存先を別のドライブへ移す | 任意 |
| 3節 | Ubuntu の更新 | 必須 |
| 4節 | ROS 2 Jazzy の導入（`ros-dev-tools` と `ros-jazzy-desktop`）と、`~/.bashrc` への `source /opt/ros/jazzy/setup.bash` の追記 | 必須 |
| 5節 | 2つのターミナルで、ROS 2 のデモの送る側と受ける側をつなぐ動作確認 | 必須 |
| 6節 | 練習用のワークスペースの場所（`~/ros2_ws`）を確かめる | 必須（この教材も `~/ros2_ws` を使う） |
| 7節 | GitHub の認証などの開発の環境 | 不要 |

6節まで終えたら、親プロジェクトの手順書の「次へ」（親プロジェクトのフェーズ1）には進まず、このページの2-2節へ戻る。

### 2-2. 確かめる

導入が終わったら、**新しいターミナルを開いて**、次を実行する。新しいターミナルで確かめるのは、`~/.bashrc` に書いた `source` の行が効いているか（ターミナルを開くたびに ROS 2 が読み込まれるか）を見るためである。

```bash
lsb_release -a

printenv ROS_DISTRO

ls /opt/ros

command -v ros2 colcon
```

**期待する結果**（4つのコマンドの表示をまとめた。`Description` の末尾の小さな版数は、更新した時期によって変わる）:

```text
$ lsb_release -a
Distributor ID:	Ubuntu
Description:	Ubuntu 24.04.5 LTS
Release:	24.04
Codename:	noble
$ printenv ROS_DISTRO
jazzy
$ ls /opt/ros
jazzy
$ command -v ros2 colcon
/opt/ros/jazzy/bin/ros2
/usr/bin/colcon
```

`Release` が `24.04`・`Codename` が `noble` なら、Ubuntu 24.04 である（環境によっては、先頭に `No LSB modules are available.` の1行が出るが、問題ない）。`printenv ROS_DISTRO` は、読み込まれている ROS 2 の名前を表示する。`jazzy` と出れば、新しいターミナルで ROS 2 Jazzy が読み込まれている。`ls /opt/ros` は、導入した ROS 2 の一覧で、`jazzy` が出ればよい。`command -v` は、コマンドの場所を表示する。`ros2`（ROS 2 のコマンド）と `colcon`（ワークスペースをビルドするコマンド）の2行が出れば、フェーズ1-1から使うコマンドがそろっている。

`printenv ROS_DISTRO` が何も表示しない場合は、ROS 2 が読み込まれていない。6節の1つ目を見る。

## 3. Gazebo Harmonic を入れて、確かめる

### 3-1. どの Gazebo を入れるか

Gazebo には、版ごとに組み合わせる ROS 2 が決まっている。ROS 2 Jazzy に組み合わせるのは **Gazebo Harmonic**（版の番号は 8）である。公式の Gazebo の文書は、これから始める人に、より新しい組み合わせも案内しているが、この教材は Jazzy と Harmonic の組み合わせで作り、確かめている。

ROS 2 Jazzy では、Gazebo Harmonic が、ROS 2 のパッケージの取得元から、**vendor パッケージ**（ROS 2 のパッケージの形に包んだ Gazebo のライブラリとコマンド）として配られている。そのため、ROS 2 から Gazebo を使うパッケージの一式 `ros-jazzy-ros-gz` を入れれば、Gazebo Harmonic の本体も一緒に入る。Gazebo の配布元の取得元を別に足して `gz-harmonic` を入れる必要はない。vendor パッケージの Gazebo は `/opt/ros/jazzy/opt` の下に入り、`source /opt/ros/jazzy/setup.bash` で読み込んだターミナルで `gz` のコマンドが使えるようになる。

`ros-jazzy-ros-gz` には、次のパッケージが含まれる。この教材で使うのは、上の2つである。

| パッケージ | 役割 | 使うフェーズ |
|---|---|---|
| `ros_gz_sim` | ROS 2 の launch から Gazebo を起動し、模型を Gazebo に出す | フェーズ1-2から |
| `ros_gz_bridge` | ROS 2 のトピックと Gazebo のトピックの間で、メッセージを中継する | フェーズ1-2から |
| `ros_gz_image` | カメラの画像を中継する | 使わない |
| `ros_gz_interfaces` | Gazebo に固有のメッセージの型 | 直接は使わない |
| `ros_gz_sim_demos` | 公式のデモの launch と模型 | 使わない |

### 3-2. 入っているかを確かめ、無ければ導入する

まず、すでに入っているかを確かめる。

```bash
gz sim --version

ros2 pkg prefix ros_gz_sim
```

**期待する結果**（入っている場合。2つのコマンドの表示をまとめた。版の数字は、導入した時期によって変わる）:

```text
$ gz sim --version
Gazebo Sim, version 8.15.0
Copyright (C) 2018 Open Source Robotics Foundation.
Released under the Apache 2.0 License.

$ ros2 pkg prefix ros_gz_sim
/opt/ros/jazzy
```

`ros2 pkg prefix` は、パッケージが入っている場所を表示する。版が 8 で始まり、`ros_gz_sim` の場所に `/opt/ros/jazzy` が出れば、Gazebo Harmonic と `ros_gz` が入っている。3-3節へ進む。`gz: command not found` や `Package not found` と出た場合は（Gazebo だけを別に入れていて、`ros_gz` が無い場合を含む）、次のコマンドで導入する。`sudo` で始まるコマンドは、管理者の権限で実行するので、Ubuntu の自分のパスワードを聞かれる。

```bash
sudo apt install ros-jazzy-ros-gz
```

**期待する結果**: 導入するパッケージの一覧（`ros-jazzy-gz-sim-vendor` などの vendor パッケージを含む）が表示され、`Do you want to continue? [Y/n]` と聞かれるので `Y` で進める。最後にエラー（`E:` で始まる行）が出ずにプロンプトへ戻れば成功である。その後、**新しいターミナルを開いて**（`gz` のコマンドを読み込み直すため）、上の `gz sim --version` を実行し、8 で始まる版が出ることを確かめる。

### 3-3. ROS 2 から使えるかを確かめる

```bash
ros2 pkg list | grep ros_gz

command -v gz
```

**期待する結果**（2つのコマンドの表示をまとめた）:

```text
$ ros2 pkg list | grep ros_gz
ros_gz
ros_gz_bridge
ros_gz_image
ros_gz_interfaces
ros_gz_sim
ros_gz_sim_demos
$ command -v gz
/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz
```

`ros2 pkg list` は、読み込んでいる ROS 2 のパッケージの名前を一覧にする。`grep ros_gz` で、名前に `ros_gz` を含む行だけを取り出した。`ros_gz_sim` と `ros_gz_bridge` が出れば、フェーズ1-2から使うパッケージがそろっている。`command -v gz` の場所が `/opt/ros/jazzy/opt` の下なら、3-1節の vendor パッケージの Gazebo を使っている。`ros_gz_sim`・`ros_gz_bridge` が出ない場合や、`command -v gz` の場所が `/opt/ros/jazzy/opt` の下でない場合は、`ros-jazzy-ros-gz` が入っていないか、ROS 2 が読み込まれていない。3-2節の `sudo apt install ros-jazzy-ros-gz` で導入し、新しいターミナルで確かめ直す。

Gazebo の画面（ウィンドウ）は、ここでは開かない。WSL2 で ROS 2 や Gazebo のウィンドウが表示されるかは、[フェーズ1-1](phase1_1_urdf.md)（RViz2）と [フェーズ1-2](phase1_2_gazebo.md)（Gazebo）で、台車を表示するときに確かめる。

## 4. 各フェーズで足すパッケージ

ROS 2 本体（`ros-jazzy-desktop`）と `ros-jazzy-ros-gz` のほかに、次のパッケージを使う。どれも、使うフェーズの4-1節で、入っているかを確かめてから導入する手順にしているので、ここで入れておく必要はない。

| フェーズ | パッケージ（apt の名前） | 何に使うか |
|---|---|---|
| [1-1](phase1_1_urdf.md) | `ros-jazzy-xacro`・`ros-jazzy-joint-state-publisher-gui`（どちらも `ros-jazzy-desktop` には含まれない。`ros-jazzy-xacro` は、3節の `ros-jazzy-ros-gz` を先に入れていれば、一緒に入っている。GUI でない `joint_state_publisher` も、GUI 版と一緒に入る） | 台車の模型の展開と、関節を手で動かす画面 |
| [3-2](phase3_2_ros2_control.md)（任意） | `ros-jazzy-gz-ros2-control`・`ros-jazzy-ros2-controllers` | ros2_control の標準のコントローラで台車を動かす |
| [5](phase5_slam.md) | `ros-jazzy-slam-toolbox`・`ros-jazzy-nav2-map-server`・`ros-jazzy-teleop-twist-keyboard`（3つめは `ros-jazzy-desktop` に含まれる） | 地図を作り、保存する。キーボードで台車を動かす（任意） |
| [6-1](phase6_1_nav2_setup.md) | `ros-jazzy-navigation2` | 目的地までの経路を計画し、たどる（Nav2） |

回線が使えない時間に進めたいなどの理由で、先にまとめて入れておく場合は、次のコマンドを使う（フェーズ3-2を読まない場合は、`ros-jazzy-gz-ros2-control` と `ros-jazzy-ros2-controllers` を除いてよい）。

```bash
sudo apt install ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-teleop-twist-keyboard ros-jazzy-navigation2
```

**期待する結果**: 3-2節の `ros-jazzy-ros-gz` の導入と同じく、一覧の後に `Y` で進め、`E:` で始まる行が出ずにプロンプトへ戻れば成功である。すでに入っているパッケージは、`is already the newest version` と表示されて、そのままになる。

## 5. まとめ

- この教材の環境は、WSL2 と Ubuntu 24.04 → ROS 2 Jazzy → Gazebo Harmonic と `ros_gz` → 各フェーズのパッケージ、の順に重ねる。
- ROS 2 本体は、親プロジェクトの環境構築の手順書の手順で入れ、新しいターミナルの `printenv ROS_DISTRO` が `jazzy` を表示することで、毎回読み込まれていることを確かめた。
- ROS 2 Jazzy と組み合わせる Gazebo は Harmonic で、`ros-jazzy-ros-gz` を入れると、vendor パッケージとして一緒に入る。`gz sim --version` が 8 で始まる版を表示し、`ros2 pkg list` に `ros_gz_sim` と `ros_gz_bridge` が出ることを確かめた。

## 6. つまずきやすい点

- **新しいターミナルで `printenv ROS_DISTRO` が何も表示しない・`ros2: command not found` と出る**: ROS 2 が読み込まれていない。`~/.bashrc` に `source /opt/ros/jazzy/setup.bash` の行があるかを確かめる（親プロジェクトの環境構築の手順書の4節）。行を足した後は、新しいターミナルを開くと効く。
- **`gz: command not found` と出る（`ros-jazzy-ros-gz` を入れた後）**: `gz` のコマンドは、ROS 2 を読み込んだターミナルでだけ使える（3-1節）。上の項目と同じく、ROS 2 が読み込まれているかを確かめる。導入の前から開いていたターミナルでは、新しいターミナルを開き直す。
- **`sudo apt install ros-jazzy-ros-gz` が `E: Unable to locate package` で止まる**: ROS 2 のパッケージの取得元が足されていないか、取得元の一覧が古い。親プロジェクトの環境構築の手順書の4節の取得元の追加が終わっているかを確かめ、`sudo apt update` を実行してから、もう一度導入する。
- **`gz sim --version` が 8 以外の版を表示する**: 別の取得元から、ほかの版の Gazebo を入れている。この教材は Gazebo Harmonic（8）で確かめているので、`command -v gz` で、`/opt/ros/jazzy/opt` の下の `gz` を使っているかを確かめる。`/opt/ros/jazzy/opt` の下でなければ、`ros-jazzy-ros-gz` が入っていないか、ROS 2 が読み込まれていない。3-2節で導入し、新しいターミナルで確かめ直す。Gazebo の配布元から `gz-harmonic` も入れている PC でも、ROS 2 を読み込んだターミナルでは、`setup.bash` が vendor パッケージの `gz` の場所をコマンドの探し先の前に足すので、`/opt/ros/jazzy/opt` の下の `gz` が先に使われる。
- **ワークスペースを `/mnt/c` などの Windows 側のドライブの下に作る**: Windows と Linux のファイルシステムをまたぐので、ビルドが大幅に遅くなる。この教材のワークスペースは、ホームの下の `~/ros2_ws` に作る（親プロジェクトの環境構築の手順書の6節）。

## 次へ

[フェーズ1-1](phase1_1_urdf.md) で、URDF で台車の形と関節を書き、RViz2 で見る。まだ読んでいなければ、先に [フェーズ0](phase0_overview.md)（アッカーマン式の台車と、自律の移動の全体の構成）を読む。

## 出典

- [Installation: Ubuntu (deb packages)（ROS 2 Jazzy の公式の文書）](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html): ROS 2 Jazzy の導入の手順。親プロジェクトの環境構築の手順書の4節は、これに沿っている。
- [Installing Gazebo with ROS（Gazebo Harmonic の公式の文書）](https://gazebosim.org/docs/harmonic/ros_installation/): ROS 2 の版ごとに組み合わせる Gazebo の版と、`ros-jazzy-ros-gz` での導入。
- [Gazebo vendor packages（Gazebo Harmonic の公式の文書）](https://gazebosim.org/docs/harmonic/ros2_gz_vendor_pkgs/): vendor パッケージの仕組みと、`setup.bash` を読み込むと `gz` のコマンドが使えること。
- 親プロジェクトの [環境構築の手順書](https://github.com/SanghunIm1991/ros2MinimalPhysicalAi/blob/main/docs/setup_wsl2_ros2.md): WSL2・Ubuntu 24.04・ROS 2 Jazzy の導入の詳しい手順。
