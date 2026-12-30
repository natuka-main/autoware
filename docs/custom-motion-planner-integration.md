# 独自モーションプランナーをPlanning Simulatorへ結合する方法

## 1. 調査結果と推奨方式

現在のローカルソースと [bringup.sh](../bringup.sh) を対象に調査した。対象イメージは `ghcr.io/autowarefoundation/autoware:universe-devel-cuda-jazzy-2.1.0`。

最初は、Rule Based構成の **path_optimizerだけを独自ノードに置き換える方式**を推奨する。行動経路計画、交通ルールの速度計画、障害物に応じた速度計画、速度平滑化、軌跡検証を利用したまま、独自の経路最適化を評価できる。

ここでいうモーションプランナーには複数の範囲がある。独自アルゴリズムが何を出力するかで結合位置を選ぶ。

| 方式 | 置き換え／追加する部分 | 適するアルゴリズム | 影響範囲 |
|---|---|---|---|
| A：推奨 | path_optimizerを独自ROSノードへ置換 | 経路最適化、曲率・運動学制約を考慮した軌跡生成 | 小さい。後段の既存処理を利用できる |
| B | motion_velocity_plannerにプラグインを追加 | 独自の停止・減速・追従など | 小さい。既存の速度計画結果と統合される |
| C | 車線走行用のモーション計画列全体を置換 | 経路と速度を同時に生成する時空間計画 | 大きい。置換範囲の機能を独自側で担う |

方式Aでは独自の速度プロファイルが後段で変更される。時刻や速度を厳密に最適化する研究では、最終出力との差も計測し、方式Cの必要性を判断する。

本書の追加ファイル名・パッケージ名・変更例は実装案であり、まだ作成・適用していない。既存コードの修正、コンテナ操作、ビルド、依存導入、外部通信、ROS起動、実機操作は行っていない。

## 2. 既存の接続と結合位置

```mermaid
flowchart TD
    BP["behavior_path_planner"] --> BV["behavior_velocity_planner"]
    BV -->|"Path"| EB["elastic_band_smoother"]
    EB -->|"Path"| CUSTOM["独自モーションプランナー<br/>既存path_optimizerを置換"]
    ODOM["Odometry"] -.-> CUSTOM
    CUSTOM -->|"Trajectory"| MV["motion_velocity_planner"]
    MV -->|"車線走行軌跡"| SS["scenario_selector"]
    FP["freespace_planner<br/>既存の駐車計画"] --> SS
    SS --> VS["velocity_smoother"]
    VS --> PV["planning_validator"]
    PV -->|"/planning/trajectory"| CTRL["制御系 → 車両シミュレータ"]
```

接続の根拠は [motion_planning.launch.xml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_launch/launch/scenario_planning/lane_driving/motion_planning/motion_planning.launch.xml)。既存のpath_optimizerはコンポーネントとしてロードされ、以下の入出力がリマップされている。

| 方向 | 型 | 絶対トピック名 |
|---|---|---|
| 入力 | `autoware_planning_msgs/msg/Path` | `/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path` |
| 入力 | `nav_msgs/msg/Odometry` | `/localization/kinematic_state` |
| 出力 | `autoware_planning_msgs/msg/Trajectory` | `/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory` |

出力トピックに `path_optimizer` とあるが、独自ノードもこの名前へ出力すれば後段の接続を維持できる。独自ノード自体の名前を `path_optimizer` にする必要はない。

## 3. 独自ノードの入出力仕様

### 入力Pathの意味

[Path.msg](../src/core/autoware_msgs/autoware_planning_msgs/msg/Path.msg) は、ヘッダー、経路点列、左右の走行可能領域境界を持つ。[PathPoint.msg](../src/core/autoware_msgs/autoware_planning_msgs/msg/PathPoint.msg) には位置・姿勢だけでなく、速度なども含まれる。

上流が付けた停止点・速度制約を読み取り、経路形状を変更した後の点列へ適切に対応付ける。全点へ一定速度を設定すると、信号や停止線の指示を失う可能性がある。

`left_bound` と `right_bound` は自車中心だけでなく車体寸法を考慮した境界チェックに使う。方式Aの入力Path自体には、認識物体一覧は含まれない。独自アルゴリズムが障害物を直接考慮する場合は、別途認識トピックの購読と鮮度管理が必要になる。

### 出力Trajectoryの意味

[Trajectory.msg](../src/core/autoware_msgs/autoware_planning_msgs/msg/Trajectory.msg) と [TrajectoryPoint.msg](../src/core/autoware_msgs/autoware_planning_msgs/msg/TrajectoryPoint.msg) が契約となる。

- `header.frame_id`：入力と整合した座標系。通常は `map`。
- `header.stamp`：入力由来の時刻と処理時刻を区別し、既存ノードの方針と整合させる。古い入力に現在時刻を付け直して鮮度を偽装しない。
- `pose`：有効な姿勢を含む経路点。NaN、Inf、無効なQuaternionを出さない。
- `longitudinal_velocity_mps`：上流の速度上限・停止点を反映する。
- `acceleration_mps2`、ヨーレート、操舵角：実装の責任範囲に応じて整合した値を設定する。
- `time_from_start`：フィールドは存在するが、既存列全体が時間パラメータ化を保証するわけではない。時間最適化を評価する場合は、各段の時刻情報の扱いを調べる。

点列の順序、間隔、長さ、前進・後退の符号、終端停止の扱いも合わせる。単なるPath→Trajectoryのコピーは接続確認には使えても、実用のモーションプランナーとしては不足する。

### 実装とアルゴリズムを分ける

ROSノードは購読、鮮度管理、パラメータ、診断、出力を担当し、アルゴリズム本体はROS通信に依存しない関数・クラスへ分離する。

```text
Path / Odometry受信
  → 必要入力の存在・時刻・有限値を確認
  → 独自アルゴリズムで経路を生成
  → 停止点・速度制約を対応付け
  → 曲率・境界・速度などを検証
  → Trajectoryを出力
```

入力欠損、最適化失敗、タイムアウト時の挙動を定義する。最後の軌跡を無期限に再送することや、入力断時に何も出力しないことだけで安全停止が保証されると考えない。下流のタイムアウト処理と連携した停止方針を試験する。

## 4. 方式Aの実装手順

### 4.1 独立パッケージを作る

推奨配置例：

```text
src/custom/custom_motion_planner/
  package.xml
  CMakeLists.txt
  include/custom_motion_planner/algorithm.hpp
  src/algorithm.cpp
  src/node.cpp
  config/custom_motion_planner.param.yaml
  test/
```

最初は通常の `rclcpp::Node` と実行ファイル `custom_motion_planner_node` でよい。既存がComposable Nodeでも、トピック契約を合わせれば別プロセスのノードで接続できる。必要になってからコンポーネント登録を追加する。

主な依存は `ament_cmake`、`rclcpp`、`autoware_planning_msgs`、`nav_msgs`。車体寸法を扱うなら `autoware_vehicle_info_utils` などを追加し、使用するヘッダーに対応する直接依存を `package.xml` とCMakeに明記する。追加ソルバーの導入は別途、バージョン・ライセンス・配布元などを確認する。

ノードでは、例えば次のプライベートトピック名を使用する。

```text
~/input/path       : Pathを購読
~/input/odometry   : Odometryを購読
~/output/trajectory: Trajectoryを配信
```

ノードパラメータは独自YAMLで管理する。既存path_optimizer専用のパラメータファイルを無条件に流用しない。車体パラメータが必要ならlaunchから `vehicle_param_file` を渡し、ノード側で読み込む。

### 4.2 launchへ独自方式の分岐を追加する

前述の `motion_planning.launch.xml` で、`motion_path_planner_type` が `custom` の場合の分岐を追加する。追加位置は、既存の `path_optimizer`、`path_sampler`、`none` の分岐と同じモーション計画名前空間内とする。

以下は追加するXMLの案。独自ノードとパラメータファイルを作成した後に適用する。

```xml
<group if="$(eval &quot;'$(var motion_path_planner_type)' == 'custom'&quot;)">
  <node pkg="custom_motion_planner"
        exec="custom_motion_planner_node"
        name="custom_motion_planner"
        namespace=""
        output="screen">
    <remap from="~/input/path" to="path_smoother/path"/>
    <remap from="~/input/odometry" to="/localization/kinematic_state"/>
    <remap from="~/output/trajectory" to="path_optimizer/trajectory"/>
    <param from="$(find-pkg-share custom_motion_planner)/config/custom_motion_planner.param.yaml"/>
  </node>
</group>
```

`custom` は既存の選択肢ではないため、プリセットを書き換えるだけでは独自ノードは起動しない。必ず上記のような分岐を実装する。

launchパッケージから独自パッケージを必須で参照する構成なら、`autoware_planning_launch/package.xml` の実行時依存も更新する。

### 4.3 専用プリセットを追加する

[default_preset.yaml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_config/config/preset/default_preset.yaml) を基に、同じディレクトリへ `custom_motion_preset.yaml` を追加する。最初は選択方式だけ変える。

```yaml
# 完全なプリセットのうち、変更する部分のみ抜粋
- arg:
    name: motion_path_planner_type
    default: custom
```

既存と同じ `launch:` 配下の構造を維持し、他のモジュール設定も残す。`motion_path_smoother_type=elastic_band` は初期段階では維持する。独自アルゴリズムが平滑化前のPathを必要とする場合だけ、後で `none` と比較する。

`motion_path_planner_type=custom` により既存path_optimizerの分岐は選ばれなくなる。独自と既存が同じ出力トピックへ同時配信しない構成にする。

## 5. コンテナ内ビルドとbringup.shへの反映

### 現状の注意点

`bringup.sh` はプロジェクトをコンテナ内の `/home/aw/autoware` にマウントしている。一方、先頭ペインは `/opt/autoware/setup.bash` のみを読み込み、追加ペインはワークスペースの `install/setup.bash` も読む。

そのため、新しいパッケージやlaunchをビルドしても、先頭ペインの起動では反映されない可能性がある。ソースの編集、ビルド、インストール先の読み込みは別の工程である。

### ビルド例

以下は、上記のパッケージとlaunch変更を実装した後、開発コンテナ内で行う例。既存の `install` と混ぜないよう、専用のビルド・インストール先を使用する。

```bash
cd /home/aw/autoware
source /opt/autoware/setup.bash

colcon --log-base log_custom build \
  --build-base build_custom \
  --install-base install_custom \
  --symlink-install \
  --packages-select \
    custom_motion_planner \
    autoware_planning_launch \
    autoware_planning_config

source /home/aw/autoware/install_custom/setup.bash
```

この例は依存パッケージがイメージに揃っていることを前提とする。独自の依存パッケージもソースから作る場合は対象へ追加する。既存パッケージの上書き確認を要求された場合は、対象3パッケージと依存関係を確認してから必要なオプションを追加する。

ローカルソースとイメージのAPI・ABIが一致するかも確認する。メッセージや共通ライブラリの定義が変わっている場合、launchの上書きだけでは解決せず、依存パッケージの整合した再ビルドが必要になる。ホストの別ROS環境で生成したバイナリを流用しない。

ソルバーや依存が不足しても、調査文書のコマンドは自動ダウンロードしない。パッケージ導入・イメージ取得は別途確認する。

### bringup.shで変更する箇所

実装後、`simulation_command` の内容を次の形に変更する案がある。これは文書上の提案であり、現スクリプトには適用していない。

```bash
source /home/aw/autoware/install_custom/setup.bash && \
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle \
  sensor_model:=sample_sensor_kit \
  planning_setting:=rule_based \
  planning_module_preset:=custom_motion
```

先頭ペインでは既に `/opt/autoware/setup.bash` を読み込む。ここで `&&` を使い、独自オーバーレイの読み込み失敗時に既存構成のまま起動しないようにする。

追加ペインも、既存の `install/setup.bash` の代わりに `install_custom/setup.bash` を読む構成へ揃える。異なるビルドのオーバーレイを不用意に重ねない。

現在のスクリプトはシミュレータのコマンドを入力するだけでEnterを送らない。この動作を保つなら、利用者が内容を確認してからEnterを押す。自動起動へ変更することは、この結合とは別の変更として扱う。

### 読み込み元を確認する

起動前に同じコンテナ内シェルで確認する。

```bash
ros2 pkg prefix custom_motion_planner
ros2 pkg prefix autoware_planning_launch
ros2 pkg prefix autoware_planning_config
```

これらが `install_custom` 配下を参照することを確認する。`autoware_launch` 自体を変更しない方式Aでは、入口がイメージ側でも、入れ子で参照されるプランニングパッケージをオーバーレイへ切り替えられる。

## 6. 方式B：速度計画プラグインとして追加する場合

独自アルゴリズムが停止点・減速区間・速度上限を返すものなら、ROSノードを置き換えず、既存の `motion_velocity_planner` に追加できる。

基底クラスは [PluginModuleInterface](../src/core/autoware_core/planning/motion_velocity_planner/autoware_motion_velocity_planner_common/include/autoware/motion_velocity_planner_common/plugin_module_interface.hpp)。主な実装対象は次のとおり。

```cpp
void init(rclcpp::Node & node, const std::string & module_name);
RequiredSubscriptionInfo getRequiredSubscriptions() const;
void update_parameters(const std::vector<rclcpp::Parameter> & parameters);
VelocityPlanningResult plan(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & raw_trajectory_points,
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & smoothed_trajectory_points,
  const std::shared_ptr<const PlannerData> planner_data);
std::string get_module_name() const;
```

これはインターフェースの抜粋であり、完全なクラス宣言ではない。

実装手順：

1. 同インターフェースを継承したクラスを共有ライブラリとして実装する。
2. `PLUGINLIB_EXPORT_CLASS` と `plugins.xml` で登録する。
3. CMakeで `pluginlib_export_plugin_description_file(autoware_motion_velocity_planner plugins.xml)` を呼ぶ。
4. `motion_planning.launch.xml` が組み立てる `motion_velocity_planner_launch_modules` に独自クラス名を追加し、必要なパラメータファイルも読み込ませる。
5. 専用プリセットに独自の起動フラグを追加し、そのフラグをlaunchの条件へ接続する。
6. プラグイン、launch、設定パッケージをビルドしてオーバーレイへ反映する。

登録方法は [既存ObstacleStopModule](../src/core/autoware_core/planning/motion_velocity_planner/autoware_motion_velocity_obstacle_stop_module) の `CMakeLists.txt` と `plugins.xml` が参考になる。

プラグインは `VelocityPlanningResult` を返し、親ノードが結果を軌跡へ反映する。経路形状全体を自由に差し替えるためのインターフェースではない。既存モジュールと制約が重複した場合の統合結果も評価する。

## 7. 方式C：モーション計画全体を置き換える場合

`lane_driving.launch.xml` で既存 `motion_planning.launch.xml` の読み込みと独自launchを排他的に選ぶ方式が考えられる。

```text
behavior_velocity_planner
  → 独自モーション計画（経路＋速度）
  → /planning/scenario_planning/lane_driving/trajectory
  → scenario_selector → velocity_smoother → planning_validator
```

この場合は元の `motion_velocity_planner` も停止するため、その境界逸脱・障害物停止・速度制限などを引き継げない。独自側で何を担い、後段の検証で何を確認するか明示する。

最初から `/planning/trajectory` へ直接配信することは推奨しない。scenario_selector、速度平滑化、軌跡検証を迂回し、既存出力との競合も生じるためである。

## 8. 検証の進め方

1. **静的確認・単体テスト**：直線、カーブ、停止点、狭い境界などの合成入力でアルゴリズムを確認する。空入力、NaN、Inf、入力断、タイムアウト、最適化失敗も対象とする。
2. **独立した接続試験**：制御に使わない専用トピックへ出力し、型・座標系・停止点・計算時間を確認する。実機や別ROSシステムと接続されない試験環境で実施する。
3. **シミュレーションへの結合**：専用プリセットで既存と排他的に切り替える。駐車への遷移時にも競合しないか確認する。
4. **比較評価**：入力、独自出力、速度計画後、速度平滑化後、検証後の軌跡を比較する。

シミュレーション起動後の読み取り確認例：

```bash
ros2 node list
ros2 topic info -v \
  /planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory
ros2 topic hz \
  /planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory
```

出力トピックのPublisherが独自ノード1つであることを確認する。`ros2 node list` に既存path_optimizerと独自ノードの両方が残っていないかも確認する。これらのROSコマンドは本調査では実行していない。

RVizのTrajectory表示には、方式Aの独自出力トピックを指定する。後段の `/planning/scenario_planning/lane_driving/trajectory`、`/planning/scenario_planning/velocity_smoother/trajectory`、`/planning/trajectory` も別色で表示し、どの段階で形状・速度・停止点が変わったか確認する。速度は表示設定に加え、必要に応じてグラフでも比較する。

車両が停止しても、独自アルゴリズムの計算失敗とは限らない。交通ルール、境界逸脱防止、衝突検証、入力不足、軌跡検証の診断を確認する。原因確認なしに安全機能を無効化しない。

## 9. 既存構成へ戻す方法

`planning_module_preset:=default` で起動すれば、方式Aの独自分岐は選ばれず、既存path_optimizerを選択できる。イメージ本来のlaunch構成まで戻す場合は、新しいシェルで `/opt/autoware/setup.bash` のみを読み、独自オーバーレイを読み込まない。

ソース・ビルド成果物の削除やGit履歴の変更は不要。まず引数と読み込むオーバーレイで切り替える。

## 10. 実装前に決める事項

- 独自アルゴリズムが担当する範囲：経路形状、速度、時間パラメータ化のどこまでか。
- 使用する入力と、その更新周期・タイムアウト。
- 車両モデルと、曲率・速度・加速度・ジャークなどの制約。
- 入力の停止点や速度上限を出力へ対応付ける方法。
- 計算失敗時・入力欠損時の動作。
- 比較指標：計算時間、追従誤差、境界余裕、停止位置、快適性など。

コード読解の順序と全体構成は [Rule Based Planning コード読解ガイド](rule-based-planning-code-guide.md) を参照。
