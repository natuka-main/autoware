# Rule Based Planning コード読解ガイド

## 対象と読み方

このガイドは、ローカルソースの `planning_simulator.launch.xml` から起動する `planning_setting=rule_based`、`planning_module_preset=default` の構成を対象とする。実行中のROSグラフを取得したものではない。コンテナ内のインストール済みファイルとソースのバージョンが異なる場合は、実行時の構成も異なり得る。

最初にノード間の入出力を理解し、その後、ノード内のプラグインを読む。launchの読み込み関係と、実行中のトピック接続は別の図として扱う。

## 1. launchと設定の読み込み関係

```text
planning_simulator.launch.xml
  └─ autoware.launch.xml
       └─ component_planning.launch.xml
            └─ planning.launch.xml
                 ├─ default_preset.yaml
                 ├─ mission_planning.launch.xml
                 ├─ scenario_planning.launch.xml（rule_basedの場合）
                 │    ├─ scenario_selector.launch.xml
                 │    ├─ lane_driving.launch.xml
                 │    │    ├─ behavior_planning.launch.xml
                 │    │    └─ motion_planning.launch.xml
                 │    ├─ parking.launch.xml
                 │    └─ velocity_smootherなど
                 └─ planning_validatorなどの共通処理
```

| ファイル | 確認する内容 |
|---|---|
| [planning_simulator.launch.xml](../src/launcher/autoware_launch/autoware_launch/launch/planning_simulator.launch.xml) | 起動引数、シミュレーション用機能、Autoware本体への引数受け渡し |
| [autoware.launch.xml](../src/launcher/autoware_launch/autoware_launch/launch/autoware.launch.xml) | `planning_setting`、`planning_module_preset` をプランニングへ渡す部分 |
| [component_planning.launch.xml](../src/launcher/autoware_launch/autoware_launch/launch/components/component_planning.launch.xml) | `planning.launch.xml` の読み込み |
| [planning.launch.xml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_launch/launch/planning.launch.xml) | Rule BasedとDiffusionの分岐、各パラメータファイルのパス、検証処理 |
| [default_preset.yaml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_config/config/preset/default_preset.yaml) | 各モジュールの有効・無効、プランナー方式の選択 |

`default_preset.yaml` は全ノードの起動一覧ではない。例えば `scenario_selector` はプリセットに項目がなくても、Rule Based側のlaunchから読み込まれる。

`$(find-pkg-share ...)` が参照するのは、ROS環境が選択したパッケージのshareディレクトリである。ソースの変更が、そのまま実行に反映されるとは限らない。

## 2. 上流から下流への接続図

実線は主なデータの流れ、点線は制限・シナリオ・補助情報。ノードの名前空間と、一部の共通入力・仲介ノードは省略している。矢印は起動順序を意味しない。

```mermaid
flowchart TD
    GOAL["ゴール・経由点の要求"] --> MP["mission_planner<br/>車線ルートの生成"]
    MAP["Lanelet2地図"] --> MP
    MP -->|"route"| BP["behavior_path_planner<br/>経路・走行可能領域の生成"]
    BP -->|"PathWithLaneId"| BV["behavior_velocity_planner<br/>交通ルールに基づく速度計画"]
    BV -->|"Path"| EB["elastic_band_smoother<br/>経路の平滑化"]
    EB -->|"Path"| PO["path_optimizer<br/>経路の最適化"]
    PO -->|"Trajectory"| MV["motion_velocity_planner<br/>障害物・境界に応じた速度計画"]

    MAP -.-> CG["costmap_generator<br/>駐車用の占有格子生成"]
    OBS["認識物体・点群"] -.-> CG
    CG -->|"OccupancyGrid"| FP["freespace_planner<br/>駐車軌跡の生成"]
    MP -.-> FP

    MV -->|"車線走行軌跡"| SS["scenario_selector<br/>車線走行／駐車を選択"]
    FP -->|"駐車軌跡"| SS
    FP -.->|"駐車完了"| SS
    SS -.->|"scenario"| BP
    SS -.->|"scenario"| CG
    SS -.->|"scenario"| FP

    API["外部からの速度上限"] -.-> VL["external_velocity_limit_selector"]
    MV -.->|"速度制限・解除要求"| VL
    SS --> VS["velocity_smoother<br/>JerkFilteredによる速度平滑化"]
    VL -.->|"max_velocity"| VS
    VS --> PV["planning_validator<br/>軌跡検証"]
    PV -->|"/planning/trajectory"| CTRL["制御系"]

    STATE["自己位置・速度・加速度"] -.-> BP
    STATE -.-> PO
    STATE -.-> MV
    STATE -.-> VS
    STATE -.-> PV
    OBS -.-> BP
    OBS -.-> BV
    OBS -.-> MV
    OBS -.-> PV
    SIGNAL["信号情報"] -.-> BV
```

ルート要求の周辺には `route_selector`、手動車線変更のハンドラーなどもある。駐車経路は車線走行用の処理列を通らず、`scenario_selector` で合流する。

### 主な中間トピック

| 送信側 → 受信側 | トピック |
|---|---|
| behavior_path_planner → behavior_velocity_planner | `/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id` |
| behavior_velocity_planner → elastic_band_smoother | `/planning/scenario_planning/lane_driving/behavior_planning/path` |
| elastic_band_smoother → path_optimizer | `/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path` |
| path_optimizer → motion_velocity_planner | `/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory` |
| motion_velocity_planner → scenario_selector | `/planning/scenario_planning/lane_driving/trajectory` |
| freespace_planner → scenario_selector | `/planning/scenario_planning/parking/trajectory` |
| scenario_selector → velocity_smoother | `/planning/scenario_planning/scenario_selector/trajectory` |
| velocity_smoother → planning_validator | `/planning/scenario_planning/velocity_smoother/trajectory` |
| planning_validator → 制御系 | `/planning/trajectory` |

接続を追う際は、次のlaunchの `remap` と `push-ros-namespace` を組み合わせて読む。

- [behavior_planning.launch.xml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_launch/launch/scenario_planning/lane_driving/behavior_planning/behavior_planning.launch.xml)
- [motion_planning.launch.xml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_launch/launch/scenario_planning/lane_driving/motion_planning/motion_planning.launch.xml)
- [scenario_planning.launch.xml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_launch/launch/scenario_planning/scenario_planning.launch.xml)
- [parking.launch.xml](../src/launcher/autoware_launch/autoware_universe_launch/autoware_planning_launch/launch/scenario_planning/parking.launch.xml)

## 3. ノードとプラグインの区別

以下の機能は、それぞれ独立したROSノードではなく、親ノードがロードするプラグインである。各項目をトピックで直列につなぐ構造ではない。

| 親ノード | defaultプリセットで有効な機能 |
|---|---|
| behavior_path_planner | 静的障害物回避、車線変更による回避、左右の車線変更、発進、ゴール進入、横方向シフト、双方向通行 |
| behavior_velocity_planner | 横断歩道、歩道、信号、交差点、巻き込み確認、検知領域、仮想信号、停止禁止領域、停止線 |
| motion_velocity_planner | 障害物停止・減速・追従、移動障害物停止、車線外干渉、障害物速度制限、飛び出し、境界逸脱防止、道路利用者停止 |
| planning_validator | 遅延検証、軌跡の妥当性検証、交差点衝突検証、後方衝突検証 |

`motion_velocity_planner` の [planner_manager.cpp](../src/core/autoware_core/planning/motion_velocity_planner/autoware_motion_velocity_planner/src/planner_manager.cpp) にある `plan_velocities()` は、ロードした各プラグインの `plan()` を呼んで結果を集める。結果がどう軌跡へ反映されるかは、ノード側の `generate_trajectory()` と合わせて読む。

このほか、プリセットでは `elastic_band`、`path_optimizer`、速度平滑化の `JerkFiltered`、駐車機能、残距離・時間計算が選択されている。

## 4. コードを読むおすすめ順序

主経路の理解を優先し、個別の判断ロジックと数理最適化は後から読む。

| 順番 | コード入口 | 学習する内容 |
|---|---|---|
| 1 | 前述のlaunch一式 | 引数、名前空間、トピックのリマップ、条件分岐 |
| 2 | [scenario_selector/src/node.cpp](../src/universe/autoware_universe/planning/autoware_scenario_selector/src/node.cpp) | `onTimer()` → `updateData()` → `isDataReady()` → `updateCurrentScenario()`。軌跡出力は受信コールバック側で行う点も確認 |
| 3 | [behavior_path_planner_node.cpp](../src/universe/autoware_universe/planning/behavior_path_planner/autoware_behavior_path_planner/src/behavior_path_planner_node.cpp) | `run()` を起点に、地図・ルート・認識から経路を作る枠組みを読む |
| 4 | [behavior_velocity_planner/src/experimental/node.cpp](../src/core/autoware_core/planning/behavior_velocity_planner/autoware_behavior_velocity_planner/src/experimental/node.cpp) | `onTrigger()` → `generatePath()` → `planPathVelocity()`。経路に停止・速度制約を付ける流れ |
| 5 | [motion_velocity_planner/src/node.cpp](../src/core/autoware_core/planning/motion_velocity_planner/autoware_motion_velocity_planner/src/node.cpp) | `on_trajectory()` → `generate_trajectory()`。プラグインの結果を出力へ反映する流れ |
| 6 | [velocity_smoother/src/node.cpp](../src/core/autoware_core/planning/autoware_velocity_smoother/src/node.cpp) | `onCurrentTrajectory()`。速度上限、加速度、ジャーク、停止点の扱い |
| 7 | [planning_validator/src/node.cpp](../src/universe/autoware_universe/planning/planning_validator/autoware_planning_validator/src/node.cpp) | `onTrajectory()` と `publishTrajectory()`。検証結果と出力の関係 |
| 8 | [elastic_band_smoother.cpp](../src/universe/autoware_universe/planning/autoware_path_smoother/src/elastic_band_smoother.cpp) → [path_optimizer/src/node.cpp](../src/universe/autoware_universe/planning/autoware_path_optimizer/src/node.cpp) | `onPath()`。形状変更、再計画条件、停止点、走行可能領域を確認してから最適化の内部へ進む |
| 9 | [mission_planner_universe](../src/universe/autoware_universe/planning/autoware_mission_planner_universe) | ゴールから車線ルートを作る仕組みと、ルート要求のインターフェース |
| 10 | [costmap_generator](../src/universe/autoware_universe/planning/autoware_costmap_generator) → [freespace_planner](../src/universe/autoware_universe/planning/autoware_freespace_planner) | 自由空間の駐車計画、シナリオによる動作切り替え |

現在のlaunchは `experimental::BehaviorVelocityPlannerNode` を使う。同じパッケージにある通常版 `src/node.cpp` と混同しない。

### 個別プラグインの読解順

1. 交通ルール：停止線 → 信号 → 検知領域 → 横断歩道 → 歩道 → 停止禁止領域 → 仮想信号 → 巻き込み確認 → 交差点。
2. 障害物・境界：障害物停止 → 減速 → 追従 → 移動障害物停止 → 飛び出し → 障害物速度制限 → 車線外干渉 → 境界逸脱防止 → 道路利用者停止。
3. 行動経路：横方向シフト → 発進 → ゴール進入 → 左右車線変更 → 車線変更による回避 → 静的障害物回避 → 双方向通行。
4. 検証：遅延 → 軌跡の妥当性 → 交差点衝突 → 後方衝突。

実装ディレクトリ：

- [行動経路計画](../src/universe/autoware_universe/planning/behavior_path_planner)
- 交通ルールの速度計画：[Core](../src/core/autoware_core/planning/behavior_velocity_planner) ／ [Universe](../src/universe/autoware_universe/planning/behavior_velocity_planner)
- 障害物・境界の速度計画：[Core](../src/core/autoware_core/planning/motion_velocity_planner) ／ [Universe](../src/universe/autoware_universe/planning/motion_velocity_planner)
- [軌跡検証](../src/universe/autoware_universe/planning/planning_validator)

各機能は「launchのプラグイン名 → 親ノードの呼び出し → 個別モジュールの判定 → 結果の反映 → `.param.yaml`」の順に読む。`true` はロードを有効にする設定であり、常時介入する意味ではない。

## 5. 補助機能と無効な機能

| 補助機能 | 役割 |
|---|---|
| external_velocity_limit_selector | 外部・内部からの速度上限要求を選択し、velocity_smootherへ渡す |
| hazard_lights_selector | プランニング側とシステム側のハザード要求を選択 |
| remaining_distance_time_calculator | 地図・ルート・自己位置・シナリオから残距離と残時間を計算 |
| planning_evaluator | 軌跡などを評価。軌跡生成の主経路とは別系統 |

defaultプリセットでは、動的障害物の経路回避、Sampling Planner、外部要求による左右車線変更、方向転換、ラウンドアバウト、私有地からの合流、occlusion_spot、speed_bump、no_drivable_lane、surround_obstacle_checkerは無効。主経路を理解した後、必要に応じて読む。

## 6. scenario_selectorの読解メモ

### 受信軌跡の保持と出力

`lane_driving_trajectory_` は、車線走行側から最後に受信した軌跡の共有ポインタ。`parking_trajectory_` は駐車側の軌跡を保持する。

`onLaneDrivingTrajectory()` は、常に受信軌跡を保存し、車線走行が選択されている場合だけ `publishTrajectory(msg)` を呼ぶ。駐車側も対応する受信コールバックで同様に処理する。

保持した軌跡は、`updateCurrentScenario()` で終端付近にいるかを判定する際にも使う。タイマーはシナリオを更新・通知し、軌跡の転送は受信コールバックで行う。

### OdometryのPollingとAll policy

`onTimer()` の先頭で `updateData()` が呼ばれ、`sub_odom_->take_data()` で取得した複数のメッセージを `onOdom()` へ渡す。`onOdom()` は速度履歴を保持し、停止判定に使う。

`All` の意味は、取得時にキューから取り出せるメッセージをすべて配列で返すこと。購読のQoS深さは100であり、送信された全件を無条件に保証するものではない。

通常のサブスクライバでも、受信ごとに速度履歴を蓄積すれば同等の処理を実装できる。Pollingが機能的に必須という意味ではない。最新値だけを保持する方式では、タイマー間の途中の速度サンプルが失われる点に注意する。

実装は [polling_subscriber.hpp](../src/core/autoware_utils/autoware_utils_rclcpp/include/autoware_utils_rclcpp/polling_subscriber.hpp) の `All<MessageT>::take_data()`。`InterProcessPollingSubscriber` はpolicyを継承するため、変数の型と継承元をたどる。

### データ存在確認と鮮度確認

`if (!current_pose_)` はポインタが空かどうかの確認。座標がゼロかどうかの判定ではない。一度有効なデータを保持すると、明示的にクリアしない限り、通信が途絶えてもこの条件では検出できない。

### current_scenarioとactivating_scenarios

`current_scenario` は現在選択したシナリオ。駐車時は `activating_scenarios` に `PARKING` を追加して通知する。この処理がノードのプロセスを新規起動するわけではない。

### Trajectoryは時間パラメータ化済みとは限らない

[TrajectoryPoint.msg](../src/core/autoware_msgs/autoware_planning_msgs/msg/TrajectoryPoint.msg) には、位置・姿勢、速度、加速度、`time_from_start` などがある。ただし時間フィールドが有効な値で埋まっているかは生成元次第。AutowareのPathにも速度が含まれるため、「Pathは位置だけ、Trajectoryは時刻付き」という区別だけでは読めない。

## 7. コードの探し方

プロジェクトのルートから、対象を絞って検索する。`src` 内の外部リポジトリがignore対象でも検索するため、必要に応じて `--no-ignore` を付ける。

```bash
# メンバ変数の宣言と使用箇所
rg -n --no-ignore 'lane_driving_trajectory_|sub_odom_' \
  src/universe/autoware_universe/planning/autoware_scenario_selector

# メソッドの定義と継承関係
rg -n --no-ignore \
  'class InterProcessPollingSubscriber|All<MessageT>::take_data' \
  src/core/autoware_utils

# 境界逸脱の表示文字列から実装を特定
rg -n --no-ignore 'boundary_departure_critical' \
  src/universe/autoware_universe/planning/motion_velocity_planner
```

VS Codeの「定義へ移動」も使う。テンプレートや継承で候補が複数出る場合は、変数の型 → テンプレート引数 → 継承元 → 実装の順に追う。

`boundary_departure_critical` は [boundary_departure_prevention_module.cpp](../src/universe/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_boundary_departure_prevention_module/src/boundary_departure_prevention_module.cpp) に現れる。表示生成箇所と `plan()`、速度制約を作る処理を合わせて読む。

## 8. 読解時のチェック項目

各ノード・プラグインについて次をメモすると、全体を比較しやすい。

1. 入力トピックとメッセージ型。
2. 実行のきっかけ：タイマー、トピック、サービス。
3. 入力が欠けた場合、古い場合の扱い。
4. 状態として保持する変数。
5. 主な判定条件と、それを調整するパラメータ。
6. 出力で何を変更するか：経路形状、速度、停止点、シナリオ。
7. 停止理由、診断、RVizマーカーの出力箇所。

このガイドの作成ではROSノードを起動せず、外部通信・実機操作も行っていない。
