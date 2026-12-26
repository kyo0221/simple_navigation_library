# simple_navigation_library

ROS 非依存のナビゲーションアルゴリズムライブラリです。

## モジュール

- A*
- Dijkstra
- DWA
- Pure Pursuit
- Costmap / Collision Checker
- Path / Kinematics / Kinematic Limits

## ビルド

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## テスト

```bash
ctest --test-dir build --output-on-failure
```

## ROS 2

ROS 2 ノード、メッセージ変換、TF、パラメータ処理は別リポジトリで管理します。
