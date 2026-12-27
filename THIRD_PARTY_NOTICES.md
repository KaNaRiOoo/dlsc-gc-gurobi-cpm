# 上游来源与第三方许可

以下提交用于核对本仓库的源码来源。各组件保留各自的版权和许可证。此文件不为整个仓库重新授权。

## 规划器和 ROS 消息

- [dlsc_gc_planner](https://github.com/qwerty35/dlsc_gc_planner/tree/87663878ebd8629c9111fe0eb41cc6a1fca9a512)：Copyright (c) 2021 Jungwon Park。上游规划器采用 [MIT 许可证](dlsc_gc_gurobi/dlsc_gc_planner/LICENSE)。复制或分发该软件或其实质性部分时，请保留完整的版权和许可声明。
- [dlsc_gc_msgs](https://github.com/qwerty35/dlsc_gc_msgs/tree/1ed33566d7af567c7c7f1e4cf4c4e6921f0c38ee)：本仓库使用其消息及服务定义，构建文件中的包名由 `dynamic_msgs` 调整为 `dlsc_gc_msgs`。上游 [package.xml](https://github.com/qwerty35/dlsc_gc_msgs/blob/1ed33566d7af567c7c7f1e4cf4c4e6921f0c38ee/package.xml) 的许可字段是 `TODO`。规划器的 MIT 声明不能作为该独立消息包的再发布许可。

## 随规划器提供的组件

| 组件 | 声明与许可 |
| --- | --- |
| [openGJK](dlsc_gc_gurobi/dlsc_gc_planner/src/openGJK/openGJK.cpp) | Copyright (C) Mattia Montanari 2018 - 2019，[GPL-3.0-or-later](LICENSES/GPL-3.0-or-later.txt) |
| [RapidJSON](dlsc_gc_gurobi/dlsc_gc_planner/include/rapidjson) | THL A29 Limited 与 Milo Yip，[MIT 和相关第三方条款](LICENSES/RapidJSON.txt) |
| [convhull_3d](dlsc_gc_gurobi/dlsc_gc_planner/include/convhull_3d) | Leo McCormack，[MIT](dlsc_gc_gurobi/dlsc_gc_planner/include/convhull_3d/LICENSE)。测试模型及素材另见各文件声明 |
| [grid-pathfinding](dlsc_gc_gurobi/dlsc_gc_planner/third_party/grid-pathfinding) | Keisuke Okumura，[MIT](dlsc_gc_gurobi/dlsc_gc_planner/third_party/grid-pathfinding/LICENCE.txt) |
| GoogleTest | [BSD 条款](dlsc_gc_gurobi/dlsc_gc_planner/third_party/grid-pathfinding/third_party/googletest/LICENSE)，另见 [Google Mock 生成器许可](dlsc_gc_gurobi/dlsc_gc_planner/third_party/grid-pathfinding/third_party/googletest/googlemock/scripts/generator/LICENSE) |

上游另致谢 [Kei18/mapf-IR](https://github.com/Kei18/mapf-IR) 的 PIBT 实现。请保留各源码文件中的原有声明。

## Gurobi 与组合程序

[Gurobi](https://www.gurobi.com/product/pricing-and-licensing/) 由用户另行安装并取得许可。本仓库不提供求解器授权。请勿提交许可证文件、密钥或求解器二进制文件。

[构建配置](dlsc_gc_gurobi/dlsc_gc_planner/CMakeLists.txt) 将 openGJK 编译进 `multi_sync_simulator_node`，并将同一个目标链接到 Gurobi。分发组合程序前需核对 GPL 的适用范围、对应源码义务以及 Gurobi 许可条款。本声明不提供链接例外。
