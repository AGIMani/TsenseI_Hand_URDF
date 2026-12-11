# A3.2 24149 辨识版

用于动力学仿真和训练。此 MJCF 版本使用 24149 辨识参数与接触配置，目录中的 v1.1 表示腕法兰坐标参考。`palm_link` 原点位于腕法兰安装面中心，两侧标注腕点 0 为 `[0, 0, 0]`。

| 手侧 | MJCF | 21 点标注 |
| --- | --- | --- |
| 左手 | [left_hand.xml](left_hand.xml) | [left.yaml](retarget/left.yaml) |
| 右手 | [right_hand.xml](right_hand.xml) | [right.yaml](retarget/right.yaml) |

每侧 MJCF 有 48 个关节、20 个执行器、14 个闭环连接约束和 40 个传感器。`cad_saved` 提供装配检查姿态。控制程序按所选 MJCF 的执行器名称与 `ctrlrange` 接入。[模型总览](../../README.md)
