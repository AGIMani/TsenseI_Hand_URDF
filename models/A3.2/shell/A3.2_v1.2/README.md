# A3.2 v1.2 空心基准版

用于渲染、姿态检查和运动学集成。每只手的 URDF 和 MJCF 各使用 24 个物理碰撞凸包，手掌和五根手指各使用 4 个。MJCF 的碰撞凸包位于组 4，外观和显示层单独保留。

| 手侧 | URDF | URDF 标注 | MJCF | MJCF 标注 |
| --- | --- | --- | --- | --- |
| 左手 | [模型](urdf/left/urdf/hand.urdf) | [21 点标注](urdf/retarget/left.yaml) | [模型](mjcf/left/hand.xml) | [21 点标注](mjcf/retarget/left.yaml) |
| 右手 | [模型](urdf/right/urdf/hand.urdf) | [21 点标注](urdf/retarget/right.yaml) | [模型](mjcf/right/hand.xml) | [21 点标注](mjcf/retarget/right.yaml) |

`palm_link` 原点在腕法兰安装面中心。加载模型时保留网格相对路径，按同侧和格式选择配套标注。[关节与控制索引](control-order.json) · [模型总览](../../README.md)
