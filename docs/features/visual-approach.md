# 识别夹具与接近目标

给夹具贴上已知尺寸的 AprilTag，相机测量的是夹具上的标记。工件轮廓变化时，可以继续使用夹具作为定位基准。标记到实际抓取点的偏移、夹紧确认与机床握手仍需在上下料工艺中定义。

| 环节 | 现有实现 |
| --- | --- |
| 读取图像并发布检测 | [AprilTag 节点](../../ros/src/robotending/robotending/vision/apriltag_node.py) 向 `/rebotarm/apriltag/detections` 发布观测 |
| 估计目标并计算接近步长 | [视觉模块](../../src/robotending_core/robotending_core/vision) 与 [接近算法](../../src/robotending_core/robotending_core/approach) |
| 连续对中、接近、绕行与恢复 | [ROS 跟踪节点](../../ros/src/robotending/robotending/approach/tag_tracking.py) |
| 单次测量、按规划接近、停稳复测 | [单次接近](../../ros/src/robotending/robotending/approach/snapshot_approach.py) 与操作台的复测流程 |

[真机参数](../../ros/src/robotending/robotending/approach/real-tag-params.yaml) 保存 Tag 尺寸、相机方向、焦距和速度等。原站点设置为 40 mm 黑框、100 mm 停距，使用其他夹具时按实际尺寸配置。真机控制台可选择“停稳后复测并自动微调”。[操作台入口](operator.md)
