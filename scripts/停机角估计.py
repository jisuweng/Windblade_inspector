#!/usr/bin/env python3
"""停机角流水线兼容入口。

核心实现已经拆为普通模块；本文件暂时保留原来的单进程启动方式，供现有
批量仿真配置使用。新节点验证完成后，bringup 应分别启动两个独立节点。
"""

import rospy

from blade_rest_angle_estimator import BladeRestAngleEstimator
from fermat_hub_optimizer import FermatHubOptimizer


__all__ = ["FermatHubOptimizer", "BladeRestAngleEstimator"]


class BladeInspectionPipelineNotImport:
    """兼容原入口：在同一个ROS进程内组合两个普通模块。"""

    def __init__(self):
        self.hub_optimizer = FermatHubOptimizer()
        self.rest_angle_estimator = BladeRestAngleEstimator()
        rospy.loginfo(
            "blade_inspection_pipeline ready: "
            "climb-stop coarse geometry -> Fermat hub refinement "
            "-> rest angle estimator"
        )


def main():
    rospy.init_node("blade_inspection_pipeline")
    try:
        BladeInspectionPipelineNotImport()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    main()
