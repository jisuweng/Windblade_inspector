#!/usr/bin/env python3
"""Extract a skeleton from a depth mask aligned with the RGB image.

Finite depth pixels are foreground.  The mask is already in RGB pixel
coordinates, so it is used both to select the corresponding RGB region and
as the binary input of skeletonization.  RGB intensity is not re-segmented.
"""

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image


def build_valid_depth_mask(depth):
    """Return a mono8 mask: finite depth=255, NaN/Inf=0."""
    if depth.ndim != 2:
        raise ValueError("depth image must be a two-dimensional array")
    return np.where(np.isfinite(depth), 255, 0).astype(np.uint8)


def _odd_kernel_size(value):
    value = max(0, int(value))
    if value == 0:
        return 0
    return value if value % 2 == 1 else value + 1


def filter_depth_mask(mask, close_kernel=5, open_kernel=0, min_area=20):
    """Connect nearby samples, suppress noise, and remove small components."""
    if mask.ndim != 2:
        raise ValueError("mask must be a two-dimensional array")
    filtered = np.where(mask != 0, 255, 0).astype(np.uint8)

    close_kernel = _odd_kernel_size(close_kernel)
    if close_kernel:
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (close_kernel, close_kernel)
        )
        filtered = cv2.morphologyEx(filtered, cv2.MORPH_CLOSE, kernel)

    open_kernel = _odd_kernel_size(open_kernel)
    if open_kernel:
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (open_kernel, open_kernel)
        )
        filtered = cv2.morphologyEx(filtered, cv2.MORPH_OPEN, kernel)

    min_area = max(0, int(min_area))
    if min_area > 1 and np.any(filtered):
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            filtered, connectivity=8
        )
        keep = np.zeros(count, dtype=bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_area
        filtered = np.where(keep[labels], 255, 0).astype(np.uint8)
    return filtered


def skeletonize_mask(mask):
    """Compute a morphological skeleton without requiring opencv-contrib."""
    work = np.where(mask != 0, 255, 0).astype(np.uint8)
    skeleton = np.zeros_like(work)
    kernel = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))

    # At least one foreground pixel disappears per iteration, so this ends
    # even for an image completely filled with foreground.
    while cv2.countNonZero(work):
        eroded = cv2.erode(work, kernel)
        opened = cv2.dilate(eroded, kernel)
        skeleton = cv2.bitwise_or(skeleton, cv2.subtract(work, opened))
        work = eroded
    return skeleton


def compose_debug_mosaic(
    image_bgr, mask, filtered_mask, masked_rgb, skeleton, overlay
):
    """Build a labelled 2x3 overview image from all processing stages."""
    def panel(image, title):
        if image.ndim == 2:
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        else:
            image = image.copy()
        scale = max(0.5, min(image.shape[:2]) / 700.0)
        thickness = max(1, int(round(scale * 2.0)))
        cv2.rectangle(image, (0, 0), (image.shape[1], 34), (0, 0, 0), -1)
        cv2.putText(
            image,
            title,
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 255, 255),
            thickness,
            cv2.LINE_AA,
        )
        return image

    panels = [
        panel(image_bgr, "RGB"),
        panel(mask, "Valid depth mask"),
        panel(filtered_mask, "Filtered depth mask"),
        panel(masked_rgb, "Depth-aligned RGB region"),
        panel(skeleton, "Skeleton"),
        panel(overlay, "Skeleton overlay"),
    ]
    return cv2.vconcat(
        [cv2.hconcat(panels[:3]), cv2.hconcat(panels[3:])]
    )


class LivoxDepthSkeletonNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.image_topic = rospy.get_param(
            "~image_topic", "/iris_0/camera/image_raw"
        )
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/iris_0/camera/depth/accumulated"
        )
        self.close_kernel = rospy.get_param("~close_kernel", 5)
        self.open_kernel = rospy.get_param("~open_kernel", 0)
        self.min_area = rospy.get_param("~min_area", 20)

        self.mask_pub = rospy.Publisher(
            rospy.get_param("~mask_topic", "~valid_depth_mask"), Image, queue_size=1
        )
        self.filtered_pub = rospy.Publisher(
            rospy.get_param("~filtered_mask_topic", "~filtered_mask"),
            Image,
            queue_size=1,
        )
        self.masked_rgb_pub = rospy.Publisher(
            rospy.get_param("~masked_rgb_topic", "~depth_aligned_rgb"),
            Image,
            queue_size=1,
        )
        self.skeleton_pub = rospy.Publisher(
            rospy.get_param("~skeleton_topic", "~skeleton"), Image, queue_size=1
        )
        self.overlay_pub = rospy.Publisher(
            rospy.get_param("~overlay_topic", "~skeleton_overlay"),
            Image,
            queue_size=1,
        )
        self.mosaic_pub = rospy.Publisher(
            rospy.get_param("~mosaic_topic", "~debug_mosaic"),
            Image,
            queue_size=1,
        )

        image_sub = message_filters.Subscriber(self.image_topic, Image)
        depth_sub = message_filters.Subscriber(self.depth_topic, Image)
        queue_size = max(2, int(rospy.get_param("~sync_queue_size", 10)))
        sync_slop = max(0.0, float(rospy.get_param("~sync_slop", 0.10)))
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [image_sub, depth_sub], queue_size, sync_slop, allow_headerless=False
        )
        self.sync.registerCallback(self._callback)
        rospy.loginfo(
            "Depth-mask skeleton aligned to RGB: image=%s depth=%s",
            self.image_topic,
            self.depth_topic,
        )

    def _publish(self, publisher, image, encoding, header):
        message = self.bridge.cv2_to_imgmsg(image, encoding=encoding)
        message.header = header
        publisher.publish(message)

    def _callback(self, image_message, depth_message):
        try:
            rgb = self.bridge.imgmsg_to_cv2(image_message, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(
                depth_message, desired_encoding="32FC1"
            )
        except CvBridgeError as error:
            rospy.logerr_throttle(5.0, "RGB/depth conversion failed: %s", error)
            return

        if rgb.shape[:2] != depth.shape:
            rospy.logwarn_throttle(
                5.0,
                "RGB/depth size mismatch: %s versus %s",
                rgb.shape[:2],
                depth.shape,
            )
            return

        mask = build_valid_depth_mask(depth)
        filtered_mask = filter_depth_mask(
            mask, self.close_kernel, self.open_kernel, self.min_area
        )
        masked_rgb = cv2.bitwise_and(rgb, rgb, mask=filtered_mask)
        skeleton = skeletonize_mask(filtered_mask)

        overlay = rgb.copy()
        overlay[skeleton != 0] = (0, 0, 255)
        mosaic = compose_debug_mosaic(
            rgb, mask, filtered_mask, masked_rgb, skeleton, overlay
        )
        header = depth_message.header
        self._publish(self.mask_pub, mask, "mono8", header)
        self._publish(self.filtered_pub, filtered_mask, "mono8", header)
        self._publish(self.masked_rgb_pub, masked_rgb, "bgr8", header)
        self._publish(self.skeleton_pub, skeleton, "mono8", header)
        self._publish(self.overlay_pub, overlay, "bgr8", header)
        self._publish(self.mosaic_pub, mosaic, "bgr8", header)

        rospy.loginfo_throttle(
            5.0,
            "Mask pixels: depth=%d filtered=%d skeleton=%d",
            cv2.countNonZero(mask),
            cv2.countNonZero(filtered_mask),
            cv2.countNonZero(skeleton),
        )


if __name__ == "__main__":
    rospy.init_node("livox_depth_skeleton")
    LivoxDepthSkeletonNode()
    rospy.spin()
