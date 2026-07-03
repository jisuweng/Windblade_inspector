#!/usr/bin/env python3

import sys
import time

import rospy
from gazebo_msgs.srv import DeleteModel


def main():
    rospy.init_node("delete_gazebo_model_once", anonymous=True)

    model_name = rospy.get_param("~model_name", "Mid360")
    service_name = rospy.get_param("~service_name", "/gazebo/delete_model")
    timeout = float(rospy.get_param("~timeout", 30.0))
    retry_period = float(rospy.get_param("~retry_period", 0.5))
    optional = bool(rospy.get_param("~optional", True))

    deadline = time.time() + timeout
    try:
        rospy.wait_for_service(service_name, timeout=timeout)
    except rospy.ROSException as exc:
        rospy.logerr("Timed out waiting for %s: %s", service_name, exc)
        return 0 if optional else 1

    delete_model = rospy.ServiceProxy(service_name, DeleteModel)
    last_status = ""
    while not rospy.is_shutdown():
        try:
            response = delete_model(model_name)
        except rospy.ServiceException as exc:
            last_status = str(exc)
        else:
            last_status = response.status_message
            if response.success:
                rospy.loginfo("Deleted Gazebo model '%s'", model_name)
                return 0

        if time.time() >= deadline:
            message = "Could not delete Gazebo model '{}': {}".format(
                model_name, last_status or "timeout"
            )
            if optional:
                rospy.logwarn(message)
                return 0
            rospy.logerr(message)
            return 1

        rospy.sleep(retry_period)

    return 0


if __name__ == "__main__":
    sys.exit(main())
