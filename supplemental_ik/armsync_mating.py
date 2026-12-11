#!/usr/bin/env python3
"""Move BURT's cuff to the human forearm using URDF mating frames.

ROS 1 Noetic / MoveIt 1. For the simplified BURT model with fixed URDF
frames `forearm_mate` (human arm) and `cuff_mate` (BURT cuff).

Run while `roslaunch jt2package burt_demo.launch` is active:
  python3 armsync_mating.py
  python3 armsync_mating.py --plan-only

This aligns two *reference frames* and does not simulate physical contact,
force control, or attach the forearm to the device. Single-shot, not tracking.
"""

import argparse
import math
import sys

import numpy as np
import rospy
import tf2_ros
import tf.transformations as tr
import moveit_commander
from geometry_msgs.msg import PoseStamped


HUMAN_MATE = "forearm_mate"
CUFF_MATE = "cuff_mate"
CUFF_LINK = "cuff"  # This is still MoveIt group 'Burt' end-effector link.


def as_matrix(transform_stamped):
    """Convert TF2 TransformStamped into 4x4 T_target_source matrix."""
    t = transform_stamped.transform.translation
    q = transform_stamped.transform.rotation
    matrix = tr.quaternion_matrix((q.x, q.y, q.z, q.w))
    matrix[:3, 3] = (t.x, t.y, t.z)
    return matrix


def as_pose_stamped(matrix, frame):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = rospy.Time(0)  # Request in the planning frame.
    pose.pose.position.x = float(matrix[0, 3])
    pose.pose.position.y = float(matrix[1, 3])
    pose.pose.position.z = float(matrix[2, 3])
    q = tr.quaternion_from_matrix(matrix)
    pose.pose.orientation.x = float(q[0])
    pose.pose.orientation.y = float(q[1])
    pose.pose.orientation.z = float(q[2])
    pose.pose.orientation.w = float(q[3])
    return pose


def rotation_error_rad(a, b):
    """Angle of relative rotation between two 4x4 poses."""
    r = a[:3, :3].T @ b[:3, :3]
    costheta = float(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0))
    return math.acos(costheta)


def trajectory_from_plan(result):
    """Accommodate old and new MoveIt Commander plan() return types."""
    if isinstance(result, tuple):
        return (bool(result[0]), result[1])
    traj = result
    return (bool(traj and traj.joint_trajectory.points), traj)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--plan-only", action="store_true",
        help="Check whether MoveIt can plan without executing the trajectory.",
    )
    parser.add_argument(
        "--position-tolerance", type=float, default=0.03,
        help="Allowable cuff-link pose position error in metres (default 0.03).",
    )
    parser.add_argument(
        "--orientation-tolerance", type=float, default=0.25,
        help="Allowable cuff-link orientation error in radians (default 0.25).",
    )
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if args.position_tolerance <= 0 or args.orientation_tolerance <= 0:
        parser.error("Tolerances must be positive")

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("burt_forearm_mating", anonymous=True)
    burt = moveit_commander.MoveGroupCommander("Burt")
    planning_frame = burt.get_planning_frame()
    rospy.loginfo("BURT MoveIt planning frame: %s", planning_frame)

    # The demo's robot_state_publisher broadcasts the new fixed link frames.
    # Read them directly from TF rather than duplicating URDF offset numbers.
    tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
    listener = tf2_ros.TransformListener(tf_buffer)  # Keep listener alive.

    try:
        # T_P_H: human's forearm mating frame in MoveIt's planning frame.
        human_tf = tf_buffer.lookup_transform(
            planning_frame, HUMAN_MATE, rospy.Time(0), rospy.Duration(10.0)
        )
        # T_C_M: cuff mating frame relative to the actual MoveIt tip link.
        cuff_offset_tf = tf_buffer.lookup_transform(
            CUFF_LINK, CUFF_MATE, rospy.Time(0), rospy.Duration(10.0)
        )
    except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException) as exc:
        rospy.logerr("Required TF frames are unavailable: %s", exc)
        rospy.logerr("Check that combined2.urdf contains '%s' and '%s', "
                     "and robot_state_publisher is running.", HUMAN_MATE, CUFF_MATE)
        return 1

    T_P_H = as_matrix(human_tf)
    T_C_M = as_matrix(cuff_offset_tf)

    # Want T_P_M (the cuff's mate frame) to equal T_P_H (the human's mate).
    # Since T_P_M = T_P_C @ T_C_M, solve for the requested cuff-link pose:
    # T_P_C_target = T_P_H @ inverse(T_C_M).
    T_P_C_target = T_P_H @ np.linalg.inv(T_C_M)
    goal = as_pose_stamped(T_P_C_target, planning_frame)

    rospy.loginfo("Human forearm mate: (%.3f, %.3f, %.3f) m",
                  *T_P_H[:3, 3])
    rospy.loginfo("Cuff-link target: (%.3f, %.3f, %.3f) m",
                  *T_P_C_target[:3, 3])
    rospy.loginfo("Goal for link '%s': %.0f mm / %.1f deg tolerances",
                  CUFF_LINK, args.position_tolerance * 1000,
                  math.degrees(args.orientation_tolerance))

    burt.set_goal_position_tolerance(args.position_tolerance)
    burt.set_goal_orientation_tolerance(args.orientation_tolerance)
    burt.set_max_velocity_scaling_factor(0.15)
    burt.set_max_acceleration_scaling_factor(0.15)
    burt.set_planning_time(10.0)
    burt.set_num_planning_attempts(10)
    burt.set_pose_target(goal, end_effector_link=CUFF_LINK)

    try:
        if args.plan_only:
            ok, traj = trajectory_from_plan(burt.plan())
            if not ok:
                rospy.logwarn("No plan found. This human pose may be outside "
                              "BURT's reachable workspace or orientation limits.")
                return 2
            rospy.loginfo("Plan found (%d trajectory points). No motion commanded.",
                          len(traj.joint_trajectory.points))
            return 0

        rospy.loginfo("Planning and moving BURT once toward the forearm...")
        if not burt.go(wait=True):
            rospy.logwarn("Could not plan/execute mating motion. Try another "
                          "human pose, or relax tolerances only after checking alignment.")
            return 2
        rospy.loginfo("MoveIt reported execution complete.")
        rospy.sleep(0.6)  # Allow fake joint states and robot TF to update.

        try:
            # Verification concerns the *mating frames*, not just the cuff link.
            actual_tf = tf_buffer.lookup_transform(
                planning_frame, CUFF_MATE, rospy.Time(0), rospy.Duration(2.0)
            )
            T_P_M_actual = as_matrix(actual_tf)
            translation_error = float(np.linalg.norm(
                T_P_M_actual[:3, 3] - T_P_H[:3, 3]
            ))
            orientation_error = rotation_error_rad(T_P_M_actual, T_P_H)
            rospy.loginfo("Mating-frame residual: %.1f mm, %.1f degrees",
                          1000 * translation_error, math.degrees(orientation_error))
            if (translation_error > args.position_tolerance or
                    orientation_error > args.orientation_tolerance):
                rospy.logwarn("The mating frames are not perfectly aligned. "
                              "The reported residual matters more than MoveIt's "
                              "execution-success flag.")
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn("Couldn't verify resulting cuff TF: %s", exc)
        return 0
    finally:
        burt.stop()
        burt.clear_pose_targets()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (rospy.ROSException, rospy.ROSInterruptException) as exc:
        print("ROS error: {}".format(exc), file=sys.stderr)
        sys.exit(1)
