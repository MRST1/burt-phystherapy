#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import geometry_msgs.msg

def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('dual_arm_motion_plan', anonymous=True)

    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()

    # Move group commanders
    human_group = moveit_commander.MoveGroupCommander("Human")
    burt_group = moveit_commander.MoveGroupCommander("Burt")
    fwrist_group = moveit_commander.MoveGroupCommander("FWrist")

    # Get pose of wrist
    human_end_effector_pose = fwrist_group.get_current_pose().pose

    # Set pose as target for burt
    burt_group.set_pose_target(human_end_effector_pose)

    # Plan and execute
    plan1 = burt_group.go(wait=True)
    burt_group.stop()  
    burt_group.clear_pose_targets()

    # Pause for RViz
    rospy.sleep(10)

if __name__ == '__main__':
    main()
