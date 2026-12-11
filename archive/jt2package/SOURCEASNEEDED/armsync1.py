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
    fcuff_group = moveit_commander.MoveGroupCommander("FCuff")
    
    burt_group.set_goal_joint_tolerance(0.2)

     # Get pose of wrist
    human_end_effector_pose = fwrist_group.get_current_pose().pose

    # Trim out the info about orientation, an axis will be reversed
    target_pos = [human_end_effector_pose.position.x,
                       human_end_effector_pose.position.y,
                       human_end_effector_pose.position.z]
    burt_group.set_position_target(target_pos)

    # Execute
    plan1 = burt_group.go(wait=True)
    if not plan1:
        print("Could not find a valid solution.")
        return

    fwrist_group.stop() 
    fwrist_group.clear_pose_targets()

    rospy.sleep(1)

if __name__ == '__main__':
    main()
