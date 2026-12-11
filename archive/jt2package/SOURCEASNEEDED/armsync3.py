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

    # Create move group commanders for each arm
    # Move group commanders
    human_group = moveit_commander.MoveGroupCommander("Human")
    burt_group = moveit_commander.MoveGroupCommander("Burt")
    fwrist_group = moveit_commander.MoveGroupCommander("FWrist")
    fcuff_group = moveit_commander.MoveGroupCommander("FCuff")
    
    burt_group.set_goal_position_tolerance(3)
    burt_group.set_goal_orientation_tolerance(0.1)

     # Get pose of wrist
    human_end_effector_pose = fwrist_group.get_current_pose().pose

    # Preserve the position, reverse the orientation
    target_pose=geometry_msgs.msg.Pose()
    
    target_pose.position.x=human_end_effector_pose.position.x
    target_pose.position.y=human_end_effector_pose.position.y
    target_pose.position.z=human_end_effector_pose.position.z
    
    target_pose.orientation.x=human_end_effector_pose.orientation.x-3.14
    target_pose.orientation.y=human_end_effector_pose.orientation.y-3.14
    target_pose.orientation.z=human_end_effector_pose.orientation.z-3.14
    target_pose.orientation.w=human_end_effector_pose.orientation.w
    
    burt_group.set_pose_target(target_pose)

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
