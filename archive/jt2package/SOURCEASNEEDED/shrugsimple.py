#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import geometry_msgs.msg

def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('human_arm_motion_plan', anonymous=True)

    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()

    # Create move group commanders for each arm
    # Move group commanders
    human_group = moveit_commander.MoveGroupCommander("Human")
    burt_group = moveit_commander.MoveGroupCommander("Burt")
    fwrist_group = moveit_commander.MoveGroupCommander("FWrist")
    fcuff_group = moveit_commander.MoveGroupCommander("FCuff")
    
    # Set number of planning attempts
    human_group.set_num_planning_attempts(20)
    human_group.set_planning_time(10)

     # Get pose of wrist
    human_end_effector_pose = fwrist_group.get_current_pose().pose
    human_goal_pose = human_end_effector_pose

    # Trim out the info about orientation, an axis will be reversed
    pose_target = geometry_msgs.msg.Pose()
    pose_target.position.x=-0.75
    pose_target.position.y=0.6
    pose_target.position.z=.85
    pose_target.orientation.w=1
    pose_target.orientation.x=0
    pose_target.orientation.y=0
    pose_target.orientation.z=0
    human_group.set_goal_joint_tolerance(0.01)
    
    print("Goal:\n"+str(pose_target))
    print("Current:\n"+str(human_end_effector_pose))
    
    human_group.set_pose_target(pose_target)

    # Execute
    plan1 = human_group.go(wait=True)
    #if not plan1:
        #print("Could not find a valid solution.")
       # return

    fwrist_group.stop() 
    fwrist_group.clear_pose_targets()


if __name__ == '__main__':
    main()
