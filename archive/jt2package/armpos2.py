#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import geometry_msgs.msg
import tf.transformations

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
    
    burt_group.set_goal_position_tolerance(0.3)
    burt_group.set_goal_orientation_tolerance(1)

     # Get pose of wrist
    human_end_effector_pose = fwrist_group.get_current_pose().pose
    burt_ee_pose=fcuff_group.get_current_pose().pose
    
    hor = geometry_msgs.msg.Quaternion()
    hor.x=human_end_effector_pose.orientation.x
    hor.y=human_end_effector_pose.orientation.y
    hor.z=human_end_effector_pose.orientation.z
    hor.w=human_end_effector_pose.orientation.w
    
    bor = geometry_msgs.msg.Quaternion()
    bor.x=burt_ee_pose.orientation.x
    bor.y=burt_ee_pose.orientation.y
    bor.z=burt_ee_pose.orientation.z
    bor.w=burt_ee_pose.orientation.w
    
    #Convert quaternion to RPY
    (roll, pitch, yaw) = tf.transformations.euler_from_quaternion([
    	hor.x,
    	hor.y,
    	hor.z,
    	hor.w
    ])
    
    (burt_roll, burt_pitch, burt_yaw) = tf.transformations.euler_from_quaternion([
    	bor.x,
    	bor.y,
    	bor.z,
    	bor.w
    ])
    
    print(str(roll)+"\n"+str(pitch)+"\n"+str(yaw))
    print(str(burt_roll)+"\n"+str(burt_pitch)+"\n"+str(burt_yaw))
    
    
if __name__ == '__main__':
    main()
