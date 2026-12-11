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
    
    burt_group.set_goal_position_tolerance(0.2)
    burt_group.set_goal_orientation_tolerance(1)

     # Get pose of wrist
    human_end_effector_pose = fwrist_group.get_current_pose().pose

    # Preserve the position, reverse the orientation
    target_pose=geometry_msgs.msg.Pose()
    
    target_pose.position.x=human_end_effector_pose.position.x
    target_pose.position.y=human_end_effector_pose.position.y
    target_pose.position.z=human_end_effector_pose.position.z
    
    tor = geometry_msgs.msg.Quaternion()
    tor.x=human_end_effector_pose.orientation.x
    tor.y=human_end_effector_pose.orientation.y
    tor.z=human_end_effector_pose.orientation.z
    tor.w=human_end_effector_pose.orientation.w
    
    #Convert quaternion to RPY
    (roll, pitch, yaw) = tf.transformations.euler_from_quaternion([
    	tor.x,
    	tor.y,
    	tor.z,
    	tor.w
    ])
    
    print(str(roll)+"\n"+str(pitch)+"\n"+str(yaw))
    
    # Flipping to match coords
    yaw+=3.14
    pitch*=-1
    roll=0
    antiparallel_tor=tf.transformations.quaternion_from_euler(roll,pitch,yaw)
    
    target_pose.orientation.x=antiparallel_tor[0]
    target_pose.orientation.y=antiparallel_tor[1]
    target_pose.orientation.z=antiparallel_tor[2]
    target_pose.orientation.w=antiparallel_tor[3]
    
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
