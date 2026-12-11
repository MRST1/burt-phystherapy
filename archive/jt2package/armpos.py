#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import geometry_msgs.msg

def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('print_ee_position_xyz', anonymous=True)

    robot = moveit_commander.RobotCommander()
    h = "Human"
    b = "Burt"
    hGP = "FWrist"
    bGP = "FCuff"
    h_group = moveit_commander.MoveGroupCommander(h)
    b_group = moveit_commander.MoveGroupCommander(b)
    human_group = moveit_commander.MoveGroupCommander(hGP)
    burt_group = moveit_commander.MoveGroupCommander(bGP)
    
    h_pose = h_group.get_current_pose().pose
    b_pose = b_group.get_current_pose().pose
    hGP_pose = human_group.get_current_pose().pose
    bGP_pose = burt_group.get_current_pose().pose
    h_pos = h_group.get_current_pose().pose.position
    b_pos = b_group.get_current_pose().pose.position
    hGP_pos = human_group.get_current_pose().pose.position
    bGP_pos = burt_group.get_current_pose().pose.position
    
    print("\nFull human: \n"+str(h_pose)+"\n"+str(h_pos.x)+", "+str(h_pos.y)+", "+str(h_pos.z))
    print("\nFull Burt: \n"+str(b_pose)+"\n"+str(b_pos.x)+", "+str(b_pos.y)+", "+str(b_pos.z))
    print("\nHuman: \n"+str(hGP_pose)+"\n"+str(hGP_pos.x)+", "+str(hGP_pos.y)+", "+str(hGP_pos.z))
    print("\nBurt: \n"+str(bGP_pose)+"\n"+str(bGP_pos.x)+", "+str(bGP_pos.y)+", "+str(bGP_pos.z))


if __name__ == '__main__':
    main()
