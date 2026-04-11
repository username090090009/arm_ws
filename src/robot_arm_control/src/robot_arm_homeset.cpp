#include <moveit/move_group_interface/move_group_interface.h>
#include <ros/ros.h>

int main(int argc, char **argv)
{
	ros::init(argc, argv, "robot_arm_home");
	ros::AsyncSpinner spinner(1);
	spinner.start();
	moveit::planning_interface::MoveGroupInterface arm("arm");	
	arm.setGoalJointTolerance(0.001);
	arm.setMaxAccelerationScalingFactor(0.2);
	arm.setMaxVelocityScalingFactor(0.2);
	arm.set	NameTarget("home");
	arm.move();
	sleep(10);
	ros::shutdown();
	return 0;
}
