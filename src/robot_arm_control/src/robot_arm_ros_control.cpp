#include <robot_arm_control/robot_arm_hw_interface.h>

int main(int argc, char **argv)
{
	// initialize ros
	ros::init(argc, argv, "robot_arm_control_node");
	ros::NodeHandle nh;

	RaHwInterface robot;
	controller_manager::ControllerManager cm(&robot, nh);
	//	start loop
	ros::Rate rate(1.0 / robot.getPeriod().toSec());
	ros::AsyncSpinner spinner(3);
	spinner.start();

	while (ros::ok())
	{
		if (loop_flag)
		{
			 //robot.update();
			robot.read();
			cm.update(robot.getTime(), robot.getPeriod());
			robot.write();
		}
		rate.sleep();
	}
	spinner.stop();
	ros::shutdown();
	return 0;
}
