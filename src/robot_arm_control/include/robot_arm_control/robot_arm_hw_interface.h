#ifndef ROBOT_ARM_HW_INTERFACE_H
#define ROBOT_ARM_HW_INTERFACE_H

#include <vector>
#include <iostream>
#include <ros/ros.h>
#include <ros/time.h>
#include <ros/duration.h>
#include <controller_manager/controller_manager.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/joint_state_interface.h>
#include <hardware_interface/robot_hw.h>
#include <transmission_interface/simple_transmission.h>
#include <transmission_interface/transmission_interface.h>
#include <std_msgs/Int64.h>
#include "robot_arm_control/robot_arm_state.h"
#define NDOF 6
#define PI 3.1415926

extern "C" {
	#include "arm_ethercat/arm_ethercat.h"
}


class RaHwInterface : public hardware_interface::RobotHW
{
public:
	RaHwInterface();
	~RaHwInterface();

	void read();
    void write();
	void update();
	int home_down = 0;
	ros::Time getTime() const;
	ros::Duration getPeriod() const;
	ros::NodeHandle n;
	ros::Publisher robot_arm_state_pub;
	ros::Subscriber home_done_sub;
	robot_arm_control::robot_arm_state robot_arm_state_msg;
	std_msgs::Int64 home_done_msg;

private:
//	Raw Data
	unsigned int n_dof_;

	std::vector<std::string> jnt_names_;
	std::vector<double> jnt_curr_pos_;
	std::vector<double> jnt_curr_vel_;
	std::vector<double> jnt_curr_eff_;
	std::vector<double> jnt_cmd_pos_;
	//std::vector<double> eth_home_pos_temp_;

//	Hardware Interface
	hardware_interface::JointStateInterface    jnt_state_interface_;
	hardware_interface::PositionJointInterface jnt_pos_interface_;

};

#endif // SP_ROBOT_HW_INTERFACE_H
