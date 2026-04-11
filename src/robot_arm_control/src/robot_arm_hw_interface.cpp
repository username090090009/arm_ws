#include <sstream>
#include <robot_arm_control/robot_arm_hw_interface.h>
int count = 0;
int cmd_pos_offset_[NDOF];
int *eth_curr_pos_temp_;
int *eth_home_pos_temp_;
int *switch_state_;
float ENC_FULL_[6] = {13107200, 13107200, 13107200, 13107200, 13107200, 13107200};

int home_done_1 = 0, home_done_2 = 1;

void callback(const std_msgs::Int64::ConstPtr &msg)
{
	home_done_1 = msg->data;
}

RaHwInterface::RaHwInterface() : n_dof_(6)
{
	// Cleanup
	jnt_curr_pos_.clear();
	jnt_curr_vel_.clear();
	jnt_curr_eff_.clear();
	jnt_cmd_pos_.clear();

	// Joints
	jnt_names_.push_back("joint1");
	jnt_names_.push_back("joint2");
	jnt_names_.push_back("joint3");
	jnt_names_.push_back("joint4");
	jnt_names_.push_back("joint5");
	jnt_names_.push_back("joint6");

	// Raw Data
	jnt_curr_pos_.resize(n_dof_);
	jnt_curr_vel_.resize(n_dof_);
	jnt_curr_eff_.resize(n_dof_);
	jnt_cmd_pos_.resize(n_dof_);

	// eth_home_pos_temp_.clear();
	// eth_home_pos_temp_.resize(n_dof_);

	// Hardware Interface
	for (size_t i = 0; i < n_dof_; ++i)
	{
		jnt_state_interface_.registerHandle(hardware_interface::JointStateHandle(
			jnt_names_[i], &jnt_curr_pos_[i], &jnt_curr_vel_[i], &jnt_curr_eff_[i]));

		jnt_pos_interface_.registerHandle(hardware_interface::JointHandle(
			jnt_state_interface_.getHandle(jnt_names_[i]), &jnt_cmd_pos_[i]));
		ROS_DEBUG_STREAM("Registered joint '" << jnt_names_[i] << "' in the PositionJointInterface.");
	}
	registerInterface(&jnt_state_interface_);
	registerInterface(&jnt_pos_interface_);
	std::cout << "igh_configure start" << std::endl;
	// Initialize Ethercat
	bool init_igh;
	init_igh = igh_configure();
	// igh_start();
	// ini_driver();
	std::cout << "igh_configure ok" << std::endl;
	// Initialize joint value
	switch_state_ = igh_get_switch_state();
	eth_home_pos_temp_ = igh_get_home_pos();
	// eth_home_pos_temp_[0] = 0;
	std::cout << "eth_home_pos_temp_[0] :" << eth_home_pos_temp_[0] << std::endl;
	eth_curr_pos_temp_ = igh_get_curr_pos();
	robot_arm_state_pub = n.advertise<robot_arm_control::robot_arm_state>("robot_arm_state", 1000);
	home_done_sub = n.subscribe("home_done", 1000, callback);
}

RaHwInterface::~RaHwInterface()
{
	igh_stop();
	igh_cleanup();
}

void RaHwInterface::update()
{
	//	Handle current position (for reading)
	robot_arm_state_msg.loop_flag = 1;
	for (size_t i = 0; i < NDOF; i++)
	{
		jnt_curr_pos_[i] = ((eth_curr_pos_temp_[i] - eth_home_pos_temp_[i]) / ENC_FULL_[i]) * (2 * PI);
		// robot_arm_state_msg.jnt_name[i] = jnt_names_[i];
		// robot_arm_state_msg.switch_state[i] = switch_state_[i];
		// robot_arm_state_msg.jnt_position[i] = jnt_curr_pos_[i];
	}
	// jnt_curr_pos_[NDOF - 1] = jnt_cmd_pos_[NDOF - 1];
	// robot_arm_state_pub.publish(robot_arm_state_msg);

	//	Handle cammand data (for wirting)
	for (size_t jnt = 0; jnt < NDOF; jnt++)
	{
		cmd_pos_offset_[jnt] = (((jnt_cmd_pos_[jnt]) / (2 * PI)) * ENC_FULL_[jnt]) /*+eth_home_pos_temp_[jnt]*/;
	}

	//	Update Ethercat
	eth_curr_pos_temp_ = igh_update(cmd_pos_offset_);

	ROS_INFO_STREAM(" cmd_pos_offset_0 =" << cmd_pos_offset_[0]);
	ROS_INFO_STREAM(" cmd_pos_offset_1=" << cmd_pos_offset_[1]);
	ROS_INFO_STREAM(" jnt_cmd_pos_0 =" << jnt_cmd_pos_[0]);
	ROS_INFO_STREAM(" jnt_cmd_pos_1=" << jnt_cmd_pos_[1]);
	ROS_INFO_STREAM(" jnt_cmd_pos_4=" << jnt_cmd_pos_[4]);

	ROS_INFO_STREAM(" jnt_curr_pos_0 =" << jnt_curr_pos_[0]);
	ROS_INFO_STREAM(" jnt_curr_pos_1 =" << jnt_curr_pos_[1]);
	ROS_INFO_STREAM(" jnt_curr_pos_2 =" << jnt_curr_pos_[2]);
	ROS_INFO_STREAM(" jnt_curr_pos_3 =" << jnt_curr_pos_[3]);
	ROS_INFO_STREAM(" jnt_curr_pos_4 =" << jnt_curr_pos_[4]);
	ROS_INFO_STREAM(" jnt_curr_pos_5 =" << jnt_curr_pos_[5]);

	ROS_INFO_STREAM(" eth_curr_pos_temp_0 =" << eth_curr_pos_temp_[0]);
	ROS_INFO_STREAM(" eth_curr_pos_temp_1 =" << eth_curr_pos_temp_[1]);
	ROS_INFO_STREAM(" eth_home_pos_temp_0 =" << eth_home_pos_temp_[0]);
	ROS_INFO_STREAM(" eth_home_pos_temp_1 =" << eth_home_pos_temp_[1]);

	count++;

	// #if 1
	if (count % 1000 == 0)
	{
		ROS_INFO_STREAM(" jnt_curr_pos_0 =" << jnt_curr_pos_[0]);
		ROS_INFO_STREAM(" jnt_curr_pos_1 =" << jnt_curr_pos_[1]);
		ROS_INFO_STREAM(" jnt_curr_pos_2 =" << jnt_curr_pos_[2]);
		ROS_INFO_STREAM(" jnt_curr_pos_3 =" << jnt_curr_pos_[3]);
		ROS_INFO_STREAM(" jnt_curr_pos_4 =" << jnt_curr_pos_[4]);
		ROS_INFO_STREAM(" jnt_curr_pos_5 =" << jnt_curr_pos_[5]);
		ROS_INFO_STREAM(" cmd_pos_offset_0 =" << cmd_pos_offset_[0]);
		ROS_INFO_STREAM(" cmd_pos_offset_1=" << cmd_pos_offset_[1]);
		// std::cout<<"jnt_curr_pos_0 = " << jnt_curr_pos_[0] << std::endl;
		//  std::cout<<"jnt_curr_pos_1 = " << jnt_curr_pos_[1] << std::endl;
		//  std::cout<<"jnt_curr_pos_2 = " << jnt_curr_pos_[2] << std::endl;
		//  std::cout<<"jnt_curr_pos_3 = " << jnt_curr_pos_[3] << std::endl;
		//  std::cout<<"jnt_curr_home_pos_0 = " << eth_home_pos_temp_[0] << std::endl;
	}
// #endif
#if 0
  	if(count % 1000 ==0)
  	{
//		for(size_t i = 0; i < n_dof_; i++)
//			std::cout << switch_state_[i] << std::endl;
		std::cout << "read at " << std::setprecision(13) << ros::Time::now().toSec() << " s : " << std::endl;
	 	for(size_t i = 0; i < n_dof_; i++)
			std::cout << jnt_names_[i] << ": "<< eth_curr_pos_temp_[i] << std::endl;	
		std::cout << std::endl;
		std::cout << "write at " << std::setprecision(13) << ros::Time::now().toSec() << " s : " << std::endl;
		for(size_t i = 0; i < n_dof_; i++)
			std::cout << jnt_names_[i] << ": "<< jnt_cmd_pos_[i] << std::endl;
		std::cout << std::endl;
	}
#endif
}

void RaHwInterface::read()
{
	eth_curr_pos_temp_ = igh_read();
		for (size_t i = 0; i < NDOF; i++)
	{
		jnt_curr_pos_[i] = ((eth_curr_pos_temp_[i] - eth_home_pos_temp_[i]) / ENC_FULL_[i]) * (2 * PI);
		ROS_INFO_STREAM(" jnt_curr_pos_ "<<i<<"= " << jnt_curr_pos_[i]);
	}
}

void RaHwInterface::write()
{
		//	Handle cammand data (for wirting)
	for (size_t jnt = 0; jnt < NDOF; jnt++)
	{
		cmd_pos_offset_[jnt] = (((jnt_cmd_pos_[jnt]) / (2 * PI)) * ENC_FULL_[jnt]) /*+eth_home_pos_temp_[jnt]*/;
		ROS_INFO_STREAM(" jnt_cmd_pos_"<<jnt<<"= " << jnt_cmd_pos_[jnt]);

	}
	igh_write(cmd_pos_offset_);
}

ros::Time RaHwInterface::getTime() const
{
	return ros::Time::now();
}

ros::Duration RaHwInterface::getPeriod() const
{
	return ros::Duration(0.001);
}
