#include <moveit/move_group_interface/move_group_interface.h>
#include <ros/ros.h>
// 对应tf2_ros::TransformListener监听器
#include "tf2_ros/transform_listener.h"
// 对应的是tf2_ros::Buffer节点（用于监听器来接收数据的一块缓冲区）
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/message_filter.h"
#include <nav_msgs/Path.h>
#include <message_filters/subscriber.h>

// moveit::planning_interface::MoveGroupInterface arm("arm_group");
using tf2_filter = tf2_ros::MessageFilter<nav_msgs::Path>;
class PlanGet
{
public:
	PlanGet() : nh()
	{
		this->arm = std::unique_ptr<moveit::planning_interface::MoveGroupInterface>(new moveit::planning_interface::MoveGroupInterface("arm"));
		tf2_ros::TransformListener listener(this->buffer);
		this->end_effector_link = this->arm->getEndEffectorLink();
		this->end_effector_link = "link6";
		this->reference_frame = "base_link";
		this->arm->setPoseReferenceFrame(reference_frame);
		this->arm->allowReplanning(true);

		this->arm->setGoalPositionTolerance(0.01);	  // 0.001
		this->arm->setGoalOrientationTolerance(0.05); // 0.01

		this->arm->setMaxAccelerationScalingFactor(0.2);
		this->arm->setMaxVelocityScalingFactor(0.2);
		// this->arm->setPlannerId("TRRT");//设置路径规划算法
		tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(ros::Duration(10));
		tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
		path_sub_.subscribe(nh, "trajectory", 10);
		// path_sub = nh.subscribe("/trajectory", 1,
		// 						&PlanGet::PlanCallback, this);
		tf2_filter_ = std::make_shared<tf2_filter>(path_sub_, *tf2_buffer_, "base_link", 10, nullptr);
		tf2_filter_->registerCallback(&PlanGet::PlanCallback, this);
	};
	~PlanGet() {};

	void PlanCallback(const nav_msgs::Path::ConstPtr &msg);

private:
	ros::NodeHandle nh;
	ros::Subscriber path_sub;
	std::string end_effector_link;
	std::string reference_frame;
	tf2_ros::Buffer buffer;
	std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
	std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
	std::shared_ptr<tf2_filter> tf2_filter_;
	message_filters::Subscriber<nav_msgs::Path> path_sub_;
	std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm = nullptr;
};
void PlanGet::PlanCallback(const nav_msgs::Path::ConstPtr &msg)
{
	geometry_msgs::Pose start_pose = this->arm->getCurrentPose(end_effector_link).pose;
	std::vector<geometry_msgs::Pose> waypoints;
	//waypoints.push_back(start_pose);
	for (auto &path_pose : msg->poses)
	{
		// 核心代码：将ps转换为base_link的坐标点
		geometry_msgs::PoseStamped ps;
		geometry_msgs::PoseStamped ps_out;
		ps.header = msg->header;

		// ps.header.stamp =  ros::Time::now();
		ps.pose = path_pose.pose;
		ps_out.header.frame_id = "camera_link";
		ps_out.header.stamp = ros::Time::now();
		ROS_INFO("old:(%.2f,%.2f,%.2f)",
				 path_pose.pose.position.x,
				 path_pose.pose.position.y,
				 path_pose.pose.position.z);
		try
		{
			// 转换算法
			// ps_out.pose = this->buffer.transform(ps, "link1");
			ps_out.pose = tf2_buffer_->transform(ps, "base_link").pose;
			ROS_INFO("new:(%.2f,%.2f,%.2f)",
					 ps_out.pose.position.x,
					 ps_out.pose.position.y,
					 ps_out.pose.position.z);

			waypoints.push_back(ps_out.pose);
		}
		catch (const std::exception &e)
		{
			std::cerr << e.what() << '\n';
			return;
			// waypoints.push_back(path_pose.pose);
		}
	}

	// 笛卡尔空间下的路径规划
	moveit_msgs::RobotTrajectory trajectory;
	const double jump_threshold = 0.0;
	const double eef_step = 0.01;
	double fraction = 0.0;
	int maxtries = 100; // 最大尝试规划次数
	int attempts = 0;	// 已经尝试规划次数
	while (fraction < 1.0 && attempts < maxtries)
	{
		fraction = this->arm->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
		attempts++;

		if (attempts % 10 == 0)
			ROS_INFO("Still trying after %d attempts...", attempts);
	}

	if (fraction == 1)
	{
		ROS_INFO("Path computed successfully. Moving the arm.");

		// 生成机械臂的运动规划数据
		moveit::planning_interface::MoveGroupInterface::Plan plan;
		plan.trajectory_ = trajectory;
		int n_joints = plan.trajectory_.joint_trajectory.joint_names.size(); // 获取关节个数
		double scale = 1.0;
		for (int i = 0; i < plan.trajectory_.joint_trajectory.points.size(); i++) // 通过for循环对plan中所有的轨迹点作一个遍历
		{
			plan.trajectory_.joint_trajectory.points[i].time_from_start *= 1 / scale; // 速度变慢，时间变长为 1/scale 倍

			for (int j = 0; j < n_joints; j++) // 遍历各个关节，每一个关节的速度和加速度数据都要作一个尺度的变化
			{
				plan.trajectory_.joint_trajectory.points[i].velocities[j] *= scale;			   // 速度变化为原来的 scale
				plan.trajectory_.joint_trajectory.points[i].accelerations[j] *= scale * scale; // 加速度变化为原来的 scale * scale
			}
		}
		// 执行运动
		this->arm->execute(plan);
		sleep(1);
	}
	else
	{
		ROS_INFO("Path planning failed with only %0.6f success after %d attempts.", fraction, maxtries);
	}
}

int main(int argc, char **argv)
{
	ros::init(argc, argv, "robot_arm_group");
	// ros::MultiThreadedSpinner spinner(2);
	// //spinner.start();

	// //sleep(10);
	PlanGet PlanWay;
	// spinner.spin();

    ros::spin();

	// arm.setNamedTarget("home");
	// arm.move();
	// sleep(10);
	return 0;
}
