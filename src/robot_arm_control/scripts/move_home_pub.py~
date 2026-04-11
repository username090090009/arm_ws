#!/usr/bin/env python
import os
import tty
import termios
import rospy, sys
import actionlib
from std_msgs.msg import Int64
from robot_arm_control.msg import robot_arm_state
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
class MoveHome:
	def __init__(self):
		rospy.init_node('move_home_pub', anonymous = True)
		rospy.Subscriber('robot_arm_state', robot_arm_state, self.callback, queue_size = 1)
		self.pub = rospy.Publisher('home_done', Int64, queue_size = 10)
		self.arm_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_eef']
		self.cmd_position = [0,0,0,0]
		self.curr_position = [0,0,0,0]
		self.switch_state = [0,0,0,0]
		self.joint_position = [0,0,0,0]
		self.offset_position_0 = [0.02, 0.02, 0.01, -0.1]
		self.offset_position = [0.2,0.2,0.01,-0.1]
		self.move_flag = [1,1,1,1]
		self.stop_flag = [1,1,1,1]
		self.Done = False
		self.record_position = [0,0,0,0]
		self.record_offset_position = [1.95,1.50,0,0]
		self.go = 0
		count = 1
		rospy.loginfo('Waiting for arm trajectory controller...')
		self.arm_client = actionlib.SimpleActionClient('robot_arm_controller/follow_joint_trajectory', FollowJointTrajectoryAction)
		self.arm_client.wait_for_server()
		rospy.loginfo('...connected')
		while not self.Done:
			if self.go:
				self.move_home()
#				count += 1
#				if count == 20000:
#					break

	def callback(self, data):
		self.go = data.loop_flag
		for i in range(0,4):
			self.curr_position[i] = data.jnt_position[i]
			self.switch_state[i] = data.switch_state[i]
	
	def arm_move(self):
		for i in range(0,4):
			self.joint_position[i] = self.cmd_position[i] + self.curr_position[i]
		self.joint_positions = self.joint_position
#		print self.joint_positions
		self.arm_trajectory = JointTrajectory()
		self.arm_trajectory.joint_names = self.arm_joints
		self.arm_trajectory.points.append(JointTrajectoryPoint())
		self.arm_trajectory.points[0].positions = self.joint_positions
		self.arm_trajectory.points[0].velocities = [0.00 for i in self.arm_joints]
		self.arm_trajectory.points[0].accelerations = [0.00 for i in self.arm_joints]		 
		self.arm_trajectory.points[0].time_from_start = rospy.Duration(1.0)
#		rospy.loginfo('Moving the arm to goal position...')
		self.joint_positions = FollowJointTrajectoryGoal()
		self.joint_positions.trajectory = self.arm_trajectory
		self.joint_positions_time_tolerance = rospy.Duration(0.0)

		self.arm_client.send_goal(self.joint_positions)
#		self.arm_client.wait_for_result(rospy.Duration(0.00001))
#		rospy.loginfo('---done')

	def joint_move(self, direction, jnt_num):
		if direction == 'stop':
			self.cmd_position[jnt_num] = 0
		elif direction == 'left':
			self.cmd_position[jnt_num] = self.offset_position[jnt_num]
		elif direction == 'right':
			self.cmd_position[jnt_num] = -self.offset_position[jnt_num]
	def move_home(self):
		'''joint_1 joint_2 joint_3'''
		for i in range(0,3):
			if self.switch_state[i] == 4 and self.stop_flag[i] == 2:
				self.joint_move('stop', i)
				self.move_flag[i] = 2
			elif self.switch_state[i] == 2:
				self.joint_move('right', i)
				self.move_flag[i] = 0
				self.stop_flag[i] = 2
				self.record_position[i] = self.curr_position[i]
			elif self.stop_flag[i] == 1 and self.move_flag[i] == 1:
				self.joint_move('left', i)
			elif self.move_flag[i] == 0:
				self.joint_move('right', i)
				if (self.record_position[i] - self.curr_position[i]) > self.record_offset_position[i]:
					self.offset_position[i] = self.offset_position_0[i]
		'''joint_eef'''
		if self.switch_state[3] == 0:
			self.joint_move('right',3)
		elif self.switch_state[3] == 4:
			self.joint_move('stop', 3)
			self.move_flag[3] = 2

		self.arm_move()
		if self.move_flag == [2,2,2,2] and self.switch_state == [4,4,4,4]:
			print "joint is on position"
			self.cmd_position = [0, -0.36865806066, 0, 0]
			self.arm_move()
			rospy.sleep(3)
			self.Done = 1
			self.pub.publish(self.Done)
			self.cmd_position = [0, 0, 0, 0]
			self.arm_move()
		else:
			self.Done = 0

if __name__ == '__main__':
		try:
			MoveHome()
		except rospy.ROSInterruptException:
			pass


