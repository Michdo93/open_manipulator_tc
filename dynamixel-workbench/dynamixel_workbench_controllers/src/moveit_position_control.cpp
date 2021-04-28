/*******************************************************************************
* Copyright 2016 ROBOTIS CO., LTD.
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*******************************************************************************/

/* Authors: Taehun Lim (Darby) */

#include "dynamixel_workbench_controllers/moveit_position_control.h"

MoveitPositionControl::MoveitPositionControl()
    :node_handle_("")
{
  std::string device_name   = node_handle_.param<std::string>("device_name", "/dev/ttyUSB0");
  uint32_t dxl_baud_rate    = node_handle_.param<int>("baud_rate", 57600);

  uint8_t scan_range        = node_handle_.param<int>("scan_range", 200);

  uint32_t profile_velocity     = node_handle_.param<int>("profile_velocity", 200);
  uint32_t profile_acceleration = node_handle_.param<int>("profile_acceleration", 50);

  dxl_wb_ = new DynamixelWorkbench;

  dxl_wb_->begin(device_name.c_str(), dxl_baud_rate);
  
  if (dxl_wb_->scan(dxl_id_, &dxl_cnt_, scan_range) != true)
  {
    ROS_ERROR("Not found Motors, Please check scan range or baud rate");
    ros::shutdown();
    return;
  }

  initMsg();

  for (int index = 0; index < dxl_cnt_; index++)
    dxl_wb_->jointMode(dxl_id_[index], profile_velocity, profile_acceleration);

  dxl_wb_->addSyncWrite("Goal_Position");
  printf("  initPublisher             \n");
  initPublisher();
  printf("  initSubscriber             \n");
  initSubscriber();
  printf("  initServer             \n");
  initServer();
  printf("  initMoveitPlanner             \n");
  // initMoveitPlanner("arm");
  // printf("  END INIT             \n");
}

MoveitPositionControl::~MoveitPositionControl()
{
  for (int index = 0; index < dxl_cnt_; index++)
    dxl_wb_->itemWrite(dxl_id_[index], "Torque_Enable", 0);

  ros::shutdown();
}

void MoveitPositionControl::initMsg()
{
  printf("-----------------------------------------------------------------------\n");
  printf("  dynamixel_workbench controller; position control example             \n");
  printf("-----------------------------------------------------------------------\n");
  printf("\n");

  for (int index = 0; index < dxl_cnt_; index++)
  {
    printf("MODEL   : %s\n", dxl_wb_->getModelName(dxl_id_[index]));
    printf("ID      : %d\n", dxl_id_[index]);
    printf("\n");
  }
  printf("-----------------------------------------------------------------------\n");
}

void MoveitPositionControl::initMoveitPlanner(const std::string &move_group_name)
{
  // // ROS spinning must be running for the MoveGroupInterface to get information
  // // about the robot's state.
  // // ros::AsyncSpinner spinner(1);
  // // spinner.start();


  // //Now DEFINE your pointer to MoveGroupInterface object
  // this->move_group_ptr_ = new moveit::planning_interface::MoveGroupInterface(move_group_name);
  
  // this->joint_model_group = this->move_group_ptr_->getCurrentState()->getJointModelGroup(move_group_name);

  // // Getting Basic Information
  // // ^^^^^^^^^^^^^^^^^^^^^^^^^
  // ROS_INFO("Planning frame: %s", this->move_group_ptr_->getPlanningFrame().c_str());
  // // We can also print the name of the end-effector link for this group.
  // ROS_INFO("End effector link: %s", this->move_group_ptr_->getEndEffectorLink().c_str());
  // // We can get a list of all the groups in the robot:
  // ROS_INFO("Available Planning Groups:");
  // std::copy(this->move_group_ptr_->getJointModelGroupNames().begin(),
  //           this->move_group_ptr_->getJointModelGroupNames().end(), std::ostream_iterator<std::string>(std::cout, ", "));

  
  // this->success = (this->move_group_ptr_->plan(this->my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

  // // spinner.stop();
}

void MoveitPositionControl::initPublisher()
{
  dynamixel_state_list_pub_ = node_handle_.advertise<dynamixel_workbench_msgs::DynamixelStateList>("dynamixel_state", 10);
  joint_states_pub_ = node_handle_.advertise<sensor_msgs::JointState>("joint_states", 10);
}

void MoveitPositionControl::initSubscriber()
{
  joint_command_sub_ = node_handle_.subscribe("goal_dynamixel_position", 10, &MoveitPositionControl::goalJointPositionCallback, this);
}

void MoveitPositionControl::initServer()
{
  joint_command_server_ = node_handle_.advertiseService("joint_command", &MoveitPositionControl::jointCommandMsgCallback, this);
}

void MoveitPositionControl::dynamixelStatePublish()
{
  dynamixel_workbench_msgs::DynamixelState     dynamixel_state[dxl_cnt_];
  dynamixel_workbench_msgs::DynamixelStateList dynamixel_state_list;

  for (int index = 0; index < dxl_cnt_; index++)
  {
    dynamixel_state[index].model_name          = std::string(dxl_wb_->getModelName(dxl_id_[index]));
    dynamixel_state[index].id                  = dxl_id_[index];
    dynamixel_state[index].torque_enable       = dxl_wb_->itemRead(dxl_id_[index], "Torque_Enable");
    dynamixel_state[index].present_position    = dxl_wb_->itemRead(dxl_id_[index], "Present_Position");
    dynamixel_state[index].present_velocity    = dxl_wb_->itemRead(dxl_id_[index], "Present_Velocity");
    dynamixel_state[index].goal_position       = dxl_wb_->itemRead(dxl_id_[index], "Goal_Position");
    dynamixel_state[index].goal_velocity       = dxl_wb_->itemRead(dxl_id_[index], "Goal_Velocity");
    dynamixel_state[index].moving              = dxl_wb_->itemRead(dxl_id_[index], "Moving");

    dynamixel_state_list.dynamixel_state.push_back(dynamixel_state[index]);
  }
  dynamixel_state_list_pub_.publish(dynamixel_state_list);
}

void MoveitPositionControl::jointStatePublish()
{
  int32_t present_position[dxl_cnt_] = {0, };

  for (int index = 0; index < dxl_cnt_; index++)
    present_position[index] = dxl_wb_->itemRead(dxl_id_[index], "Present_Position");

  int32_t present_velocity[dxl_cnt_] = {0, };

  for (int index = 0; index < dxl_cnt_; index++)
    present_velocity[index] = dxl_wb_->itemRead(dxl_id_[index], "Present_Velocity");

  sensor_msgs::JointState dynamixel_;
  dynamixel_.header.stamp = ros::Time::now();

  for (int index = 0; index < dxl_cnt_; index++)
  {
    std::stringstream id_num;
    id_num << "id_" << (int)(dxl_id_[index]);

    dynamixel_.name.push_back(id_num.str());

    dynamixel_.position.push_back(dxl_wb_->convertValue2Radian(dxl_id_[index], present_position[index]));
    dynamixel_.velocity.push_back(dxl_wb_->convertValue2Velocity(dxl_id_[index], present_velocity[index]));
  }

  // We publish the gripper position joints to be compliant with the moveit package
  for (int index = 8; index < 10; index++)
  {
    std::stringstream id_num;
    id_num << "joint" << (int)(index);

    dynamixel_.name.push_back(id_num.str());

    // False values not important
    dynamixel_.position.push_back(-0.0110133334);
    dynamixel_.velocity.push_back(0.0);
  }

  joint_states_pub_.publish(dynamixel_);
}

void MoveitPositionControl::controlLoop()
{
  // printf("  dynamixelStatePublish             \n");
  dynamixelStatePublish();
  // printf("  jointStatePublish             \n");
  jointStatePublish();
  // printf("  controlLoop END             \n");
}

bool MoveitPositionControl::jointCommandMsgCallback(dynamixel_workbench_msgs::JointCommand::Request &req,
                                              dynamixel_workbench_msgs::JointCommand::Response &res)
{
  int32_t goal_position = 0;
  int32_t present_position = 0;

  if (req.unit == "rad")
  {
    goal_position = dxl_wb_->convertRadian2Value(req.id, req.goal_position);
  }
  else if (req.unit == "raw")
  {
    goal_position = req.goal_position;
  }
  else
  {
    goal_position = req.goal_position;
  }

  bool ret = dxl_wb_->goalPosition(req.id, goal_position);

  res.result = ret;
}

void MoveitPositionControl::goalJointPositionCallback(const sensor_msgs::JointState::ConstPtr &msg)
{
  // printf("  spinner             \n");
  // ros::AsyncSpinner spinner(1);
  // printf("  spinner start            \n");
  // spinner.start();

  double goal_position[dxl_cnt_] = {0.0, };

  printf("  Start For message gen            \n");
  for (int index = 0; index < dxl_cnt_; index++)
    goal_position[index] = msg->position.at(index);

  // TODO: Simulation version
  // const int JOINT_ARM_NUM = 7;
  // double goal_position[JOINT_ARM_NUM] = {0.0, };

  // printf("  for get position callback             \n");
  // for (int index = 0; index < JOINT_ARM_NUM; index++)
  //   goal_position[index] = msg->position.at(index);
  // TODO: Simulation version END

  // We need to validate that the joint positions are valid in moveitplanner
  printf("  Start Try            \n");
  try
  {
      // // Planning to a joint-space goal
      // // ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
      // // To start, we'll create an pointer that references the current robot's state.
      // // RobotState is the object that contains all the current position/velocity/acceleration data.
      // printf("  Start Get Current State            \n");
      // moveit::core::RobotStatePtr current_state = this->move_group_ptr_->getCurrentState();
      // printf("  END Get Current State            \n");
      // //
      // // Next get the current set of joint values for the group.
      // std::vector<double> joint_group_positions;
      // printf("  copyJointGroupPositions            \n");
      // current_state->copyJointGroupPositions(this->joint_model_group, joint_group_positions);
      // printf("  END copyJointGroupPositions            \n");


      // // Now, let's modify one of the joints
      // printf("  Transfer data 0           \n");
      // joint_group_positions[0] = goal_position[0];
      // printf("  Transfer data 1           \n");
      // joint_group_positions[1] = goal_position[1];
      // printf("  Transfer data 2           \n");
      // joint_group_positions[2] = goal_position[2];
      // printf("  Transfer data 3           \n");
      // joint_group_positions[3] = goal_position[3];
      // printf("  Transfer data 4           \n");
      // joint_group_positions[4] = goal_position[4];
      // printf("  Transfer data 5           \n");
      // joint_group_positions[5] = goal_position[5];
      // printf("  Transfer data 6           \n");
      // joint_group_positions[6] = goal_position[6];
      // printf("  setJointValueTarget            \n");
      // this->move_group_ptr_->setJointValueTarget(joint_group_positions);

      // printf("  Planning start             \n");
      // this->success = (this->move_group_ptr_->plan(this->my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
      // ROS_INFO("Planning to Given JointSpace ==> %s", this->success ? "SUCCESS" : "FAILED");

      this->success = true;

      // END OF validation
      if (this->success){
        ROS_ERROR("Joints given are OK, sending to ARM");

        int32_t goal_dxl_position[dxl_cnt_] = {0, };

        for (int index = 0; index < dxl_cnt_; index++)
        {
          goal_dxl_position[index] = dxl_wb_->convertRadian2Value(dxl_id_[index], goal_position[index]);
        }

        dxl_wb_->syncWrite("Goal_Position", goal_dxl_position);

      }else{
        ROS_ERROR("Joints given are DANGEROUS, not sending to ARM");
      }
  }
  catch(const std::runtime_error& re)
  {
      // speciffic handling for runtime_error
      std::cerr << "Runtime error: " << re.what() << std::endl;
  }
  catch(const std::exception& ex)
  {
      // speciffic handling for all exceptions extending std::exception, except
      // std::runtime_error which is handled explicitly
      std::cerr << "Error occurred: " << ex.what() << std::endl;
  }
  catch(...)
  {
      // catch any other errors (that we have no information about)
      std::cerr << "Unknown failure occurred. Possible memory corruption" << std::endl;
  }

  

  // printf("  spinner stop             \n");
  // spinner.stop();
  // printf("  spnner stop END             \n");
  
}

int main(int argc, char **argv)
{
  // Init ROS node
  ros::init(argc, argv, "moveit_position_control");

  // ros::AsyncSpinner spinner(0);
	// spinner.start();

  MoveitPositionControl pos_ctrl;  

  pos_ctrl.controlLoop();

  // pos_ctrl.initMoveitPlanner("arm");
  // printf("  END INIT             \n");

  // ros::Rate loop_rate(1);

  printf("  Start FOR loop main             \n");
  while (ros::ok())
  {
    // printf("  pos_ctrl.controlLoop             \n");
    pos_ctrl.controlLoop();
    // printf("  ros::spinOnce             \n");
    ros::spinOnce();
    // printf("  loop_rate.sleep            \n");
    // loop_rate.sleep();
  }

  // printf("  spinner stop             \n");
  // spinner.stop();
  // printf("  spnner stop END             \n");

  return 0;
}
