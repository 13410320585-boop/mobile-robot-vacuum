#include "bot_serial.h"
sensor_msgs::msg::Imu Mpu6050;

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    turn_on_robot Robot_Control;//Instantiate an object //实例化一个对象
    Robot_Control.Control();
    rclcpp::shutdown();
    return 0;
}
void turn_on_robot::Control()
{ 
    _Last_Time = this->now();

    // 你 main 里直接调用这个函数 → 必须 while 循环
    while(rclcpp::ok())
    {
        try
        {
            _Now = this->now();
            Sampling_Time = (_Now - _Last_Time).seconds();

            // ==========================================
            // ✅ 20ms 定时执行一次（50Hz）
            // ==========================================
            if (Sampling_Time >= 0.02)
            {
                // 计算机器人位姿
                Robot_Pos.X += (Robot_Vel.X * cos(Robot_Pos.Z) - Robot_Vel.Y * sin(Robot_Pos.Z)) * Sampling_Time;
                Robot_Pos.Y += (Robot_Vel.X * sin(Robot_Pos.Z) + Robot_Vel.Y * cos(Robot_Pos.Z)) * Sampling_Time;
                Robot_Pos.Z += Robot_Vel.Z * Sampling_Time;

                // 发布里程计 + TF
                Publish_Odom();
                Publish_ImuSensor();
                _Last_Time = _Now;
            }

            // ==========================================
            // ✅ 你的 main 写法 → 必须加这一行！
            // 处理订阅、回调、TF、串口
            // ==========================================
            rclcpp::spin_some(this->get_node_base_interface());
        }
        catch (const rclcpp::exceptions::RCLError & e )
        {
            RCLCPP_ERROR(this->get_logger(),"error: %s",e.what());	
        }
    }
}

turn_on_robot::turn_on_robot():rclcpp::Node ("szpu_robot")
{
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    Cmd_Vel_Sub = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 2, std::bind(&turn_on_robot::Cmd_Vel_Callback, this, _1));
    RCLCPP_INFO(this->get_logger(),"szpu_robot Data ready"); //Prompt message //提示信息
    odom_publisher= create_publisher<nav_msgs::msg::Odometry>("/wheel/odom",2);
    imu_publisher = create_publisher<sensor_msgs::msg::Imu>("imu", 20);
    // 1. 创建串口配置
    drivers::serial_driver::SerialPortConfig serial_config(
      115200,
      drivers::serial_driver::FlowControl::NONE,
      drivers::serial_driver::Parity::NONE,
      drivers::serial_driver::StopBits::ONE
    );
    try
    {
      io_context_ = std::make_shared<drivers::common::IoContext>(1);
      // 初始化 serial_driver_
      serial_driver_ = std::make_shared<drivers::serial_driver::SerialDriver>(*io_context_);
      serial_driver_->init_port("/dev/wheeltec_controller", serial_config);
      serial_driver_->port()->open();
    
      RCLCPP_INFO(this->get_logger(), "Serial port initialized successfully");
    }
    catch (const std::exception &ex)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize serial port: %s", ex.what());
      return;
    } 
     async_receive_message();  
}
void turn_on_robot::Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
  Send_Data.tx[0]=FRAME_HEADER; //frame head 0x7B 
  Send_Data.tx[2] = 0; //set aside //预留位
  //printf("%f:%f:%f", twist_aux->linear.x,twist_aux->linear.x,twist_aux->angular.z);
 // RCLCPP_INFO(this->get_logger(),"cmd is ready"); 
  //The target velocity of the X-axis of the robot
  //机器人x轴的目标线速度,请填写代码
  short temp=0;
  temp=twist_aux->linear.x*1000;
  Send_Data.tx[4]=temp;
  Send_Data.tx[3]=temp>>8;


  //The target velocity of the Y-axis of the robot
  //机器人y轴的目标线速度，请填写代码
  temp=0;
  temp=twist_aux->linear.y*1000;
  Send_Data.tx[6]=temp;
  Send_Data.tx[5]=temp>>8;
  

  //The target angular velocity of the robot's Z axis
  //机器人z轴的目标角速度请填写代码

  temp=0;
  temp=twist_aux->angular.z*1000;
  Send_Data.tx[8]=temp;
  Send_Data.tx[7]=temp>>8;

  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK); //For the BCC check bits, see the Check_Sum function 
  Send_Data.tx[10]=FRAME_TAIL; //frame tail 0x7D

  // const std::string transmitted_message = "Hello ROS2 SDUT VinciRobot!\n";
  // transmit_data_buffer = std::vector<uint8_t>(transmitted_message.begin(), transmitted_message.end());
  std::vector<uint8_t> transmit_data_buffer(
      Send_Data.tx,
      Send_Data.tx + sizeof(Send_Data.tx)
  );
  try
  {
    if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open())
    {
      serial_driver_->port()->send(transmit_data_buffer);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Serial port not open, cannot send!");
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Serial send failed: %s", e.what());
  }
}
/**************************************
Date: January 28, 2021
Function: Publish the IMU data topic
功能: 发布IMU数据话题
***************************************/
void turn_on_robot::Publish_ImuSensor()
{
  sensor_msgs::msg::Imu Imu_Data_Pub  ; //Instantiate IMU topic data //实例化IMU话题数据
 
  Imu_Data_Pub.header.stamp = this->now();
  Imu_Data_Pub.header.frame_id = "imu_Link"; //IMU corresponds to TF coordinates, which is required to use the robot_pose_ekf feature pack 
                                                //IMU对应TF坐标，使用robot_pose_ekf功能包需要设置此项
  Imu_Data_Pub.orientation.x = Mpu6050.orientation.x; //A quaternion represents a three-axis attitude //四元数表达三轴姿态
  Imu_Data_Pub.orientation.y = Mpu6050.orientation.y; 
  Imu_Data_Pub.orientation.z = Mpu6050.orientation.z;
  Imu_Data_Pub.orientation.w = Mpu6050.orientation.w;
  Imu_Data_Pub.orientation_covariance[0] = 1e6; //Three-axis attitude covariance matrix //三轴姿态协方差矩阵
  Imu_Data_Pub.orientation_covariance[4] = 1e6;
  Imu_Data_Pub.orientation_covariance[8] = 1e-6;
  Imu_Data_Pub.angular_velocity.x = Mpu6050.angular_velocity.x; //Triaxial angular velocity //三轴角速度
  Imu_Data_Pub.angular_velocity.y = Mpu6050.angular_velocity.y;
  Imu_Data_Pub.angular_velocity.z = Mpu6050.angular_velocity.z;
  Imu_Data_Pub.angular_velocity_covariance[0] = 1e6; //Triaxial angular velocity covariance matrix //三轴角速度协方差矩阵
  Imu_Data_Pub.angular_velocity_covariance[4] = 1e6;
  Imu_Data_Pub.angular_velocity_covariance[8] = 1e-6;
  Imu_Data_Pub.linear_acceleration.x = Mpu6050.linear_acceleration.x; //Triaxial acceleration //三轴线性加速度
  Imu_Data_Pub.linear_acceleration.y = Mpu6050.linear_acceleration.y; 
  Imu_Data_Pub.linear_acceleration.z = Mpu6050.linear_acceleration.z;  
  imu_publisher->publish(Imu_Data_Pub); //Pub IMU topic //发布IMU话题
}
void turn_on_robot::Publish_Odom()
{
  //   //Convert the Z-axis rotation Angle into a quaternion for expression 
  //   //把Z轴转角转换为四元数进行表达
  //   tf2::Quaternion q;
  //   q.setRPY(0,0,Robot_Pos.Z);
  //   geometry_msgs::msg::Quaternion odom_quat=tf2::toMsg(q);
  //   geometry_msgs::msg::TransformStamped odom_tf;
  //   nav_msgs::msg::Odometry odom; //Instance the odometer topic data //实例化里程计话题数据
  //   odom.header.stamp = rclcpp::Node::now(); ; 
  //   odom.header.frame_id = "odom"; // Odometer TF parent coordinates //里程计TF父坐标
  //   odom.pose.pose.position.x = Robot_Pos.X; //Position //位置
  //   odom.pose.pose.position.y = Robot_Pos.Y;
  //   odom.pose.pose.position.z = Robot_Pos.Z;
  //   odom.pose.pose.orientation = odom_quat; //Posture, Quaternion converted by Z-axis rotation //姿态，通过Z轴转角转换的四元数

  //   odom.child_frame_id = "base_footprint"; // Odometer TF subcoordinates //里程计TF子坐标
  //   odom.twist.twist.linear.x =  Robot_Vel.X; //Speed in the X direction //X方向速度
  //   odom.twist.twist.linear.y =  Robot_Vel.Y; //Speed in the Y direction //Y方向速度
  //   odom.twist.twist.angular.z = Robot_Vel.Z; //Angular velocity around the Z axis //绕Z轴角速度        
  //   if(Robot_Vel.X== 0&&Robot_Vel.Y== 0&&Robot_Vel.Z== 0)
  //   //If the velocity is zero, it means that the error of the encoder will be relatively small, and the data of the encoder will be considered more reliable
  //   //如果velocity是零，说明编码器的误差会比较小，认为编码器数据更可靠
  //   {
  //       memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
  //       memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    
  //   }
  //    else
  //   //If the velocity of the trolley is non-zero, considering the sliding error that may be brought by the encoder in motion, the data of IMU is considered to be more reliable
  //   //如果小车velocity非零，考虑到运动中编码器可能带来的滑动误差，认为imu的数据更可靠
  //  {
  //   memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
  //   memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));  
 
  //   }
  //   odom_publisher->publish(odom); //Pub odometer topic //发布里程计话题

  //   odom_tf.header.stamp = odom.header.stamp;
  //   odom_tf.header.frame_id = "odom";
  //   odom_tf.child_frame_id = "base_footprint";
  //   odom_tf.transform.translation.x = Robot_Pos.X;
  //   odom_tf.transform.translation.y = Robot_Pos.Y;
  //   odom_tf.transform.translation.z = 0.0; // 2D 机器人通常 z=0
  //   odom_tf.transform.rotation = odom_quat;
  //   tf_broadcaster_->sendTransform(odom_tf);
  //Convert the Z-axis rotation Angle into a quaternion for expression 
//把Z轴转角转换为四元数进行表达
tf2::Quaternion q;
q.setRPY(0,0,Robot_Pos.Z);
geometry_msgs::msg::Quaternion odom_quat=tf2::toMsg(q);
geometry_msgs::msg::TransformStamped odom_tf;
nav_msgs::msg::Odometry odom; //Instance the odometer topic data //实例化里程计话题数据
odom.header.stamp = this->now(); // ✅ 修复时间戳
odom.header.frame_id = "odom"; // Odometer TF parent coordinates //里程计TF父坐标
odom.pose.pose.position.x = Robot_Pos.X; //Position //位置
odom.pose.pose.position.y = Robot_Pos.Y;
odom.pose.pose.position.z = 0.0; // 2D 小车 z 应该固定 0 ❌ 你之前写了 Robot_Pos.Z
odom.pose.pose.orientation = odom_quat; //Posture, Quaternion converted by Z-axis rotation //姿态

odom.child_frame_id = "base_footprint"; // Odometer TF subcoordinates
odom.twist.twist.linear.x =  Robot_Vel.X; //Speed in the X direction
odom.twist.twist.linear.y =  Robot_Vel.Y; //Speed in the Y direction
odom.twist.twist.angular.z = Robot_Vel.Z; //Angular velocity around Z axis        

if(Robot_Vel.X == 0 && Robot_Vel.Y == 0 && Robot_Vel.Z == 0)
{
    memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
    memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
}
else
{
    memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
    memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));  
}

odom_publisher->publish(odom); //Pub odometer topic

/// ===================== 2. ✅ 必须发布 TF！这是你缺失的核心 =====================

// odom_tf.header.stamp = this->now();
// odom_tf.header.frame_id = "odom";    // 父坐标系
// odom_tf.child_frame_id = "base_footprint";// 子坐标系

// // 位置
// odom_tf.transform.translation.x = Robot_Pos.X;
// odom_tf.transform.translation.y = Robot_Pos.Y;
// odom_tf.transform.translation.z = 0.0;

// // 姿态
// odom_tf.transform.rotation = odom_quat;

// // ✅ 发布 TF（这行你之前完全没写！）
// tf_broadcaster_->sendTransform(odom_tf);
}

turn_on_robot::~turn_on_robot()
{
   //对象turn_on_robot结束前向下位机发送停止运动命令
  Send_Data.tx[0]=FRAME_HEADER;
  Send_Data.tx[1] = 0;  
  Send_Data.tx[2] = 0; 

  //The target velocity of the X-axis of the robot //机器人X轴的目标线速度 
  Send_Data.tx[4] = 0;     
  Send_Data.tx[3] = 0;  

  //The target velocity of the Y-axis of the robot //机器人Y轴的目标线速度 
  Send_Data.tx[6] = 0;
  Send_Data.tx[5] = 0;  

  //The target velocity of the Z-axis of the robot //机器人Z轴的目标角速度 
  Send_Data.tx[8] = 0;  
  Send_Data.tx[7] = 0;    
  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK); //Check the bits for the Check_Sum function //校验位，规则参见Check_Sum函数
  Send_Data.tx[10]=FRAME_TAIL; 
  std::vector<uint8_t> transmit_data_buffer(
      Send_Data.tx,
      Send_Data.tx + sizeof(Send_Data.tx)
  );
  try
  {
    if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open())
    {
      serial_driver_->port()->send(transmit_data_buffer);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Serial port not open, cannot send!");
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Serial send failed: %s", e.what());
  }
 // Stm32_Serial.close(); //Close the serial port //关闭串口  
  serial_driver_->port()->close();
  RCLCPP_INFO(this->get_logger(),"Shutting down"); //Prompt message //提示信息
}