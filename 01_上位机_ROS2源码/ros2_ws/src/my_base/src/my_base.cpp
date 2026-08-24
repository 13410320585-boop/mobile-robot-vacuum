#include "bot_serial.h"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    turn_on_robot Robot_Control;//Instantiate an object //实例化一个对象
    Robot_Control.Control();
    rclcpp::shutdown();
    return 0;
}

void turn_on_robot::Control()
{ 
    _Last_Time=rclcpp::Node::now();
    while(rclcpp::ok())
    {
        try
        {
             _Now = rclcpp::Node::now();
             Sampling_Time = (_Now - _Last_Time).seconds(); 
             if (true == Get_Sensor_Data_New()) 
             {
                printf("new!");
                Robot_Vel.X=-Robot_Vel.X;
                 Robot_Pos.X+=(Robot_Vel.X * cos(Robot_Pos.Z) - Robot_Vel.Y * sin(Robot_Pos.Z)) * Sampling_Time;
                 //RCLCPP_INFO(this->get_logger(),"RobotX:%X",Robot_Pos.X);
                
            //     // 计算X方向的位移，单位：m
                 Robot_Pos.Y+=(Robot_Vel.X * sin(Robot_Pos.Z) + Robot_Vel.Y * cos(Robot_Pos.Z)) * Sampling_Time; 
            //    //计算Y方向的位移，单位：m
                 Robot_Pos.Z+=Robot_Vel.Z * Sampling_Time; 
             //绕Z轴的角位移，单位：rad 
                 Publish_Odom();      
                 _Last_Time = _Now;
             }
             
            rclcpp::spin_some(this->get_node_base_interface());
        }
        catch (const rclcpp::exceptions::RCLError & e )
        {
            RCLCPP_ERROR(this->get_logger(),"unexpectedly failed whith %s",e.what());	
        }
    }
}

turn_on_robot::turn_on_robot():rclcpp::Node ("wheeltec_robot")
{
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    Cmd_Vel_Sub = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 2, std::bind(&turn_on_robot::Cmd_Vel_Callback, this, _1));
     RCLCPP_INFO(this->get_logger(),"wheeltec_robot Data ready");
     odom_publisher= create_publisher<nav_msgs::msg::Odometry>("odom",2);
     
     blower_service_ = this->create_service<std_srvs::srv::SetBool>(
         "/set_blower", 
         std::bind(&turn_on_robot::blower_callback, this, 
                   std::placeholders::_1, 
                   std::placeholders::_2));
     RCLCPP_INFO(this->get_logger(),"Blower service /set_blower created");
     
     try
     { 
         Stm32_Serial.setPort("/dev/wheeltec_controller");
         Stm32_Serial.setBaudrate(115200);
         serial::Timeout _time = serial::Timeout::simpleTimeout(2000);
         Stm32_Serial.setTimeout(_time);
         Stm32_Serial.open();
     }
     catch (serial::IOException& e)
     {
         std::cerr<<e.what()<<std::endl;
         RCLCPP_ERROR(this->get_logger(),"wheeltec_robot can not open serial port,Please check the serial port cable! ");
     }
     if(Stm32_Serial.isOpen())
     {
         RCLCPP_INFO(this->get_logger(),"wheeltec_robot serial port opened");
     }
}

void turn_on_robot::Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
  Send_Data.tx[0] = FRAME_HEADER;
  Send_Data.tx[1] = 0;

  // 普通运动控制帧，不控制鼓风机
  Send_Data.tx[2] = 0x00;

  short temp = 0;

  temp = -twist_aux->linear.x * 1000;
  Send_Data.tx[4] = temp;
  Send_Data.tx[3] = temp >> 8;

  temp = twist_aux->linear.y * 1000;
  Send_Data.tx[6] = temp;
  Send_Data.tx[5] = temp >> 8;

  temp = twist_aux->angular.z * 1000;
  Send_Data.tx[8] = temp;
  Send_Data.tx[7] = temp >> 8;

  Send_Data.tx[9]  = Check_Sum(9, SEND_DATA_CHECK);
  Send_Data.tx[10] = FRAME_TAIL;

  try
  {
    Stm32_Serial.write(Send_Data.tx, sizeof(Send_Data.tx)); 
  }
  catch (serial::IOException& e)   
  {
    RCLCPP_ERROR(this->get_logger(), "Unable to send data through serial port"); 
  }
}

void turn_on_robot::Send_Blower_Command(bool enable)
{
    uint8_t blower_frame[11];

    blower_frame[0] = FRAME_HEADER;
    blower_frame[1] = 0;

    // 0xA1 = 开鼓风机，0xA0 = 关鼓风机
    blower_frame[2] = enable ? 0xA1 : 0xA0;

    blower_frame[3] = 0;
    blower_frame[4] = 0;
    blower_frame[5] = 0;
    blower_frame[6] = 0;
    blower_frame[7] = 0;
    blower_frame[8] = 0;

    unsigned char check_sum = 0;
    for(int k = 0; k < 9; k++)
    {
        check_sum ^= blower_frame[k];
    }

    blower_frame[9]  = check_sum;
    blower_frame[10] = FRAME_TAIL;

    try
    {
        Stm32_Serial.write(blower_frame, sizeof(blower_frame));
        RCLCPP_INFO(this->get_logger(), "Blower command sent: %s", enable ? "ON" : "OFF");
    }
    catch (serial::IOException& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to send blower command");
    }
}

void turn_on_robot::blower_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                     std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    if (!Stm32_Serial.isOpen()) {
        response->success = false;
        response->message = "Serial port not open";
        RCLCPP_ERROR(this->get_logger(), "Cannot control blower: serial port not open");
        return;
    }
    
    Send_Blower_Command(request->data);
    
    response->success = true;
    response->message = request->data ? "Blower turned ON" : "Blower turned OFF";
    
    RCLCPP_INFO(this->get_logger(), "Blower service called: %s", request->data ? "ON" : "OFF");
}

void turn_on_robot::Publish_Odom()
{
     tf2::Quaternion q;
     q.setRPY(0,0,Robot_Pos.Z);
     geometry_msgs::msg::Quaternion odom_quat=tf2::toMsg(q);
     geometry_msgs::msg::TransformStamped odom_tf;
    nav_msgs::msg::Odometry odom;
     odom.header.stamp = rclcpp::Node::now(); ; 
     odom.header.frame_id = "odom";
     odom.pose.pose.position.x = Robot_Pos.X;
     odom.pose.pose.position.y = Robot_Pos.Y;
     odom.pose.pose.position.z = Robot_Pos.Z;
     odom.pose.pose.orientation = odom_quat;

     odom.child_frame_id = "base_footprint";
     odom.twist.twist.linear.x =  Robot_Vel.X;
     odom.twist.twist.linear.y =  Robot_Vel.Y;
     odom.twist.twist.angular.z = Robot_Vel.Z;        
     if(Robot_Vel.X== 0&&Robot_Vel.Y== 0&&Robot_Vel.Z== 0)
     {
         memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
         memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    
     }
      else
    {
     memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
     memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));  
 
     }
     odom_publisher->publish(odom);

     odom_tf.header.stamp = odom.header.stamp;
     odom_tf.header.frame_id = "odom";
     odom_tf.child_frame_id = "base_footprint";
     odom_tf.transform.translation.x = Robot_Pos.X;
     odom_tf.transform.translation.y = Robot_Pos.Y;
     odom_tf.transform.translation.z = 0.0;
     odom_tf.transform.rotation = odom_quat;
     tf_broadcaster_->sendTransform(odom_tf);
}
