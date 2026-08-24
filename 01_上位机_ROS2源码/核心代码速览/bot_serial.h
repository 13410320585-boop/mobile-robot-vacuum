#ifndef bot_serial
#define bot_serial
#include <rclcpp/rclcpp.hpp>
#include "serial_driver/serial_driver.hpp"
#include <string>
#include <stdio.h>
#include "geometry_msgs/msg/twist.hpp"
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

extern sensor_msgs::msg::Imu Mpu6050;
#define GYROSCOPE_RATIO   0.00026644f
//Relates to the range set by the IMU accelerometer, range is ±2g, corresponding data range is ±32768
//Accelerometer original data conversion bit m/s^2 units, 32768/2g=32768/19.6=1671.84	
//与IMU加速度计设置的量程有关，量程±2g，对应数据范围±32768
//加速度计原始数据转换位m/s^2单位，32768/2g=32768/19.6=1671.84
#define ACCEl_RATIO 	  1671.84f  	
//宏定义
#define SEND_DATA_CHECK   1          //Send data check flag bits //发送数据校验标志位
#define READ_DATA_CHECK   0          //Receive data to check flag bits //接收数据校验标志位
#define FRAME_HEADER      0X7B       //Frame head //帧头
#define FRAME_TAIL        0X7D       //Frame tail //帧尾
#define RECEIVE_DATA_SIZE 24         //The length of the data sent by the lower computer //下位机发送过来的数据的长度
#define SEND_DATA_SIZE    11         //The length of data sent by ROS to the lower machine //ROS向下位机发送的数据的长度
#define PI 				  3.1415926f //PI //圆周率
using std::placeholders::_1;
const double odom_pose_covariance[36]   = {1e-3,    0,    0,   0,   0,    0, 
  0, 1e-3,    0,   0,   0,    0,
  0,    0,  1e6,   0,   0,    0,
  0,    0,    0, 1e6,   0,    0,
  0,    0,    0,   0, 1e6,    0,
  0,    0,    0,   0,   0,  1e3 };

const double odom_pose_covariance2[36]  = {1e-9,    0,    0,   0,   0,    0, 
  0, 1e-3, 1e-9,   0,   0,    0,
  0,    0,  1e6,   0,   0,    0,
  0,    0,    0, 1e6,   0,    0,
  0,    0,    0,   0, 1e6,    0,
  0,    0,    0,   0,   0, 1e-9 };

const double odom_twist_covariance[36]  = {1e-3,    0,    0,   0,   0,    0, 
  0, 1e-3,    0,   0,   0,    0,
  0,    0,  1e6,   0,   0,    0,
  0,    0,    0, 1e6,   0,    0,
  0,    0,    0,   0, 1e6,    0,
  0,    0,    0,   0,   0,  1e3 };
  
const double odom_twist_covariance2[36] = {1e-9,    0,    0,   0,   0,    0, 
  0, 1e-3, 1e-9,   0,   0,    0,
  0,    0,  1e6,   0,   0,    0,
  0,    0,    0, 1e6,   0,    0,
  0,    0,    0,   0, 1e6,    0,
  0,    0,    0,   0,   0, 1e-9} ;
typedef struct _RECEIVE_DATA_     
{
    uint8_t rx[RECEIVE_DATA_SIZE];
    uint8_t Flag_Stop;
    unsigned char Frame_Header;
    float X_speed;  
    float Y_speed;  
    float Z_speed;  	
    unsigned char Frame_Tail;
}RECEIVE_DATA;
//ROS向下位机发送数据的结构体
typedef struct _SEND_DATA_  
{
	  uint8_t tx[SEND_DATA_SIZE];
		float X_speed;	       
		float Y_speed;           
		float Z_speed;         
		unsigned char Frame_Tail; 
}SEND_DATA;
typedef struct __Vel_Pos_Data_
{
	float X;
	float Y;
	float Z;
}Vel_Pos_Data;
typedef struct __MPU6050_DATA_
{
	short accele_x_data; 
	short accele_y_data; 	
	short accele_z_data; 
  short gyros_x_data; 
	short gyros_y_data; 	
	short gyros_z_data; 

}MPU6050_DATA;
class turn_on_robot : public rclcpp::Node
{
	public:
		turn_on_robot();  //Constructor //构造函数
		~turn_on_robot(); //Destructor //析构函数
		void Control();   //Loop control code //循环控制代码
		//serial::Serial Stm32_Serial; //Declare a serial object //声明串口对象
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_; 
	private:
    rclcpp::TimerBase::SharedPtr odom_timer_; // 20ms 定时器
  
    std::shared_ptr<drivers::common::IoContext> io_context_;
    std::shared_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
   // std::vector<uint8_t> transmit_data_buffer = std::vector<uint8_t>(1024); // 发送缓冲区
		rclcpp::Time _Now, _Last_Time;  //Time dependent, used for integration to find displacement (mileage) //时间相关，用于积分求位移(里程)
		rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr Cmd_Vel_Sub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher; 
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;
    //Initialize the topic subscriber //初始化话题订阅者
    float Sampling_Time;         //Sampling time, used for integration to find displacement (mileage) //采样时间，用于积分求位移(里程)
    Vel_Pos_Data Robot_Vel;
    Vel_Pos_Data Robot_Pos;
    RECEIVE_DATA Receive_Data; //The serial port receives the data structure //串口接收数据结构体
    SEND_DATA Send_Data;       //The serial port sends the data structure //串口发送数据结构体 
    MPU6050_DATA Mpu6050_Data; //IMU data //IMU数据
    unsigned char Check_Sum(unsigned char Count_Number,unsigned char mode);
    void Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr twist_aux);
    void Publish_Odom();      //Pub the speedometer topic //发布里程计话题 
    void Publish_ImuSensor();
    short IMU_Trans(uint8_t Data_High,uint8_t Data_Low);
    float Odom_Trans(uint8_t Data_High,uint8_t Data_Low);
    void async_receive_message() ;

 
    };
 void turn_on_robot::async_receive_message()  //创建一个函数更方便重新调用
  {
    auto port = serial_driver_->port();
    static int count;
    // 设置接收回调函数
    port->async_receive([this](const std::vector<uint8_t> &data,const size_t &size) 
    {
        if (size > 0)
        {
            // 处理接收到的数据
            std::string received_message(data.begin(), data.begin() + size);
           

          //  RCLCPP_INFO(this->get_logger(), "Received Hex: %s | size: %zu", hex_stream.str().c_str(), size);
            //RCLCPP_INFO(this->get_logger(), "Received: %s (%ld bytes)", received_message.c_str(),size);
            for (size_t i = 0; i < size; i++)
            {
                uint8_t byte = data[i];

                // 你原来的接收逻辑（逐字节处理）
                uint8_t Receive_Data_Pr[1] = {byte};

                Receive_Data.rx[count] = Receive_Data_Pr[0];
                Receive_Data.Frame_Header = Receive_Data.rx[0];
                Receive_Data.Frame_Tail = Receive_Data.rx[23];

                if (Receive_Data_Pr[0] == FRAME_HEADER || count > 0)
                    count++;
                else
                    count = 0;

                if (count == 24)
                {
                    count = 0;
                    if (Receive_Data.Frame_Tail == FRAME_TAIL)
                    {
                        uint8_t check = Check_Sum(22, READ_DATA_CHECK);
                        if (check == Receive_Data.rx[22])
                        {
                            // 解析成功
                            Receive_Data.Flag_Stop = Receive_Data.rx[1];
                            Robot_Vel.X = Odom_Trans(Receive_Data.rx[2], Receive_Data.rx[3]);
                            Robot_Vel.Y = Odom_Trans(Receive_Data.rx[4], Receive_Data.rx[5]);
                            Robot_Vel.Z = Odom_Trans(Receive_Data.rx[6], Receive_Data.rx[7]);
                            Mpu6050_Data.accele_x_data = IMU_Trans(Receive_Data.rx[8],Receive_Data.rx[9]);   //Get the X-axis acceleration of the IMU     //获取IMU的X轴加速度  
                            Mpu6050_Data.accele_y_data = IMU_Trans(Receive_Data.rx[10],Receive_Data.rx[11]); //Get the Y-axis acceleration of the IMU     //获取IMU的Y轴加速度
                            Mpu6050_Data.accele_z_data = IMU_Trans(Receive_Data.rx[12],Receive_Data.rx[13]); //Get the Z-axis acceleration of the IMU     //获取IMU的Z轴加速度
                            Mpu6050_Data.gyros_x_data = IMU_Trans(Receive_Data.rx[14],Receive_Data.rx[15]);  //Get the X-axis angular velocity of the IMU //获取IMU的X轴角速度  
                            Mpu6050_Data.gyros_y_data = IMU_Trans(Receive_Data.rx[16],Receive_Data.rx[17]);  //Get the Y-axis angular velocity of the IMU //获取IMU的Y轴角速度  
                            Mpu6050_Data.gyros_z_data = IMU_Trans(Receive_Data.rx[18],Receive_Data.rx[19]);  //Get the Z-axis angular velocity of the IMU //获取IMU的Z轴角速度  
                            //Linear acceleration unit conversion is related to the range of IMU initialization of STM32, where the range is ±2g=19.6m/s^2
                            //线性加速度单位转化，和STM32的IMU初始化的时候的量程有关,这里量程±2g=19.6m/s^2
                            Mpu6050.linear_acceleration.x = Mpu6050_Data.accele_x_data / ACCEl_RATIO;
                            Mpu6050.linear_acceleration.y = Mpu6050_Data.accele_y_data / ACCEl_RATIO;
                            Mpu6050.linear_acceleration.z = Mpu6050_Data.accele_z_data / ACCEl_RATIO;
                            //The gyroscope unit conversion is related to the range of STM32's IMU when initialized. Here, the range of IMU's gyroscope is ±500°/s
                            //Because the robot generally has a slow Z-axis speed, reducing the range can improve the accuracy
                            //陀螺仪单位转化，和STM32的IMU初始化的时候的量程有关，这里IMU的陀螺仪的量程是±500°/s
                            //因为机器人一般Z轴速度不快，降低量程可以提高精度
                            Mpu6050.angular_velocity.x =  Mpu6050_Data.gyros_x_data * GYROSCOPE_RATIO;
                            Mpu6050.angular_velocity.y =  Mpu6050_Data.gyros_y_data * GYROSCOPE_RATIO;
                            Mpu6050.angular_velocity.z =  Mpu6050_Data.gyros_z_data * GYROSCOPE_RATIO;

                            RCLCPP_INFO(this->get_logger(), "✅ Frame success! Vel: %.2f %.2f %.2f",
                                        Robot_Vel.X, Robot_Vel.Y, Robot_Vel.Z);
                        }
                    }
                }
            }
        }
        // 继续监听新的数据
        async_receive_message();
    }
    );
  }
short turn_on_robot::IMU_Trans(uint8_t Data_High,uint8_t Data_Low)
{
  short transition_16;
  transition_16 = 0;
  transition_16 |=  Data_High<<8;   
  transition_16 |=  Data_Low;
  return transition_16;     
}
float turn_on_robot::Odom_Trans(uint8_t Data_High,uint8_t Data_Low)
{
  float data_return;
  short transition_16;
  transition_16 = 0;
  transition_16 |=  Data_High<<8;  //Get the high 8 bits of data   //获取数据的高8位
  transition_16 |=  Data_Low;      //Get the lowest 8 bits of data //获取数据的低8位
  data_return   =  (transition_16 / 1000)+(transition_16 % 1000)*0.001; // The speed unit is changed from mm/s to m/s //速度单位从mm/s转换为m/s
  return data_return;
}
unsigned char turn_on_robot::Check_Sum(unsigned char Count_Number,unsigned char mode)
{
    unsigned char check_sum=0,k;
    if(mode==0) //Receive data mode 
    {
        for(k=0;k<Count_Number;k++)
        {
            check_sum=check_sum^Receive_Data.rx[k]; //By bit or by bit //按位异或
        }
    }
    if(mode==1) //Send data mode 
    {
        for(k=0;k<Count_Number;k++)
        {
            check_sum=check_sum^Send_Data.tx[k]; //By bit or by bit //按位异或
        }
    }
    return check_sum; //Returns the bitwise XOR result //返回按位异或结果
}


#endif