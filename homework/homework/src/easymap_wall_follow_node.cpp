#include "rclcpp/rclcpp.hpp"
#include <string>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include <cmath>
#include <vector>
#include <algorithm>

class WallFollow : public rclcpp::Node {

public:
    WallFollow() : Node("wall_follow_node")
    {
        // TODO: create ROS subscribers and publishers
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            lidarscan_topic, 10, std::bind(&WallFollow::scan_callback, this, std::placeholders::_1));
        
        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            drive_topic, 10);
    }

private:
    // PID CONTROL PARAMS
    // TODO: double kp =
    double kp = 1.0;
    // TODO: double kd =
    double kd = 0.01;
    // TODO: double ki =
    double ki = 0.001;
    double servo_offset = 0.0;
    double prev_error = 0.0;
    double error = 0.0;
    double integral = 0.0;
    bool prev_direction_input=true;
    double bubble_val_=5.0;
    int L_=1080;

    // Scan parameters stored for helper functions
    double angle_min_ = 0.0;
    double angle_max_ = 0.0;
    double angle_increment_ = 0.0;
    size_t ranges_size_ = 0;
    double lidar_max=0.0;
    // Topics
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";
    /// TODO: create ROS subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;



    void preprocess_lidar(float* ranges)
    {  
    // Preprocess the LiDAR scan array. Expert implementation includes:
    // 1.Setting each value to the mean over some window
    // 2.Rejecting high values (eg. > 3m)


    for (int i=0;i<1080;i++){
    if (ranges[i]>bubble_val_|| std::isinf(ranges[i]) || std::isnan(ranges[i])){
        ranges[i]=bubble_val_;
        }
    }
    std::vector<float> mean_ranges = std::vector<float>(1080, 0.0f);
    for (int i=0;i<L_; i++){
    double mean;
    if (i>0 && i<L_-1){
        mean = (ranges[i-1]+ranges[i]+ranges[i+1])/3;
        }
    else if (i==0){
        mean = (ranges[i]+ranges[i+1])/2;
        }
    else if (i==L_-1){
        mean = (ranges[i-1]+ranges[i])/2;    
    }
    mean_ranges[i]= mean;
    }
   
   
    for (int i = 0; i < L_; i++) {
    ranges[i] = mean_ranges[i];
    }


    return;

    }
    double get_range(float* range_data, double angle)
    {
        /*
        Simple helper to return the corresponding range measurement at a given angle. Make sure you take care of NaNs and infs.

        Args:
            range_data: single range array from the LiDAR
            angle: between angle_min and angle_max of the LiDAR

        Returns:
            range: range measurement in meters at the given angle
        */

        // TODO: implement
        int index = static_cast<int>((angle - angle_min_) / angle_increment_);

        if (index < 0) index = 0;
        if (index >= static_cast<int>(ranges_size_)) index = ranges_size_ - 1;

        double range = range_data[index];

        if (std::isnan(range)) {
            return 0.0;
        }else if (std::isinf(range)){

            return lidar_max;
        }
        return range;
    }

    double get_error(float* range_data, double dist, bool direction)
    {
        /*
        Calculates the error to the wall. Follow the wall to the left (going counter clockwise in the Levine loop). You potentially will need to use get_range()

        Args:
            range_data: single range array from the LiDAR
            dist: desired distance to the wall

        Returns:
            error: calculated error
        */

        // TODO:implement
        double theta = 70 * M_PI / 180.0;
        double angle_b = 0; 
        double angle_a = 0;
        if (direction){
        angle_b = -90 * M_PI / 180.0; 
        angle_a = angle_b + theta;
        }else{
        angle_b = 90 * M_PI / 180.0; 
        angle_a = angle_b - theta;
        }

        double b = get_range(range_data, angle_b);
        double a = get_range(range_data, angle_a);

        double alpha = std::atan((a * std::cos(theta) - b) / (a * std::sin(theta)));
        double current_dist = b * std::cos(alpha);

        double lookahead_dist = 0.8; 
        double projected_dist = current_dist + lookahead_dist * std::sin(alpha);

        return dist - projected_dist;
    }
    
    bool decide_direction(float* range_data)// 어느쪽 벽을 인식할지 결정
    {
    int fov=40;
    double avr_left_dist=0;
    double avr_right_dist=0;
    int right_center_idx = static_cast<int>((-M_PI/2-angle_min_)/angle_increment_);
    int left_center_idx  = static_cast<int>(( M_PI/2-angle_min_)/angle_increment_);
    for (int i=left_center_idx-fov;i<left_center_idx+fov;i++){
        avr_left_dist+=range_data[i];
    }
    for (int i=right_center_idx-fov;i<right_center_idx+fov;i++){
        avr_right_dist+=range_data[i];
    }
    if (avr_left_dist>=avr_right_dist){
        return true;
    }else{
        return false;
    }
    }


    void pid_control(double error, double velocity, bool direction,double&steer_angle)
    {
        /*
        Based on the calculated error, publish vehicle control

        Args:
            error: calculated error
            velocity: desired velocity

        Returns:
            None
        */
        // TODO: Use kp, ki & kd to implement a PID controller
        integral += error;
        double derivative = error - prev_error;
        prev_error = error;

        double angle = (kp * error + ki * integral + kd * derivative);
        if (!direction){
            angle=-angle;
        }
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        // TODO: fill in drive message and publish
        drive_msg.header.stamp = this->now();
        drive_msg.header.frame_id = "laser";
        steer_angle=angle;
        drive_msg.drive.steering_angle = angle;
        drive_msg.drive.speed = velocity;
        RCLCPP_INFO(this->get_logger(), ">>> steering [%f] direction : %s", angle, direction ? "RIGHT" : "LEFT");

        drive_pub_->publish(drive_msg);
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {
        /*
        Callback function for LaserScan messages. Calculate the error and publish the drive message in this function.

        Args:
            msg: Incoming LaserScan message

        Returns:
            None
        */
        angle_min_ = scan_msg->angle_min;
        angle_max_ = scan_msg->angle_max;
        angle_increment_ = scan_msg->angle_increment;
        ranges_size_ = scan_msg->ranges.size();
        lidar_max=scan_msg->range_max;
        double desired_dist=0.8;
        double now_angle=0.0;
        float* range_ptr = const_cast<float*>(scan_msg->ranges.data());
        preprocess_lidar(range_ptr);
        bool direction_input;
        if (abs(now_angle)<0.01){     //////////////////// 코너링때 불필요하게 기준 방향 바꿀필요없으므로 필터링
        direction_input=decide_direction(range_ptr);
        }else{
        direction_input=prev_direction_input;  ////// 코너링 중이면 이전 기준그대로유지
        }
        if (!direction_input==prev_direction_input){
            integral=0;     ///////////////// 방향바뀌게되면 초기화
        }
        double error=get_error(range_ptr,desired_dist,direction_input);
        double velocity = 0.0; // TODO: calculate desired car velocity based on error
        if (std::abs(error) < 0.1) { 
            velocity = 6; 
        } else if (std::abs(error) < 0.5) {
            velocity = 4;
        } else {
            velocity = 3;
        }
        prev_direction_input = direction_input;

        // TODO: actuate the car with PID
        pid_control(error, velocity,direction_input,now_angle);
    }

};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallFollow>());
    rclcpp::shutdown();
    return 0;
}