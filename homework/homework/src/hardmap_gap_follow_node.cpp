#include "rclcpp/rclcpp.hpp"
#include <string>
#include <vector>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
using std::placeholders::_1;
/// CHECK: include needed ROS msg type headers and libraries

class ReactiveFollowGap : public rclcpp::Node {
// Implement Reactive Follow Gap on the car
// This is just a template, you are free to implement your own node!

public:


    ReactiveFollowGap() : Node("hardmap_reactive_node")
    {
        /// TODO: create ROS subscribers and publishers
    pub_=this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);

    sub_=this->create_subscription<sensor_msgs::msg::LaserScan>(lidarscan_topic,10,std::bind(&ReactiveFollowGap::lidar_callback,this,_1));

    L_=1080;
    start_find_=250;
    end_find_=830;
    bubble_idx_=2;
    rb_=0.5;
    threshold_=3;
    prev_steer_=0.0;
    bubble_val_=5.0;
    }

private:
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";
    /// TODO: create ROS subscribers and publishers

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_;
    int L_, start_find_, end_find_, bubble_idx_;
    float rb_, threshold_,  prev_steer_,bubble_val_;
 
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
    void find_max_gap(float* ranges, int* indice, size_t& gap_size_out, int&count_gap_out)
    {    
    std::vector<int> gap_index;                  //gap에 해당하는 개별 인덱스로 이루어진 베거
    std::vector<std::vector<int>> index_vector;  //gap(벡터)을 벡터로 저장        
    size_t max_index_size=0;                     //index_vector 안의 gap 벡터들 중에 벡터의 크기가 가장 큰 원소의 인덱스 찾기위한 변수
    int max_vector_index=-1;                        //index_vector안의 gap이 max size인 벡터의 인덱스
    std::vector<int> max_gap;                    //max gap에 해당하는 인덱스로 이루어진 벡터
    // Return the start index & end index of the max gap in free_space_ranges
    for (int i=start_find_;i<=end_find_;i++){
    if (ranges[i] > threshold_){
        gap_index.push_back(i);
        }
    else {                                        
        if(!gap_index.empty()){
        if (gap_index.size()>5){                  //////////////////////////////////////////////gap노이즈 제거
        index_vector.push_back(gap_index);
        }
        gap_index.clear();
        }
        }
    }
    if (!gap_index.empty()) {                   //마지막에 장애물이 안나올 경우 gap_index가 index_vector에 안담기므로 처리해야함
    index_vector.push_back(gap_index);
    }
    RCLCPP_INFO(this->get_logger(), "=== Found %ld gaps ===", index_vector.size());

    for (size_t i = 0; i < index_vector.size(); i++) {
    int start_idx = index_vector[i].front();
    int end_idx = index_vector[i].back();
    int gap_size = index_vector[i].size();
    RCLCPP_INFO(this->get_logger(),
        "Gap [%ld]: Start=%d, End=%d, Size=%d",
        i, start_idx, end_idx, gap_size);
    }

    for (size_t i=0; i<index_vector.size();i++){
    size_t curr_index_size=index_vector[i].size();
    if (curr_index_size>max_index_size){
        max_index_size=curr_index_size;
        max_vector_index=i;
    }
    }
    max_gap=index_vector[max_vector_index];
    count_gap_out=index_vector.size();
    RCLCPP_INFO(this->get_logger(), ">>> Selected MAX GAP: Gap [%d] (Size: %zu)", max_vector_index, max_index_size);
    indice[0]=max_gap.front();
    indice[1]=max_gap.back();
    gap_size_out = max_index_size;
    return;
    }


    void find_best_point(float* ranges, int* indice)
    {  
    // Start_i & end_i are start and end indicies of max-gap range, respectively
    // Return index of best point in ranges
    // Naive: Choose the furthest point within ranges and go there
    int start_i=indice[0];
    int end_i=indice[1];
    double long_dist=-1;
    int long_idx=(start_i + end_i)/2;
    for (int i=start_i;i<=end_i;i++){
    if (ranges[i] > long_dist && std::abs(ranges[i] - long_dist)<0.01f ) { //필터를 안하면 best_point index가 큰값으로만 나옴 && std::abs(ranges[i] - long_dist)<0.01f
    long_dist = ranges[i];
    long_idx = i;
    }
    //else if (std::abs(ranges[i] - long_dist) < 0.001f) {// 거리가 거의비슷하면
    //int mid = (start_i + end_i) / 2;
    //if (std::abs(i - mid) < std::abs(long_idx - mid)) {
    //long_idx = i;
    //}
    //}
    }
    indice[2]=long_idx;
   
    return;
    }


    void lidar_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
    {
    int indice[3] = {0,0,0};
    std::vector<float> msg_ranges = scan_msg->ranges;
    // Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message

    /// TODO:
    // Find closest point to LiDAR
    preprocess_lidar(msg_ranges.data());
    auto min_dist=min_element(msg_ranges.begin(), msg_ranges.end());
    float closest_dist=*min_dist;
    int closest_idx = std::distance(msg_ranges.begin(), min_dist);
    // Eliminate all points inside 'bubble' (set them to zero)
    float alpha= std::atan2(rb_, closest_dist);
    for (int i=0; i<1080; i++){
        float angle_i = scan_msg->angle_min + (i * scan_msg->angle_increment);
        float angle_closest = scan_msg->angle_min + (closest_idx * scan_msg->angle_increment);
        if (std::abs(angle_i - angle_closest) < alpha) {
        msg_ranges[i] = 0.0;
        }
    }

    // Find max length gap
    size_t current_gap_size = 0;
    int count_gap=0;
    find_max_gap(msg_ranges.data(),indice,current_gap_size,count_gap);
    // Find the best point in the gap
    find_best_point(msg_ranges.data(),indice);
    // Publish Drive message
    auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
    float steer = scan_msg->angle_min + indice[2] * scan_msg->angle_increment;
    RCLCPP_INFO(this->get_logger(), "best gap point %d",indice[2]);

    if (std::abs(steer) > 0.2 ){  //급격하게 꺾일떄보정
    drive_msg.drive.speed = 1.5;
    }
    else if(std::abs(steer) > 0.1 ) {
    drive_msg.drive.speed = 3.0;
    }
    else if (current_gap_size>390 && int(scan_msg->ranges[indice[2]])>8 && count_gap==1 && abs(steer-prev_steer_)<M_PI/30){ //크게 길 뚫려있고 아까게산한 long 인덱스에 해당하는 길이가 9보다클때                                                                                                                        
    drive_msg.drive.speed = 8.0;                                                                                           //직선구간에서 그리고 이전각과의 차이가적으면 속도 6
    }
    else{
    drive_msg.drive.speed = 6.0;
    }
 

    drive_msg.drive.steering_angle = steer;

    RCLCPP_INFO(this->get_logger(), "Now speed %f",drive_msg.drive.speed);
    RCLCPP_INFO(this->get_logger(), "Now steer %f previos steer %f",prev_steer_,drive_msg.drive.steering_angle);
    prev_steer_= steer;
    pub_->publish(drive_msg);


    }
};
int main(int argc, char ** argv) {
rclcpp::init(argc, argv);
rclcpp::spin(std::make_shared<ReactiveFollowGap>());
rclcpp::shutdown();
return 0;
}
