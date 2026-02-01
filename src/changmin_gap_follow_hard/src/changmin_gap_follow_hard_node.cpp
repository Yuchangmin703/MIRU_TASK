#include "rclcpp/rclcpp.hpp"
#include <string>
#include <vector>
#include <limits>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include <cmath>

float pi = M_PI;

/// CHECK: include needed ROS msg type headers and libraries

class ReactiveFollowGap : public rclcpp::Node {
// Implement Reactive Follow Gap on the car
// This is just a template, you are free to implement your own node!

public:
    ReactiveFollowGap() : Node("reactive_node")
    {
        /// TODO: create ROS subscribers and publishers
        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            drive_topic, 10
        );
        laser_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "/processed_lidar", 10
        );
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            lidarscan_topic, 10,
            std::bind(&ReactiveFollowGap::lidar_callback, this, std::placeholders::_1)
        );

        dot_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "/best_point_marker", 10
        );
    }

private:
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";

    /// TODO: create ROS subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr dot_pub_;

    void preprocess_lidar(float* ranges){   
        // Preprocess the LiDAR scan array. Expert implementation includes:
        // 1.Setting each value to the mean over some window
        // 2.Rejecting high values (eg. > 3m)
        float mean_ranges[1080];
        for (int i = 0; i < 1080; i++){
            int count = 0;
            mean_ranges[i] = 0.0;
            for (int j = i-2; j <= i+2; j++){
                if (j < 0 || j >= 1080){
                    continue;
                }
                if (std::isnan(ranges[j] ) || std::isinf(ranges[j])){
                    continue;
                }
                mean_ranges[i] += ranges[j];
                count++;
            }
            mean_ranges[i] /= count;
            if (mean_ranges[i] > 4.5){
                ranges[i] = 4.5;
            } 
            else {
                ranges[i] = mean_ranges[i];
            }
        }

        return;
    }

    void find_max_gap(float* ranges, int* indice){
        // Return the start index & end index of the max gap in free_space_ranges
        int max_start = 0;
        int max_end = 0;
        int max_length = 0;
        int count = 0;
        if (ranges[540] <= 2.5 && ranges[540] > 0.0){
            for (int i = 180; i < 465; i += count){
                if (ranges[i] < 4.5){
                    count = 1;
                    continue;
                }
                else
                count = 0;
                do{
                    count++;
                } while (i + count < 465 && ranges[i + count] >= 4.5 && ranges[i + count] - ranges[i + count - 1] < 0.1 && ranges[i + count] - ranges[i + count - 1] > -0.1);
                if (count > max_length){
                    max_length = count;
                    max_start = i;
                    max_end = i + count - 1;
                    
                }
            }
            for (int i = 650; i < 900; i += count){
                if (ranges[i] < 4.5){
                    count = 1;
                    continue;
                }
                else
                count = 0;
                do{
                    count++;
                } while (i + count < 900 && ranges[i + count] >= 4.5 && ranges[i + count] - ranges[i + count - 1] < 0.1 && ranges[i + count] - ranges[i + count - 1] > -0.1);
                if (count > max_length){
                    max_length = count;
                    max_start = i;
                    max_end = i + count - 1;
                    
                }
            }
        }
        else{
            for (int i = 465; i < 650; i += count){
                if (ranges[i] < 4.5){
                    count = 1;
                    continue;
                }
                else
                count = 0;
                do{
                    count++;
                } while (i + count < 650 && ranges[i + count] >= 4.5 && ranges[i + count] - ranges[i + count - 1] < 0.1 && ranges[i + count] - ranges[i + count - 1] > -0.1);
                if (count > max_length){
                    max_length = count;
                    max_start = i;
                    max_end = i + count - 1;
                    
                }
            }
        }
        if (max_length == 0){
            for (int i = 180; i < 465; i += count){
                if (ranges[i] < 4.5){
                    count = 1;
                    continue;
                }
                else
                count = 0;
                do{
                    count++;
                } while (i + count < 465 && ranges[i + count] >= 4.5 && ranges[i + count] - ranges[i + count - 1] < 0.1 && ranges[i + count] - ranges[i + count - 1] > -0.1);
                if (count > max_length){
                    max_length = count;
                    max_start = i;
                    max_end = i + count - 1;
                    
                }
            }
            for (int i = 650; i < 900; i += count){
                if (ranges[i] < 4.5){
                    count = 1;
                    continue;
                }
                else
                count = 0;
                do{
                    count++;
                } while (i + count < 900 && ranges[i + count] >= 4.5 && ranges[i + count] - ranges[i + count - 1] < 0.1 && ranges[i + count] - ranges[i + count - 1] > -0.1);
                if (count > max_length){
                    max_length = count;
                    max_start = i;
                    max_end = i + count - 1; 
                }
            }
        }
        
        *indice = max_start;
        *(indice + 1) = max_end;

        return;
    }

    void find_best_point(float* ranges, int* indice){   
        // Start_i & end_i are start and end indicies of max-gap range, respectively
        // Return index of best point in ranges
	    // Naive: Choose the furthest point within ranges and go there
        //최대 지점들 중 가운데 지점을 간다
        int start_i = *indice;
        int end_i = *(indice + 1);
        // 최대값이 있을 경우 중간을 잡기 위한 방법
        int start_p = 0;
        int end_p = *(indice + 1);

        int best_point = start_i;
        for (int i = start_i; i <= end_i; i++){
            if (ranges[i] == 4.5){
                if(start_p == 0){
                    start_p = i;
                }
                end_p = i;
                continue;
            }
            else{
                best_point = (start_i + end_i) / 2;
            }
        }
        if (start_p != 0){
            best_point = (start_p + end_p) / 2;
        }
        *(indice + 2) = best_point;

        return;
    }


    void lidar_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {   
        // Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message
        int indice[3] = {0, 0, 0}; // start & end & best index of max gap
        std::vector<float> ranges_copy = scan_msg->ranges;
        float* ranges = ranges_copy.data();

        /// TODO:
        // Find closest point to LiDAR
        // 벽과 장애물을 구분 짓기 위해 거리 차이가 큰 지점도 같이 찾아야 됨
        preprocess_lidar(ranges);
        float min_distance = 100;
        int min_i = 0;
        for (int i = 180; i < 900; i++){
            if (ranges[i] < min_distance){
                min_distance = ranges[i];
                min_i = i;
            }
        }

        // Eliminate all points inside 'bubble' (set them to zero) 
        // 자동차의 반경을 0.5m로 가정, 0으로 조정하여야 할 index는 반경에 해당 point와의 거리를 나눈 라디안 값
        float bubble_radius = 0.45;
        float point_distance = ranges[min_i];
        float bubble_radian = atan2(bubble_radius, point_distance);
        int bubble_number = (bubble_radian / scan_msg->angle_increment);
        for (int i = min_i - bubble_number - 10; i <= min_i + bubble_number + 10; i++){
            if (i < 180 || i >= 900){
                continue;
            }
            ranges[i] = 0.0;
        }    

        // Find max length gap 
        find_max_gap(ranges, indice);

        // Find the best point in the gap 
        find_best_point(ranges, indice);
        int best_index = *(indice + 2);
        float best_angle = (best_index / 4 - 135) * (pi / 180);

        float velocity = 0.0;
        if ((best_index > 180 && best_index < 535) || (best_index > 545 && best_index < 900) || (ranges[540] < 4.5)){
            velocity = 3.0;
        }
        else{
            velocity = 9.0;
        }

        // Publish processed range
        auto laser = sensor_msgs::msg::LaserScan();
        laser.header = scan_msg->header;
        laser.angle_min = scan_msg->angle_min;
        laser.angle_max = scan_msg->angle_max;
        laser.angle_increment = scan_msg->angle_increment;
        laser.time_increment = scan_msg->time_increment;
        laser.scan_time = scan_msg->scan_time;
        laser.range_min = scan_msg->range_min;
        laser.range_max = scan_msg->range_max;
        laser.ranges = std::vector<float>(ranges, ranges + 1080);
        laser.intensities = scan_msg->intensities;
        laser_pub_->publish(laser);

        // Publish best index info
        auto dot = sensor_msgs::msg::LaserScan();
        dot.header = scan_msg->header;
        dot.angle_min = scan_msg->angle_min;
        dot.angle_max = scan_msg->angle_max;
        dot.angle_increment = scan_msg->angle_increment;
        dot.time_increment = scan_msg->time_increment;
        dot.scan_time = scan_msg->scan_time;
        dot.range_min = scan_msg->range_min;
        dot.range_max = scan_msg->range_max;
        // 모든 점을 inf로 초기화
        dot.ranges = std::vector<float>(
        scan_msg->ranges.size(),
        std::numeric_limits<float>::infinity()
        );
        dot.ranges[best_index] = ranges[best_index];
        dot.intensities = scan_msg->intensities;
        dot_pub_->publish(dot);

        // Publish Drive message
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        drive_msg.drive.steering_angle = best_angle;
        drive_msg.drive.speed = velocity;
        drive_pub_->publish(drive_msg);
        }
};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReactiveFollowGap>());
    rclcpp::shutdown();
    return 0;
}