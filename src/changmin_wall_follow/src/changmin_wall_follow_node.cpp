#include "rclcpp/rclcpp.hpp"
#include <string>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include <cmath>

double pi = M_PI;

class WallFollow : public rclcpp::Node {

public:
    WallFollow() : Node("wall_follow_node")
    {
        // TODO: create ROS subscribers and publishers
        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            drive_topic, 10
        );

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            lidarscan_topic, 10,
            std::bind(&WallFollow::scan_callback, this, std::placeholders::_1)
        );
    }

private:
    // PID CONTROL PARAMS
    // TODO: double kp =
    double kp = 1.0;
    // TODO: double kd =
    double kd = 5.0;
    // TODO: double ki =
    double ki = 0.0;
    double servo_offset = 0.0;
    double prev_error = 0.0;
    double error = 0.0;
    double integral = 0.0;

    // Topics
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";

    /// TODO: create ROS subscribers and publishers
    
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;


    double get_range(const float* range_data, double angle, int number_index)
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
        float min_angle = -3 * pi / 4;
        float max_angle = 3 * pi / 4;
        float part_angle = (max_angle - min_angle) / (number_index - 1);
        int index = (angle - min_angle) / part_angle;
        return range_data[index];
    }

    double get_error(const float* range_data, double dist, int number_index)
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

        double alpha = atan2(get_range(range_data, pi / 4, number_index) * cos(pi / 4) - get_range(range_data, pi / 2, number_index), get_range(range_data, pi / 4, number_index) * sin(pi / 4));
        double distance_current = get_range(range_data, pi / 2, number_index) * cos(alpha);
        double distance = distance_current + 0.5 * sin(alpha);
        return distance - dist;
    }

    void pid_control(double error, double velocity, const float* range_data)
    {
        /*
        Based on the calculated error, publish vehicle control

        Args:
            error: calculated error
            velocity: desired velocity

        Returns:
            None
        */
        double angle = 0.0;
        // TODO: Use kp, ki & kd to implement a PID controller
        integral += error;
        double derivative = error - prev_error;
        angle = kp * error + ki * integral + kd * derivative + servo_offset;
        // 왼쪽과 앞쪽에 벽이 가까이 있을 때, 오른쪽으로 회전
        if (get_range(range_data, 0.0, 1080) < 1.4 && get_range(range_data, pi / 2, 1080) < 0.9){
            angle = - pi / 2;
            velocity = 2.0;
        }

        // 왼쪽에 벽이 없고 앞쪽에 벽이 가까이 있을 때, 왼쪽으로 회전
        if (get_range(range_data, 0.0, 1080) < 1.0 && get_range(range_data, pi / 2, 1080) > 1.5){
            angle = pi / 2;
            velocity = 2.0;
        }

        prev_error = error;
        
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        drive_msg.drive.steering_angle = angle;
        drive_msg.drive.speed = velocity;
        // TODO: fill in drive message and publish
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
        int number_index = scan_msg->ranges.size();
        const float* ranges = scan_msg->ranges.data();
        double velocity = 5.0;
        double error = get_error(ranges, 0.75, number_index); // TODO: replace with error calculated by get_error()

        // TODO: calculate desired car velocity based on error
        // TODO: actuate the car with PID
        pid_control(error, velocity, ranges);
    }

};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallFollow>());
    rclcpp::shutdown();
    return 0;
}