#ifndef PERCEPTION_H
#define PERCEPTION_H

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <mutex>
#include <cstdint>
#include <vector>

struct LaserScanSnapshot
{
    std::vector<float> ranges;
    float angleMin;
    float angleIncrement;
    float rangeMin;
    float rangeMax;
    std::uint64_t timestampNanoseconds;
};

class Perception
{
    public:
        Perception();
        
        LaserScanSnapshot getLatestLaserScan() const;
        std::vector<float> getLatestLaserRanges();
        std::vector<float> getLatestSonarRanges();
        std::vector<float> getLatestPose();
        
        void receiveLaser(const sensor_msgs::msg::LaserScan::ConstSharedPtr &value);
        void receiveSonar(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &value);
        void recievePose(const nav_msgs::msg::Odometry::ConstSharedPtr &value);

    private:
        mutable std::mutex laserMutex;
        sensor_msgs::msg::LaserScan laserROS;
        sensor_msgs::msg::PointCloud2 sonarROS;
        nav_msgs::msg::Odometry poseROS;

};

#endif // PERCEPTION_H
