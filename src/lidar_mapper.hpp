#pragma once

#include "bno055_imu.hpp"
#include "m10_protocol.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstddef>
#include <vector>

namespace m10 {

enum class MappingMode {
    LiveScan = 0,     // Single 360-deg frame in LiDAR local coordinates
    Accumulate = 1,   // Raw static accumulation (no pose estimation)
    Slam2D = 2,       // 2D moving floorplan SLAM (scan-to-map 2D ICP + optional BNO055 yaw/leveling)
    TiltSweep3D = 3,  // 3D orientation tilt-sweep using BNO055 3D quaternion
};

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw_rad = 0.0;
};

struct SlamStats {
    Pose2D pose{};
    double last_fitness_score = 0.0;
    std::size_t accepted_scans = 0;
    std::size_t rejected_scans = 0;
    bool tracking_ok = true;
    bool imu_assisted = false;
};

// 2D Moving SLAM mapper using scan-to-map 2D ICP (PCL TransformationEstimation2D)
// with voxel grid map maintenance and optional BNO055 yaw prior + tilt leveling.
class Slam2DMapper {
public:
    Slam2DMapper();

    void reset();

    // Register a completed 360-deg LiDAR scan into the global 2D map.
    // imu_opt may be nullptr or invalid when running LiDAR-only SLAM.
    // Returns true if the scan was accepted and merged into the map.
    bool addScan(const std::vector<LidarPoint>& scan, const ImuSample* imu_opt);

    const std::vector<LidarPoint>& mapPoints() const { return map_points_; }
    const std::vector<Pose2D>& trajectory() const { return trajectory_; }
    SlamStats stats() const { return stats_; }

    void setVoxelLeafSize(float leaf_m) { voxel_leaf_size_ = leaf_m; }

private:
    void rebuildMapVector();

    pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_;
    std::vector<LidarPoint> map_points_;
    std::vector<Pose2D> trajectory_;
    SlamStats stats_{};

    bool initialized_ = false;
    bool has_prev_imu_yaw_ = false;
    double prev_imu_yaw_rad_ = 0.0;
    double vel_dx_ = 0.0;
    double vel_dy_ = 0.0;
    double vel_dyaw_ = 0.0;
    float voxel_leaf_size_ = 0.03f; // 3 cm map resolution
};

// 3D Tilt-Sweep mapper that rotates each incoming 2D LiDAR slice into 3D space
// using the BNO055's full 3D quaternion orientation.
class Tilt3DMapper {
public:
    Tilt3DMapper();

    void reset();

    // Transform and accumulate a packet's points using the live BNO055 orientation.
    // Optional origin offsets allow anchoring the 3D sweep at a given (x, y, z).
    void addPoints(
        const std::vector<LidarPoint>& points,
        const ImuSample& imu,
        float origin_x = 0.0f,
        float origin_y = 0.0f,
        float origin_z = 0.0f);

    const std::vector<LidarPoint>& mapPoints() const { return map_points_; }
    void setVoxelLeafSize(float leaf_m) { voxel_leaf_size_ = leaf_m; }

private:
    void downsampleIfNeeded();

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_3d_;
    std::vector<LidarPoint> map_points_;
    std::size_t pending_since_voxel_ = 0;
    float voxel_leaf_size_ = 0.03f; // 3 cm 3D voxel resolution
};

} // namespace m10
