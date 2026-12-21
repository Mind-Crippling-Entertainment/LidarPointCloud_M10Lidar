#include "lidar_mapper.hpp"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/transformation_estimation_2D.h>

#include <Eigen/Core>

#include <algorithm>
#include <cmath>

namespace m10 {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

double wrapAngleRad(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

Eigen::Matrix4f pose2DToMatrix(const Pose2D& p) {
    Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
    const float c = static_cast<float>(std::cos(p.yaw_rad));
    const float s = static_cast<float>(std::sin(p.yaw_rad));
    mat(0, 0) = c;
    mat(0, 1) = -s;
    mat(0, 3) = static_cast<float>(p.x);
    mat(1, 0) = s;
    mat(1, 1) = c;
    mat(1, 3) = static_cast<float>(p.y);
    return mat;
}

Pose2D matrixToPose2D(const Eigen::Matrix4f& mat) {
    Pose2D p;
    p.x = static_cast<double>(mat(0, 3));
    p.y = static_cast<double>(mat(1, 3));
    p.yaw_rad = std::atan2(static_cast<double>(mat(1, 0)), static_cast<double>(mat(0, 0)));
    return p;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr voxelDownsample(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& input,
    float leaf_size) {
    if (!input || input->empty() || leaf_size <= 0.0f) {
        return input;
    }
    auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(input);
    vg.setLeafSize(leaf_size, leaf_size, leaf_size);
    vg.filter(*filtered);
    return filtered;
}

} // namespace

Slam2DMapper::Slam2DMapper()
    : map_cloud_(std::make_shared<pcl::PointCloud<pcl::PointXYZ>>()) {}

void Slam2DMapper::reset() {
    map_cloud_->clear();
    map_points_.clear();
    trajectory_.clear();
    stats_ = SlamStats{};
    initialized_ = false;
    has_prev_imu_yaw_ = false;
    prev_imu_yaw_rad_ = 0.0;
    vel_dx_ = 0.0;
    vel_dy_ = 0.0;
    vel_dyaw_ = 0.0;
}

bool Slam2DMapper::addScan(const std::vector<LidarPoint>& scan, const ImuSample* imu_opt) {
    if (scan.size() < 20) {
        return false;
    }

    const bool use_imu = (imu_opt != nullptr && imu_opt->valid);
    stats_.imu_assisted = use_imu;

    // Build local 2D scan cloud; if IMU is active, remove roll/pitch tilt so floorplan stays level
    auto local_scan = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    local_scan->points.reserve(scan.size());

    Quaternion tilt_quat{1.0, 0.0, 0.0, 0.0};
    if (use_imu) {
        // Skip scans tilted more than 35 degrees from horizontal in 2D floorplan mode
        if (std::abs(imu_opt->roll_deg) > 35.0 || std::abs(imu_opt->pitch_deg) > 35.0) {
            ++stats_.rejected_scans;
            stats_.tracking_ok = false;
            return false;
        }
        tilt_quat = eulerDegToQuaternion(imu_opt->roll_deg, imu_opt->pitch_deg, 0.0);
    }

    for (const auto& pt : scan) {
        float lx = pt.x;
        float ly = pt.y;
        float lz = 0.0f;
        if (use_imu) {
            rotatePointByQuaternion(tilt_quat, pt.x, pt.y, 0.0f, lx, ly, lz);
        }
        local_scan->points.emplace_back(lx, ly, 0.0f);
    }
    local_scan->width = static_cast<std::uint32_t>(local_scan->points.size());
    local_scan->height = 1;
    local_scan->is_dense = true;

    const double imu_yaw_rad = use_imu ? wrapAngleRad(imu_opt->yaw_deg * kDegToRad) : 0.0;

    if (!initialized_) {
        stats_.pose = Pose2D{0.0, 0.0, 0.0};
        stats_.tracking_ok = true;
        stats_.accepted_scans = 1;
        stats_.last_fitness_score = 0.0;
        *map_cloud_ = *voxelDownsample(local_scan, voxel_leaf_size_);
        trajectory_.push_back(stats_.pose);
        rebuildMapVector();

        initialized_ = true;
        if (use_imu) {
            has_prev_imu_yaw_ = true;
            prev_imu_yaw_rad_ = imu_yaw_rad;
        }
        return true;
    }

    // Predict initial pose for this scan
    Pose2D pred_pose = stats_.pose;
    pred_pose.x += vel_dx_ * 0.8;
    pred_pose.y += vel_dy_ * 0.8;

    if (use_imu) {
        if (has_prev_imu_yaw_) {
            const double imu_dyaw = wrapAngleRad(imu_yaw_rad - prev_imu_yaw_rad_);
            pred_pose.yaw_rad = wrapAngleRad(stats_.pose.yaw_rad + imu_dyaw);
        } else {
            pred_pose.yaw_rad = wrapAngleRad(stats_.pose.yaw_rad + vel_dyaw_ * 0.5);
        }
    } else {
        pred_pose.yaw_rad = wrapAngleRad(stats_.pose.yaw_rad + vel_dyaw_ * 0.7);
    }

    // Pre-transform the scan by the predicted pose so ICP only solves the residual error
    const Eigen::Matrix4f T_pred = pose2DToMatrix(pred_pose);
    auto scan_pred = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::transformPointCloud(*local_scan, *scan_pred, T_pred);

    // Downsample source slightly if very dense to keep 10 Hz real-time ICP fast
    auto scan_for_icp = (scan_pred->size() > 450) ? voxelDownsample(scan_pred, 0.04f) : scan_pred;

    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    auto te2d = std::make_shared<pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>>();
    icp.setTransformationEstimation(te2d);
    icp.setInputSource(scan_for_icp);
    icp.setInputTarget(map_cloud_);
    icp.setMaxCorrespondenceDistance(0.50);
    icp.setMaximumIterations(30);
    icp.setTransformationEpsilon(1e-5);
    icp.setEuclideanFitnessEpsilon(1e-4);

    pcl::PointCloud<pcl::PointXYZ> aligned_dummy;
    icp.align(aligned_dummy);

    if (!icp.hasConverged()) {
        ++stats_.rejected_scans;
        stats_.tracking_ok = false;
        if (use_imu) {
            prev_imu_yaw_rad_ = imu_yaw_rad;
            has_prev_imu_yaw_ = true;
        }
        return false;
    }

    const double fitness = icp.getFitnessScore(0.50);
    const Eigen::Matrix4f T_refined = icp.getFinalTransformation() * T_pred;
    const Pose2D new_pose = matrixToPose2D(T_refined);

    const double step_dx = new_pose.x - stats_.pose.x;
    const double step_dy = new_pose.y - stats_.pose.y;
    const double step_dist = std::hypot(step_dx, step_dy);
    const double step_dyaw = wrapAngleRad(new_pose.yaw_rad - stats_.pose.yaw_rad);

    // Reject implausible jumps or badly mismatched frames so the map stays clean
    if (fitness > 0.15 || step_dist > 0.90) {
        ++stats_.rejected_scans;
        stats_.last_fitness_score = fitness;
        stats_.tracking_ok = false;
        if (use_imu) {
            prev_imu_yaw_rad_ = imu_yaw_rad;
            has_prev_imu_yaw_ = true;
        }
        return false;
    }

    // Accept pose & update velocity prior
    vel_dx_ = step_dx;
    vel_dy_ = step_dy;
    vel_dyaw_ = step_dyaw;
    stats_.pose = new_pose;
    stats_.last_fitness_score = fitness;
    stats_.tracking_ok = true;
    ++stats_.accepted_scans;

    if (use_imu) {
        prev_imu_yaw_rad_ = imu_yaw_rad;
        has_prev_imu_yaw_ = true;
    }

    // Record trajectory waypoint whenever sensor moved >= 3 cm or rotated >= 5 deg
    const Pose2D& last_wp = trajectory_.back();
    const double wp_dist = std::hypot(new_pose.x - last_wp.x, new_pose.y - last_wp.y);
    const double wp_yaw = std::abs(wrapAngleRad(new_pose.yaw_rad - last_wp.yaw_rad));
    if (wp_dist >= 0.03 || wp_yaw >= (5.0 * kDegToRad)) {
        trajectory_.push_back(new_pose);
    }

    // Transform full local scan into world frame and merge into voxel-filtered map
    auto scan_world = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::transformPointCloud(*local_scan, *scan_world, T_refined);
    *map_cloud_ += *scan_world;
    map_cloud_ = voxelDownsample(map_cloud_, voxel_leaf_size_);

    rebuildMapVector();
    return true;
}

void Slam2DMapper::rebuildMapVector() {
    map_points_.clear();
    map_points_.reserve(map_cloud_->size());
    for (const auto& pt : map_cloud_->points) {
        LidarPoint lp;
        lp.x = pt.x;
        lp.y = pt.y;
        lp.z = pt.z;
        lp.distance_m = std::hypot(pt.x, pt.y);
        lp.angle_deg = std::atan2(static_cast<double>(pt.y), static_cast<double>(pt.x)) * (180.0 / kPi);
        map_points_.push_back(lp);
    }
}

Tilt3DMapper::Tilt3DMapper()
    : cloud_3d_(std::make_shared<pcl::PointCloud<pcl::PointXYZ>>()) {}

void Tilt3DMapper::reset() {
    cloud_3d_->clear();
    map_points_.clear();
    pending_since_voxel_ = 0;
}

void Tilt3DMapper::addPoints(
    const std::vector<LidarPoint>& points,
    const ImuSample& imu,
    float origin_x,
    float origin_y,
    float origin_z) {
    if (points.empty()) {
        return;
    }

    const Quaternion q = imu.valid ? imu.quat : Quaternion{1.0, 0.0, 0.0, 0.0};
    cloud_3d_->points.reserve(cloud_3d_->points.size() + points.size());

    for (const auto& pt : points) {
        float rx = pt.x;
        float ry = pt.y;
        float rz = 0.0f;
        rotatePointByQuaternion(q, pt.x, pt.y, 0.0f, rx, ry, rz);
        cloud_3d_->points.emplace_back(rx + origin_x, ry + origin_y, rz + origin_z);
    }
    cloud_3d_->width = static_cast<std::uint32_t>(cloud_3d_->points.size());
    cloud_3d_->height = 1;
    cloud_3d_->is_dense = true;

    pending_since_voxel_ += points.size();
    downsampleIfNeeded();
}

void Tilt3DMapper::downsampleIfNeeded() {
    if (pending_since_voxel_ >= 1200 || cloud_3d_->size() > 250000) {
        cloud_3d_ = voxelDownsample(cloud_3d_, voxel_leaf_size_);
        pending_since_voxel_ = 0;
    }

    map_points_.clear();
    map_points_.reserve(cloud_3d_->size());
    for (const auto& pt : cloud_3d_->points) {
        LidarPoint lp;
        lp.x = pt.x;
        lp.y = pt.y;
        lp.z = pt.z;
        lp.distance_m = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
        map_points_.push_back(lp);
    }
}

} // namespace m10
