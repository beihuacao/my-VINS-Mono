#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <feature_tracker/pinhole_camera_model.hpp>

namespace feature_tracker
{

struct FeatureTrackerConfig
{
    int max_feature_count = 150;        // 维护的最大特征点数量
    double quality_level = 0.01;        //
    double min_feature_distance = 30.0; // 特征点间的最小间隔（像素）

    double f_ransac_threshold = 1.0;        // 点到极线的最大距离，单位是虚拟像素
    double f_ransac_confidence = 0.99;     // RANSAC 置信度
    double virtual_focal_length = 460.0;    // 归一化坐标映射到虚拟像素比平面的尺度

};  // struct FeatureTrackerConfig

struct FeatureObservation
{
    int feature_id = -1;
    
    cv::Point2f normalized_point;       // 去畸变后的归一化相机平面坐标(x, y)
    cv::Point2f pixel_point;            // 图像像素坐标(ux, uy)
    cv::Point2f normalized_velocity;

    int track_count = 0;
};  // struct FeatureObservation

struct TrackingResult
{
    // 成功跟踪且通过空间筛选的老特征，用于画运动轨迹
    std::vector<cv::Point2f> tracked_previous_points;
    std::vector<cv::Point2f> tracked_current_points;

    // 本帧新检测的特征
    std::vector<cv::Point2f> new_points;

    // 本帧最终保留的所有特征，包含老点和新点
    std::vector<cv::Point2f> current_points;
    std::vector<int> feature_ids;
    std::vector<int> track_counts;

    // 本帧最终的结构化特征观测
    std::vector<FeatureObservation> observations;

    std::size_t optical_flow_count = 0;
    std::size_t ransac_removed_count = 0;
    std::size_t spatially_removed_count = 0;
    std::size_t added_count = 0;

    bool is_first_frame = false;
};  // struct TrackingResult



class FeatureTracker
{
public:
    explicit FeatureTracker(
        const FeatureTrackerConfig &config,
        const CameraCalibration &camera_calibration);

    TrackingResult process_image(
        const cv::Mat &gray_image,
        double timestamp);

    void reset();

private:
    std::vector<cv::Point2f> detect_features(
        const cv::Mat &gray_image,
        int max_feature_count,
        const cv::Mat &mask = cv::Mat()) const;
    
    bool is_inside_image(
        const cv::Point2f &point,
        const cv::Mat &image) const;

    void initialize_features(
        const cv::Mat &gray_image);

    cv::Mat apply_feature_mask(
        const cv::Mat &gray_image,
        std::vector<cv::Point2f> &previous_points,
        std::vector<cv::Point2f> &current_points,
        std::vector<int> &feature_ids,
        std::vector<int> &track_counts) const;

    std::vector<FeatureObservation> build_observations(
        const std::vector<cv::Point2f> &pixel_points,
        const std::vector<int> &feature_ids,
        const std::vector<int> &track_counts,
        double timestamp);

    std::size_t reject_outliers_with_f(
        std::vector<cv::Point2f> &previous_points,
        std::vector<cv::Point2f> &current_points,
        std::vector<int> &feature_ids,
        std::vector<int> &track_counts) const;

    FeatureTrackerConfig config_;
	PinholeCameraModel camera_model_;

    cv::Mat previous_image_;
    std::vector<cv::Point2f> previous_points_;

    std::vector<int> feature_ids_;
    std::vector<int> track_counts_;

    int next_feature_id_ = 0;
    double previous_timestamp_ = -1.0;

    std::unordered_map<int, cv::Point2f> previous_normalized_points_;

};  // class FeatureTracker

}   // namespace feature_tracker
