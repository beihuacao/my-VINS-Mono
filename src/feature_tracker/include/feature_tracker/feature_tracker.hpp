#pragma once

#include <cstdint>
#include <vector>

#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace feature_tracker
{

struct FeatureTrackerConfig
{
    int max_feature_count = 150;        // 维护的最大特征点数量
    double quality_level = 0.01;        //
    double min_feature_distance = 30.0; // 特征点间的最小间隔（像素）

};  // struct FeatureTrackerConfig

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

    std::size_t optical_flow_count = 0;
    std::size_t spatially_removed_count = 0;
    std::size_t added_count = 0;

    bool is_first_frame = false;
};  // struct TrackingResult

class FeatureTracker
{
public:
    explicit FeatureTracker(const FeatureTrackerConfig &config);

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

    FeatureTrackerConfig config_;

    cv::Mat previous_image_;
    std::vector<cv::Point2f> previous_points_;

    std::vector<int> feature_ids_;
    std::vector<int> track_counts_;

    int next_feature_id_ = 0;
    double previous_timestamp_ = -1.0;

};  // class FeatureTracker

}   // namespace feature_tracker
