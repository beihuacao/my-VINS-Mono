#include "feature_tracker/pinhole_camera_model.hpp"

namespace feature_tracker
{

PinholeCameraModel::PinholeCameraModel(
    const CameraCalibration &calibration)
    : calibration_(calibration)
{
    camera_matrix_ =  (
        cv::Mat_<double>(3, 3) << 
            calibration_.fx,    0.0,                calibration_.cx,
            0.0,                  calibration_.fy,  calibration_.cy,
            0.0,                0.0,                1.0);
    distortion_coefficients_ = (
        cv::Mat_<double>(1, 4) << 
            calibration_.k1,
            calibration_.k2,
            calibration_.p1,
            calibration_.p2);
}

std::vector<cv::Point2f> PinholeCameraModel::pixels_to_normalized(
    const std::vector<cv::Point2f> &pixel_points) const
{
    if (pixel_points.empty()) {
        return {};
    }
    std::vector<cv::Point2f> normalized_points;
    normalized_points.reserve(pixel_points.size());

    // 如果已经去过畸变，则直接计算归一化坐标
    if (calibration_.image_is_rectified) {
        for (const cv::Point2f &pixel_point : pixel_points) {
            const float normalized_x = 
                static_cast<float>((pixel_point.x - calibration_.cx) / calibration_.fx);
            const float normalized_y = 
                static_cast<float>((pixel_point.y - calibration_.cy) / calibration_.fy);
            normalized_points.emplace_back(normalized_x, normalized_y);
        }
        return normalized_points;
    }
    // 如果没有去畸变，那么先去畸变，再计算归一化坐标
    cv::undistortPoints(
        pixel_points,
        normalized_points,
        camera_matrix_,
        distortion_coefficients_);
        
    return normalized_points;
}

int PinholeCameraModel::image_width() const
{
    return calibration_.image_width;
}

int PinholeCameraModel::image_height() const
{
    return calibration_.image_height;
}

bool PinholeCameraModel::matches_image_size(int width, int height) const
{
    return width == calibration_.image_width &&
           height == calibration_.image_height;
}

}   // namesapce feature_tracker


    
