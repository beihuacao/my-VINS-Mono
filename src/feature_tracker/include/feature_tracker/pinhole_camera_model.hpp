#pragma once

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>

namespace feature_tracker
{

struct CameraCalibration
{
    int image_width = 0;
    int image_height = 0;

    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

    double k1 = 0.0;
    double k2 = 0.0;
    double p1 = 0.0;
    double p2 = 0.0;

    bool image_is_rectified = false;
};

class PinholeCameraModel
{
public:
    explicit PinholeCameraModel(const CameraCalibration &calibration);

    std::vector<cv::Point2f> pixels_to_normalized(
        const std::vector<cv::Point2f> &pixel_points) const;

    int image_width() const;

    int image_height() const;

    bool matches_image_size(int width, int height) const;

private:
    CameraCalibration calibration_;

    cv::Mat camera_matrix_;
    cv::Mat distortion_coefficients_;
};   // class PinholeCameraModel


} // namespace feature_tracker

