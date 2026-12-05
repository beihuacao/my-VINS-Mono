#pragma once

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace imu_frontend
{

// 相机到IMU/Body坐标系的外参。
//
// p_b = R_bc * p_c + t_bc
//
// rotation_body_camera:
//     将Camera坐标系向量旋转到Body坐标系。
//
// translation_body_camera:
//     Camera原点在Body坐标系中的位置。
struct ImuExtrinsics
{
    Eigen::Matrix3d rotation_body_camera{
        Eigen::Matrix3d::Identity()};

    Eigen::Vector3d translation_body_camera{
        Eigen::Vector3d::Zero()};

    bool all_finite() const
    {
        return rotation_body_camera.allFinite() &&
               translation_body_camera.allFinite();
    }

    bool rotation_is_valid(
        const double tolerance = 1e-6) const
    {
        if (!rotation_body_camera.allFinite())
        {
            return false;
        }

        const Eigen::Matrix3d orthogonality_error =
            rotation_body_camera.transpose() *
                rotation_body_camera -
            Eigen::Matrix3d::Identity();

        return orthogonality_error.norm() < tolerance &&
               std::abs(
                   rotation_body_camera.determinant() - 1.0) <
                   tolerance;
    }

    Eigen::Vector3d camera_point_to_body(
        const Eigen::Vector3d& point_camera) const
    {
        return rotation_body_camera * point_camera +
               translation_body_camera;
    }

    Eigen::Vector3d body_point_to_camera(
        const Eigen::Vector3d& point_body) const
    {
        return rotation_body_camera.transpose() *
               (point_body - translation_body_camera);
    }
};

}  // namespace imu_frontend