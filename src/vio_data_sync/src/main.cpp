#include <memory>

#include "imu_frontend/imu_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vio_data_sync/data_sync_node.hpp"
#include "vio_data_sync/imu_frontend_processor.hpp"


namespace
{

imu_frontend::ImuParameters load_imu_parameters(
    rclcpp::Node& node)
{
    imu_frontend::ImuParameters parameters;

    parameters.accelerometer_noise_density =
        node.declare_parameter<double>(
            "imu.accelerometer_noise_density");

    parameters.gyroscope_noise_density =
        node.declare_parameter<double>(
            "imu.gyroscope_noise_density");

    parameters.accelerometer_random_walk =
        node.declare_parameter<double>(
            "imu.accelerometer_random_walk");

    parameters.gyroscope_random_walk =
        node.declare_parameter<double>(
            "imu.gyroscope_random_walk");

    parameters.gravity_magnitude =
        node.declare_parameter<double>(
            "imu.gravity_magnitude");

    parameters.validate();
    return parameters;
}

}  // namespace

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);
	
	std::shared_ptr<vio_data_sync::ImuFrontendProcessor>
		imu_processor;

	auto node =
		std::make_shared<vio_data_sync::DataSyncNode>(
			[&imu_processor](
				const vio_data_sync::SynchronizedMeasurement&
					measurement)
			{
				if (imu_processor) {
					imu_processor->process(measurement);
				}
			});

	const imu_frontend::ImuParameters imu_parameters =
		load_imu_parameters(*node);

	imu_processor =
		std::make_shared<
			vio_data_sync::ImuFrontendProcessor>(
				imu_parameters,
				node->get_logger());

	rclcpp::spin(node);
	rclcpp::shutdown();

	return 0;
}

