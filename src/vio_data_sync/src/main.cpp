#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "vio_data_sync/data_sync_node.hpp"

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<vio_data_sync::DataSyncNode>();
	rclcpp::spin(node);
	rclcpp::shutdown();

	return 0;
}

