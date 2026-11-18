// landing_trajectory_node: the landing guidance, publishing its setpoints on
// command/trajectory for offboard_controller_node to track.

#include "tiltrotor_stsmc_landing/landing/landing_trajectory_base.h"

class LandingTrajectoryPublisherNode : public LandingTrajectoryNodeBase {
public:
  LandingTrajectoryPublisherNode() : LandingTrajectoryNodeBase("landing_trajectory_publisher") {}
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LandingTrajectoryPublisherNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
