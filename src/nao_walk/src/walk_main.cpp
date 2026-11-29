#include "nao_walk/walk_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nao_walk::WalkNode>());
  rclcpp::shutdown();
  return 0;
}
