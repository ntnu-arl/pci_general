#include "pci_general/pci_general.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("pci_general");
    auto tracker = std::make_shared<explorer::PCIGeneral>(node);
    explorer::PlannerControlInterface pci(node, tracker);
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("pci_general"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
