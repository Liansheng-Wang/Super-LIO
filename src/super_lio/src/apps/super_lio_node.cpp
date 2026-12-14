

#include <cstdlib>
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper = std::make_shared<ROSWrapper>();
  
  auto lio = std::make_shared<SuperLIO>();
  lio->setROSWrapper(data_wrapper);
  lio->init();

  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio]() { lio->process(); },
    data_wrapper->getSensorCallbackGroup()
  );

  int rc = 0;
  try {
    rclcpp::spin(data_wrapper);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("super_lio_node"), "%s", error.what());
    rc = EXIT_FAILURE;
  }

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return rc;
}
