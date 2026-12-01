

#include <csignal>
#include <cstdlib>
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

void SigHandle(int sig) {
  g_flag_run = false;
}

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper;
  std::shared_ptr<SuperLIOReLoc> lio;
  try {
    data_wrapper = std::make_shared<ROSWrapper>();
    lio = std::make_shared<SuperLIOReLoc>();
    lio->setROSWrapper(data_wrapper);
    lio->init();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("relocation_node"), "%s", error.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio]() { lio->process(); },
    data_wrapper->getSensorCallbackGroup()
  );

  rclcpp::spin(data_wrapper);

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
