#include "prism_ros_adapter/supported_device.hpp"
#include <prism/usb/exposure.hpp>
#include <iostream>

int main() {
  using prism::DeviceModel;
  using prism_ros_adapter::requireSupportedDevice;
  static_assert(prism::cameraMinExposureUs(DeviceModel::Prism413GSV0Mono) == 30);
  static_assert(prism::cameraMinExposureUs(DeviceModel::Prism413GSV0) == 50);
  static_assert(prism::cameraMinExposureUs(DeviceModel::Unknown) == 50);
  for (int id = 0; id <= 255; ++id) {
    auto m = static_cast<DeviceModel>(id);
    bool supported = true;
    try {
      requireSupportedDevice(m);
    } catch (const std::runtime_error&) {
      supported = false;
    }
    if (supported != (id == 0 || id == 1 || id == 5)) {
      std::cerr << "Unexpected model policy for " << id << '\n';
      return 1;
    }
  }
  std::cout << "PASS color 413, 413 Mono and legacy unknown\n";
}
