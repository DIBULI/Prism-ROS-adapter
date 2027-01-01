#pragma once

#include <cstdint>
#include <vector>

namespace prism_ros_adapter {

// Decode only the luma plane. Mono hardware can send a three-component JPEG
// with neutral chroma, so the number of JPEG components is not a model ID.
bool decodeMonoJpeg(const std::vector<uint8_t>& jpeg, uint32_t width,
                    uint32_t height, std::vector<uint8_t>& pixels);

// Both ROS generations use the same image layout and trigger header.
template <class Image, class Header>
bool makeMonoImage(const std::vector<uint8_t>& jpeg, uint32_t width,
                   uint32_t height, const Header& header, Image& image) {
  if (!decodeMonoJpeg(jpeg, width, height, image.data)) return false;
  image.header = header;
  image.height = height;
  image.width = width;
  image.encoding = "mono8";
  image.is_bigendian = false;
  image.step = width;
  return true;
}

}  // namespace prism_ros_adapter
