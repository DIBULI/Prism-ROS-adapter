#include "prism_ros_adapter/mono_image.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <jpeglib.h>
#include <stdexcept>
#include <string>

namespace {
struct Image {
  uint32_t width{}, height{}, step{};
  bool is_bigendian = true;
  std::string encoding, header;
  std::vector<uint8_t> data;
};

std::vector<uint8_t> fixture(bool neutral_chroma, uint8_t y) {
  jpeg_compress_struct info{};
  jpeg_error_mgr error{};
  info.err = jpeg_std_error(&error);
  jpeg_create_compress(&info);
  unsigned char* buffer = nullptr;
  unsigned long size = 0;
  jpeg_mem_dest(&info, &buffer, &size);
  info.image_width = 1280;
  info.image_height = 1024;
  info.input_components = neutral_chroma ? 3 : 1;
  info.in_color_space = neutral_chroma ? JCS_YCbCr : JCS_GRAYSCALE;
  jpeg_set_defaults(&info);
  jpeg_set_quality(&info, 100, TRUE);
  jpeg_start_compress(&info, TRUE);
  std::vector<uint8_t> row(info.image_width * info.input_components, 128);
  for (size_t i = 0; i < row.size(); i += info.input_components) row[i] = y;
  while (info.next_scanline < info.image_height) {
    JSAMPROW pixels = row.data();
    jpeg_write_scanlines(&info, &pixels, 1);
  }
  jpeg_finish_compress(&info);
  std::vector<uint8_t> data(buffer, buffer + size);
  jpeg_destroy_compress(&info);
  std::free(buffer);
  return data;
}
}  // namespace

int main(int argc, char** argv) {
  for (int i = 0; i < 4; ++i) {
    const uint8_t y = 40 * (i + 1);
    const auto original = fixture(i % 2, y);
    if (argc == 2) {
      std::ofstream file(std::string(argv[1]) + "/" + std::to_string(i) + ".jpg",
                         std::ios::binary);
      file.write(reinterpret_cast<const char*>(original.data()), original.size());
      if (!file) throw std::runtime_error("cannot write fixture");
    }
    auto jpeg = original;
    const auto id = "camera" + std::to_string(i);
    Image image;
    auto make = [&](uint32_t w, uint32_t h) {
      return prism_ros_adapter::makeMonoImage(jpeg, w, h, id, image);
    };
    if (!make(1280, 1024) || jpeg != original || image.header != id ||
        image.encoding != "mono8" || image.step != 1280 || image.is_bigendian ||
        image.width != 1280 || image.height != 1024 || image.data.size() != 1280*1024 ||
        !std::all_of(image.data.begin(), image.data.end(), [=](auto value) { return value == y; }))
      throw std::runtime_error("incorrect Mono pixels or headers");
    if (make(1279, 1024) || make(UINT32_MAX, 1024) || make(0, 1024))
      throw std::runtime_error("invalid dimensions accepted");
    jpeg.resize(jpeg.size() / 2);
    if (make(1280, 1024) || !image.data.empty())
      throw std::runtime_error("truncated JPEG accepted");
    jpeg = {0, 0, 0};
    if (make(1280, 1024)) throw std::runtime_error("invalid JPEG accepted");
  }
}
