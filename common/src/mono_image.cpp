#include "prism_ros_adapter/mono_image.hpp"

#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>

namespace prism_ros_adapter {
namespace {
struct DecoderError {
  jpeg_error_mgr base;
  std::jmp_buf jump;
};

void fail(j_common_ptr info) {
  std::longjmp(reinterpret_cast<DecoderError*>(info->err)->jump, 1);
}

// Keep libjpeg's longjmp inside this function. Its mutable state and the
// output vector belong to the caller, outside the jump target.
bool readLuma(jpeg_decompress_struct& info, DecoderError& error,
              const std::vector<uint8_t>& jpeg, uint32_t width, uint32_t height,
              std::vector<uint8_t>& pixels) {
  info.err = jpeg_std_error(&error.base);
  error.base.error_exit = fail;
  error.base.output_message = [](j_common_ptr) {};
  if (setjmp(error.jump)) return false;
  jpeg_create_decompress(&info);
  jpeg_mem_src(&info, jpeg.data(), jpeg.size());
  if (jpeg_read_header(&info, TRUE) != JPEG_HEADER_OK ||
      info.image_width != width || info.image_height != height) return false;
  info.out_color_space = JCS_GRAYSCALE;
  if (!jpeg_start_decompress(&info) || info.output_components != 1) return false;
  while (info.output_scanline < height) {
    JSAMPROW row = pixels.data() + info.output_scanline * width;
    if (jpeg_read_scanlines(&info, &row, 1) != 1) return false;
  }
  return jpeg_finish_decompress(&info) && error.base.num_warnings == 0;
}
}  // namespace

bool decodeMonoJpeg(const std::vector<uint8_t>& jpeg, uint32_t width,
                    uint32_t height, std::vector<uint8_t>& pixels) {
  pixels.clear();
  // Bound the allocation to the 413 preview profile before parsing input.
  if (jpeg.empty() || !width || !height || width > 1280 || height > 1024)
    return false;
  pixels.resize(width * height);
  jpeg_decompress_struct info{};
  DecoderError error{};
  const bool ok = readLuma(info, error, jpeg, width, height, pixels);
  jpeg_destroy_decompress(&info);
  if (!ok) pixels.clear();
  return ok;
}

}  // namespace prism_ros_adapter
