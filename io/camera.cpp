#include "camera.hpp"

#include <stdexcept>

#include "hikrobot/hikrobot.hpp"
#include "irayple/irayple.hpp"
#include "mindvision/mindvision.hpp"
#include "tools/yaml.hpp"

namespace io
{
Camera::Camera(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto camera_name = tools::read<std::string>(yaml, "camera_name");
  auto exposure_ms = tools::read<double>(yaml, "exposure_ms");
  // Some vehicles mount the camera upside down. Apply this in the common
  // image path so calibration and runtime use exactly the same orientation.
  rotate_180_ = yaml["rotate_180"] ? yaml["rotate_180"].as<bool>() : false;

  if (camera_name == "mindvision") {
    auto gamma = tools::read<double>(yaml, "gamma");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<MindVision>(exposure_ms, gamma, vid_pid);
  }

  else if (camera_name == "hikrobot") {
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<HikRobot>(exposure_ms, gain, vid_pid);
  }

  else if (camera_name == "irayple") {
    // iRAYPLE（大华华睿）GigE 相机，如 A3138CG000。
    // gain / serial / frame_rate 均可选：serial 用于多台相机时按序列号选机，
    // frame_rate<=0 表示不改相机当前帧率设置。
    const double gain = yaml["gain"] ? yaml["gain"].as<double>() : 0.0;
    const double frame_rate = yaml["frame_rate"] ? yaml["frame_rate"].as<double>() : 0.0;
    const std::string serial = yaml["serial"] && yaml["serial"].IsScalar()
                                 ? yaml["serial"].as<std::string>()
                                 : "";
    const bool timestamp_compensation =
      yaml["timestamp_latency_compensation"] &&
      yaml["timestamp_latency_compensation"].as<bool>();
    camera_ = std::make_unique<Irayple>(
      exposure_ms, gain, serial, frame_rate, timestamp_compensation);
  }

  else {
    throw std::runtime_error("Unknow camera_name: " + camera_name + "!");
  }
}

void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  camera_->read(img, timestamp);
  if (rotate_180_ && !img.empty()) cv::rotate(img, img, cv::ROTATE_180);
}

}  // namespace io
