#include "io/camera.hpp"

#include <opencv2/opencv.hpp>

#include <fmt/format.h>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{config-path c  | configs/camera.yaml | yaml配置文件路径 }"
  "{d display      |                     | 显示视频流       }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;

  auto config_path = cli.get<std::string>("config-path");
  auto display = cli.has("display");
  io::Camera camera(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  auto last_stamp = std::chrono::steady_clock::now();
  double display_fps = 0.0;
  while (!exiter.exit()) {
    camera.read(img, timestamp);

    auto dt = tools::delta_time(timestamp, last_stamp);
    last_stamp = timestamp;

    const double fps = 1 / dt;
    tools::logger()->info("{:.2f} fps", fps);
    // 平滑显示值，避免数字抖动
    display_fps = display_fps <= 0.0 ? fps : display_fps * 0.8 + fps * 0.2;

    if (!display) continue;

    const auto fps_text = fmt::format("FPS: {:.2f}", display_fps);
    cv::putText(
      img, fps_text, cv::Point(20, 48), cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(0, 0, 0), 5,
      cv::LINE_AA);
    cv::putText(
      img, fps_text, cv::Point(20, 48), cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(0, 255, 0), 2,
      cv::LINE_AA);
    cv::imshow("img", img);
    cv::setWindowTitle("img", fmt::format("img - {:.2f} fps (press q to quit)", display_fps));
    if (cv::waitKey(1) == 'q') break;
  }
}