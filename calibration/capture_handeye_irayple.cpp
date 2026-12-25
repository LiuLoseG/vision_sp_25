#include <fmt/core.h>
#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "calibration/board_detect.hpp"
#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

// iRAYPLE + MC02 手眼外参自动采集程序
// 标定板固定不动，程序通过 MC02 自动把云台转到多个 yaw/pitch 姿态，
// 每个姿态待云台稳定、标定板稳定识别后保存 i.jpg + i.txt（四元数 wxyz）。
// 使用方式（标定板固定，车体周围无障碍/线缆安全）：
//   ./build/capture_handeye_irayple --config-path=configs/calibration_irayple.yaml \
//     --output-folder=assets/img_irayple_handeye --yaw-span=0.16 --pitch-span=0.12
// 默认以当前云台姿态为中心自动偏移（也可用 --center-yaw/--center-pitch 指定）。

const std::string keys =
  "{help h usage ? |                                     | 输出命令行参数说明}"
  "{config-path c  | configs/calibration_irayple.yaml   | yaml 配置文件路径 }"
  "{output-folder o| assets/img_irayple_handeye          | 输出文件夹路径 }"
  "{yaw-span       | 0.16                                | yaw 扫描半幅（rad），围绕中心左右偏移 }"
  "{pitch-span     | 0.12                                | pitch 扫描半幅（rad），围绕中心上下偏移 }"
  "{yaw-steps      | 5                                   | yaw 方向姿态数（奇数建议） }"
  "{pitch-steps    | 5                                   | pitch 方向姿态数（奇数建议） }"
  "{center-yaw     | 9999                                | 扫描中心 yaw（rad），9999=用当前云台状态 }"
  "{center-pitch   | 9999                                | 扫描中心 pitch（rad，MC02 控制符号），9999=用当前状态取反 }"
  "{settle-ms      | 900                                 | 每个姿态等待云台稳定的时间（ms） }"
  "{ramp-ms        | 250                                 | 切换到下一个目标姿态的平滑时间（ms） }"
  "{timeout-ms     | 1600                                | 等待标定板稳定可识别的最长时间（ms） }"
  "{min-move       | 0.8                                 | 判稳：相邻帧角点平均位移阈值（px） }";

int find_next_index(const std::string & output_folder)
{
  for (int i = 1;; ++i) {
    const auto img_path = fmt::format("{}/{}.jpg", output_folder, i);
    if (!std::filesystem::exists(img_path)) return i;
  }
}

void write_q(const std::string & q_path, const Eigen::Quaterniond & q)
{
  std::ofstream q_file(q_path);
  if (!q_file.is_open()) throw std::runtime_error(fmt::format("无法写入 {}", q_path));
  const auto & xyzw = q.coeffs();
  q_file << fmt::format("{:.9f} {:.9f} {:.9f} {:.9f}\n", xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("config-path");
  const auto output_folder = cli.get<std::string>("output-folder");
  const double yaw_span = cli.get<double>("yaw-span");
  const double pitch_span = cli.get<double>("pitch-span");
  const int yaw_steps = cli.get<int>("yaw-steps");
  const int pitch_steps = cli.get<int>("pitch-steps");
  const double cli_center_yaw = cli.get<double>("center-yaw");
  const double cli_center_pitch = cli.get<double>("center-pitch");
  const int settle_ms = cli.get<int>("settle-ms");
  const int ramp_ms = cli.get<int>("ramp-ms");
  const int timeout_ms = cli.get<int>("timeout-ms");
  const double min_move = cli.get<double>("min-move");

  try {
    if (yaw_steps <= 0 || pitch_steps <= 0) throw std::runtime_error("steps 必须 > 0");
    if (yaw_span < 0 || pitch_span < 0) throw std::runtime_error("span 必须 >= 0");
    if (settle_ms < 0 || ramp_ms < 0 || timeout_ms <= 0) throw std::runtime_error("时间参数无效");

    auto yaml = YAML::LoadFile(config_path);
    const calib::BoardSpec board = calib::load_board_spec(yaml);

    std::filesystem::create_directories(output_folder);

    tools::Exiter exiter;
    io::Camera camera(config_path);
    io::Gimbal gimbal(config_path);

    const auto state0 = gimbal.state();
    // 注意：MC02 控制指令 pitch 与上报 state.pitch 符号可能相反（控制：抬头为负；上报：抬头为正）。
    // 默认取中心：yaw 用当前 state.yaw，pitch 用 -state.pitch；也可用命令行覆盖。
    const double center_yaw = cli_center_yaw > 9000 ? state0.yaw : cli_center_yaw;
    const double center_pitch = cli_center_pitch > 9000 ? -state0.pitch : cli_center_pitch;

    // 生成偏移姿态（含中心），按离中心距离从近到远排序，先拍中心再向外扩展
    struct Pose
    {
      double dyaw;
      double dpitch;
      double radius;
    };
    std::vector<Pose> poses;
    for (int iy = 0; iy < yaw_steps; ++iy) {
      const double fy = yaw_steps == 1 ? 0.0 : (2.0 * iy / (yaw_steps - 1) - 1.0);
      for (int ip = 0; ip < pitch_steps; ++ip) {
        const double fp = pitch_steps == 1 ? 0.0 : (2.0 * ip / (pitch_steps - 1) - 1.0);
        const double dyaw = fy * yaw_span;
        const double dpitch = fp * pitch_span;
        const double ry = yaw_span > 1e-9 ? dyaw / yaw_span : 0.0;
        const double rp = pitch_span > 1e-9 ? dpitch / pitch_span : 0.0;
        poses.push_back({dyaw, dpitch, std::hypot(ry, rp)});
      }
    }
    std::sort(poses.begin(), poses.end(), [](const Pose & a, const Pose & b) {
      return a.radius < b.radius;
    });

    tools::logger()->info(
      "手眼自动采集：标定板={}，输出目录 {}，共 {} 个姿态", calib::board_description(board),
      output_folder, poses.size());
    tools::logger()->info(
      "扫描中心（控制指令坐标）：yaw={:.4f} rad, pitch={:.4f} rad；"
      "半幅 yaw=±{:.3f} rad, pitch=±{:.3f} rad",
      center_yaw, center_pitch, yaw_span, pitch_span);
    tools::logger()->warn("即将控制云台转动，请确认周围无障碍、线缆有余量；任何时刻按 Ctrl+C 可中止");

    // 发送线程：50Hz 持续发送当前目标（mode=1 只控云台、不开火）
    std::atomic<bool> stop_sender{false};
    std::atomic<float> target_yaw{static_cast<float>(center_yaw)};
    std::atomic<float> target_pitch{static_cast<float>(center_pitch)};
    std::thread sender([&]() {
      while (!stop_sender.load()) {
        gimbal.send(
          true, false, target_yaw.load(), 0.0f, 0.0f, target_pitch.load(), 0.0f, 0.0f);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });

    auto set_target_ramp = [&](double yaw, double pitch) {
      const double yaw0 = target_yaw.load();
      const double pitch0 = target_pitch.load();
      const int steps = std::max(1, ramp_ms / 10);
      for (int s = 1; s <= steps && !exiter.exit(); ++s) {
        const double k = static_cast<double>(s) / steps;
        target_yaw.store(static_cast<float>(yaw0 + (yaw - yaw0) * k));
        target_pitch.store(static_cast<float>(pitch0 + (pitch - pitch0) * k));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    };

    int next_index = find_next_index(output_folder);
    int saved_count = 0;
    int pose_index = 0;
    cv::Mat img;

    for (const auto & pose : poses) {
      if (exiter.exit()) break;
      ++pose_index;
      const double yaw_cmd = center_yaw + pose.dyaw;
      const double pitch_cmd = center_pitch + pose.dpitch;

      set_target_ramp(yaw_cmd, pitch_cmd);

      // 等待云台运动并稳定
      const auto settle_start = std::chrono::steady_clock::now();
      while (!exiter.exit() &&
             std::chrono::steady_clock::now() - settle_start <
               std::chrono::milliseconds(settle_ms)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if (exiter.exit()) break;

      // 读取图像，等待标定板稳定（相邻帧角点位移 < min_move）
      bool saved = false;
      std::vector<cv::Point2f> prev_centers;
      bool has_prev = false;
      const auto wait_start = std::chrono::steady_clock::now();

      while (!exiter.exit() && std::chrono::steady_clock::now() - wait_start <
                                 std::chrono::milliseconds(timeout_ms)) {
        std::chrono::steady_clock::time_point timestamp;
        camera.read(img, timestamp);
        if (img.empty()) continue;

        std::vector<cv::Point2f> centers;
        const bool found = calib::detect_board(img, board, centers, false);
        if (!found) {
          has_prev = false;
          continue;
        }

        double move = 1e9;
        if (has_prev && centers.size() == prev_centers.size()) {
          double sum = 0.0;
          for (std::size_t i = 0; i < centers.size(); ++i)
            sum += cv::norm(centers[i] - prev_centers[i]);
          move = sum / static_cast<double>(centers.size());
        }
        prev_centers = centers;
        has_prev = true;
        if (move >= min_move) continue;  // 还在动/尚未稳定，再看下一帧

        // 稳定：保存图像与对应时刻的四元数（与运行时同一来源）
        const auto img_path = fmt::format("{}/{}.jpg", output_folder, next_index);
        const auto q_path = fmt::format("{}/{}.txt", output_folder, next_index);
        if (!cv::imwrite(img_path, img)) {
          tools::logger()->error("保存图片失败: {}", img_path);
          break;
        }
        const Eigen::Quaterniond q = gimbal.q(timestamp);
        write_q(q_path, q);
        const cv::Rect bbox = cv::boundingRect(centers);
        tools::logger()->info(
          "[{}/{}] 已保存 {}{}（yaw_cmd={:.3f} pitch_cmd={:.3f} rad，bbox {}x{}，move={:.2f}px）",
          pose_index, poses.size(), img_path, fmt::format(" + {}", q_path), yaw_cmd,
          pitch_cmd, bbox.width, bbox.height, move);
        ++next_index;
        ++saved_count;
        saved = true;
        break;
      }

      if (!saved) {
        tools::logger()->warn(
          "[{}/{}] 未能在 {}ms 内识别并稳定捕获标定板（yaw_cmd={:.3f} pitch_cmd={:.3f}），跳过",
          pose_index, poses.size(), timeout_ms, yaw_cmd, pitch_cmd);
      }
    }

    // 停止发送并释放云台控制
    stop_sender.store(true);
    if (sender.joinable()) sender.join();
    gimbal.send(false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    tools::logger()->info(
      "手眼采集结束：成功保存 {} / {} 个姿态，目录 {}", saved_count, poses.size(),
      output_folder);
    if (saved_count < 10) {
      tools::logger()->warn("成功样本少于 10 组，建议调整扫描中心/范围或确认标定板始终可见后重采");
    }
    return 0;
  } catch (const std::exception & e) {
    fmt::print(stderr, "[capture_handeye_irayple] 错误: {}\n", e.what());
    return 1;
  }
}
