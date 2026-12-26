#include <fmt/core.h>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <mutex>
#include <optional>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }"
  "{no-control     | false             | 只观测和显示，不向云台发送控制帧 }";

namespace
{
using Quad = std::vector<cv::Point2f>;

cv::Point2f center(const Quad & q)
{
  return (q[0] + q[1] + q[2] + q[3]) * 0.25F;
}

// Preserve the detector's TL, TR, BR, BL correspondence. Reordering here
// would mask an upside-down camera frame.
double corner_rms(const Quad & a, const Quad & b)
{
  double sum = 0;
  for (int i = 0; i < 4; ++i) {
    const auto d = a[i] - b[i];
    sum += d.dot(d);
  }
  return std::sqrt(sum / 4.0);
}

void draw_reprojection(
  cv::Mat & img, const auto_aim::Solver & solver, const auto_aim::Target & target,
  const std::list<auto_aim::Armor> & armors, const std::optional<Eigen::Vector4d> & aim,
  bool debug, bool log_frame, int frame, const std::string & state, double scale = 1.0)
{
  const auto project = [&](const Eigen::Vector4d & pose) {
    return solver.reproject_armor(pose.head<3>(), pose[3], target.armor_type, target.name);
  };
  const auto to_disp = [scale](const Quad & q) {
    Quad out;
    out.reserve(q.size());
    for (const auto & p : q) out.push_back(p * static_cast<float>(scale));
    return out;
  };
  const auto poses = target.armor_xyza_list();
  const auto id = target.last_id;
  if (id < 0 || id >= static_cast<int>(poses.size())) return;
  const auto tracked = project(poses[id]);
  for (int i = 0; i < static_cast<int>(poses.size()); ++i) {
    if (i != id) tools::draw_points(img, to_disp(project(poses[i])), {255, 255, 0}, 1);
  }
  tools::draw_points(img, to_disp(tracked), {0, 255, 0}, scale < 0.75 ? 2 : 3);
  // 红框 = planner.debug_xyza：MPC 规划轨迹的瞄准点（把射击轨迹瞄准板按 MPC 规划角旋转）
  const auto predicted = aim ? project(*aim) : Quad{};

  // One line per observation so metrics from different plates cannot mix.
  int observation = 0;
  for (const auto & armor : armors) {
    if (armor.name != target.name || armor.type != target.armor_type || armor.points.size() != 4)
      continue;
    tools::draw_points(img, to_disp(armor.points), {0, 255, 255}, 1);
    if (!debug) continue;
    const auto & object = auto_aim::Solver::armor_points(armor.type);
    cv::Vec3d rvec, tvec;
    if (!cv::solvePnP(object, armor.points, solver.camera_matrix(), solver.distort_coeffs(),
                      rvec, tvec, false, cv::SOLVEPNP_IPPE) || !(tvec[2] > 0)) continue;
    Quad fit;
    cv::projectPoints(object, rvec, tvec, solver.camera_matrix(), solver.distort_coeffs(), fit);
    for (const auto & pt : to_disp(fit))
      tools::draw_point(img, pt, {255, 0, 255}, scale < 0.75 ? 1 : 2);
    if (!log_frame) continue;
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    Eigen::Matrix3d camera_rotation;
    cv::cv2eigen(rotation, camera_rotation);
    const Eigen::Matrix3d world_rotation =
      solver.R_gimbal2world() * solver.R_camera2gimbal() * camera_rotation;
    const auto ypr = tools::eulers(world_rotation, 2, 1, 0);
    const auto measured = center(armor.points);
    const auto aim_error = predicted.empty() ? std::numeric_limits<double>::quiet_NaN()
                                             : cv::norm(center(predicted) - measured);
    tools::logger()->info(
      "[ReprojDbg] id={} tracked center={:.1f}px aim center={:.1f}px tracked quad RMS={:.1f}px "
      "full-PnP RMS={:.2f}px PnP-world-ypr=({:.3f},{:.3f},{:.3f})rad model-yaw={:.3f} "
      "det=({:.0f},{:.0f}) frame={} observation={} state={}",
      id, cv::norm(center(tracked) - measured), aim_error, corner_rms(tracked, armor.points),
      corner_rms(fit, armor.points), ypr[0], ypr[1], ypr[2], poses[id][3], measured.x,
      measured.y, frame, observation++, state);
  }
  if (!predicted.empty()) tools::draw_points(img, to_disp(predicted), {0, 0, 255}, 1);
}
}  // namespace

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  const bool no_control = cli.get<bool>("no-control");

  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  // Keep the images at sensor resolution even on a HiDPI Qt desktop.
  setenv("QT_AUTO_SCREEN_SCALE_FACTOR", "0", 1);
  setenv("QT_SCALE_FACTOR", "1", 1);
  const int win_flags = cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL;
  cv::namedWindow("detection", win_flags);
  cv::namedWindow("reprojection", win_flags);
  cv::moveWindow("detection", 0, 40);
  cv::moveWindow("reprojection", 660, 40);

  // 最新目标快照 + 代号：主循环每帧发布并立即唤醒规划线程，新检测结果不用等
  // 规划线程 10ms 周期；无新帧时仍按 10ms 超时重规划（目标按时间外推），
  // 保证向 MCU 下发的指令流在相机帧率不足时仍保持 ~100Hz 连续。
  std::mutex target_mutex;
  std::condition_variable target_cv;
  std::optional<auto_aim::Target> latest_target;
  std::chrono::steady_clock::time_point latest_target_time;
  uint64_t target_generation = 0;

  std::atomic<bool> quit = false;
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;
    bool last_control = false;
    std::ofstream csv;
    if (const char * path = std::getenv("SP_MON_CSV")) {
      csv.open(path);
      if (csv)
        tools::logger()->info("[Monitor] 记录 MPC 输出到 {}", path);
    }

    uint64_t seen_generation = 0;
    auto perf_time = t0;
    int plan_count = 0;
    double plan_ms_sum = 0.0, plan_ms_max = 0.0, age_ms_sum = 0.0;

    while (!quit) {
      std::optional<auto_aim::Target> target;
      std::chrono::steady_clock::time_point target_time;
      {
        std::unique_lock<std::mutex> lock(target_mutex);
        target_cv.wait_for(lock, 10ms, [&] {
          return quit.load() || target_generation != seen_generation;
        });
        if (quit) break;
        seen_generation = target_generation;
        target = latest_target;
        target_time = latest_target_time;
      }

      auto gs = gimbal.state();
      const auto plan_start = std::chrono::steady_clock::now();
      auto plan = planner.plan(target, gs.bullet_speed);
      const auto plan_end = std::chrono::steady_clock::now();
      const double plan_ms =
        std::chrono::duration<double, std::milli>(plan_end - plan_start).count();
      plan_ms_sum += plan_ms;
      plan_ms_max = std::max(plan_ms_max, plan_ms);
      ++plan_count;
      if (target.has_value()) {
        age_ms_sum += std::chrono::duration<double, std::milli>(plan_start - target_time).count();
      }

      if (!no_control) {
        gimbal.send(
          plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);
      }

      if (plan.control != last_control) {
        if (plan.control) {
          tools::logger()->info(
            no_control ? "[AutoAim] 目标已确认（只观测）: yaw={:.3f} pitch={:.3f} fire={}"
                       : "[AutoAim] 目标已确认，下发云台目标数据: yaw={:.3f} pitch={:.3f} fire={}",
            plan.yaw, plan.pitch, plan.fire ? 1 : 0);
        } else {
          tools::logger()->info("[AutoAim] 无有效目标，停止下发控制 (mode=0)");
        }
        last_control = plan.control;
      }

      auto fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      data["gimbal_yaw"] = gs.yaw;
      data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_pitch"] = gs.pitch;
      data["gimbal_pitch_vel"] = gs.pitch_vel;

      data["target_yaw"] = plan.target_yaw;
      data["target_pitch"] = plan.target_pitch;

      data["plan_yaw"] = plan.yaw;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      data["fire"] = plan.fire ? 1 : 0;
      data["center_aim"] = plan.center_aim ? 1 : 0;
      data["fired"] = fired ? 1 : 0;

      if (target.has_value()) {
        data["target_z"] = target->ekf_x()[4];   //z
        data["target_vz"] = target->ekf_x()[5];  //vz
        const auto x = target->ekf_x();
        data["target_x"] = x[0];
        data["target_vx"] = x[1];
        data["target_y"] = x[2];
        data["target_vy"] = x[3];
        data["target_a"] = x[6];
        data["target_r"] = x[8];
        data["target_l"] = x[9];
        data["target_h"] = x[10];
        data["last_id"] = target->last_id;
      }

      if (target.has_value()) {
        data["w"] = target->ekf_x()[7];
      } else {
        data["w"] = 0.0;
      }

      plotter.plot(data);
      if (csv.is_open()) csv << data.dump() << '\n';

      const auto perf_now = std::chrono::steady_clock::now();
      const double perf_dt = std::chrono::duration<double>(perf_now - perf_time).count();
      if (perf_dt >= 1.0 && std::getenv("SP_PERF_LOG") != nullptr) {
        if (plan_count > 0) {
          tools::logger()->info(
            "[Perf] plan {:.1f}Hz compute avg {:.2f}ms max {:.2f}ms target_age avg {:.1f}ms",
            plan_count / perf_dt, plan_ms_sum / plan_count, plan_ms_max, age_ms_sum / plan_count);
        }
        perf_time = perf_now;
        plan_count = 0;
        plan_ms_sum = plan_ms_max = age_ms_sum = 0.0;
      }
    }
  });

  std::string last_tracker_state = "lost";
  auto last_tracker_log = std::chrono::steady_clock::now() - 5s;
  auto last_reprojection_log = std::chrono::steady_clock::now() - 2s;

  const bool debug = std::getenv("SP_REPROJ_DEBUG") != nullptr;
  int frame = 0, last_frame = 0;
  double fps = 0.0;
  auto last_update = std::chrono::steady_clock::now();

  // 两帧流水：上一帧的“等待推理+后处理”与当前帧推理重叠。
  // 单 InferRequest 顺序：读新帧 → 等上一帧结果 → 对当前帧发起异步推理 → 处理/显示上一帧。
  cv::Mat prev_img;
  std::chrono::steady_clock::time_point prev_t;
  int prev_frame = 0;
  bool has_prev = false;

  // 调试窗口半尺寸显示：1280x1024 全尺寸 imshow 在软件渲染下非常慢
  constexpr double kDisplayScale = 0.5;
  cv::Mat disp_base, det_disp, reproj_disp;

  // 主循环分段耗时统计（1s 窗口）：定位相机/推理/跟踪/显示瓶颈
  const auto ms = [](auto d) { return std::chrono::duration<double, std::milli>(d).count(); };
  auto perf_last = std::chrono::steady_clock::now();
  auto last_cam_t = std::chrono::steady_clock::now();
  int perf_frames = 0;
  double acc_read = 0.0, acc_start = 0.0, acc_finish = 0.0, acc_q = 0.0;
  double acc_track = 0.0, acc_draw = 0.0, acc_show = 0.0, acc_cam_dt = 0.0;

  while (!exiter.exit()) {
    const auto iter_start = std::chrono::steady_clock::now();

    // 1) 取相机最新帧（rotate_180 在此完成），上一帧的推理仍在后台运行
    cv::Mat cur_img;
    std::chrono::steady_clock::time_point cur_t;
    camera.read(cur_img, cur_t);
    const auto after_read = std::chrono::steady_clock::now();

    // 2) 等上一帧推理完成，随后立即发起当前帧异步推理，让推理与上一帧的显示重叠
    std::list<auto_aim::Armor> armors;
    std::chrono::steady_clock::time_point after_finish = after_read;
    if (has_prev) {
      armors = yolo.finish_detect(prev_img, prev_frame);
      after_finish = std::chrono::steady_clock::now();
    }
    yolo.start_detect(cur_img, ++frame);
    const auto after_start = std::chrono::steady_clock::now();

    if (!has_prev) {
      prev_img = cur_img;
      prev_t = cur_t;
      prev_frame = frame;
      last_cam_t = cur_t;
      has_prev = true;
      continue;
    }

    // 3) 用“上一帧”的时间戳与云台姿态做跟踪/解算，时间基准保持一致
    auto q = gimbal.q(prev_t);
    solver.set_R_gimbal2world(q);
    const auto after_q = std::chrono::steady_clock::now();

    const auto now = std::chrono::steady_clock::now();
    if (now - last_update >= 1s) {
      fps = (prev_frame - last_frame) / std::chrono::duration<double>(now - last_update).count();
      last_frame = prev_frame;
      last_update = now;
    }
    const auto status =
      fmt::format("#{}  {:.1f} FPS{}", prev_frame, fps, no_control ? "  OBSERVE" : "");

    // 4) 半尺寸显示：detection 窗口
    cv::resize(prev_img, disp_base, cv::Size(), kDisplayScale, kDisplayScale, cv::INTER_LINEAR);
    det_disp = disp_base.clone();
    tools::draw_text(det_disp, status, {6, 16}, {255, 255, 255}, 0.5, 1);
    for (const auto & armor : armors) {
      Quad pts;
      pts.reserve(armor.points.size());
      for (const auto & p : armor.points) pts.push_back(p * static_cast<float>(kDisplayScale));
      tools::draw_points(det_disp, pts, {0, 255, 0}, 1);
      const auto label = fmt::format(
        "{:.2f} {} {} {}", armor.confidence, auto_aim::COLORS[armor.color],
        auto_aim::ARMOR_NAMES[armor.name], auto_aim::ARMOR_TYPES[armor.type]);
      tools::draw_text(
        det_disp, label,
        armor.center * static_cast<float>(kDisplayScale) + cv::Point2f(0, -12), {0, 255, 0}, 0.45,
        1);
    }
    cv::imshow("detection", det_disp);
    const auto after_det_draw = std::chrono::steady_clock::now();

    // 5) 跟踪 + 发布最新目标（立即唤醒 MPC 规划线程）
    auto targets = tracker.track(armors, prev_t);
    const auto tracker_state = tracker.state();
    if (tracker_state != last_tracker_state) {
      const auto log_now = std::chrono::steady_clock::now();
      // temp_lost <-> tracking 抖动时限制日志频率，避免刷屏
      if (tracker_state == "lost" || log_now - last_tracker_log > 1s) {
        tools::logger()->info("[Tracker] state: {} -> {}", last_tracker_state, tracker_state);
        last_tracker_log = log_now;
      }
      last_tracker_state = tracker_state;
    }
    {
      // 发布最新目标并立即唤醒规划线程
      std::lock_guard<std::mutex> lock(target_mutex);
      if (!targets.empty())
        latest_target = targets.front();
      else
        latest_target = std::nullopt;
      latest_target_time = std::chrono::steady_clock::now();
      ++target_generation;
    }
    target_cv.notify_one();
    const auto after_track = std::chrono::steady_clock::now();

    // 6) 半尺寸显示：reprojection 窗口
    reproj_disp = disp_base.clone();
    if (!targets.empty()) {
      const bool log_frame = debug && now - last_reprojection_log >= 1s;
      if (log_frame) last_reprojection_log = now;
      draw_reprojection(reproj_disp, solver, targets.front(), armors,
                        planner.debug_xyza_snapshot(), debug, log_frame, prev_frame, tracker_state,
                        kDisplayScale);
    }
    tools::draw_text(
      reproj_disp, status + "  " + tracker_state, {6, 16}, {255, 255, 255}, 0.5, 1);
    tools::draw_text(
      reproj_disp,
      std::string("green=tracked  yellow=model  cyan=detected  red=MPC aim plate") +
        (debug ? "  magenta=PnP corners" : ""),
      {6, 32}, {255, 255, 255}, 0.4, 1);
    const auto after_reproj_draw = std::chrono::steady_clock::now();
    cv::imshow("reprojection", reproj_disp);
    // pollKey 非阻塞处理 GUI 事件，省去 waitKey(1) 每帧至少 1ms 的等待
    auto key = cv::pollKey();
    const auto after_show = std::chrono::steady_clock::now();
    if (key == 'q') break;

    // 7) 轮转：当前帧成为下一轮的“上一帧”
    prev_img = cur_img;
    prev_t = cur_t;
    prev_frame = frame;

    ++perf_frames;
    acc_read += ms(after_read - iter_start);
    acc_start += ms(after_start - after_finish);
    acc_finish += ms(after_finish - after_read);
    acc_q += ms(after_q - after_start);
    acc_track += ms(after_track - after_det_draw);
    acc_draw += ms(after_det_draw - after_q) + ms(after_reproj_draw - after_track);
    acc_show += ms(after_show - after_reproj_draw);
    acc_cam_dt += ms(prev_t - last_cam_t);
    last_cam_t = prev_t;
    const double perf_dt = std::chrono::duration<double>(after_show - perf_last).count();
    if (perf_dt >= 1.0 && perf_frames > 0 && std::getenv("SP_PERF_LOG") != nullptr) {
      tools::logger()->info(
        "[Perf] main {:.1f}fps cam_dt {:.1f}ms | read {:.1f} finish {:.1f} start {:.1f} q {:.1f} "
        "track {:.1f} draw {:.1f} show {:.1f} | armors {} state {}",
        perf_frames / perf_dt, acc_cam_dt / perf_frames, acc_read / perf_frames,
        acc_finish / perf_frames, acc_start / perf_frames, acc_q / perf_frames,
        acc_track / perf_frames, acc_draw / perf_frames, acc_show / perf_frames, armors.size(),
        tracker_state);
      perf_last = after_show;
      perf_frames = 0;
      acc_read = acc_start = acc_finish = acc_q = acc_track = acc_draw = acc_show = acc_cam_dt =
        0.0;
    }
  }

  quit = true;
  target_cv.notify_all();
  if (plan_thread.joinable()) plan_thread.join();
  if (!no_control) gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
