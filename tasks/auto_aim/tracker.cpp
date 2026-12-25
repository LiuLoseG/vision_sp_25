#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  detect_miss_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  if (yaml["max_detect_miss_count"])
    max_detect_miss_count_ = yaml["max_detect_miss_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
  // 自转目标的转速估计精度直接决定提前量，默认值与原实现一致（100/400）
  if (yaml["ekf_acc_var"]) acc_var_ = yaml["ekf_acc_var"].as<double>();
  if (yaml["ekf_omega_acc_var"]) omega_acc_var_ = yaml["ekf_omega_acc_var"].as<double>();
  if (yaml["ekf_ca"]) use_ca_ = yaml["ekf_ca"].as<bool>();
  if (yaml["ekf_jerk_var"]) jerk_var_ = yaml["ekf_jerk_var"].as<double>();
  if (yaml["ekf_radius_var"]) radius_var_ = yaml["ekf_radius_var"].as<double>();
  if (yaml["ekf_init_w_var"]) init_w_var_ = yaml["ekf_init_w_var"].as<double>();
  if (yaml["four_armor_radius"]) {
    const double configured_radius = yaml["four_armor_radius"].as<double>();
    if (!std::isfinite(configured_radius) || configured_radius <= 0.0 || configured_radius > 0.5) {
      throw std::runtime_error("four_armor_radius must be finite and in (0, 0.5] m");
    }
    four_armor_radius_ = configured_radius;
  }
  if (yaml["image_center"] && yaml["image_center"].IsSequence() &&
      yaml["image_center"].size() == 2) {
    image_center_ = cv::Point2f(
      yaml["image_center"][0].as<float>(), yaml["image_center"][1].as<float>());
  } else if (yaml["camera_matrix"] && yaml["camera_matrix"].IsSequence() &&
             yaml["camera_matrix"].size() == 9) {
    // 没有显式配置时退而使用内参主点，避免相机分辨率改变后排序失效
    image_center_ = cv::Point2f(
      yaml["camera_matrix"][2].as<float>(), yaml["camera_matrix"][5].as<float>());
  }

  // 观测源：默认使用 UVL（无 PnP）观测模型
  if (yaml["observation"]) {
    observation_ = (yaml["observation"].as<std::string>() == "pnp") ? Observation::pnp
                                                                     : Observation::uvl;
  }

  // UVL 观测/匹配参数，缺省值见 UvlParams
  if (yaml["uvl"]) {
    const auto uvl = yaml["uvl"];
    auto read = [&](const char * key, double & value) {
      if (uvl[key]) value = uvl[key].as<double>();
    };
    read("sigma_px_by_length", uvl_params_.sigma_px_by_length);
    read("sigma_length_by_length", uvl_params_.sigma_length_by_length);
    read("sigma_angle", uvl_params_.sigma_angle);
    read("match_w_center", uvl_params_.match_w_center);
    read("match_w_angle", uvl_params_.match_w_angle);
    read("match_w_side_length", uvl_params_.match_w_side_length);
    read("match_gate", uvl_params_.match_gate);
    read("match_gate_not_init", uvl_params_.match_gate_not_init);
  }

  tools::logger()->info(
    "[Tracker] 观测模型: {}", observation_ == Observation::uvl ? "UVL(无 PnP)" : "PnP");
}

UvlCameraContext Tracker::camera_context() const
{
  UvlCameraContext ctx;
  ctx.camera_matrix = solver_.camera_matrix();
  ctx.distort_coeffs = solver_.distort_coeffs();
  ctx.R_camera2gimbal = solver_.R_camera2gimbal();
  ctx.t_camera2gimbal = solver_.t_camera2gimbal();
  ctx.R_gimbal2world = solver_.R_gimbal2world();
  return ctx;
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  // 30fps 主循环偶尔渲染/推理抖动到 ~100ms，阈值卡 0.1s 会把正常跟踪强行复位成
  // lost 并在重捕时引入 PnP 初始跳变，这里放宽到 0.25s。
  constexpr double MAX_FRAME_GAP = 0.25;
  if (state_ != "lost" && dt > MAX_FRAME_GAP) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 过滤前哨站顶部装甲板
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板
  armors.sort([this](const Armor & a, const Armor & b) {
    auto distance_1 = cv::norm(a.center - image_center_);
    auto distance_2 = cv::norm(b.center - image_center_);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  // detecting 仅表示“正在确认目标”，未达到 min_detect_count 前不对外输出，
  // 避免单帧检测抖动直接产生控制脉冲（下位机会在 PC 目标与当前角之间反复跳变）。
  if (state_ == "lost" || state_ == "detecting") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  constexpr double MAX_FRAME_GAP = 0.25;
  if (state_ != "lost" && dt > MAX_FRAME_GAP) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  // 优先选择靠近图像中心的装甲板
  armors.sort([this](const Armor & a, const Armor & b) {
    auto distance_1 = cv::norm(a.center - image_center_);
    auto distance_2 = cv::norm(b.center - image_center_);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
    detect_miss_count_ = 0;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      detect_miss_count_ = 0;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_miss_count_++;
      // 允许确认期间少量漏检（max_detect_miss_count_=0 时与旧逻辑一致）
      if (detect_miss_count_ > max_detect_miss_count_) {
        detect_count_ = 0;
        detect_miss_count_ = 0;
        state_ = "lost";
      }
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
      detect_count_ = 1;
      detect_miss_count_ = 0;
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  if (observation_ == Observation::uvl && armor.points.size() == 4) {
    // 不做 PnP：灯条几何直接给初始状态，后续由 UVL 观测收敛。
    // 四点重投影误差过大说明这一帧的角点/尺寸不可信（例如光晕把灯条并进背景、
    // 大/小装甲判错），从这种初值出发会让滤波长期收敛不回来，直接跳过等下一帧。
    constexpr double MAX_INIT_ERROR_PX = 8.0;
    if (solver_.solve_uvl(armor) > MAX_INIT_ERROR_PX) {
      tools::logger()->debug("[Tracker] UVL 初始化质量不足，跳过本帧");
      return false;
    }
  } else {
    // 没有灯条几何（或显式要求 PnP）时才回退到 solvePnP
    solver_.solve(armor);
  }

  // PnP 离群保护：距离/高度明显异常的观测不建立轨迹，避免首帧就把 EKF 拉飞
  {
    const auto & xyz = armor.xyz_in_world;
    const double dist = xyz.norm();
    if (
      !xyz.allFinite() || !std::isfinite(armor.ypr_in_world[0]) || dist < 0.3 || dist > 15.0 ||
      std::abs(xyz.z()) > 3.0) {
      tools::logger()->debug("[Tracker] 观测距离/高度异常，跳过本帧 (dist={:.2f} z={:.2f})", dist,
        xyz.z());
      return false;
    }
  }

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 1, 1, 1, 1, 1, 0.4, init_w_var_, radius_var_, 1e-3, 1e-3, 4, 4}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0, 0, 0}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    // 半径/高度先验必须很紧：UVL 观测在单装甲可见时对 r/l/h 几乎无信息，
    // 先验给 1（=1m 方差）会让首帧残差直接把 r 推到负值，整车几何崩掉。
    // 初始线速度方差不宜过大：PnP 噪声下会立刻估出几 m/s 的假速度，
    // 短暂丢检时预测位置飞走，重捕后目标/红框大幅摆动；
    // 初始角速度方差放大，让自转目标（小陀螺 w≈2~6rad/s）在 0.3s 内收敛。
    Eigen::VectorXd P0_dig{{1, 1, 1, 1, 1, 1, 0.4, init_w_var_, radius_var_, 1e-3, 1e-3, 4, 4}};
    target_ = Target(armor, t, four_armor_radius_, 4, P0_dig);
  }

  // 普通车辆目标的过程噪声可由 yaml 覆盖（默认值与历史实现一致）
  if (armor.name != ArmorName::outpost && armor.name != ArmorName::base)
    target_.set_process_noise(acc_var_, omega_acc_var_);

  // 匀加速（CA）模型：变速端点跟随更快，默认开启（仅 UVL 链路需要时可关闭）
  target_.set_ca_model(use_ca_, jerk_var_);

  target_.set_uvl_params(uvl_params_);

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  if (observation_ == Observation::uvl) {
    // UVL 观测不需要分类器给出的编号：对每块（已按敌方颜色过滤的）装甲板做
    // 几何门控匹配。但真实场景里蓝灯反射/其它蓝色物体会产生多块误检，如果
    // 所有检测都依次更新同一个滤波器，误检会把状态拉飞；这里只挑匹配代价最小、
    // 且在门限内的一块执行更新。
    const auto ctx = camera_context();
    Armor * best_armor = nullptr;
    int best_id = -1;
    double best_cost = std::numeric_limits<double>::infinity();
    for (auto & armor : armors) {
      if (armor.points.size() != 4) continue;
      double cost = std::numeric_limits<double>::infinity();
      const int id = target_.match_uvl_armor(armor, ctx, cost);
      if (id >= 0 && cost < best_cost) {
        best_cost = cost;
        best_id = id;
        best_armor = &armor;
      }
    }
    if (best_armor == nullptr) return false;
    return target_.update_uvl_with_id(*best_armor, ctx, best_id);
  }

  int found_count = 0;
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
  }

  if (found_count == 0) return false;

  int updated_count = 0;
  // 逆序更新：armors 已按“离图像中心由近到远”排序，最后更新离中心最近的装甲板，
  // 这样 Target::last_id 会停在当前正对相机的主装甲板上（多块装甲板同时可见时，
  // 避免 Planner 瞄准到最后一帧处理的侧/后方装甲板导致瞄准点左右跳）。
  for (auto it = armors.rbegin(); it != armors.rend(); ++it) {
    auto & armor = *it;
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;

    // 用预测的各装甲板在图像上的位置找到最可能是哪一块，把它的 yaw 作为时间先验
    auto yaw_hint = std::numeric_limits<double>::quiet_NaN();
    double best_px_dist = 1e9;
    for (const auto & xyza : target_.armor_xyza_list()) {
      auto image_points = solver_.reproject_armor(
        xyza.head<3>(), xyza[3], target_.armor_type, target_.name);
      if (image_points.size() != 4) continue;
      cv::Point2f c(0, 0);
      for (const auto & p : image_points) c += p;
      c *= 0.25f;
      const double d = cv::norm(c - armor.center);
      if (std::isfinite(d) && d < best_px_dist) {
        best_px_dist = d;
        yaw_hint = xyza[3];
      }
    }

    solver_.solve(armor, yaw_hint);

    // PnP 离群保护：距离/高度明显异常的观测不送入 EKF，避免 target 状态被拉飞
    const auto & xyz = armor.xyz_in_world;
    const double dist = xyz.norm();
    if (
      !xyz.allFinite() || !std::isfinite(armor.ypr_in_world[0]) || dist < 0.3 || dist > 15.0 ||
      std::abs(xyz.z()) > 3.0) {
      continue;
    }

    if (std::getenv("SP_TRACK_DEBUG") != nullptr) {
      tools::logger()->info(
        "[TrackDbg] ypr=({:.3f},{:.3f},{:.3f}) ypd=({:.3f},{:.3f},{:.3f}) hint={:.3f} "
        "pts={}",
        armor.ypr_in_world[0], armor.ypr_in_world[1], armor.ypr_in_world[2],
        armor.ypd_in_world[0], armor.ypd_in_world[1], armor.ypd_in_world[2], yaw_hint,
        armor.points.size());
    }

    target_.update(armor);
    if (std::getenv("SP_TRACK_DEBUG") != nullptr) {
      const auto & x = target_.ekf_x();
      tools::logger()->info(
        "[TrackDbg] id={} a={:.3f} w={:.2f} r={:.3f} x={:.2f} y={:.2f} z={:.2f} vx={:.2f} "
        "vy={:.2f}",
        target_.last_id, x[6], x[7], x[8], x[0], x[2], x[4], x[1], x[3]);
    }
    ++updated_count;
  }

  return updated_count > 0;
}

}  // namespace auto_aim
