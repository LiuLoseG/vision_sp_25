#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
  // 自转目标的转速估计精度直接决定提前量，默认值与原实现一致（100/400）
  if (yaml["ekf_acc_var"]) acc_var_ = yaml["ekf_acc_var"].as<double>();
  if (yaml["ekf_omega_acc_var"]) omega_acc_var_ = yaml["ekf_omega_acc_var"].as<double>();
  if (yaml["ekf_ca"]) use_ca_ = yaml["ekf_ca"].as<bool>();
  if (yaml["ekf_jerk_var"]) jerk_var_ = yaml["ekf_jerk_var"].as<double>();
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
  if (state_ != "lost" && dt > 0.1) {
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

  if (state_ == "lost") return {};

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
  if (state_ != "lost" && dt > 0.1) {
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
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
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

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-3, 1e-3, 1e-3, 4, 4}};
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
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-3, 1e-3, 1e-3, 4, 4}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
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
    // UVL 观测不需要分类器给出的编号：直接对每块（已按敌方颜色过滤的）装甲板做
    // 几何门控匹配，匹配成功就以图像灯条观测更新整车状态。
    // 仿真/实车的小装甲编号分类都不可靠，按编号过滤会丢掉大量有效观测
    // （实测 2m/s 平移时有 27% 的帧因此被判为 temp_lost，只能开环预测）。
    const auto ctx = camera_context();
    int matched = 0;
    for (auto & armor : armors) {
      if (armor.points.size() != 4) continue;
      if (target_.update_uvl(armor, ctx)) ++matched;
    }
    return matched > 0;
  }

  int found_count = 0;
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
  }

  if (found_count == 0) return false;

  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    solver_.solve(armor);
    target_.update(armor);
  }

  return true;
}

}  // namespace auto_aim