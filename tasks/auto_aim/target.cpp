#include "target.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numeric>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  update_count_(0),
  armor_num_(armor_num),
  nominal_radius_(radius),
  t_(t),
  is_switch_(false),
  is_converged_(false),
  switch_count_(0)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // x vx y vy z vz a w r l h ax ay
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  // ax/ay: 车体系加速度（CA 模型），在状态尾部追加，不影响任何已有下标
  Eigen::VectorXd x0{
    {center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0, 0, 0}};  //初始化预测量
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

Target::Target(double x, double vyaw, double radius, double h)
: armor_num_(4), nominal_radius_(radius)
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h, 0, 0}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt);
  t_ = t;
}

void Target::predict(double dt)
{
  // 状态：x vx y vy z vz a w r l h ax ay（13 维）
  // CA 模型：位置 + 速度 + 加速度；非 CA 时退化为原来的匀速模型。
  const bool ca_ok = use_ca_ && name != ArmorName::outpost && name != ArmorName::base;
  const double d2 = 0.5 * dt * dt;

  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(13, 13);
  F(0, 1) = dt;   // x <- x + vx*dt
  F(2, 3) = dt;   // y <- y + vy*dt
  F(4, 5) = dt;   // z <- z + vz*dt
  F(6, 7) = dt;   // a <- a + w*dt
  if (ca_ok) {
    F(0, 11) = d2;  // x <- ... + 0.5*ax*dt²
    F(1, 11) = dt;  // vx <- vx + ax*dt
    F(2, 12) = d2;
    F(3, 12) = dt;
  }

  // 过程噪声
  double v1, v2;
  if (name == ArmorName::outpost) {
    v1 = 10;   // 前哨站加速度方差
    v2 = 0.1;  // 前哨站角加速度方差
  } else {
    // 默认值保持历史行为；自转靶（小陀螺）时增大转速估计噪声会让 wz 抖动，
    // 直接放大提前量误差，可用 yaml 的 ekf_omega_acc_var 调小。
    v1 = acc_var_;
    v2 = omega_acc_var_;
  }
  auto a = dt * dt * dt * dt / 4;
  auto b = dt * dt * dt / 2;
  auto c = dt * dt;

  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(13, 13);
  if (ca_ok) {
    // 常加加速度（Jerk）模型：
    //   Q = q * [dt^5/20 dt^4/8 dt^3/6; dt^4/8 dt^3/3 dt^2/2; dt^3/6 dt^2/2 dt]
    const double q = jerk_var_;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt3 * dt;
    const double dt5 = dt4 * dt;
    auto fill = [&](int ip, int iv, int ia) {
      Q(ip, ip) = dt5 / 20.0 * q;
      Q(ip, iv) = Q(iv, ip) = dt4 / 8.0 * q;
      Q(ip, ia) = Q(ia, ip) = dt3 / 6.0 * q;
      Q(iv, iv) = dt3 / 3.0 * q;
      Q(iv, ia) = Q(ia, iv) = dt2 / 2.0 * q;
      Q(ia, ia) = dt * q;
    };
    fill(0, 1, 11);
    fill(2, 3, 12);
    // z 方向机动小，保留原来的白噪声加速度模型
    Q(4, 4) = a * v1;
    Q(4, 5) = Q(5, 4) = b * v1;
    Q(5, 5) = c * v1;
  } else {
    Q(0, 0) = a * v1;
    Q(0, 1) = Q(1, 0) = b * v1;
    Q(1, 1) = c * v1;
    Q(2, 2) = a * v1;
    Q(2, 3) = Q(3, 2) = b * v1;
    Q(3, 3) = c * v1;
    Q(4, 4) = a * v1;
    Q(4, 5) = Q(5, 4) = b * v1;
    Q(5, 5) = c * v1;
  }
  // 旋转（a / w）
  Q(6, 6) = a * v2;
  Q(6, 7) = Q(7, 6) = b * v2;
  Q(7, 7) = c * v2;

  // 防止夹角求和出现异常值
  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[6] = tools::limit_rad(x_prior[6]);
    return x_prior;
  };

  // 前哨站转速特判
  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[7]) > 2)
    this->ekf_.x[7] = this->ekf_.x[7] > 0 ? 2.51 : -2.51;

  ekf_.predict(F, Q, f);
  clamp_state();
}

void Target::clamp_state()
{
  // 半径：物理上 0~50cm（前哨站/基地固定较大半径；普通目标允许缩到 0：
  // 单块静止装甲板原地自转时，正确模型是 r=0，否则中心会绕着装甲板转圈）。
  const double MIN_R = (name == ArmorName::outpost || name == ArmorName::base) ? 0.05 : 0.0;
  double r_lo = MIN_R, r_hi = 0.5;
  // 4 装甲普通目标：车体安装半径是已知量（配置 four_armor_radius，靶车 0.2875m）。
  // 单板可见时 r 与旋转中心沿视线方向退化，观测噪声会把 r 推大（0.29→0.47）或推小，
  // 模型预测的其它装甲板就落到车体外、瞄准/射击跟着偏；这里把 r 和 r+l 约束在
  // 标称半径附近（±5%）。
  if (
    armor_num_ == 4 && name != ArmorName::outpost && name != ArmorName::base &&
    nominal_radius_ > 0.0) {
    r_lo = nominal_radius_ * 0.95;
    r_hi = nominal_radius_ * 1.05;
  }
  ekf_.x[8] = std::clamp(ekf_.x[8], r_lo, r_hi);
  // l = r2 - r1：保证 r2 = r + l 也在合法区间
  ekf_.x[9] = std::clamp(ekf_.x[9], r_lo - ekf_.x[8], r_hi - ekf_.x[8]);
  // h：两块装甲板高度差
  ekf_.x[10] = std::clamp(ekf_.x[10], -0.5, 0.5);
  // 角速度：规则限制内（前哨站另有 2.51 的硬约束）
  ekf_.x[7] = std::clamp(ekf_.x[7], -35.0, 35.0);
  // 加速度：地面机器人横向加速度有限
  if (ekf_.x.size() > 11) {
    ekf_.x[11] = std::clamp(ekf_.x[11], -20.0, 20.0);
    ekf_.x[12] = std::clamp(ekf_.x[12], -20.0, 20.0);
  }
  // 线速度：RM 地面机器人最大约 3m/s，限幅防止单帧异常观测/错误匹配把速度推飞
  ekf_.x[1] = std::clamp(ekf_.x[1], -12.0, 12.0);
  ekf_.x[3] = std::clamp(ekf_.x[3], -12.0, 12.0);
  ekf_.x[5] = std::clamp(ekf_.x[5], -12.0, 12.0);
  ekf_.x[6] = tools::limit_rad(ekf_.x[6]);
}

void Target::update(const Armor & armor)
{
  // 装甲板匹配
  int id;
  auto min_angle_error = 1e10;
  const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  // 取前3个distance最小的装甲板
  for (int i = 0; i < 3; i++) {
    const auto & xyza = xyza_i_list[i].first;
    Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    auto angle_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3])) +
                       std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0]));

    if (std::abs(angle_error) < std::abs(min_angle_error)) {
      id = xyza_i_list[i].second;
      min_angle_error = angle_error;
    }
  }

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  update_ypda(armor, id);
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  // Eigen::VectorXd R_dig{{4e-3, 4e-3, 1, 9e-2}};
  auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);
  // 观测 z = {yaw, pitch, distance, armor_yaw}。原实现距离方差取 log(|delta|+1)+1
  // (≈1~2 m²)，几乎放弃 PnP 测距，中心位置/半径在自转目标上容易漂移；姿态角方差
  // 反而只有 ~0.09 rad²。这里按实测 PnP 噪声收紧距离方差，并让姿态角噪声随斜视
  // 角增大，兼顾角速度收敛与斜视时的鲁莽翻转。
  const double angle_var = std::clamp(0.04 + 0.2 * delta_angle * delta_angle, 0.04, 0.4);
  Eigen::VectorXd R_dig{{4e-3, 4e-3, 0.04, angle_var}};

  //测量过程噪声偏差的方差
  Eigen::MatrixXd R = R_dig.asDiagonal();

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);
  clamp_state();
}

// ============================ UVL 观测（无 PnP） ============================

int Target::match_uvl(const Armor & armor, const UvlModel & model, double * out_cost) const
{
  if (out_cost) *out_cost = std::numeric_limits<double>::infinity();
  if (armor.points.size() != 4) return -1;

  // 候选：预测“正面朝向相机”的装甲板，取最正对的 3 块（与 awakening 一致）
  std::vector<std::pair<double, int>> visible;
  visible.reserve(armor_num_);
  for (int i = 0; i < armor_num_; i++) visible.emplace_back(model.visibility(ekf_.x, i), i);
  std::sort(
    visible.begin(), visible.end(),
    [](const std::pair<double, int> & a, const std::pair<double, int> & b) {
      return a.first > b.first;
    });
  const auto candidate_num = std::min<std::size_t>(3, visible.size());

  const std::array<cv::Point2f, 4> meas{
    armor.points[0], armor.points[1], armor.points[2], armor.points[3]};

  // 仅初始化前几帧（且尚未跳板）放宽门限；稳定跟踪后必须用严格门限，
  // 否则代价 900+ 的错误检测/错误装甲编号会把状态一下拉飞。
  const bool initializing = (update_count_ < 3) && !jumped;
  const double gate = initializing ? uvl_params_.match_gate_not_init : uvl_params_.match_gate;

  auto edge_angle = [](const cv::Point2f & a, const cv::Point2f & b) {
    return std::atan2(b.y - a.y, b.x - a.x);
  };

  double best_cost = std::numeric_limits<double>::max();
  int best_id = -1;

  for (std::size_t k = 0; k < candidate_num; k++) {
    const int id = visible[k].second;
    // 初始化后的前几帧状态里 v/w 还是 0，对快速平移+自转的目标预测误差很大：
    // 此时只能继续匹配初始化用的同一块板（last_id），否则容易把代价略低的
    // 相邻/背面板误关联进来，一次错误更新就能把 w 从 0 拉到 -30 rad/s。
    if (initializing && id != last_id) continue;
    const auto pred = model.project_armor(ekf_.x, id);

    cv::Point2f pred_center(0, 0), meas_center(0, 0);
    for (int i = 0; i < 4; i++) {
      pred_center += pred[i];
      meas_center += meas[i];
    }
    pred_center *= 0.25F;
    meas_center *= 0.25F;
    const double center_error = cv::norm(pred_center - meas_center);

    double angle_error = 0.0;
    double perimeter_pred = 0.0;
    double perimeter_meas = 0.0;
    for (int i = 0; i < 4; i++) {
      const int p = (i + 1) % 4;
      angle_error +=
        std::abs(tools::limit_rad(edge_angle(pred[i], pred[p]) - edge_angle(meas[i], meas[p])));
      perimeter_pred += cv::norm(pred[i] - pred[p]);
      perimeter_meas += cv::norm(meas[i] - meas[p]);
    }
    if (perimeter_pred < 1e-6) continue;
    const double side_length_error = std::abs(perimeter_pred - perimeter_meas) / perimeter_pred;

    const double cost = uvl_params_.match_w_center * center_error +
                        uvl_params_.match_w_angle * angle_error +
                        uvl_params_.match_w_side_length * side_length_error;

    if (cost < best_cost) {
      best_cost = cost;
      best_id = id;
    }
  }

  if (out_cost) *out_cost = best_cost;
  if (best_id < 0 || best_cost > gate) {
    tools::logger()->debug(
      "[Target] UVL match out of gate: {:.1f} (gate={:.0f}) r={:.3f} pos=({:.2f},{:.2f})",
      best_cost, gate, ekf_.x[8], ekf_.x[0], ekf_.x[2]);
    if (std::getenv("SP_UVL_DEBUG") != nullptr)
      tools::logger()->info(
        "[UvlDbg] reject cost={:.1f} gate={:.0f} best_id={} meas_c=({:.1f},{:.1f}) "
        "state=({:.2f},{:.2f}) v=({:.2f},{:.2f}) r={:.3f} a={:.2f} w={:.2f} jumped={}",
        best_cost, gate, best_id, armor.center.x, armor.center.y, ekf_.x[0], ekf_.x[2],
        ekf_.x[1], ekf_.x[3], ekf_.x[8], ekf_.x[6], ekf_.x[7], jumped);
    return -1;
  }
  if (std::getenv("SP_UVL_DEBUG") != nullptr)
    tools::logger()->info(
      "[UvlDbg] match id={} cost={:.1f} meas_c=({:.1f},{:.1f}) state=({:.2f},{:.2f}) "
      "v=({:.2f},{:.2f}) r={:.3f} a={:.2f} w={:.2f} jumped={}",
      best_id, best_cost, armor.center.x, armor.center.y, ekf_.x[0], ekf_.x[2], ekf_.x[1],
      ekf_.x[3], ekf_.x[8], ekf_.x[6], ekf_.x[7], jumped);
  return best_id;
}

bool Target::update_uvl_light(
  const UvlModel & model, int id, bool is_left, const cv::Point2f & top,
  const cv::Point2f & bottom)
{
  const UvlVec z = UvlModel::observe(top, bottom);
  const Eigen::MatrixXd H = model.jacobian(ekf_.x, id, is_left);

  // 观测噪声与灯条像素长度成比例（awakening 的做法）
  const double length = std::max(cv::norm(top - bottom), 1.0);
  const double sigma_px = uvl_params_.sigma_px_by_length * length;
  const double sigma_length = uvl_params_.sigma_length_by_length * length;
  const double sigma_angle = uvl_params_.sigma_angle;
  Eigen::Vector4d R_dig{
    {sigma_angle * sigma_angle / 2.0, sigma_px * sigma_px / 2.0, sigma_px * sigma_px / 2.0,
     sigma_length * sigma_length / 2.0}};
  Eigen::Matrix4d R = R_dig.asDiagonal();

  auto h = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd { return model.predict(x, id, is_left); };

  // angle 分量需要做 ±pi 归一化
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    return c;
  };

  const auto z_pred = h(ekf_.x);
  const Eigen::VectorXd res = z_subtract(z, z_pred);
  const Eigen::MatrixXd S = H * ekf_.P * H.transpose() + R;
  const double nis = res.transpose() * S.inverse() * res;

  if (std::getenv("SP_UVL_DEBUG") != nullptr) {
    const Eigen::VectorXd dx = ekf_.P * H.transpose() * S.inverse() * res;
    tools::logger()->info(
      "[UvlDbg] light id={} {} z=({:.3f},{:.1f},{:.1f},{:.1f}) pred=({:.3f},{:.1f},{:.1f},"
      "{:.1f}) res=({:.3f},{:.1f},{:.1f},{:.1f}) dx=({:.3f},{:.3f},{:.3f},{:.3f},{:.3f}) "
      "dth={:.4f} dw={:.3f} P=({:.3f},{:.3f},{:.3f}) nis={:.1f}",
      id, is_left ? "L" : "R", z[0], z[1], z[2], z[3], z_pred[0], z_pred[1], z_pred[2],
      z_pred[3], res[0], res[1], res[2], res[3], dx[0], dx[2], dx[6], dx[7], dx[8], dx[6],
      dx[7], ekf_.P(6, 6), ekf_.P(7, 7), ekf_.P(6, 7), nis);
  }

  // 单条灯条的新息卡方门控：匹配代价通过但和当前预测严重冲突的观测（常见于误检/错误
  // 编号）如果放进去会把状态直接拉飞。χ²(4) 99.99% 约 23.5；实测正常跟踪（含跳板、
  // 6rad/s 自转）NIS 最大 ~7，取 50 留余量。原 300 会放进 NIS=228 的错误观测，
  // 一帧就把 w 拉到 -32 rad/s。
  // 初始化前几帧状态里 v/w 还是 0、预测残差天然偏大（实测首帧 NIS 可达 ~80~120），
  // 此时放宽到 300；且 match 阶段已把候选限制为 last_id 同一块板，不会误关联。
  const bool initializing = (update_count_ < 3) && !jumped;
  const double max_nis = initializing ? 300.0 : 50.0;
  if (!std::isfinite(nis) || nis > max_nis) {
    tools::logger()->debug(
      "[Target] UVL light rejected by NIS: {:.1f} (id={} {})", nis, id, is_left ? "L" : "R");
    return false;
  }

  ekf_.update(z, H, R, h, z_subtract);
  return true;
}

int Target::match_uvl_armor(const Armor & armor, const UvlCameraContext & ctx, double & cost) const
{
  cost = std::numeric_limits<double>::infinity();
  if (armor.points.size() != 4) return -1;
  UvlModel model(ctx, armor_num_, armor_type, name);
  return match_uvl(armor, model, &cost);
}

bool Target::update_uvl(Armor & armor, const UvlCameraContext & ctx)
{
  if (armor.points.size() != 4) return false;
  UvlModel model(ctx, armor_num_, armor_type, name);
  const int id = match_uvl(armor, model);
  if (id < 0) return false;
  return update_uvl_with_model(armor, ctx, model, id);
}

bool Target::update_uvl_with_id(Armor & armor, const UvlCameraContext & ctx, int id)
{
  if (armor.points.size() != 4) return false;
  UvlModel model(ctx, armor_num_, armor_type, name);
  return update_uvl_with_model(armor, ctx, model, id);
}

bool Target::update_uvl_with_model(
  Armor & armor, const UvlCameraContext & ctx, const UvlModel & model, int id)
{
  const Eigen::VectorXd x_before = ekf_.x;
  const Eigen::MatrixXd P_before = ekf_.P;

  // 一块完整装甲板 = 左灯条 + 右灯条两条 UVL 观测；只要有一条被 NIS 门控拒绝，
  // 就回滚整块装甲的更新，避免单侧灯条更新出半残状态。
  if (
    !update_uvl_light(model, id, true, armor.points[0], armor.points[3]) ||
    !update_uvl_light(model, id, false, armor.points[1], armor.points[2])) {
    ekf_.x = x_before;
    ekf_.P = P_before;
    return false;
  }

  clamp_state();
  clamp_state();

  if (id != 0) jumped = true;

  is_switch_ = (id != last_id);
  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  if (std::getenv("SP_UVL_DEBUG") != nullptr)
    tools::logger()->info(
      "[UvlDbg] update id={} state=({:.2f},{:.2f}) v=({:.2f},{:.2f}) r={:.3f} a={:.2f} "
      "w={:.2f}",
      id, ekf_.x[0], ekf_.x[2], ekf_.x[1], ekf_.x[3], ekf_.x[8], ekf_.x[6], ekf_.x[7]);

  // 用滤波后的整车状态回填装甲板三维量（debug / 其它模块仍在用这些字段）
  const Eigen::Matrix3d R_armor2world = model.R_armor2world(ekf_.x, id);
  armor.xyz_in_world = model.armor_xyz(ekf_.x, id);
  armor.xyz_in_gimbal = ctx.R_gimbal2world.transpose() * armor.xyz_in_world;
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);
  armor.ypr_in_gimbal = tools::eulers(
    ctx.R_gimbal2world.transpose() * R_armor2world, 2, 1, 0);
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.yaw_raw = armor.ypr_in_world[0];

  return true;
}

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }
const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  if (!ekf_.x.allFinite()) return true;
  // 位置明显超出场地范围也直接判发散，避免状态被拉飞到几米外仍继续输出
  const double dist_xy = std::hypot(ekf_.x[0], ekf_.x[2]);
  if (!(dist_xy < 15.0) || !(std::abs(ekf_.x[4]) < 3.0)) {
    tools::logger()->debug(
      "[Target] position diverged: ({:.2f},{:.2f},{:.2f})", ekf_.x[0], ekf_.x[2], ekf_.x[4]);
    return true;
  }
  // clamp_state 会把 r、r+l 限幅到合法区间，这里必须用闭区间判断，否则状态
  // 一到限幅边界就会误报发散导致 Tracker 清状态重捕。
  const double min_r = (name == ArmorName::outpost || name == ArmorName::base) ? 0.05 : 0.0;
  auto r = ekf_.x[8];
  auto r2 = ekf_.x[8] + ekf_.x[9];
  auto r_ok = r >= min_r && r <= 0.5;
  auto l_ok = r2 >= min_r && r2 <= 0.5;

  if (r_ok && l_ok) return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", r, ekf_.x[9]);
  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,     0, 0, 0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,     0, 0, 0},
    {0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh, 0, 0},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,     0, 0, 0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0, 0, 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0, 0, 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0, 0, 0},
    {                0,                 0,                 0, 1, 0, 0}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit() { return isinit; }

}  // namespace auto_aim
