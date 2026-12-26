#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "uvl.hpp"

namespace auto_aim
{

class Target
{
public:
  ArmorName name;
  ArmorType armor_type;
  ArmorPriority priority;
  bool jumped;
  int last_id = 0;  // Most recently matched armor index

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);

  // 常规观测：需要 armor 已经过 PnP（armor.ypd_in_world / ypr_in_world）
  void update(const Armor & armor);

  // UVL 观测：直接把图像上的左右灯条拆成 (angle, cx, cy, length) 观测，
  // 由整车状态投影预测观测值，不再依赖 PnP。
  // 返回 false 表示匹配门限内没有找到对应编号的装甲板。
  bool update_uvl(Armor & armor, const UvlCameraContext & ctx);

  // 只做 UVL 几何匹配、不改变滤波器状态；cost 返回图像四边形匹配代价，
  // 未匹配返回 -1。供 Tracker 在一帧多块检测中挑选最优检测，避免误检把状态拉飞。
  int match_uvl_armor(const Armor & armor, const UvlCameraContext & ctx, double & cost) const;

  // 用已匹配的装甲编号 id 执行 UVL 更新（不再重新做匹配）。
  bool update_uvl_with_id(Armor & armor, const UvlCameraContext & ctx, int id);

  void set_uvl_params(const UvlParams & params) { uvl_params_ = params; }
  int armor_num() const { return armor_num_; }

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  bool diverged() const;

  bool convergened();

  // 只读版本：供 Shooter 等 const 上下文判断是否已收敛
  bool converged() const { return is_converged_; }

  bool isinit = false;

  bool checkinit();

  // EKF 过程噪声（Piecewise White Noise Model）。默认值与原实现一致，
  // 自转目标的转速估计精度对提前量影响极大，可通过 yaml 调整。
  void set_process_noise(double acc_var, double omega_acc_var)
  {
    acc_var_ = acc_var;
    omega_acc_var_ = omega_acc_var;
  }

  // 匀加速(CA)模型：状态尾部追加 x/y 方向加速度，用 jerk 噪声推进。
  // 匀速模型在靶车反向（变速端点）时会滞后半个加速度周期，实测把
  // 2m/s 平移的装甲位置误差从米级压到 0.2m 以内；旋转不受影响。
  void set_ca_model(bool enable, double jerk_var)
  {
    use_ca_ = enable;
    jerk_var_ = jerk_var;
  }

private:
  double acc_var_ = 100.0;
  double omega_acc_var_ = 400.0;
  bool use_ca_ = true;
  double jerk_var_ = 200.0;

  int armor_num_;
  int switch_count_;
  int update_count_;
  // 标称半径（配置的 four_armor_radius）。单板可见时 r 与旋转中心沿视线退化，
  // EKF 观测噪声会把 r 越推越大，用它做上限约束。
  double nominal_radius_ = 0.0;

  bool is_switch_, is_converged_;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  // UVL 观测下半径/高度几乎不可观测（单装甲时与距离退化），
  // 必须在每次预测/更新后限幅，否则会被单帧残差推到非物理值并连带整车几何崩掉。
  void clamp_state();

  // UVL 观测相关
  UvlParams uvl_params_;
  int match_uvl(const Armor & armor, const UvlModel & model, double * out_cost = nullptr) const;
  bool update_uvl_with_model(
    Armor & armor, const UvlCameraContext & ctx, const UvlModel & model, int id);
  bool update_uvl_light(
    const UvlModel & model, int id, bool is_left, const cv::Point2f & top,
    const cv::Point2f & bottom);

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP