#include "yolov5.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>

#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
YOLOV5::YOLOV5(const std::string & config_path, bool debug)
: debug_(debug), detector_(config_path, false)
{
  auto yaml = YAML::LoadFile(config_path);

  model_path_ = yaml["yolov5_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();
  binary_threshold_ = yaml["threshold"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  int x = 0, y = 0, width = 0, height = 0;
  x = yaml["roi"]["x"].as<int>();
  y = yaml["roi"]["y"].as<int>();
  width = yaml["roi"]["width"].as<int>();
  height = yaml["roi"]["height"].as<int>();
  use_roi_ = yaml["use_roi"].as<bool>();
  use_traditional_ = yaml["use_traditional"].as<bool>();
  if (yaml["relax_type_check"]) relax_type_check_ = yaml["relax_type_check"].as<bool>();
  if (yaml["relax_force_infantry"]) relax_force_infantry_ = yaml["relax_force_infantry"].as<bool>();
  if (yaml["pixel_color_check"]) pixel_color_check_ = yaml["pixel_color_check"].as<bool>();
  if (yaml["min_armor_ratio"]) min_armor_ratio_ = yaml["min_armor_ratio"].as<double>();
  if (yaml["max_armor_ratio"]) max_armor_ratio_ = yaml["max_armor_ratio"].as<double>();
  if (yaml["max_side_ratio"]) max_side_ratio_ = yaml["max_side_ratio"].as<double>();
  if (yaml["max_rectangular_error"])
    max_rectangular_error_ = yaml["max_rectangular_error"].as<double>() / 57.3;
  if (yaml["min_lightbar_length"])
    min_lightbar_length_ = yaml["min_lightbar_length"].as<double>();
  if (yaml["score_threshold"]) score_threshold_ = yaml["score_threshold"].as<float>();
  roi_ = cv::Rect(x, y, width, height);
  offset_ = cv::Point2f(x, y);

  save_path_ = "imgs";
  std::filesystem::create_directory(save_path_);
  auto model = core_.read_model(model_path_);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, 640, 640, 3})
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    .scale(255.0);

  // TODO: ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY)
  model = ppp.build();
  // 可用 yaml 的 num_threads 覆盖 OpenVINO CPU 推理线程数（未配置则用默认）
  if (yaml["num_threads"] && yaml["num_threads"].as<int>() > 0) {
    compiled_model_ = core_.compile_model(
      model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY),
      ov::inference_num_threads(yaml["num_threads"].as<int>()));
  } else {
    compiled_model_ = core_.compile_model(
      model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
  }
  try {
    tools::logger()->info(
      "[YOLO] 推理线程数: {}", compiled_model_.get_property(ov::inference_num_threads));
  } catch (const std::exception &) {
  }
  // 推理请求复用：每帧 create_infer_request() 会重复分配输入/输出缓冲
  infer_request_ = compiled_model_.create_infer_request();
}

std::list<Armor> YOLOV5::detect(const cv::Mat & raw_img, int frame_count)
{
  start_detect(raw_img, frame_count);
  return finish_detect(raw_img, frame_count);
}

void YOLOV5::start_detect(const cv::Mat & raw_img, int frame_count)
{
  pending_ = false;
  if (raw_img.empty()) {
    tools::logger()->warn("Empty img!, camera drop!");
    return;
  }

  pending_prep_start_ = std::chrono::steady_clock::now();
  cv::Mat bgr_img;
  if (use_roi_) {
    if (roi_.width == -1) {  // -1 表示该维度不裁切
      roi_.width = raw_img.cols;
    }
    if (roi_.height == -1) {  // -1 表示该维度不裁切
      roi_.height = raw_img.rows;
    }
    bgr_img = raw_img(roi_);
  } else {
    bgr_img = raw_img;
  }

  auto x_scale = static_cast<double>(640) / bgr_img.rows;
  auto y_scale = static_cast<double>(640) / bgr_img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(bgr_img.rows * scale);
  auto w = static_cast<int>(bgr_img.cols * scale);

  // preprocess
  auto roi = cv::Rect(0, 0, w, h);
  if (input_img_.empty() || input_w_ != w || input_h_ != h) {
    input_img_ = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    input_w_ = w;
    input_h_ = h;
  }
  cv::resize(bgr_img, input_img_(roi), {w, h});
  ov::Tensor input_tensor(ov::element::u8, {1, 640, 640, 3}, input_img_.data);
  pending_infer_start_ = std::chrono::steady_clock::now();

  // 异步发起推理：调用方可在等待结果期间处理上一帧的跟踪/显示
  infer_request_.set_input_tensor(input_tensor);
  infer_request_.start_async();

  pending_scale_ = scale;
  pending_frame_ = frame_count;
  pending_ = true;
}

std::list<Armor> YOLOV5::finish_detect(const cv::Mat & raw_img, int frame_count)
{
  (void)frame_count;
  if (!pending_) return {};
  pending_ = false;

  infer_request_.wait();
  const auto t_infer_end = std::chrono::steady_clock::now();

  // postprocess
  auto output_tensor = infer_request_.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());

  auto armors = parse(pending_scale_, output, raw_img, pending_frame_);

  if (std::getenv("SP_PERF_LOG")) {
    const auto t_end = std::chrono::steady_clock::now();
    const auto ms = [](auto d) { return std::chrono::duration<double, std::milli>(d).count(); };
    static double prep_sum = 0.0, infer_sum = 0.0, post_sum = 0.0;
    static int n = 0;
    static auto last_log = std::chrono::steady_clock::now();
    prep_sum += ms(pending_infer_start_ - pending_prep_start_);
    infer_sum += ms(t_infer_end - pending_infer_start_);
    post_sum += ms(t_end - t_infer_end);
    ++n;
    const double dt = std::chrono::duration<double>(t_end - last_log).count();
    if (dt >= 1.0) {
      tools::logger()->info(
        "[YOLO] prep {:.1f}ms infer {:.1f}ms post {:.1f}ms armors {}",
        prep_sum / n, infer_sum / n, post_sum / n, armors.size());
      prep_sum = infer_sum = post_sum = 0.0;
      n = 0;
      last_log = t_end;
    }
  }

  return armors;
}

std::list<Armor> YOLOV5::parse(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  // for each row: xywh + classess
  std::vector<int> color_ids, num_ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<std::vector<cv::Point2f>> armors_key_points;
  for (int r = 0; r < output.rows; r++) {
    double score = output.at<float>(r, 8);
    score = sigmoid(score);

    if (score < score_threshold_) continue;

    std::vector<cv::Point2f> armor_key_points;

    //颜色和类别独热向量
    cv::Mat color_scores = output.row(r).colRange(9, 13);     //color
    cv::Mat classes_scores = output.row(r).colRange(13, 22);  //num
    cv::Point class_id, color_id;
    int _class_id, _color_id;
    double score_color, score_num;
    cv::minMaxLoc(classes_scores, NULL, &score_num, NULL, &class_id);
    cv::minMaxLoc(color_scores, NULL, &score_color, NULL, &color_id);
    _class_id = class_id.x;
    _color_id = color_id.x;

    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 0) / scale, output.at<float>(r, 1) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 6) / scale, output.at<float>(r, 7) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 4) / scale, output.at<float>(r, 5) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 2) / scale, output.at<float>(r, 3) / scale));

    float min_x = armor_key_points[0].x;
    float max_x = armor_key_points[0].x;
    float min_y = armor_key_points[0].y;
    float max_y = armor_key_points[0].y;

    for (int i = 1; i < armor_key_points.size(); i++) {
      if (armor_key_points[i].x < min_x) min_x = armor_key_points[i].x;
      if (armor_key_points[i].x > max_x) max_x = armor_key_points[i].x;
      if (armor_key_points[i].y < min_y) min_y = armor_key_points[i].y;
      if (armor_key_points[i].y > max_y) max_y = armor_key_points[i].y;
    }

    cv::Rect rect(min_x, min_y, max_x - min_x, max_y - min_y);

    color_ids.emplace_back(_color_id);
    num_ids.emplace_back(_class_id);
    boxes.emplace_back(rect);
    confidences.emplace_back(score);
    armors_key_points.emplace_back(armor_key_points);
  }

  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);

  std::list<Armor> armors;
  for (const auto & i : indices) {
    if (use_roi_) {
      armors.emplace_back(
        color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i], offset_);
    } else {
      armors.emplace_back(color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i]);
    }
  }

  tmp_img_ = bgr_img;
  const bool yolo_dbg = std::getenv("SP_YOLO_DEBUG") != nullptr;
  if (yolo_dbg) {
    for (const auto & a : armors) {
      tools::logger()->info(
        "[YOLO] raw conf={:.2f} color={} name={} type={} ratio={:.2f} rect_err={:.1f}deg",
        a.confidence, COLORS[a.color], ARMOR_NAMES[a.name], ARMOR_TYPES[a.type], a.ratio,
        a.rectangular_error * 57.3);
    }
  }
  for (auto it = armors.begin(); it != armors.end();) {
    if (relax_type_check_) {
      // 放宽模式：只要求置信度足够，不信任网络给出的编号/大小（包括编号头的
      // not_armor），避免低照度下编号分类抖动把真实装甲板误删。
      if (it->confidence <= min_confidence_) {
        if (yolo_dbg)
          tools::logger()->info("[YOLO] drop low_conf conf={:.2f}", it->confidence);
        it = armors.erase(it);
        continue;
      }
    } else {
      if (!check_name(*it)) {
        if (yolo_dbg)
          tools::logger()->info(
            "[YOLO] drop check_name conf={:.2f} name={}", it->confidence,
            ARMOR_NAMES[it->name]);
        it = armors.erase(it);
        continue;
      }

      if (!check_type(*it)) {
        if (yolo_dbg)
          tools::logger()->info(
            "[YOLO] drop check_type name={} type={}", ARMOR_NAMES[it->name],
            ARMOR_TYPES[it->type]);
        it = armors.erase(it);
        continue;
      }
    }
    // YOLO 关键点退化（如截图里贴边的竖长条误检）直接过滤，避免 PnP 解算发散
    if (!check_geometry(*it)) {
      if (yolo_dbg) {
        const auto & p = it->points;
        tools::logger()->info(
          "[YOLO] drop geometry conf={:.2f} Lh={:.1f} Rh={:.1f} Tw={:.1f} Bw={:.1f} "
          "ratio={:.2f} rect={:.1f}deg",
          it->confidence, cv::norm(p[0] - p[3]), cv::norm(p[1] - p[2]), cv::norm(p[0] - p[1]),
          cv::norm(p[3] - p[2]), it->ratio, it->rectangular_error * 57.3);
      }
      it = armors.erase(it);
      continue;
    }
    // 使用传统方法二次矫正角点；若矫正后几何反而变差（选错灯条等），
    // 回退到 YOLO 原始关键点，而不是把整块有效装甲板删掉。
    const std::vector<cv::Point2f> yolo_points = it->points;
    if (use_traditional_) detector_.detect(*it, bgr_img);
    if (!check_geometry(*it)) {
      if (yolo_dbg) tools::logger()->info("[YOLO] traditional refine invalid, fallback");
      it->points = yolo_points;
    }

    // 像素级颜色校验：丢弃白/灰误检，并用真实像素颜色修正网络颜色头
    if (pixel_color_check_) {
      const auto color = get_pixel_color(bgr_img, *it);
      if (yolo_dbg) {
        tools::logger()->info(
          "[YOLO] pixel_color={} net_color={} conf={:.2f}", COLORS[color], COLORS[it->color],
          it->confidence);
      }
      if (color == Color::extinguish) {
        if (yolo_dbg) tools::logger()->info("[YOLO] drop pixel_color extinguish");
        it = armors.erase(it);
        continue;
      }
      it->color = color;
    }

    if (relax_type_check_) {
      if (relax_force_infantry_ ||
          (it->name != ArmorName::outpost && it->name != ArmorName::base)) {
        // 编号/兵种分类不可信：统一成普通步兵小装甲，避免编号跳变导致跟踪丢失
        it->name = ArmorName::three;
        it->type = ArmorType::small;
      }
    }

    it->center_norm = get_center_norm(bgr_img, it->center);
    ++it;
  }

  if (debug_) draw_detections(bgr_img, armors, frame_count);

  return armors;
}

bool YOLOV5::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于神经网络的迭代
  // if (name_ok && !confidence_ok) save(armor);

  return name_ok && confidence_ok;
}

bool YOLOV5::check_type(const Armor & armor) const
{
  auto name_ok = (armor.type == ArmorType::small)
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
                      armor.name != ArmorName::outpost);

  // 保存异常的图案，用于神经网络的迭代
  // if (!name_ok) save(armor);

  return name_ok;
}

bool YOLOV5::check_geometry(const Armor & armor) const
{
  if (armor.points.size() != 4) return false;
  const auto & p = armor.points;

  // YOLO 关键点顺序（Armor 构造函数约定）：p0=左上, p1=右上, p2=右下, p3=左下
  const double left_h = cv::norm(p[0] - p[3]);
  const double right_h = cv::norm(p[1] - p[2]);
  const double top_w = cv::norm(p[0] - p[1]);
  const double bottom_w = cv::norm(p[3] - p[2]);
  const double min_side = std::min(left_h, right_h);
  const double max_side = std::max(left_h, right_h);
  const double max_w = std::max(top_w, bottom_w);

  if (min_side < 1e-3 || max_side < min_lightbar_length_ || max_w < 1e-3) return false;

  // 装甲板宽/灯条高：小装甲约 2.4、大装甲约 4.1；竖长条误检会 < 1
  const double ratio = max_w / max_side;
  if (ratio < min_armor_ratio_ || ratio > max_armor_ratio_) return false;
  if (max_side / min_side > max_side_ratio_) return false;

  const auto left_center = (p[0] + p[3]) / 2;
  const auto right_center = (p[1] + p[2]) / 2;
  const auto left2right = right_center - left_center;
  const double roll = std::atan2(left2right.y, left2right.x);
  const auto left_vec = p[3] - p[0];
  const auto right_vec = p[2] - p[1];
  const double err_l = std::abs(std::atan2(left_vec.y, left_vec.x) - roll - CV_PI / 2);
  const double err_r = std::abs(std::atan2(right_vec.y, right_vec.x) - roll - CV_PI / 2);
  if (std::max(err_l, err_r) > max_rectangular_error_) return false;

  return true;
}

Color YOLOV5::get_pixel_color(const cv::Mat & bgr_img, const Armor & armor) const
{
  if (armor.points.size() != 4 || bgr_img.empty()) return Color::extinguish;

  std::vector<cv::Point> poly(4);
  for (int i = 0; i < 4; ++i)
    poly[i] = cv::Point(cvRound(armor.points[i].x), cvRound(armor.points[i].y));

  const cv::Rect bb = cv::boundingRect(poly) & cv::Rect(0, 0, bgr_img.cols, bgr_img.rows);
  if (bb.width < 4 || bb.height < 4) return Color::extinguish;

  const cv::Mat roi = bgr_img(bb);

  // 装甲板左右两侧是灯条（p0-p3 左边，p1-p2 右边），只统计靠近这两条边的像素，
  // 避免中间白色数字/板面反光把颜色均值冲淡导致蓝/红灯条被误判成 extinguish。
  const auto dist_to_segment = [](const cv::Point2f & pt, const cv::Point2f & a,
                                  const cv::Point2f & b) {
    const cv::Point2f ab = b - a;
    const cv::Point2f ap = pt - a;
    const float denom = ab.dot(ab);
    if (denom < 1e-6f) return cv::norm(ap);
    const float t = std::clamp(ab.dot(ap) / denom, 0.0f, 1.0f);
    return cv::norm(pt - (a + t * ab));
  };

  const double avg_w = 0.5 * (cv::norm(armor.points[0] - armor.points[1]) +
                              cv::norm(armor.points[3] - armor.points[2]));
  const double band = std::clamp(avg_w * 0.12, 3.0, 14.0);

  // 分别统计左/右两侧灯条带内的最亮值（x, y 为 bb 内坐标，转回原图坐标计算距离）
  int max_bright = 0, left_max = 0, right_max = 0;
  for (int y = 0; y < roi.rows; ++y) {
    const auto * row = roi.ptr<cv::Vec3b>(y);
    for (int x = 0; x < roi.cols; ++x) {
      const cv::Point2f pt(static_cast<float>(x + bb.x), static_cast<float>(y + bb.y));
      const double dl = dist_to_segment(pt, armor.points[0], armor.points[3]);
      const double dr = dist_to_segment(pt, armor.points[1], armor.points[2]);
      if (std::min(dl, dr) > band) continue;
      const int bright = std::max({int(row[x][0]), int(row[x][1]), int(row[x][2])});
      max_bright = std::max(max_bright, bright);
      if (dl <= band) left_max = std::max(left_max, bright);
      if (dr <= band) right_max = std::max(right_max, bright);
    }
  }
  if (max_bright < 30) return Color::extinguish;

  // 真实装甲板左右各有一根灯条：两侧都必须有足够亮的像素，且亮度不能差太多。
  // 云台横梁两端的单根装饰灯带 / 反光只有一侧亮，会被 YOLO 偶尔预测成装甲板
  // （例如 0.36 置信度的蓝 three small），在这里直接拒绝。
  const int min_side_bright = std::max(60, static_cast<int>(binary_threshold_ * 0.8));
  const bool both_sides_bright = left_max >= min_side_bright &&
                                 right_max >= min_side_bright &&
                                 std::min(left_max, right_max) * 100 >= max_bright * 40;
  if (!both_sides_bright) {
    if (std::getenv("SP_YOLO_DEBUG") != nullptr) {
      tools::logger()->info(
        "[YOLO] drop lightbar pair missing left_max={} right_max={} max={} band={:.1f}",
        left_max, right_max, max_bright, band);
    }
    return Color::extinguish;
  }

  // 只统计最亮的一部分灯条像素
  const int bright_thresh = std::max(30, max_bright * 55 / 100);
  double B = 0, G = 0, R = 0;
  int n = 0, n_left = 0, n_right = 0;
  for (int y = 0; y < roi.rows; ++y) {
    const auto * row = roi.ptr<cv::Vec3b>(y);
    for (int x = 0; x < roi.cols; ++x) {
      const cv::Point2f pt(static_cast<float>(x + bb.x), static_cast<float>(y + bb.y));
      const double dl = dist_to_segment(pt, armor.points[0], armor.points[3]);
      const double dr = dist_to_segment(pt, armor.points[1], armor.points[2]);
      if (std::min(dl, dr) > band) continue;
      const auto v = row[x];
      if (std::max({int(v[0]), int(v[1]), int(v[2])}) < bright_thresh) continue;
      if (dl <= band) ++n_left;
      if (dr <= band) ++n_right;
      B += v[0];
      G += v[1];
      R += v[2];
      ++n;
    }
  }
  if (n == 0 || n_left < 4 || n_right < 4) return Color::extinguish;
  B /= n;
  G /= n;
  R /= n;

  if (std::getenv("SP_YOLO_DEBUG") != nullptr) {
    tools::logger()->info(
      "[YOLO] pixel sample B={:.0f} G={:.0f} R={:.0f} n={} (L={} R={}) max={} band={:.1f}",
      B, G, R, n, n_left, n_right, max_bright, band);
  }

  if (R > 40 && R > 1.08 * B) return Color::red;
  if (B > 40 && B > 1.08 * R) return Color::blue;
  return Color::extinguish;
}

cv::Point2f YOLOV5::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

void YOLOV5::draw_detections(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const
{
  auto detection = img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});
  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {} {} {}", armor.confidence, COLORS[armor.color], ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.center, {0, 255, 0});
  }

  if (use_roi_) {
    cv::Scalar green(0, 255, 0);
    cv::rectangle(detection, roi_, green, 2);
  }
  cv::resize(detection, detection, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
  cv::imshow("detection", detection);
}

void YOLOV5::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  auto img_path = fmt::format("{}/{}_{}.jpg", save_path_, armor.name, file_name);
  cv::imwrite(img_path, tmp_img_);
}

double YOLOV5::sigmoid(double x)
{
  if (x > 0)
    return 1.0 / (1.0 + exp(-x));
  else
    return exp(x) / (1.0 + exp(x));
}

std::list<Armor> YOLOV5::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return parse(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim