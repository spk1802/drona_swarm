#ifndef WHYCODE__CWHYCON_H
#define WHYCODE__CWHYCON_H

#include <vector>
#include <deque>
#include <map>
#include <array>
#include <stdlib.h>
#include <string>
#include <cmath>
#include <memory>

#include <opencv2/opencv.hpp>

#include "whycode/CCircleDetect.h"
#include "whycode/CTransformation.h"
#include "whycode/CNecklace.h"
#include "whycode/CRawImage.h"

namespace whycode {

class CWhycode {
public:
  int num_found_ = 0;
  int num_static_ = 0;

  int id_bits_;
  int id_samples_;
  int hamming_dist_;

  ~CWhycode();
  
  void init(float circle_diam, int id_b, int id_s, int ham_dist);

  void setDrawing(bool draw_coords, bool draw_segments);

  void autocalibration();

  void manualcalibration();

  void selectMarker(float x, float y);

  void updateCameraInfo(const std::array<double, 9> &intrinsic_mat, const std::vector<double> &distortion_coeffs);

  std::vector<SMarker> processImage(CRawImage &image);

  void set_parameters(Parameters &p);

  Parameters get_parameters();

  bool is_calibrated();

  void setCalibrationConfig(const CalibrationConfig &config);

  CalibrationConfig getCalibrationConfig();

  void saveCalibration(const std::string &str);

  void loadCalibration(const std::string &str);

private:
  Parameters params_{};

  int eval_time_;

  CTransformation *trans_;
  CNecklace *decoder_;

  std::vector<SMarker> current_marker_array_;
  std::vector<SMarker> last_marker_array_;
  std::vector<std::unique_ptr<CCircleDetect>> detector_array_;

  bool calibrated_coords_ = false;

  std::array<std::map<int, int>, 4> indices_autocalib;
  int index_autocalib[4];

  const int calibration_steps_ = 20;
  const int auto_calibration_steps_ = 30;
  const int auto_calibration_pre_steps_ = 10;
  int calib_num_ = 5;
  STrackedObject calib_[4];
  std::vector<STrackedObject> calib_tmp_;
  int calib_step_ = calibration_steps_ + 2;
  
  bool autocalibrate_ = false;
  bool mancalibrate_ = false;

  ETransformType last_transform_type_ = TRANSFORM_2D;
  int was_markers_ = 1;

  void manualCalib();

  void autoCalib();
};

}

#endif
