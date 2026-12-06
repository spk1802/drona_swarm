#ifndef WHYCODE__CTRANSFORMATION_H
#define WHYCODE__CTRANSFORMATION_H

#include <string>
#include <vector>
#include <array>
#include <opencv2/opencv.hpp>

#include "whycode/types.h"

namespace whycode {

class CTransformation {
public:
  CTransformation(float circle_diam);

  void updateCameraParams(const std::array<double, 9> &intri, const std::vector<double> &dist);

  SEllipseCenters calcSolutions(const SSegment segment);

  void transformCoordinates(STrackedObject &obj);
  
  void calcOrientation(STrackedObject &obj);

  ETransformType getTransformType();

  void setTransformType(int trans);

  void setTransformType(ETransformType trans);

  void setCircleDiameter(const float circle_diam);

  void calibrate2D(const STrackedObject *in, const float g_dim_x, const float g_dim_y, const float robot_radius = 0.0, const float robot_height = 0.0, const float camera_height = 1.0);

  void calibrate3D(const STrackedObject *o, const float g_dim_x, const float g_dim_y);

  void setCalibrationConfig(const CalibrationConfig &config);

  CalibrationConfig getCalibrationConfig();

  bool is_calibrated(){ return calibrated_; };

private:
  void transform2D(STrackedObject &o);

  void transform3D(STrackedObject &o, const int num = 4);

  S3DTransform calibrate3D(const STrackedObject &o0, const STrackedObject &o1, const STrackedObject &o2, const float g_dim_x, const float g_dim_y);

  void transformXY(float &x,float &y);

  void reTransformXY(float &x, float &y, float &z);

  void calcQuaternion(STrackedObject &obj);

  void calcEulerFromQuat(STrackedObject &obj);

  void normalize_quaternion(float &qx1, float &qy1, float &qz1, float &qw1);
  float quaternion_norm(float qx1, float qy1, float qz1, float qw1);
  void conjugate_quaternion(float qx1, float qy1, float qz1, float qw1, float &qx2, float &qy2, float &qz2, float &qw2);
  void hamilton_product(float qx1, float qy1, float qz1, float qw1, float qx2, float qy2, float qz2, float qw2, float &qx3, float &qy3, float &qz3, float &qw3);
  SEllipseCenters calcEigen(const float *data);

  bool calibrated_ = false;
  float grid_dim_x_;
  float grid_dim_y_;
  float circle_diameter_;
  
  float hom_[9];
  S3DTransform D3transform_[4];
  ETransformType transform_type_;

  cv::Mat intrinsic_mat_;
  cv::Mat distortion_coeffs_;
};

}

#endif
