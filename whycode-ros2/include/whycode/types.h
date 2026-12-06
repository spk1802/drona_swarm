#ifndef WHYCODE__TYPES_H
#define WHYCODE__TYPES_H

namespace whycode {

struct Parameters {
  int id_bits;
  int id_samples = 360;
  int hamming_dist = 1;
  
  bool draw_coords = true;
  bool draw_segments = true;
  bool use_gui = true;
  bool identify = true;
  int coords_method;
  int num_markers = 1;
  int min_size = 100;
  int max_size = 1000000;
  int min_size_outer = 50;
  int min_size_inner = 30;
  double circle_diameter = 0.122;
  double calib_dist_x = 1.0;
  double calib_dist_y = 1.0;
  double initial_circularity_tolerance = 100.0;
  double final_circularity_tolerance = 2.0;
  double area_ratio_tolerance = 40.0;
  double center_distance_tolerance_ratio = 10.0;
  double center_distance_tolerance_abs = 5.0;

  bool operator==(const Parameters&) const = default;
};

struct SDecoded {
  float angle;
  int id;
  int edgeIndex;
};

struct SSegment {
  float x;
  float y;
  float angle, horizontal;
  int size;
  int maxy, maxx, miny, minx;
  int mean;
  int type;
  float roundness;
  float bwRatio;
  bool round;
  bool valid;
  float m0, m1;
  float v0, v1;
  float r0, r1;
  int ID;
};

typedef enum {
  TRANSFORM_NONE = 0,
  TRANSFORM_2D = 1,
  TRANSFORM_3D = 2,
  TRANSFORM_4D = 3,
  TRANSFORM_INV = 4,
  TRANSFORM_NUMBER = 5
} ETransformType;

struct STrackedObject {
  float u, v;
  float x, y, z, d;
  float roll, pitch, yaw;
  float angle;
  float n0, n1, n2;
  float qx, qy, qz, qw;
};

struct SEllipseCenters {
  float u[2];
  float v[2];
  float n[2][3];
  float t[2][3];
};

struct S3DTransform {
  float orig[3];
  float simlar[9];
};

struct SMarker {
  bool valid;
  SSegment seg;
  STrackedObject obj;
  int outer_size;
  int inner_size;
};

struct CalibrationConfig {
  float grid_dim_x_;
  float grid_dim_y_;
  float hom_[9];
  S3DTransform D3transform_[4];
};

}

#endif
