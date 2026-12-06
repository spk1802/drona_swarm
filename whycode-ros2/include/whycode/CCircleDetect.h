#ifndef WHYCODE__CCIRCLEDETECT_H
#define WHYCODE__CCIRCLEDETECT_H

#include <math.h>
#include <memory>
#include "whycode/CRawImage.h"
#include "whycode/CTransformation.h"
#include "whycode/CNecklace.h"
#include "whycode/types.h"

#define INNER 0
#define OUTER 1

namespace whycode {

struct SSegSmall {
    float x, y;
    float m0, m1;
    float v0, v1;
};

class CCircleDetect {
public:
  CCircleDetect(bool id, int bits, int samples, bool draw, CTransformation *trans, CNecklace *decoder);

  void reconfigure(float ict,float fct,float art,float cdtr,float cdta, bool id, int minS, int maxS, int minS_outer, int minS_inner);

  SMarker findSegment(CRawImage &image, SSegment init);

  void setDraw(bool draw);

  int debug;
  bool draw_, lastTrackOK;
  bool localSearch;
  bool identify;

private:
  bool examineSegment(CRawImage &image, SSegment *segmen, int ii, float areaRatio, bool is_inner = false);

  SSegment calcSegment(SSegment segment,int size,long int x,long int y,long int cm0,long int cm1,long int cm2);

  void bufferCleanup(SSegment init);

  bool changeThreshold();

  float normalizeAngle(float a);

  void adjustDimensions(int wi, int he);

  bool ambiguityAndObtainCode(CRawImage &image);
  void ambiguityPlain();

  CTransformation *trans_;
  CNecklace *decoder_;
  
  int idBits;
  int idSamples;
  int hammingDist;
  bool track;
  int maxFailed;
  int numFailed;
  int threshold; 

  int minSize;
  int maxSize;
  int minSizeOuter;
  int minSizeInner;
  int lastThreshold;
  int thresholdBias; 
  int maxThreshold; 

  int thresholdStep;
  float circularTolerance;
  float circularityTolerance;
  float ratioTolerance;
  float centerDistanceToleranceRatio;
  int centerDistanceToleranceAbs;
  bool enableCorrections;

  int ID;
  int step;
  SSegment inner;
  SSegment outer;
  int lastOuterSize;
  int lastInnerSize;
  float outerAreaRatio, innerAreaRatio, areasRatio;
  int queueStart, queueEnd, queueOldStart, numSegments;
  int expand[4];
  unsigned char *ptr;
  float diameterRatio;
  bool ownBuffer;

  static int width;
  static int height;
  static int len;
  static std::unique_ptr<int> buffer;
  static std::unique_ptr<int> queue;

  SEllipseCenters ellipse_centers;
  STrackedObject tracked_object;
};

}

#endif
