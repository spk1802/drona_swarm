#ifndef WHYCODE__CNECKLACE_H
#define WHYCODE__CNECKLACE_H

#include <stdlib.h>
#include <math.h>
#include <stdio.h>
#include "whycode/types.h"

namespace whycode {

struct SNecklace {
    int id;
    int rotation;
    int hamming;
};

class CNecklace {
public:
  CNecklace(int bits, int samples, int minimalHamming = 1);

  ~CNecklace();

  SNecklace get(int sequence, bool probabilistic = false, float confidence = 1.0);

  int verifyHamming(int a[], int bits, int len);

  float observationEstimation(float confidence);

  SDecoded decode(char *code, char *realCode, int maxIndex, float segmentV0, float segmentV1);

private:
  SNecklace unknown;
  SNecklace *idArray;

  float* probArray;
  int maxID;
  int idSamples;
  int length;
  int idLength;
  bool debug;

  int getEstimatedID();

  int getHamming(int a, int b);

  int getMinimalHamming(int a, int len);
};

}

#endif
