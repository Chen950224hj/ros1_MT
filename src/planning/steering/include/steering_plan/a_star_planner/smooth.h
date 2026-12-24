#pragma once

#include "type.h"

namespace steering {

class Smoother {
 public:
  Smoother() = default;
  ~Smoother() = default;

  VectorVec4d smoothPath(const VectorVec4d& raw_path,
                         double alpha = 0.2,  // 原始路径保真权重
                         double beta = 0.8,   // 平滑权重
                         int max_iter = 50);

  VectorVec4d smoothPathTwoStage(const VectorVec4d& raw_path, double max_kappa, int max_iter);
};

}  // namespace steering
