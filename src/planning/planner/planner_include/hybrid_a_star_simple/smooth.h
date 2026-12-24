#pragma once

#include "type.h"

namespace SmoothMethod
{

    class Smoother
    {
    public:
        Smoother() = default;
        ~Smoother() = default;

        VectorVec4d smoothPath(const VectorVec4d &raw_path,
                               bool is_forward,
                               double alpha = 0.2, // 原始路径保真权重
                               double beta = 0.8,  // 平滑权重
                               int max_iter = 50);
    };

} // namespace SmoothMethod
