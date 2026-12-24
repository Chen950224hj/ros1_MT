#ifndef REGION_CHECK_H
#define REGION_CHECK_H
#include <vector>
#include <string>

namespace zpollo
{
    namespace decider
    {
        struct Point2D
        {
            double x;
            double y;
        };

        /* 从文件加载多边形顶点，每行 "x y" 格式（空格分隔） */
        std::vector<Point2D> LoadPolygonFromFile(const std::string& filepath);

        /* 射线法判断点是否在多边形内部 */
        bool IsPointInPolygon(double x, double y, const std::vector<Point2D>& polygon);
    }
}
#endif // REGION_CHECK_H
