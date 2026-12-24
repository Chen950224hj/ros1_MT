#include "region_check.h"
#include <ros/ros.h>
#include <fstream>
#include <sstream>

namespace zpollo
{
    namespace decider
    {
        std::vector<Point2D> LoadPolygonFromFile(const std::string& filepath)
        {
            std::vector<Point2D> polygon;
            std::ifstream ifs(filepath);
            if (!ifs.is_open())
            {
                ROS_WARN("区域文件打开失败: %s", filepath.c_str());
                return polygon;
            }

            std::string line;
            while (std::getline(ifs, line))
            {
                /* 跳过空行和注释行 */
                if (line.empty() || line[0] == '#')
                {
                    continue;
                }
                std::istringstream iss(line);
                Point2D pt;
                if (iss >> pt.x >> pt.y)
                {
                    polygon.push_back(pt);
                }
                else
                {
                    ROS_WARN("区域文件行解析失败: %s", line.c_str());
                }
            }
            ifs.close();

            /* 若首尾点重复，移除末尾重复点，保证射线法处理一致 */
            if (polygon.size() >= 2)
            {
                const Point2D& first = polygon.front();
                const Point2D& last = polygon.back();
                if (std::abs(first.x - last.x) < 1e-9 && std::abs(first.y - last.y) < 1e-9)
                {
                    polygon.pop_back();
                }
            }

            if (polygon.size() < 3)
            {
                ROS_WARN("区域文件有效顶点数不足(=%zu)，无法构成多边形: %s",
                         polygon.size(), filepath.c_str());
                polygon.clear();
            }
            else
            {
                ROS_INFO("加载区域文件成功: %s，顶点数=%zu", filepath.c_str(), polygon.size());
            }
            return polygon;
        }

        bool IsPointInPolygon(double x, double y, const std::vector<Point2D>& polygon)
        {
            if (polygon.size() < 3)
            {
                return false;
            }

            /* 射线投射法：从待测点向右水平射出，统计与多边形边的交点数 */
            bool inside = false;
            size_t n = polygon.size();
            for (size_t i = 0, j = n - 1; i < n; j = i++)
            {
                const Point2D& pi = polygon[i];
                const Point2D& pj = polygon[j];

                /* 判断射线是否穿过边 (pi, pj) */
                bool intersect = ((pi.y > y) != (pj.y > y)) &&
                                 (x < (pj.x - pi.x) * (y - pi.y) / (pj.y - pi.y) + pi.x);
                if (intersect)
                {
                    inside = !inside;
                }
            }
            return inside;
        }
    }
}
