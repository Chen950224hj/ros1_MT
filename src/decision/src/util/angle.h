#ifndef ANGLE_H
#define ANGLE_H
namespace zpollo
{
    namespace decider
    {
        namespace util
        {
#ifdef __USE_CPP14__
            template <typename T>
            constexpr T pi = T(3.141592653589793238462643383279502884L);
            template <typename T>
            constexpr T degree = T(57.29577951308232087679815481410517033L);
            template <typename T>
            constexpr T radius = T(0.01745329251994329576923690768488612713L);
            template <typename T>
            constexpr T roundAngle = T(360);
            template <typename T>
            constexpr T straightAngle = T(180);

            template <typename T>
            T Rad2Deg(const T rad)
            {
                return rad * degree<T>;
            }

            template <typename T>
            T Deg2Rad(const T deg)
            {
                return deg * radius<T>;
            }

            template <typename T>
            T NormalizeAngle(T angle)
            {
                if (angle > roundAngle<T>)
                {
                    angle -= roundAngle<T>;
                    return NormalizeAngle(angle);
                }
                else if (angle < 0)
                {
                    angle += roundAngle<T>;
                    return NormalizeAngle(angle);
                }
                else
                {
                    return angle;
                }
#endif

#define __USE_CPP11__
#ifdef __USE_CPP11__
                const double pi = double(3.141592653589793238462643383279502884L);
                constexpr double degree = double(57.29577951308232087679815481410517033L);
                constexpr double radius = double(0.01745329251994329576923690768488612713L);
                constexpr double roundAngle = double(360);
                constexpr double straightAngle = double(180);

                template <typename T1, typename T2>
                T2 Rad2Deg(const T1 rad)
                {
                    return static_cast<T2>(rad) * static_cast<T2>(degree);
                }

                template <typename T1, typename T2>
                T2 Deg2Rad(const T1 deg)
                {
                    return static_cast<T2>(deg) * static_cast<T2>(radius);
                }

                template <typename T>
                T NormalizeAngle(T angle)
                {
                    if (angle > static_cast<T>(roundAngle))
                    {
                        angle -= static_cast<T>(roundAngle);
                        return NormalizeAngle(angle);
                    }
                    else if (angle < 0)
                    {
                        angle += static_cast<T>(roundAngle);
                        return NormalizeAngle(angle);
                    }
                    else
                    {
                        return angle;
                    }
#endif
                }

            } // namespace
        }
    }

#endif // ANGLE_H

    // int main(int argc, char** argv)
    // {
    //     using std::cout;
    //     using std::endl;
    //     double angle;
    //     while(std::cin >> angle)
    //     std::cout<<std::to_string(angle)<<":"<<util::NormalizeAngle(angle)<<std::endl;
    //     return 0;
    // }
