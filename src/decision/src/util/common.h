#ifndef COMMON_H
#define COMMON_H
#include <stdio.h>
#include <ctime>
#include <iostream>
#include <std_msgs/Header.h>

namespace zpollo
{
  namespace decider
  {
    /*自定义基础数据类型*/
    typedef unsigned char UINT8;
    typedef signed char INT8;
    typedef char CHARACTER;
    typedef int INTEGER32;
    typedef unsigned int UINTEGER32;
    typedef float REAL32;
    typedef double REAL64;

    typedef unsigned short int UINT16;
    typedef signed short int INT16;
    typedef unsigned int UINT32;
    typedef signed int INT32;

// 指定某一位置１
#define setbit(x, y) x |= (1 << y)
// 指定某一位置０
#define clrbit(x, y) x &= ~(1 << y)

    typedef struct cpu_occupy_ // 定义一个cpu occupy的结构体
    {
      char name[20];       // 定义一个char类型的数组名name有20个元素
      unsigned int user;   // 定义一个无符号的int类型的user
      unsigned int nice;   // 定义一个无符号的int类型的nice
      unsigned int system; // 定义一个无符号的int类型的system
      unsigned int idle;   // 定义一个无符号的int类型的idle
      unsigned int iowait;
      unsigned int irq;
      unsigned int softirq;
    } cpu_occupy_t;

    union endian
    {
      int a = 1;
      bool b;
    };

    int checkSystem(void);

    void DecomposeEightBytes(unsigned char *buffer, unsigned int offset, long long value);

    unsigned int ComPoseFourBytes(unsigned char *buffer);
    void DecomposeFourBytes(unsigned char *buffer, unsigned int offset, unsigned int value);

    unsigned int ComPoseThreeBytes(unsigned char *buffer);
    void DecomposeThreeBytes(unsigned char *buffer, unsigned int offset, unsigned int value);

    unsigned short ComPoseTwoBytes(unsigned char *buffer);
    void DecomposeTwoBytes(unsigned char *buffer, unsigned int offset, unsigned short value);

    unsigned char ComPoseOneBytes(unsigned char *buffer);
    void DecomposeOneBytes(unsigned char *buffer, unsigned int offset, unsigned char value);
    void DecomposeBytes(unsigned int byte_num, unsigned char *buffer, unsigned int offset, unsigned int value);

    unsigned char GetBitsValueFromOneByte(unsigned char *buffer, unsigned char startBit, unsigned char endBit);
    void SetOneBitsValueFromOneByte(unsigned char *buffer, unsigned char startBit, unsigned char value);
    void SetTwoBitsValueFromOneByte(unsigned char *buffer, unsigned char startBit, unsigned char value);
    unsigned short GetBitsValueFromTwoByte(unsigned char *buffer, unsigned char startBit, unsigned char endBit);

    unsigned short CRC16_IBM(unsigned char *puchMsg, unsigned int usDataLen);
    unsigned short CRC16_XMODEM(unsigned char *puchMsg, unsigned int usDataLen);

    UINT16 Comn_GetCRC16(const UINT8 inBuf_aU8[],
                         const INT32 inLEN_I32,
                         const UINT16 inCRCInit_U16);

    bool CheckCrc16(unsigned char *buffer, unsigned int bufferLen);

    bool CheckCrc16Xmodem(unsigned char *buffer, unsigned int bufferLen);

    void time_consuming_start(void);

    void time_consuming_print(char *strPuts);

    int int24_int32(const unsigned char *p);
    void int_int24(unsigned char *p, int t);
    std::string HourMinSecNowTime();
    std::string GetYearMonthDayNowTime();
    std::string GetRosExecPath(char *filename);
    std::string GetTime();
    std::string timeToStr(const std_msgs::Header& header);    
    double P2RelativeP1X(double p_x1, double p_y1, double p_x2, double p_y2, double p_yaw1);
    double P2RelativeP1Y(double p_x1, double p_y1, double p_x2, double p_y2, double p_yaw1);
    double get_sysCpuUsage();
    double get_sysCpuTemp();
    double get_sysDiskFreePercent();
    double GetCycleTime();
    int FailingEdgeFilter(int signal, int times);
  }
}
#endif // COMMON_H