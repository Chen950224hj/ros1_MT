#include "common.h"
#include <string.h>
#include <fstream>
#include <sstream>
#include <unistd.h> // To use: access.
#include <cmath>
#include <iomanip>
#include <sys/statfs.h>
// using namespace std;

namespace zpollo
{
    namespace decider
    {
        endian g_endian_;
        /**
         *  通用CRC16算法所用到的多项式表格。
         */
        static const UINT16 c_Crc16Table_aU16[256L] =
            {
                0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
                0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
                0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
                0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
                0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
                0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
                0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
                0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
                0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
                0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
                0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
                0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
                0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
                0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
                0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
                0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
                0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
                0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
                0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
                0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
                0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
                0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
                0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
                0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
                0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
                0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
                0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
                0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
                0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
                0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
                0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
                0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U};

        /*************************************************
        Function:checkSystem
        Description:判断系统大小端
        Param:
        Param:
        Return:0 大端　1 小端
        *************************************************/
        int checkSystem(void)
        {
            int i = 0x12345678;

            char *c = (char *)&i;

            return ((c[0] == 0x78) && (c[1] == 0x56) && (c[2] == 0x34) && (c[3] == 0x12));
        }

        /*************************************************
         * Function:
         * Description:
         * Param:
         * Return:
         *************************************************/
        void MyEndianCp(unsigned char *buf, unsigned char *src, unsigned char len)
        {
            if (buf == nullptr || src == nullptr)
            {
                return;
            }
            memcpy(buf, src, len);
            if (!g_endian_.b)
            {
                for (unsigned int i = 0; i < len / 2; ++i)
                {
                    unsigned char tmp = buf[i];
                    buf[i] = buf[len - i];
                    buf[len - i] = tmp;
                }
            }
        }

        void DecomposeEightBytes(unsigned char *buffer, unsigned int offset, long long value)
        {
            if (sizeof(long long) == 4)
            {
                std::cout << "\33[31m error this is 32bit mashine we need 64bit mashine\33[0m" << std::endl;
            }
            if (checkSystem()) // 小端
            {
                buffer[offset] = (value & 0xff);
                buffer[offset + 1] = ((value >> 8) & 0xff);
                buffer[offset + 2] = ((value >> 16) & 0xff);
                buffer[offset + 3] = ((value >> 24) & 0xff);
                buffer[offset + 4] = ((value >> 32) & 0xff);
                buffer[offset + 5] = ((value >> 40) & 0xff);
                buffer[offset + 6] = ((value >> 48) & 0xff);
                buffer[offset + 7] = ((value >> 56) & 0xff);
            }
            else
            {
                std::cout << "\33[31m attention this is big endian mashine\33[0m" << std::endl;
            }
        }

        unsigned int ComPoseFourBytes(unsigned char *buffer)
        {
            return (unsigned int)(buffer[3] << 24) +
                   (unsigned int)(buffer[2] << 16) +
                   (unsigned int)(buffer[1] << 8) +
                   (unsigned int)(buffer[0]);
        }

        void DecomposeFourBytes(unsigned char *buffer, unsigned int offset, unsigned int value)
        {
            if (checkSystem()) // 小端
            {
                buffer[offset] = (value & 0xff);
                buffer[offset + 1] = ((value & 0xff00) >> 8);
                buffer[offset + 2] = ((value & 0xff0000) >> 16);
                buffer[offset + 3] = ((value & 0xff000000) >> 24);
            }
            else
            {
                buffer[offset + 3] = (value & 0xff);
                buffer[offset + 2] = ((value & 0xff00) >> 8);
                buffer[offset + 1] = ((value & 0xff0000) >> 16);
                buffer[offset] = ((value & 0xff000000) >> 24);
            }
        }

        unsigned int ComPoseThreeBytes(unsigned char *buffer)
        {

            return (unsigned int)(buffer[2] << 16) +
                   (unsigned int)(buffer[1] << 8) +
                   (unsigned int)(buffer[0]);
        }

        /*************************************************
         * Function:DecomposeThreeBytes
         * Description:value根据协议规则转换成3个字节到buffer
         * Param:buffer
         * Return:void
         * WARNING: 确认memcpy(p, (uint8*)&t, 3);是否适合大端
         *************************************************/
        void DecomposeThreeBytes(unsigned char *buffer, unsigned int offset, unsigned int value)
        {
            int_int24(buffer + offset, value);

            MyEndianCp(buffer + offset, (unsigned char *)&value, 3);
        }

        unsigned short ComPoseTwoBytes(unsigned char *buffer)
        {

            return (unsigned short)(buffer[1] << 8) + (unsigned short)buffer[0];
        }

        void DecomposeTwoBytes(unsigned char *buffer, unsigned int offset, unsigned short value)
        {
            if (checkSystem()) // 小端
            {
                buffer[offset] = (value & 0xff);
                buffer[offset + 1] = ((value & 0xff00) >> 8);
            }
            else
            {
                buffer[offset + 1] = ((value & 0xff));
                buffer[offset] = ((value & 0xff00) >> 8);
            }
        }

        unsigned char ComPoseOneBytes(unsigned char *buffer)
        {
            return buffer[0];
        }

        void DecomposeOneBytes(unsigned char *buffer, unsigned int offset, unsigned char value)
        {
            buffer[offset] = value;
        }

        void DecomposeBytes(unsigned int byte_num, unsigned char *buffer, unsigned int offset, unsigned int value)
        {
            if (1 == byte_num)
            {
                DecomposeOneBytes(buffer, offset, value);
            }
            else if (2 == byte_num)
            {
                DecomposeTwoBytes(buffer, offset, value);
            }
            else if (3 == byte_num)
            {
                DecomposeThreeBytes(buffer, offset, value);
            }
            else if (4 == byte_num)
            {
                DecomposeFourBytes(buffer, offset, value);
            }
            else if (8 == byte_num)
            {
                DecomposeEightBytes(buffer, offset, value);
            }
            else
            {
                std::cout << "DecomposeBytes error" << std::endl;
            }
            // offset=offset+byte_num;
        }

        void InvertUint8(unsigned char *dBuf, unsigned char *srcBuf)
        {
            int i;
            unsigned char tmp[4];
            tmp[0] = 0;
            for (i = 0; i < 8; i++)
            {
                if (srcBuf[0] & (1 << i))
                {
                    tmp[0] |= 1 << (7 - i);
                }
            }
            dBuf[0] = tmp[0];
        }
        void InvertUint16(unsigned short *dBuf, unsigned short *srcBuf)
        {
            int i;
            unsigned short tmp[4];
            tmp[0] = 0;
            for (i = 0; i < 16; i++)
            {
                if (srcBuf[0] & (1 << i))
                {
                    tmp[0] |= 1 << (15 - i);
                }
            }
            dBuf[0] = tmp[0];
        }

        void InvertUint32(unsigned int *dBuf, unsigned int *srcBuf)
        {
            int i;
            unsigned int tmp[4];

            tmp[0] = 0;

            for (i = 0; i < 32; i++)
            {
                if (srcBuf[0] & (1 << i))
                {
                    tmp[0] |= 1 << (15 - i);
                }
            }
            dBuf[0] = tmp[0];
        }

        unsigned short CRC16_XMODEM(unsigned char *puchMsg, unsigned int usDataLen)
        {
            unsigned short wCRCin = 0x0000;
            unsigned short wCPoly = 0x1021;
            unsigned char wChar = 0;

            while (usDataLen--)
            {
                wChar = *(puchMsg++);
                wCRCin ^= (wChar << 8);
                for (int i = 0; i < 8; i++)
                {
                    if (wCRCin & 0x8000)
                    {
                        wCRCin = (wCRCin << 1) ^ wCPoly;
                    }
                    else
                    {
                        wCRCin = wCRCin << 1;
                    }
                }
            }
            return (wCRCin);
        }

        /*************************************************
        Function:GetBitsValueFromOnByte
        Description:跟一个字节的开始结束位获取值
        Param:
        Param:
        Return:
        *************************************************/
        unsigned char GetBitsValueFromOneByte(unsigned char *buffer, unsigned char startBit, unsigned char endBit)
        {
            unsigned char rt = 0;
            rt = (unsigned char)(buffer[0] << (7 - endBit));
            rt = rt >> (7 - endBit + startBit);
            return rt;
        }

        void SetOneBitsValueFromOneByte(unsigned char *buffer, unsigned char startBit, unsigned char value)
        {
            if (startBit > 7)
            {
                std::cout << "\33[31m SetBitsValueFromOneByte param over size 7\33[0m" << std::endl;
                return;
            }

            if (1 == value)
            {
                setbit(buffer[0], startBit);
            }
            else
            {
                clrbit(buffer[0], startBit);
            }
        }

        void SetTwoBitsValueFromOneByte(unsigned char *buffer, unsigned char startBit, unsigned char value)
        {
            if (startBit > 7)
            {
                std::cout << "\33[31m SetBitsValueFromOneByte param over size 7\33[0m" << std::endl;
                return;
            }
            if (1 == (value & 0x01))
            {
                setbit(buffer[0], startBit);
            }
            else
            {
                clrbit(buffer[0], startBit);
            }

            if (2 == (value & 0x02))
            {
                setbit(buffer[0], startBit + 1);
            }
            else
            {
                clrbit(buffer[0], startBit + 1);
            }
        }

        /*************************************************
        Function:GetBitsValueFromOnByte
        Description:跟一个字节的开始结束位获取值
        Param:
        Param:
        Return:
        *************************************************/
        unsigned short GetBitsValueFromTwoByte(unsigned char *buffer, unsigned char startBit, unsigned char endBit)
        {
            unsigned short rt;
            rt = (unsigned short)(buffer[1] << 8) + (unsigned int)(buffer[0]);
            rt = (unsigned short)(rt << (15 - endBit));
            rt = (unsigned short)(rt >> (startBit + (15 - endBit)));
            return rt;
        }

        unsigned short CRC16_IBM(unsigned char *puchMsg, unsigned int usDataLen)
        {
            unsigned short wCRCin = 0x0000;
            unsigned short wCPoly = 0x8005;
            unsigned char wChar = 0;

            while (usDataLen--)
            {
                wChar = *(puchMsg++);
                InvertUint8(&wChar, &wChar);
                wCRCin ^= (wChar << 8);
                for (int i = 0; i < 8; i++)
                {
                    if (wCRCin & 0x8000)
                    {
                        wCRCin = (wCRCin << 1) ^ wCPoly;
                    }
                    else
                    {
                        wCRCin = wCRCin << 1;
                    }
                }
            }
            InvertUint16(&wCRCin, &wCRCin);
            return (wCRCin);
        }

        /******************************************************************************
         *Name     : Comn_F_GetCRC16
         *Function : 对输入的数据计算CRC16校验码。
         *Para     : inTable_aU8         -[in]参与CRC16计算的表。
         *           inBuf_aU8           -[in]待进行CRC计算的缓存。
         *           inCRCInit_U32       -[in]待进行CRC计算的初始值。
         *           inLEN_I32           -[in]要进行计算的数据长度
         *Return   : void                -
         ******************************************************************************/
        static UINT16 Comn_F_GetCRC16(const UINT16 inTable_aU8[256L],
                                      const UINT16 inCRCInit_U16,
                                      const UINT8 inBuf_aU8[],
                                      const INT32 inLEN_I32)
        {
            INT32 i = 0L;
            UINT16 vCRC16_U16 = inCRCInit_U16;
            UINT8 vTemp_U8 = 0U;

            while (i < inLEN_I32)
            {
                vTemp_U8 = (UINT8)(((vCRC16_U16 >> 8U) ^ inBuf_aU8[i]) & 0xFFU);
                vCRC16_U16 = (UINT16)(vCRC16_U16 << 8U) ^ inTable_aU8[vTemp_U8];
                i += 1L;
            }
            return vCRC16_U16;
        }

        /******************************************************************************
         *Name     : ATO_Comn_GetCRC16
         *Function : 非平台算法的CRC16,CRC16_CCITT：多项式x16+x12+x5+1（0x1021）
         *Para     : inBuf_aU8           -[in]待进行CRC计算的缓存。
         *           inLEN_I32           -[in]要进行计算的数据长度。
         *           inCRCInit_U16       -[in]CRC校验初始值。
         *Return   : UINT16              -计算结果。
         ******************************************************************************/
        UINT16 Comn_GetCRC16(const UINT8 inBuf_aU8[],
                             const INT32 inLEN_I32,
                             const UINT16 inCRCInit_U16)
        {
            return Comn_F_GetCRC16(c_Crc16Table_aU16, inCRCInit_U16, inBuf_aU8, inLEN_I32);
        }

        bool CheckCrc16(unsigned char *buffer, unsigned int bufferLen)
        {
            unsigned short crc16 = CRC16_IBM(buffer, bufferLen - 2);
            unsigned short bufercrc16 = (unsigned short)(buffer[bufferLen - 2]) + (unsigned short)(buffer[bufferLen - 1] << 8);

            if (crc16 == bufercrc16)
            {
                return true;
            }
            else
            {
                std::cout << "crc check error" << std::endl;
                return false;
            }
        }

        bool CheckCrc16Xmodem(unsigned char *buffer, unsigned int bufferLen)
        {
            unsigned short crc16 = CRC16_XMODEM(buffer, bufferLen - 2);
            // unsigned short bufercrc16 = (unsigned short)(buffer[bufferLen - 2]) + (unsigned short)(buffer[bufferLen - 1] << 8);
            unsigned short bufercrc16 = ComPoseTwoBytes(buffer + bufferLen - 2);
            if (crc16 == bufercrc16)
            {
                return true;
            }
            else
            {
                std::cout << "crc check error" << std::endl;
                return false;
            }
        }

        int int24_int32(const unsigned char *p)
        {
            if (p == nullptr)
            {
                return 0;
            }
            int t = 0;
            unsigned char *tmp = (unsigned char *)(&t);
            memcpy(tmp, p, 3);
            if (p[2] & 0x80)
            {
                tmp[3] |= 0xFF;
            }
            return t;
        }

        void int_int24(unsigned char *p, int t)
        {
            if (p == nullptr)
            {
                return;
            }
            int flag = (t >= 0) ? 0 : 1;
            memcpy(p, (unsigned char *)&t, 3);
            p[2] &= 0x7F;
            if (flag)
            {
                p[2] |= 0x80;
            }
        }

        /*************************************************
         * Function:HourMinSecNowTime
         * Description:获取当前系统时间
         * Param:
         * Return:std::string
         *************************************************/
        std::string HourMinSecNowTime()
        {
            time_t t = time(0);
            char buffer[9] = {0};
            strftime(buffer, 9, "%H_%M_%S", localtime(&t));
            return std::string(buffer);
        }

        /*************************************************
         * Function:YearMonthDayNowTime
         * Description:获取当前系统时间
         * Param:
         * Return:std::string
         *************************************************/
        std::string GetYearMonthDayNowTime()
        {
            struct tm *t;
            time_t tt;
            time(&tt);
            t = localtime(&tt);
            return std::to_string(t->tm_year + 1900) + "_" + std::to_string(t->tm_mon + 1) + "_" + std::to_string(t->tm_mday);
        }

        std::string GetRosExecPath(char *filename)
        {
            const std::string kRosLaunchPath = "../../../src/config/" + std::string(filename);
            const std::string kRosRunPath = "./src/config/" + std::string(filename);
            std::string tmp_path_str = kRosRunPath;
            if (access(tmp_path_str.c_str(), R_OK) == -1)
            {
                tmp_path_str.assign(kRosLaunchPath);
            }

            if (access(tmp_path_str.c_str(), R_OK) == -1)
            {
                std::cout << "cfg default path error. Did you set cwd = \"node\" in launch file?" << std::endl;
                exit(1);
            }
            return tmp_path_str;
        }

        /*************************************************
         * Function:ObstacleAxisToRelativeVehilce
         * Description: （X1，Y1）点作为原点,(X2,Y2）相对于原点位置的横纵向距离。
         * Param:
         * Return:
         *************************************************/
        double P2RelativeP1X(double p_x1, double p_y1, double p_x2, double p_y2, double p_yaw1)
        {
            double theta0 = p_yaw1 / 180.0 * 3.1415926;
            double x1_t = p_x2 - p_x1;
            double y1_t = p_y2 - p_y1;
            return (x1_t * std::cos(theta0) + y1_t * std::sin(theta0));
        }

        /*************************************************
         * Function:ObstacleAxisToRelativeVehilce
         * Description: （X1，Y1）点作为原点,(X2,Y2）相对于原点位置的横纵向距离。ｘ>0表示前，ｙ>0表示左
         * Param:
         * Return:
         *************************************************/
        double P2RelativeP1Y(double p_x1, double p_y1, double p_x2, double p_y2, double p_yaw1)
        {
            double theta0 = p_yaw1 / 180.0 * 3.1415926;
            double x1_t = p_x2 - p_x1;
            double y1_t = p_y2 - p_y1;
            return (-x1_t * std::sin(theta0) + y1_t * std::cos(theta0));
        }

        /*************************************************
         * Function:GetTime
         * Description:获取当前时间%F-%H-%M-%S 年－月－时－分－秒格式
         * Param:
         * Return:
         *************************************************/
        std::string GetTime()
        {
            std::time_t timestamp;
            std::time(&timestamp);
            std::tm *now = std::localtime(&timestamp);

            std::string pattern("%F-%H-%M-%S");
            std::stringstream sstream;
            sstream.imbue(std::locale(sstream.getloc()));
            sstream << std::put_time(now, pattern.data());

            std::string trace_file_name = sstream.str();

            return (std::string(trace_file_name));
        }


        std::string timeToStr(const std_msgs::Header& header)
        {
            const ros::Time& t = header.stamp;
            time_t epoch_sec = t.sec;

            std::tm *now = std::localtime(&epoch_sec);

            std::string pattern("%F-%H-%M-%S");
            std::stringstream sstream;
            sstream.imbue(std::locale(sstream.getloc()));
            sstream << std::put_time(now, pattern.data());

            std::string trace_file_name = sstream.str();

            return (std::string(trace_file_name));
        }


        double cal_cpuoccupy(cpu_occupy_t *o, cpu_occupy_t *n)
        {
            double od, nd;
            double id, sd;
            double cpu_use;

            od = (double)(o->user + o->nice + o->system + o->idle + o->softirq + o->iowait + o->irq); // 第一次(用户+优先级+系统+空闲)的时间再赋给od
            nd = (double)(n->user + n->nice + n->system + n->idle + n->softirq + n->iowait + n->irq); // 第二次(用户+优先级+系统+空闲)的时间再赋给od

            id = (double)(n->idle); // 用户第一次和第二次的时间之差再赋给id
            sd = (double)(o->idle); // 系统第一次和第二次的时间之差再赋给sd
            if ((nd - od) != 0)
                cpu_use = 100.0 - ((id - sd)) / (nd - od) * 100.00; //((用户+系统)乖100)除(第一次和第二次的时间差)再赋给g_cpu_used
            else
                cpu_use = 0;
            return cpu_use;
        }

        void get_cpuoccupy(cpu_occupy_t *cpust, unsigned int *totalcpu, unsigned int *occupycpu)
        {
            FILE *fd;
            int n;
            char buff[256];
            cpu_occupy_t *cpu_occupy;
            cpu_occupy = cpust;

            fd = fopen("/proc/stat", "r");
            if (fd == NULL)
            {
                return;
            }
            fgets(buff, sizeof(buff), fd);

            sscanf(buff, "%s %u %u %u %u %u %u %u", cpu_occupy->name, &cpu_occupy->user, &cpu_occupy->nice, &cpu_occupy->system, &cpu_occupy->idle, &cpu_occupy->iowait, &cpu_occupy->irq, &cpu_occupy->softirq);

            fclose(fd);
            *totalcpu = cpu_occupy->user + cpu_occupy->nice + cpu_occupy->system + cpu_occupy->idle + cpu_occupy->iowait + cpu_occupy->irq + cpu_occupy->softirq;
            *occupycpu = cpu_occupy->user + cpu_occupy->nice + cpu_occupy->system + cpu_occupy->iowait + cpu_occupy->irq + cpu_occupy->softirq;
        }

        double get_sysCpuUsage()
        {
            static int cpu_count = 0;
            cpu_occupy_t cpu_stat1;
            cpu_occupy_t cpu_stat2;
            static unsigned int totalcputime1 = 0;
            static unsigned int totalcputime2 = 0;
            static unsigned int occupycputime1 = 0;
            static unsigned int occupycputime2 = 0;
            static bool cal_cpu = false;
            static double cpu = 0.0;
            if (cpu_count == 1)
            {
                get_cpuoccupy((cpu_occupy_t *)&cpu_stat1, &totalcputime1, &occupycputime1);
                cal_cpu = false;
            }

            // 第二次获取cpu使用情况
            if (cpu_count == 5)
            {
                get_cpuoccupy((cpu_occupy_t *)&cpu_stat2, &totalcputime2, &occupycputime2);
                cpu_count = 0;
                cal_cpu = true;
            }
            cpu_count++;

            // 计算cpu使用率
            if (true == cal_cpu && totalcputime2 - totalcputime1 != 0)
            {
                cpu = 100.0 * (occupycputime2 - occupycputime1) / (totalcputime2 - totalcputime1);
            }

            return cpu;
        }

        double get_sysCpuTemp()
        {
            std::ifstream temp_file("/sys/class/thermal/thermal_zone0/temp");
            if (!temp_file.is_open())
            {
                return -1.0;
            }
            int temp_millidegree = 0;
            temp_file >> temp_millidegree;
            temp_file.close();
            return temp_millidegree / 1000.0;
        }

        double get_sysDiskFreePercent()
        {
            struct statfs disk_info;
            if (statfs("/", &disk_info) != 0)
            {
                return -1.0;
            }
            double total = (double)disk_info.f_blocks * disk_info.f_frsize;
            double free = (double)disk_info.f_bavail * disk_info.f_frsize;
            if (total <= 0.0)
            {
                return -1.0;
            }
            return (free / total) * 100.0;
        }

        /*@brief获取主程序程序运行一周期时间 */
        double GetCycleTime()
        {
            static clock_t start, end;
            end = clock();
            double seconds;
            if (CLOCKS_PER_SEC != 0)
            {
                seconds = (double)(end - start) / CLOCKS_PER_SEC;
            }

            start = clock();
            return seconds;
        }

        /*************************************************
         * Function:FailingEdgeFilter
         * Description:下降沿滤波
         * Param:
         * Return:std::string
         *************************************************/
        int FailingEdgeFilter(int signal, int times)
        {
            static int last_signal = 0;
            static int ignore_edge = 0;
            static int ignore_edge_times = 0;
            if (signal != last_signal && signal == 0)
            {
                ignore_edge = 1;
                ignore_edge_times = ignore_edge_times + 1;
                last_signal = signal;
                return 1;
            }

            else if (signal == 0 && ignore_edge == 1 && ignore_edge_times < times)
            {
                ignore_edge_times = ignore_edge_times + 1;
                last_signal = signal;
                return 1;
            }

            else if (signal == 0 && ignore_edge_times >= times)
            {
                ignore_edge = 0;
                last_signal = signal;
                return 0;
            }

            else
            {
                last_signal = signal;
                ignore_edge = 0;
                ignore_edge_times = 0;
                return signal;
            }
        }
    }
}