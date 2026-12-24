#include "fault_upload_utils.h"
#include <ctime>
#include <cstdint>
#include <algorithm>
#include <cctype>


std::string trim(const std::string &s);

uint64_t SafeStrToUll(const std::string& s)
{
    std::string v = trim(s);
    if (v.empty())
        return 0;
    uint64_t res = 0;
    std::istringstream iss(v);
    iss >> res;
    if (iss.fail())
    {
        std::cerr << "ERROR: task_id非法字符串 len=" << s.size() << " data=[" << s << "]" << std::endl;
        return 0;
    }
    return res;
}

uint32_t hex2int(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return 0;
}

std::string trim(const std::string &s)
{
    auto start = s.begin();
    while (start != s.end() && std::isspace(static_cast<unsigned char>(*start)))
        start++;
    auto end = s.end();
    do
        end--;
    while (end != start && std::isspace(static_cast<unsigned char>(*end)));
    return std::string(start, end + 1);
}

std::string cleanAllSpace(const std::string &s)
{
    std::string res;
    for (unsigned char ch : s)
    {
        if (!std::isspace(ch) && ch != 0xE2)
            res += ch;
    }
    return res;
}

std::string unicodeToUtf8(const std::string &src)
{
    std::string res;
    for (size_t i = 0; i < src.size(); ++i)
    {
        if (src[i] == '\\' && i + 5 < src.size() && src[i+1] == 'u')
        {
            uint32_t code = hex2int(src[i+2]) << 12
                          | hex2int(src[i+3]) << 8
                          | hex2int(src[i+4]) << 4
                          | hex2int(src[i+5]);
            i += 5;
            if (code <= 0x7F)
                res += static_cast<char>(code);
            else if (code <= 0x7FF)
            {
                res += static_cast<char>(0xC0 | ((code >> 6) & 0x1F));
                res += static_cast<char>(0x80 | (code & 0x3F));
            }
            else if (code <= 0xFFFF)
            {
                res += static_cast<char>(0xE0 | ((code >> 12) & 0x0F));
                res += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
                res += static_cast<char>(0x80 | (code & 0x3F));
            }
            continue;
        }
        res += src[i];
    }
    return res;
}

std::string rosTimeToString(const ros::Time& t)
{
    time_t sec = t.sec;
    struct tm* tm_ptr = localtime(&sec);
    char buf[64] = {0};
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", tm_ptr);
    return std::string(buf);
}

FaultLevel strToLevel(const std::string& levelStr)
{
    std::string val = cleanAllSpace(levelStr);
    if (val == "严重")  return LE_ERROR;
    if (val == "一般")  return LE_GENERAL;
    if (val == "告警")  return LE_WARN;
    return LE_UNKNOWN;
}