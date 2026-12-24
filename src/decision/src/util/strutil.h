#ifndef ZPOLLO_STRUTIL_H_
#define ZPOLLO_STRUTIL_H_

#include <string>

#include "restrict_class.h"
//------------------------------------------------------
namespace zpollo
{
    namespace decider
    {

        class StrUtil : public StaticUtilClass
        {
        public:
            template <typename StringPtrType>
            static bool NullOrEmpty(StringPtrType strPtr)
            {
                return !(strPtr && strPtr[0]);
            }

            template <typename StringPtrType>
            static bool NotNullOrEmpty(StringPtrType strPtr)
            {
                return (strPtr && strPtr[0]);
            }

            static std::string SafeGetString(const char *data)
            {
                return std::string(nullptr != data ? data : empty_);
            }

            static bool StartsWith(const std::string &str, const std::string &sub_str)
            {
                return str.find(sub_str) == 0 ? true : false;
            }

            static bool EndsWith(const std::string &str, const std::string &sub_str)
            {
                return str.rfind(sub_str) == (str.length() - sub_str.length()) ? true : false;
            }

        public:
            static const std::string empty_;

        private:
            StrUtil();
        };

    }
}

#endif // #ifndef ZPOLLO_STRUTIL_H_
