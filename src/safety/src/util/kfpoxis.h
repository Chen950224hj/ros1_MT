#ifndef ZPOLLO_POSIX_H_
#define ZPOLLO_POSIX_H_

namespace zpollo
{
  namespace safe
  {

#define KF_LIKELY(x) __builtin_expect(!!(x), 1)
#define KF_UNLIKELY(x) __builtin_expect(!!(x), 0)
  }
}

#endif // #ifndef ZPOLLO_POSIX_H_
