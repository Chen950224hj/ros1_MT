#ifndef ZPOLLO_EVENT_H_
#define ZPOLLO_EVENT_H_

#include <memory>
#include <ostream>
#include <type_traits>

#include "fsmtype.h"

namespace zpollo
{
    namespace decider
    {

        class Event
        {

        public:
            Event()
            {
            }

            virtual ~Event()
            {
            }

        public:
            virtual std::ostream &ToStream(std::ostream &str) const = 0;
            virtual std::string ToString() const = 0;
        };

        template <class EventType,
                  class = typename std::enable_if<std::is_enum<EventType>::value>::type>
        class EventTemplate : public Event
        {

        public:
            typedef EventType Type;

            EventTemplate(Type type)
                : type_(type)
            {
            }

            virtual ~EventTemplate()
            {
            }

            Type GetType() const
            {
                return type_;
            }

        protected:
            Type type_;
        };

        std::ostream &operator<<(std::ostream &str, const Event &event);

    }
} // namespace zpollo

#endif // #ifndef ZPOLLO_EVENT_H_
