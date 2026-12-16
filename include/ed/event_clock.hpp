#ifndef ED_EVENT_CLOCK_HPP_
#define ED_EVENT_CLOCK_HPP_

#include <sys/time.h>

namespace ed
{

class EventClock
{
public:
    EventClock() : cycle_duration_(0), t_last_trigger_(0) {}

    explicit EventClock(double freq) : cycle_duration_(1.0 / freq), t_last_trigger_(0) {}

    bool triggers()
    {
        struct timeval now{};
        gettimeofday(&now, nullptr);

        double const t_secs = static_cast<double>(now.tv_sec) + (static_cast<double>(now.tv_usec) / 1e6);
        if ((t_secs - t_last_trigger_) > cycle_duration_)
        {
            t_last_trigger_ = t_secs;
            return true;
        }
        return false;
    }

private:
    double cycle_duration_;
    double t_last_trigger_;
};

} // namespace ed

#endif
