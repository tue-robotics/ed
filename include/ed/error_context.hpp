#ifndef ED_ERROR_CONTEXT_HPP_
#define ED_ERROR_CONTEXT_HPP_

#include <vector>

namespace ed
{

struct ErrorContextData
{
    std::vector<std::pair<const char*, const char*>> stack;
};

class ErrorContext
{

public:
    explicit ErrorContext(const char* msg, const char* value = nullptr);

    ~ErrorContext();

    static void change(const char* msg, const char* value = nullptr);

    static ErrorContextData* data();
};

} // end namespace ed

#endif
