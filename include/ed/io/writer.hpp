#ifndef ED_IO_WRITER_HPP_
#define ED_IO_WRITER_HPP_

#include <string>
#include <vector>

// #include "ed/io/data.h"

#include <ostream>

namespace ed::io
{

class Writer
{

public:
    explicit Writer(std::ostream& out) : out_(out) {}

    virtual ~Writer() = default;

    virtual void writeGroup(const std::string& name) = 0;
    virtual void endGroup() = 0;

    virtual void writeValue(const std::string& key, float f) = 0;
    virtual void writeValue(const std::string& key, double d) = 0;
    virtual void writeValue(const std::string& key, int i) = 0;
    virtual void writeValue(const std::string& key, const std::string& s) = 0;

    virtual void writeValue(const std::string& key, const float* fs, std::size_t size) = 0;
    virtual void writeValue(const std::string& key, const int* is, std::size_t size) = 0;
    virtual void writeValue(const std::string& key, const std::string* ss, std::size_t size) = 0;

    virtual void writeValue(const std::string& key, const std::vector<float>& fs)
    {
        writeValue(key, fs.data(), fs.size());
    }
    virtual void writeValue(const std::string& key, const std::vector<int>& is)
    {
        writeValue(key, is.data(), is.size());
    }
    virtual void writeValue(const std::string& key, const std::vector<std::string>& ss)
    {
        writeValue(key, ss.data(), ss.size());
    }

    virtual void writeArray(const std::string& key) = 0;
    virtual void addArrayItem() = 0;
    virtual void endArrayItem() = 0;
    virtual void endArray() = 0;

    virtual void finish() {}

protected:
    // The writer is bound to a stream owned by the caller.
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-const-or-ref-data-members)
    std::ostream& out_;
};

} // namespace ed::io

#endif
