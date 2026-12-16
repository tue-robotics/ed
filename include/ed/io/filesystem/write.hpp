#ifndef ED_IO_FILESYSTEM_WRITE_HPP_
#define ED_IO_FILESYSTEM_WRITE_HPP_

#include <string>

namespace ed
{

class Measurement;
class Entity;

bool write(const std::string& filename, const Measurement& msr);

bool write(const std::string& filename, const Entity& e);

} // namespace ed

#endif
