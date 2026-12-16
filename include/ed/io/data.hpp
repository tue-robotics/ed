#ifndef ERA_TUE_CONFIGURATION_DATA_HPP_
#define ERA_TUE_CONFIGURATION_DATA_HPP_

#include "ed/io/variant.hpp"
#include <cstdint>

#include <map>
#include <string>
#include <vector>

namespace ed::io
{

// ----------------------------------------------------------------------------------------------------

enum class NodeType : std::uint8_t
{
    ARRAY,
    MAP,
    VALUE
};

// ----------------------------------------------------------------------------------------------------

struct Node
{
    Node() = default;
    Node(unsigned int idx_, NodeType type_) : idx(idx_), type(type_) {}

    unsigned int idx{};
    NodeType type{};
};

// ----------------------------------------------------------------------------------------------------

struct Data
{
    std::vector<std::vector<Node>> arrays;
    std::vector<unsigned int> array_parents;

    std::vector<std::map<std::string, Node>> maps;
    std::vector<unsigned int> map_parents;

    std::vector<Variant> values;
};

} // namespace ed::io

#endif
