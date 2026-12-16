#ifndef WIRE_VOLUME_MODEL_DB_XML_SHAPE_PARSER_HPP_
#define WIRE_VOLUME_MODEL_DB_XML_SHAPE_PARSER_HPP_

#include <geolib/datatypes.hpp>

geo::ShapePtr parseXMLShape(const std::string& filename, std::string& error);

#endif
