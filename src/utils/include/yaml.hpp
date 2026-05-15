#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <yaml-cpp/yaml.h>
#include <stdexcept>
#include <string>

#include "logger.hpp"

namespace utils
{
inline YAML::Node load(const std::string & path)
{
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::BadFile & e) {
    utils::logger()->error("[YAML] Failed to load file: {}", e.what());
    throw std::runtime_error("YAML file loading failed: " + std::string(e.what()));
  } catch (const YAML::ParserException & e) {
    utils::logger()->error("[YAML] Parser error: {}", e.what());
    throw std::runtime_error("YAML parser error: " + std::string(e.what()));
  }
}

template <typename T>
inline T read(const YAML::Node & yaml, const std::string & key)
{
  if (yaml[key]) return yaml[key].as<T>();
  utils::logger()->error("[YAML] {} not found!", key);
  throw std::runtime_error("YAML key not found: " + key);
}

}  // namespace tools

#endif  // TOOLS__YAML_HPP