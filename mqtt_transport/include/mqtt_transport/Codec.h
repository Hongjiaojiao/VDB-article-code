#pragma once

#include <cstdint>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace mqtt_transport {

std::string base64Encode(const std::vector<std::uint8_t>& data);
std::string base64Encode(const std::uint8_t* data, std::size_t size);
bool base64Decode(const std::string& text,
                  std::vector<std::uint8_t>& data,
                  std::string& error);
bool sha256File(const std::filesystem::path& path,
                std::string& digest_hex,
                std::string& error);

} // namespace mqtt_transport
