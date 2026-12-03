#include "mqtt_transport/Codec.h"

#include <openssl/evp.h>
#include <openssl/sha.h>

#include <array>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

namespace mqtt_transport {

std::string base64Encode(const std::vector<std::uint8_t>& data)
{
    return base64Encode(data.data(), data.size());
}

std::string base64Encode(const std::uint8_t* data, std::size_t size)
{
    if (size == 0) return {};
    if (!data || size > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        return {};
    std::string encoded(4 * ((size + 2) / 3), '\0');
    const int count = EVP_EncodeBlock(
        reinterpret_cast<unsigned char*>(&encoded[0]), data,
        static_cast<int>(size));
    encoded.resize(static_cast<std::size_t>(count));
    return encoded;
}

bool base64Decode(const std::string& text,
                  std::vector<std::uint8_t>& data,
                  std::string& error)
{
    if (text.empty()) {
        data.clear();
        error.clear();
        return true;
    }
    if (text.size() % 4 != 0) {
        error = "base64 length is not divisible by four";
        return false;
    }
    data.resize((text.size() / 4) * 3);
    const int count = EVP_DecodeBlock(data.data(),
        reinterpret_cast<const unsigned char*>(text.data()),
        static_cast<int>(text.size()));
    if (count < 0) {
        error = "invalid base64 payload";
        data.clear();
        return false;
    }
    std::size_t padding = 0;
    if (!text.empty() && text.back() == '=') ++padding;
    if (text.size() > 1 && text[text.size() - 2] == '=') ++padding;
    data.resize(static_cast<std::size_t>(count) - padding);
    error.clear();
    return true;
}

bool sha256File(const std::filesystem::path& path,
                std::string& digest_hex,
                std::string& error)
{
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        error = "cannot open file for SHA-256: " + path.string();
        return false;
    }
    SHA256_CTX context;
    SHA256_Init(&context);
    std::array<char, 1024 * 1024> buffer{};
    while (input) {
        input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
        const auto count = input.gcount();
        if (count > 0) SHA256_Update(&context, buffer.data(), static_cast<std::size_t>(count));
    }
    if (!input.eof()) {
        error = "failed while reading file for SHA-256";
        return false;
    }
    std::array<unsigned char, SHA256_DIGEST_LENGTH> digest{};
    SHA256_Final(digest.data(), &context);
    std::ostringstream text;
    text << std::hex << std::setfill('0');
    for (const auto byte : digest) text << std::setw(2) << static_cast<int>(byte);
    digest_hex = text.str();
    error.clear();
    return true;
}

} // namespace mqtt_transport
