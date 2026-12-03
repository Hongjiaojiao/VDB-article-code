#include "mqtt_transport/Codec.h"

#include <cassert>
#include <cstdint>
#include <vector>

int main()
{
    const std::vector<std::uint8_t> original{0, 1, 2, 3, 127, 128, 254, 255};
    const std::string encoded = mqtt_transport::base64Encode(original);
    assert(encoded == mqtt_transport::base64Encode(original.data(), original.size()));
    std::vector<std::uint8_t> decoded;
    std::string error;
    assert(mqtt_transport::base64Decode(encoded, decoded, error));
    assert(decoded == original);
    assert(!mqtt_transport::base64Decode("abc", decoded, error));
    return 0;
}
