#include "shahbaz/modules/wifi_link/WifiLink.hpp"

// Compile the host-independent protocol core as an ESP-IDF component too.
// Runtime socket/SoftAP ownership is provided by the board integration layer.
static_assert(shahbaz::modules::wifi_link::kMaxPacketSize == 290U);
