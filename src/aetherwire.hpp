// ==============================================================================
// AetherWire C++17 Idiomatic Object-Oriented Header Wrapper
// ==============================================================================
#ifndef AETHERWIRE_HPP
#define AETHERWIRE_HPP

#include "aetherwire.h"
#include <string>
#include <functional>

namespace Aether {

enum class QoS {
    Critical = AW_QOS_CRITICAL,
    Telemetry = AW_QOS_TELEMETRY
};

class Wire {
public:
    static bool init(uint16_t cluster_id = AW_DEFAULT_CLUSTER_ID, uint8_t channel = 1) {
        return aetherwire_init(cluster_id, channel);
    }

    static bool send(const std::string& mac, const std::string& msg, QoS qos = QoS::Telemetry) {
        return aetherwire_send(mac.c_str(), (const uint8_t*)msg.data(), msg.size(), (aetherwire_qos_t)qos);
    }

    static bool broadcast(const std::string& msg, QoS qos = QoS::Telemetry) {
        return aetherwire_broadcast((const uint8_t*)msg.data(), msg.size(), (aetherwire_qos_t)qos);
    }

    static bool pushScript(const std::string& mac, const std::string& filename, const std::string& code) {
        return aetherwire_push_script(mac.empty() ? nullptr : mac.c_str(), filename.c_str(), code.c_str());
    }

    static bool available() {
        return aetherwire_available();
    }

    static std::string lastMessage() {
        return std::string(aetherwire_last_msg());
    }

    static std::string lastSender() {
        return std::string(aetherwire_last_mac());
    }

    static int lastRssi() {
        return aetherwire_last_rssi();
    }

    static std::string peersJson() {
        char buf[1024];
        aetherwire_get_peers_json(buf, sizeof(buf));
        return std::string(buf);
    }

    static void onReceive(std::function<void(const std::string& sender, const std::string& data, int rssi)> cb) {
        static std::function<void(const std::string&, const std::string&, int)> s_cb = cb;
        aetherwire_register_rx([](const uint8_t*, const char* mac_str, const uint8_t* data, size_t len, int rssi, uint8_t) {
            if (s_cb) {
                s_cb(std::string(mac_str), std::string((const char*)data, len), rssi);
            }
        });
    }
};

} // namespace Aether

#endif // AETHERWIRE_HPP
