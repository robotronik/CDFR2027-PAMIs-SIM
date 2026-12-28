// The constants of the mast protocol and the sizes of its messages, for protocol.rs

#include "mastLink/protocol.hpp"

struct Protocol {
    uint16_t port;
    uint8_t version;
    uint8_t reportType;
    uint8_t startType;
    uint8_t tableType;
    uint8_t blueTeam;
    size_t reportSize;
    size_t startSize;
    size_t tableSize;
    size_t maxAllyMainRobots;
    size_t maxAllyPamis;
    size_t maxStones;
    uint64_t maxAgeMs;
};

extern "C" Protocol brainProtocol() {
    return {MAST_PORT,
            MAST_PROTOCOL_VERSION,
            static_cast<uint8_t>(MessageType::Report),
            static_cast<uint8_t>(MessageType::Start),
            static_cast<uint8_t>(MessageType::Table),
            static_cast<uint8_t>(Team::Blue),
            sizeof(ReportMessage),
            sizeof(StartMessage),
            sizeof(TableMessage),
            MAX_MAIN_ROBOTS,
            MAX_ALLY_PAMIS,
            MAX_STONES,
            static_cast<uint64_t>(MAX_AGE.count())};
}
