// Host-side cross-repository contract check. It verifies the generated C ABI constants
// and reads the legacy firmware enums without requiring Arduino headers.
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "flybrix_core.h"

static_assert(FB_CORE_ABI_VERSION == 1, "unexpected core ABI version");
static_assert(FB_COMMAND_SET_SERIAL_RC == 18, "SET_SERIAL_RC command bit changed");
static_assert(FB_SERIAL_RC_BODY_LEN == 10, "SET_SERIAL_RC body length changed");
static_assert(FB_STATE_SAFETY == 27, "safety state bit changed");
static_assert(FB_SAFETY_PROTOCOL_VERSION == 1, "safety protocol version changed");
static_assert(sizeof(uint8_t) + 4 * sizeof(int16_t) + sizeof(uint8_t) ==
                  FB_SERIAL_RC_BODY_LEN,
              "SET_SERIAL_RC field layout changed");

static std::string read_file(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot read " + path);
    std::ostringstream contents;
    contents << input.rdbuf();
    return contents.str();
}

static std::string strip_comments(const std::string& source) {
    std::string out;
    bool line = false;
    bool block = false;
    for (std::size_t i = 0; i < source.size(); ++i) {
        if (line) {
            if (source[i] == '\n') {
                line = false;
                out += source[i];
            }
        } else if (block) {
            if (source[i] == '*' && i + 1 < source.size() && source[i + 1] == '/') {
                block = false;
                ++i;
            }
        } else if (source[i] == '/' && i + 1 < source.size() && source[i + 1] == '/') {
            line = true;
            ++i;
        } else if (source[i] == '/' && i + 1 < source.size() && source[i + 1] == '*') {
            block = true;
            ++i;
        } else {
            out += source[i];
        }
    }
    return out;
}

static std::string trim(std::string value) {
    const std::string whitespace = " \t\r\n";
    const auto first = value.find_first_not_of(whitespace);
    if (first == std::string::npos) return {};
    const auto last = value.find_last_not_of(whitespace);
    return value.substr(first, last - first + 1);
}

static int enum_index(const std::string& path, const std::string& marker,
                      const std::string& wanted) {
    const std::string source = strip_comments(read_file(path));
    const auto marker_at = source.find(marker);
    if (marker_at == std::string::npos) throw std::runtime_error("missing " + marker);
    const auto begin = source.find('{', marker_at);
    const auto end = source.find('}', begin);
    if (begin == std::string::npos || end == std::string::npos)
        throw std::runtime_error("malformed enum in " + path);

    std::istringstream items(source.substr(begin + 1, end - begin - 1));
    std::string item;
    int index = 0;
    while (std::getline(items, item, ',')) {
        item = trim(item);
        const auto assignment = item.find('=');
        if (assignment != std::string::npos) item = trim(item.substr(0, assignment));
        if (item == wanted) return index;
        if (!item.empty()) ++index;
    }
    throw std::runtime_error("missing " + wanted + " in " + path);
}

static void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::runtime_error("usage: check <flybrix-firmware-path>");
        const std::string root = argv[1];
        const std::string commands = root + "/serial_subcommands.h";
        const std::string states = root + "/serial_substates.h";

        require(enum_index(commands, "enum SerialComm::Commands", "SET_SERIAL_RC") ==
                    FB_COMMAND_SET_SERIAL_RC,
                "firmware SET_SERIAL_RC command bit differs");
        require(enum_index(commands, "enum SerialComm::Commands", "END_OF_COMMANDS") == 28,
                "firmware command count differs");
        require(enum_index(states, "enum SerialComm::States", "LOOP_COUNT") == 26,
                "firmware LOOP_COUNT state bit differs");
        require(enum_index(states, "enum SerialComm::States", "END_OF_STATES") ==
                    FB_STATE_SAFETY,
                "safety telemetry is not additive after legacy firmware states");

        std::cout << "firmware contract ok: SET_SERIAL_RC="
                  << static_cast<unsigned>(FB_COMMAND_SET_SERIAL_RC)
                  << " body=" << static_cast<unsigned>(FB_SERIAL_RC_BODY_LEN)
                  << " safety_state=" << static_cast<unsigned>(FB_STATE_SAFETY)
                  << " safety_version=" << static_cast<unsigned>(FB_SAFETY_PROTOCOL_VERSION)
                  << " abi=" << FB_CORE_ABI_VERSION << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "contract check failed: " << error.what() << '\n';
        return 1;
    }
}
