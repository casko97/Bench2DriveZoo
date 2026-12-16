// Partial TM PID override for a dedicated synchronous diagnostic world.
// Input rows: target actor ID, angular deviation, velocity deviation, steer.
// The coordinator must exclude all world ticks and TM/lifecycle changes.
#include <rpc/client.h>
#include <cmath>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  try {
    auto port = std::stoul(argv[1]);
    auto frame = std::stoull(argv[2]);
    if (!port || port > 65535) return 2;
    std::ifstream input(argv[3]);
    if (!input) return 2;
    std::vector<std::tuple<uint64_t, float, float, float>> entries;
    std::set<uint64_t> ids;
    std::string line;
    while (std::getline(input, line)) {
      std::istringstream row(line);
      uint64_t id;
      float angular, velocity, steer;
      std::string extra;
      if (!(row >> id >> angular >> velocity >> steer) || (row >> extra)) return 2;
      if (!id || !ids.insert(id).second || !std::isfinite(angular) ||
          !std::isfinite(velocity) || !std::isfinite(steer) || steer < -1 || steer > 1 ||
          entries.size() >= 1024) return 2;
      entries.emplace_back(id, angular, velocity, steer);
    }
    if (!input.eof() || entries.empty()) return 2;
    rpc::client client("127.0.0.1", static_cast<uint16_t>(port));
    client.set_timeout(30000);
    return client.call("diagnostic_restore_pid", frame, entries).as<bool>() ? 0 : 1;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 3;
  }
}
