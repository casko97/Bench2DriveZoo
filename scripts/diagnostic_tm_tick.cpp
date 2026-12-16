// Advance one dedicated local Traffic Manager independently of world.tick.
// Diagnostic only; callers must control the simulator/TM tick ordering.
#include <rpc/client.h>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  try {
    auto port = std::stoul(argv[1]);
    if (!port || port > 65535) return 2;
    rpc::client client("127.0.0.1", static_cast<uint16_t>(port));
    client.set_timeout(30000);
    return client.call("synchronous_tick").as<bool>() ? 0 : 1;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 3;
  }
}
