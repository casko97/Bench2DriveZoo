// Advance a disposable synchronous CARLA server without invoking client-side
// TrafficManager::Tick. Diagnostic only: this breaks normal TM/world timing.
#include <carla/rpc/Metadata.h>
#include <carla/rpc/Response.h>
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
    auto result = client.call("tick_cue", carla::rpc::Metadata::MakeSync())
                      .as<carla::rpc::Response<uint64_t>>();
    if (result.HasError()) { std::cerr << result.GetError().What() << '\n'; return 3; }
    std::cout << result.Get() << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 3;
  }
}
