// Bounded file bridge for CARLA's existing portable traffic-light RPCs.
// Diagnostic use only: this is not a full simulator checkpoint.
#include <carla/rpc/Metadata.h>
#include <carla/rpc/PortableTrafficLightsCheckpoint.h>
#include <carla/rpc/Response.h>
#include <rpc/msgpack.hpp>
#include <rpc/client.h>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

int main(int argc, char **argv) {
  if (argc != 5) return 2;
  try {
    auto port = std::stoul(argv[1]);
    std::string mode(argv[2]), path(argv[3]), build_id(argv[4]);
    if (!port || port > 65535 || build_id.size() != 64) return 2;
    rpc::client client("127.0.0.1", static_cast<uint16_t>(port));
    client.set_timeout(30000);
    if (mode == "export") {
      auto response = client.call("export_traffic_lights_checkpoint", carla::rpc::Metadata::MakeSync(), build_id)
                          .as<carla::rpc::Response<carla::rpc::PortableTrafficLightsCheckpoint>>();
      if (response.HasError()) { std::cerr << response.GetError().What() << '\n'; return 3; }
      const auto &data = response.Get();
      if (!data.IsValid() || data.build_id != build_id) return 3;
      clmdep_msgpack::sbuffer buffer;
      clmdep_msgpack::pack(buffer, data);
      if (!buffer.size() || buffer.size() > 8u * 1024u * 1024u) return 3;
      std::ofstream out(path, std::ios::binary | std::ios::trunc);
      out.write(buffer.data(), buffer.size());
      return out ? 0 : 3;
    }
    if (mode == "import") {
      std::ifstream in(path, std::ios::binary | std::ios::ate);
      if (!in) return 3;
      const auto size = in.tellg();
      if (size <= 0 || size > 8 * 1024 * 1024) return 3;
      in.seekg(0);
      std::vector<char> bytes(static_cast<size_t>(size));
      if (!in.read(bytes.data(), bytes.size())) return 3;
      auto object = clmdep_msgpack::unpack(bytes.data(), bytes.size());
      auto data = object.get().as<carla::rpc::PortableTrafficLightsCheckpoint>();
      if (!data.IsValid() || data.build_id != build_id) return 3;
      auto response = client.call("import_traffic_lights_checkpoint", carla::rpc::Metadata::MakeSync(), data, build_id)
                          .as<carla::rpc::Response<bool>>();
      if (response.HasError()) { std::cerr << response.GetError().What() << '\n'; return 3; }
      return response.Get() ? 0 : 1;
    }
    return 2;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 3;
  }
}
