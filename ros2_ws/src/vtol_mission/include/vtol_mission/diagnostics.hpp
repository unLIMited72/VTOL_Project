#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <vector>
namespace vtol_mission {
struct MissionDiagnostics {
  double model_time_s{};
  uint8_t active_source{}, flight_mode{};
  bool transition_locked{}, received{}, recent{}, origin_valid{},
      command_ready{};
  uint64_t rx_count{};
  uint32_t last_received_id{}, processed_high_water{};
  uint8_t last_received_mode{};
  std::array<double, 3> origin_enu{};
};
// Strict v1 Float64MultiArray[16]. No values synthesized from raw27.
std::optional<MissionDiagnostics>
decode_diagnostics(const std::vector<double> &);
class DiagnosticStore {
public:
  bool update(const std::vector<double> &data, double steady_s);
  std::optional<MissionDiagnostics> snapshot(double steady_s) const;

private:
  std::optional<MissionDiagnostics> value_;
  double received_s_{};
};
} // namespace vtol_mission
