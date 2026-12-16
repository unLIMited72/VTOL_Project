#include "vtol_mission/diagnostics.hpp"
#include <cmath>
namespace vtol_mission {
std::optional<MissionDiagnostics>
decode_diagnostics(const std::vector<double> &a) {
  if (a.size() != 16)
    return {};
  for (double v : a)
    if (!std::isfinite(v))
      return {};
  auto integer = [&](int i, double max) {
    return a[i] >= 0 && a[i] <= max && std::floor(a[i]) == a[i];
  };
  if (a[0] != 1 || a[1] < 0 || !integer(2, 1) || !integer(13, 5) ||
      !integer(6, 9007199254740991.) || !integer(7, UINT32_MAX) ||
      !integer(8, UINT32_MAX) || !integer(15, 7))
    return {};
  for (int i : {3, 4, 5, 9, 14})
    if (!integer(i, 1))
      return {};
  if ((a[4] == 0 && (a[6] != 0 || a[5] != 0 || a[7] != 0 || a[15] != 0)) ||
      (a[4] != 0 && a[6] == 0) || (a[14] != 0 && (a[4] == 0 || a[5] == 0)) ||
      ((a[13] == 3 || a[13] == 5) && a[3] == 0))
    return {};
  MissionDiagnostics d;
  d.model_time_s = a[1];
  d.active_source = static_cast<uint8_t>(a[2]);
  d.transition_locked = a[3];
  d.received = a[4];
  d.recent = a[5];
  d.rx_count = static_cast<uint64_t>(a[6]);
  d.last_received_id = static_cast<uint32_t>(a[7]);
  d.processed_high_water = static_cast<uint32_t>(a[8]);
  d.origin_valid = a[9];
  d.origin_enu = {a[10], a[11], a[12]};
  d.flight_mode = static_cast<uint8_t>(a[13]);
  d.command_ready = a[14];
  d.last_received_mode = static_cast<uint8_t>(a[15]);
  return d;
}
bool DiagnosticStore::update(const std::vector<double> &a, double now) {
  auto d = decode_diagnostics(a);
  if (!d || !std::isfinite(now)) {
    value_.reset();
    return false;
  }
  // Reject the reset/reordered packet. A subsequent fresh snapshot can be
  // displayed; this store never starts/resumes a mission or issues commands.
  if (value_ && (d->model_time_s < value_->model_time_s ||
                 d->rx_count < value_->rx_count)) {
    value_.reset();
    return false;
  }
  value_ = d;
  received_s_ = now;
  return true;
}
std::optional<MissionDiagnostics> DiagnosticStore::snapshot(double now) const {
  if (!value_ || !std::isfinite(now) || now < received_s_ ||
      now - received_s_ >= .5)
    return {};
  return value_;
}
} // namespace vtol_mission
