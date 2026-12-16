#include "vtol_mission/core.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
namespace vtol_mission {
namespace {
void number(std::ostream &o, double v) {
  if (std::isfinite(v))
    o << v;
  else
    o << "null";
}
void position(std::ostream &o, const VehicleState &s) {
  o << '[' << s.north_m << ',' << s.east_m << ',' << s.down_m << ']';
}
double wrapped(double v) { return std::atan2(std::sin(v), std::cos(v)); }
} // namespace
std::string
transition_metrics_json(const std::vector<TransitionRecord> &records) {
  std::ostringstream o;
  o << std::setprecision(15) << std::boolalpha;
  o << "{\"provenance\":\"SCRIPTED_MOCK_NOT_FLIGHT_MEASUREMENT\",\"flight_"
       "envelope_valid\":false,\"transitions\":[";
  bool comma = false;
  for (const auto &r : records) {
    if (r.samples.empty())
      continue;
    if (comma)
      o << ',';
    comma = true;
    const auto &first = r.samples.front();
    const auto &end = r.samples.back();
    double path = 0, transpath = 0, minh = -first.down_m, maxh = minh,
           minva = first.airspeed_mps, maxva = minva;
    double ming = first.ground_speed_mps, maxg = ming, roll = 0, pitch = 0,
           lateral = 0, maxgap = 0;
    for (size_t i = 0; i < r.samples.size(); ++i) {
      const auto &s = r.samples[i];
      minh = std::min(minh, -s.down_m);
      maxh = std::max(maxh, -s.down_m);
      minva = std::min(minva, s.airspeed_mps);
      maxva = std::max(maxva, s.airspeed_mps);
      ming = std::min(ming, s.ground_speed_mps);
      maxg = std::max(maxg, s.ground_speed_mps);
      roll = std::max(roll, std::abs(s.roll_rad));
      pitch = std::max(pitch, std::abs(s.pitch_rad));
      const double dn = s.north_m - first.north_m, de = s.east_m - first.east_m;
      lateral =
          std::max(lateral, std::abs(-std::sin(first.ground_course_rad) * dn +
                                     std::cos(first.ground_course_rad) * de));
      if (i) {
        const auto &prev = r.samples[i - 1];
        double d = std::hypot(s.north_m - prev.north_m, s.east_m - prev.east_m);
        path += d;
        if (r.entry_index && i > *r.entry_index)
          transpath += d;
        maxgap = std::max(maxgap, s.simulation_time_s - prev.simulation_time_s);
      }
    }
    o << "{\"request\":" << int(r.request) << ",\"request_id\":" << r.request_id
      << ",\"request_sim_s\":" << first.simulation_time_s
      << ",\"request_steady_s\":" << r.request_steady_s << ",\"entry_sim_s\":";
    if (r.entry_index)
      o << r.samples[*r.entry_index].simulation_time_s;
    else
      o << "null";
    o << ",\"entry_steady_s\":";
    number(o, r.entry_steady_s.value_or(unknown));
    o << ",\"finish_sim_s\":";
    number(o, r.finished ? end.simulation_time_s : unknown);
    o << ",\"finish_steady_s\":";
    number(o, r.finish_steady_s.value_or(unknown));
    o << ",\"guard_wait_sim_s\":";
    number(o, r.entry_index ? r.samples[*r.entry_index].simulation_time_s -
                                  first.simulation_time_s
                            : unknown);
    o << ",\"transition_duration_sim_s\":";
    number(o, r.entry_index && r.finished
                  ? end.simulation_time_s -
                        r.samples[*r.entry_index].simulation_time_s
                  : unknown);
    o << ",\"total_duration_sim_s\":";
    number(o, r.finished ? end.simulation_time_s - first.simulation_time_s
                         : unknown);
    o << ",\"start_ned_m\":";
    position(o, first);
    o << ",\"end_ned_m\":";
    position(o, end);
    o << ",\"horizontal_path_m\":" << path
      << ",\"transition_path_m\":" << transpath
      << ",\"horizontal_displacement_m\":"
      << std::hypot(end.north_m - first.north_m, end.east_m - first.east_m)
      << ",\"min_relative_altitude_m\":" << minh
      << ",\"max_relative_altitude_m\":" << maxh
      << ",\"max_altitude_loss_from_request_m\":"
      << std::max(0., -first.down_m - minh)
      << ",\"minimum_agl_m\":null,\"min_ground_speed_mps\":" << ming
      << ",\"max_ground_speed_mps\":" << maxg
      << ",\"min_airspeed_mps\":" << minva << ",\"max_airspeed_mps\":" << maxva
      << ",\"max_abs_roll_rad\":" << roll << ",\"max_abs_pitch_rad\":" << pitch
      << ",\"yaw_change_rad\":" << wrapped(end.yaw_rad - first.yaw_rad)
      << ",\"course_change_rad\":"
      << wrapped(end.ground_course_rad - first.ground_course_rad)
      << ",\"lateral_deviation_from_initial_course_m\":" << lateral
      << ",\"observed_max_sample_interval_sim_s\":" << maxgap
      << ",\"completed\":" << r.completed << ",\"aborted\":" << r.aborted
      << ",\"outcome\":\"" << r.outcome << "\",\"samples\":[";
    bool sc = false;
    for (const auto &s : r.samples) {
      if (sc)
        o << ',';
      sc = true;
      o << "{\"sim_s\":" << s.simulation_time_s
        << ",\"receive_steady_s\":" << s.last_valid_receive_s << ",\"ned_m\":";
      position(o, s);
      o << ",\"mode\":" << int(s.flight_mode)
        << ",\"forward_phase\":" << int(s.forward_transition_phase)
        << ",\"back_phase\":" << int(s.back_transition_phase)
        << ",\"ground_speed_mps\":" << s.ground_speed_mps
        << ",\"airspeed_mps\":" << s.airspeed_mps
        << ",\"roll_rad\":" << s.roll_rad << ",\"pitch_rad\":" << s.pitch_rad
        << ",\"yaw_rad\":" << s.yaw_rad
        << ",\"course_rad\":" << s.ground_course_rad
        << ",\"tilt_fl_rad\":" << s.tilt_fl_rad
        << ",\"tilt_fr_rad\":" << s.tilt_fr_rad << '}';
    }
    o << "]}";
  }
  o << "]}";
  return o.str();
}
} // namespace vtol_mission
