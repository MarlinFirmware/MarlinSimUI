#include "Gpio.h"   // Before Arduino.h, whose LOW/HIGH macros break pin_data::State

#include <cmath>
#include <imgui.h>

#include "Cutter.h"
#include "../agent/json.h"

Cutter* Cutter::instance = nullptr;

static constexpr size_t max_events = 500, max_segments = 2000, max_dwells = 200;

Cutter::Cutter(Kind kind, const Pins& pins, std::vector<Aux> aux, float max_power, float power_floor, const char* unit, const char* power_unit)
  : VirtualPrinter::Component("Cutter"), kind(kind), pins(pins), aux(std::move(aux)), max_power(max_power), power_floor(power_floor), unit(unit), power_unit(power_unit)
{
  aux_on.assign(this->aux.size(), false);

  auto watch = [this](const pin_type pin) {
    if (pin >= 0) Gpio::attach(pin, [this](GpioEvent& ev) { this->pin_changed(ev); });
  };
  watch(pins.ena);
  watch(pins.pwm);
  watch(pins.dir);
  for (auto const& a : this->aux) watch(a.pin);
  instance = this;
}

void Cutter::set_fan_pins(const std::vector<pin_type>& fans, const size_t fan) {
  std::scoped_lock lock(mutex);
  fan_pins = fans;
  for (const pin_type pin : fans)
    if (pin != pins.pwm) Gpio::attach(pin, [this](GpioEvent& ev) { this->pin_changed(ev); });
  select_fan(int(fan));
}

// Move the laser to another fan. The output is read again from that fan's pin.
void Cutter::select_fan(const int fan) {
  if (fan < 0 || fan >= int(fan_pins.size())) return;
  laser_fan = fan;
  pins.pwm = fan_pins[fan];
  sample("laser fan " + std::to_string(fan));
}

Cutter::~Cutter() {
  if (instance == this) instance = nullptr;
}

double Cutter::now_ms() {
  return Kernel::TimeControl::nanos() / double(Kernel::TimeControl::ONE_MILLION);
}

// A pin counts only once Marlin has made it an output: an undriven enable pin is floating, not on
static bool driven(const pin_type pin) { return Gpio::getDir(pin) == pin_data::Direction::OUTPUT; }
static bool pin_high(const pin_type pin) { return Gpio::get_pin_value(pin) != 0; }

void Cutter::read_pins(float& out, bool& ena, bool& rev, float& d) const {
  ena = pins.ena < 0 || (driven(pins.ena) && pin_high(pins.ena) == pins.ena_active);
  if (pins.pwm < 0)
    d = 1.0f;
  else if (!driven(pins.pwm))
    d = 0.0f;
  else {
    // set_pwm_duty() maps 0-255 onto 0-65535 for analogWrite
    d = std::min(1.0f, Gpio::get_pin_value(pins.pwm) / 65535.0f);
    if (pins.pwm_invert) d = 1.0f - d;
    // Less than one 8-bit PWM step is off. (Marlin leaves a fan pin at 1 from a digital write at boot.)
    if (d < 0.5f / 255.0f) d = 0.0f;
  }
  out = ena ? d : 0.0f;
  rev = pins.dir >= 0 && driven(pins.dir) && pin_high(pins.dir) == pins.dir_reverse;
}

// The output in the configured unit (laser: percent, spindle: RPM)
float Cutter::unit_power() const {
  return output > 0 ? power_floor + output * (max_power - power_floor) : 0;
}

// The speed (RPM, signed by direction) that the spindle runs up to
float Cutter::target_rpm() const {
  const float r = unit_power();
  return reverse ? -r : r;
}

void Cutter::pin_changed(GpioEvent& ev) {
  if (ev.event == GpioEvent::GET_VALUE || ev.event == GpioEvent::SETM) return;
  std::scoped_lock lock(mutex);
  advance(now_ms(), position, false);
  std::string what;
  if (ev.pin_id == pins.ena) what = "enable";
  else if (ev.pin_id == pins.pwm) what = "pwm";
  else if (ev.pin_id == pins.dir) what = "direction";
  else for (auto const& a : aux) if (a.pin == ev.pin_id) { what = a.name; break; }
  if (what.empty()) return;   // Another fan than the laser's
  sample(what);
}

// Read the pins after a change. Log what changed and start or end a cut segment.
void Cutter::sample(const std::string& what) {
  float new_output, new_duty; bool new_enabled, new_reverse;
  read_pins(new_output, new_enabled, new_reverse, new_duty);

  std::vector<bool> new_aux(aux.size());
  for (size_t i = 0; i < aux.size(); ++i) new_aux[i] = driven(aux[i].pin) && pin_high(aux[i].pin) == aux[i].active;

  const bool changed = new_output != output || new_enabled != enabled || new_reverse != reverse || new_aux != aux_on;
  if (!changed) { duty = new_duty; return; }

  const double t = last_ms;
  std::string note = what;
  if (kind == SPINDLE && new_reverse != reverse && std::fabs(rpm) > 1.0f) note += " (changed while spinning)";

  // The cut at the old power ends here. The energy per mm starts over at the new power.
  if (new_output != output) {
    win_joules = win_mm = 0; win_start_ms = t; line_j_mm = 0;
    end_segment(t);
    if (new_output > 0) {
      in_segment = true;
      current = { 0, position, position, 0.0, t, t, new_output };
    }
  }

  output = new_output; duty = new_duty; enabled = new_enabled; reverse = new_reverse; aux_on = new_aux;

  events.push_back({ ++event_seq, t, output, enabled, reverse, rpm, position, note });
  if (events.size() > max_events) events.pop_front();
}

void Cutter::end_segment(const double t) {
  if (!in_segment) return;
  in_segment = false;
  current.seq = ++segment_seq;
  current.t_end_ms = t;
  segments.push_back(current);
  if (segments.size() > max_segments) segments.pop_front();
}

// A laser that fired through a long step gap (it stood still) burned in one spot: log it as a dwell.
// Dwells at consecutive steps (a crawl slower than a step per dwell_threshold_ms) make one longer dwell.
void Cutter::flush_dwell(const double gap_ms) {
  if (kind == LASER && gap_ms > dwell_threshold_ms && pending_on_ms >= dwell_threshold_ms) {
    on_still_ms += pending_on_ms;
    if (!dwells.empty() && dwells.back().t_ms + dwells.back().duration_ms >= last_move_ms - 0.001)
      dwells.back().duration_ms = last_ms - dwells.back().t_ms;
    else {
      dwells.push_back({ ++dwell_seq, still_at, last_ms - pending_on_ms, pending_on_ms, pending_output });
      if (dwells.size() > max_dwells) dwells.pop_front();
    }
    dwells.back().output = std::max(dwells.back().output, pending_output);
  }
  pending_on_ms = 0;
  pending_output = 0;
}

/**
 * Account for the time since the last call, at the output that was on through it.
 *
 * A laser "moves" when X or Y changes (firing during a Z-only move is still a burn in one spot);
 * a spindle cuts along any axis. Kinematic updates come with every step, so a long gap between
 * steps means the tool stood still. Firing time in a gap longer than dwell_threshold_ms is a dwell,
 * added to on_still_ms and the dwell list when the tool moves again.
 */
void Cutter::advance(const double now, const glm::vec3& pos, const bool moved) {
  if (!have_position) { last_ms = now; return; }
  const double dt = std::max(0.0, now - last_ms);

  if (kind == SPINDLE) {
    const float target = target_rpm(), step = spin_rate_rpm_s > 0 ? float(spin_rate_rpm_s * dt / 1000.0) : 1e9f;
    rpm = rpm < target ? std::min(target, rpm + step) : std::max(target, rpm - step);
  }

  if (output > 0) {
    on_ms += dt;
    energy += output * dt;
    win_joules += laser_watts * output * dt / 1000.0;   // Laser firing in place keeps adding energy to the next stretch
    if (pending_on_ms == 0) still_at = position;
    pending_on_ms += dt;
    pending_output = std::max(pending_output, output);
  }
  last_ms = now;

  if (moved) {
    flush_dwell(now - last_move_ms);
    last_move_ms = now;
    const double d = glm::length(kind == LASER ? glm::vec3(pos.x - position.x, pos.y - position.y, 0) : pos - position);
    if (output > 0) {
      win_mm += d;
      if (now - win_start_ms >= 10 && win_mm > 0) {
        line_j_mm = float(win_joules / win_mm);
        win_joules = win_mm = 0; win_start_ms = now;
      }
      cut_mm += d;
      if (kind == SPINDLE && std::fabs(rpm) < at_speed_fraction * std::fabs(target_rpm())) below_speed_mm += d;
      if (in_segment) { current.end = pos; current.length_mm += d; current.t_end_ms = now; }
    }
    // Feed speed over at least 10ms, for checking power against feedrate (M4 dynamic mode)
    if (now - speed_from_ms >= 10) {
      speed_mm_s = glm::length(pos - speed_from) / ((now - speed_from_ms) / 1000.0);
      speed_from = pos; speed_from_ms = now;
    }
  }
  else if (now - last_move_ms > 50) speed_mm_s = 0;
}

void Cutter::observe(const glm::vec3& nozzle) {
  if (!instance) return;
  Cutter& c = *instance;
  std::scoped_lock lock(c.mutex);
  const glm::vec3 pos = c.kind == LASER ? nozzle + c.laser_offset : nozzle;   // Where the tool works
  const double now = now_ms();
  if (!c.have_position) {
    c.have_position = true;
    c.position = c.speed_from = pos;
    c.last_ms = c.speed_from_ms = c.last_move_ms = now;
    return;
  }
  const bool moved = c.kind == LASER ? (pos.x != c.position.x || pos.y != c.position.y) : pos != c.position;
  c.advance(now, pos, moved);
  c.position = pos;
}

bool Cutter::present() { return instance != nullptr; }
bool Cutter::is_laser() { return instance && instance->kind == LASER; }

bool Cutter::cutting(float& power) {
  if (!instance) return false;
  std::scoped_lock lock(instance->mutex);
  power = instance->output;
  return power > 0;
}

float Cutter::level() {
  if (!instance) return 0;
  std::scoped_lock lock(instance->mutex);
  if (instance->kind == LASER) return instance->output;
  return instance->max_power > 0 ? std::min(1.0f, std::fabs(instance->rpm) / instance->max_power) : 0.0f;
}

bool Cutter::sheet(float& thickness) {
  if (!instance) return false;
  std::scoped_lock lock(instance->mutex);
  thickness = instance->sheet_thickness;
  return instance->sheet_present;
}

float Cutter::work_surface() {
  if (!instance) return 0;
  std::scoped_lock lock(instance->mutex);
  return instance->sheet_present ? instance->sheet_thickness : 0.0f;
}

float Cutter::cut_depth(const glm::vec3& tip) {
  if (!instance) return 0;
  Cutter& c = *instance;
  std::scoped_lock lock(c.mutex);
  const float surface = c.sheet_present ? c.sheet_thickness : 0.0f;
  if (c.kind == LASER) {
    // Depth = J per mm of path / (J per mm^3 x kerf width)
    if (c.output <= 0) return 0;
    return c.line_j_mm / (c.joules_per_mm3 * c.kerf_mm);
  }
  // A spindle cuts only while it turns
  return std::fabs(c.rpm) > 0 ? std::max(0.0f, surface - tip.z) : 0.0f;
}

bool Cutter::next_dwell(uint64_t& seen, glm::vec3& at, float& depth) {
  if (!instance) return false;
  Cutter& c = *instance;
  std::scoped_lock lock(c.mutex);
  for (auto const& d : c.dwells) {
    if (d.seq <= seen) continue;
    seen = d.seq;
    at = d.position;
    // The energy goes into a spot about one kerf across and burns down
    const float joules = c.laser_watts * d.output * float(d.duration_ms) / 1000.0f;
    depth = joules / (c.joules_per_mm3 * c.kerf_mm * c.kerf_mm);
    return true;
  }
  return false;
}

float Cutter::tool_diameter() {
  if (!instance) return 0;
  std::scoped_lock lock(instance->mutex);
  return instance->kind == LASER ? instance->kerf_mm : instance->diameter_mm;
}

void Cutter::set_offset(const glm::vec3& o) {
  std::scoped_lock lock(mutex);
  laser_offset = o;
}

glm::vec3 Cutter::offset() {
  if (!instance) return {};
  std::scoped_lock lock(instance->mutex);
  return instance->kind == LASER ? instance->laser_offset : glm::vec3();
}

float Cutter::tool_length() {
  if (!instance) return 0;
  std::scoped_lock lock(instance->mutex);
  return instance->length_mm;
}

void Cutter::reset_stats() {
  on_ms = on_still_ms = cut_mm = energy = below_speed_mm = 0;
  events.clear(); segments.clear(); dwells.clear();
  pending_on_ms = 0; pending_output = 0;
  win_joules = win_mm = 0; win_start_ms = last_ms;
  if (in_segment) current = { 0, position, position, 0.0, last_ms, last_ms, output };
}

void Cutter::ui_widget() {
  std::scoped_lock lock(mutex);
  const bool laser = kind == LASER;

  ImGui::Text("%s  %s", laser ? "Laser" : "Spindle", output > 0 ? (laser ? "FIRING" : "ON") : "off");
  if (laser)
    ImGui::Text("Power %.1f%s (PWM %.1f%%)", unit_power(), unit.c_str(), duty * 100.0f);
  else {
    ImGui::Text("Target %.0f RPM %s", std::fabs(target_rpm()), reverse ? "CCW (M4)" : "CW (M3)");
    ImGui::Text("Speed  %.0f RPM", std::fabs(rpm));
  }
  ImGui::Text("Enable pin: %s", pins.ena < 0 ? "none" : !driven(pins.ena) ? "floating" : enabled ? "active" : "inactive");
  for (size_t i = 0; i < aux.size(); ++i) ImGui::Text("%s: %s", aux[i].name.c_str(), aux_on[i] ? "ON" : "off");

  ImGui::Separator();
  if (laser)
    ImGui::Text("On %.2fs, %.2fs still (%zu dwells)", on_ms / 1000.0, on_still_ms / 1000.0, dwells.size());
  else
    ImGui::Text("On %.2fs", on_ms / 1000.0);
  ImGui::Text("%s %.1fmm", laser ? "Burned" : "Cut", cut_mm);
  if (!laser) ImGui::Text("Cut below speed %.1fmm", below_speed_mm);
  if (ImGui::Button("Reset Stats")) reset_stats();

  ImGui::Separator();
  ImGui::Checkbox("Sheet on the Bed", &sheet_present);
  if (sheet_present) ImGui::SliderFloat("Sheet Thickness", &sheet_thickness, 0.5f, 20.0f, "%.1f mm");
  if (laser) {
    if (laser_fan >= 0) {
      int fan = laser_fan;
      if (ImGui::SliderInt("Laser Fan (M106 P)", &fan, 0, int(fan_pins.size()) - 1)) select_fan(fan);
    }
    ImGui::DragFloat3("Laser Offset XYZ", &laser_offset.x, 0.5f, -150.0f, 150.0f, "%.1f");
    ImGui::SliderFloat("Laser Power", &laser_watts, 0.5f, 40.0f, "%.1f W");
    ImGui::SliderFloat("Kerf Width", &kerf_mm, 0.05f, 0.5f, "%.2f mm");
    ImGui::SliderFloat("Material J/mm3", &joules_per_mm3, 0.5f, 30.0f, "%.1f");
    ImGui::Text("Now: %.3f J/mm, %.2f mm deep", line_j_mm, output > 0 ? line_j_mm / (joules_per_mm3 * kerf_mm) : 0.0f);
  }
  else {
    ImGui::SliderFloat("Tool Diameter", &diameter_mm, 0.5f, 10.0f, "%.2f mm");
    ImGui::SliderFloat("Tool Length", &length_mm, 5.0f, 50.0f, "%.1f mm");
    ImGui::SliderFloat("Run-up (RPM/s)", &spin_rate_rpm_s, 0.0f, 50000.0f, "%.0f");
  }
  if (laser) ImGui::SliderFloat("Dwell Threshold", &dwell_threshold_ms, 1.0f, 500.0f, "%.0f ms");

  if (ImGui::TreeNode("Events")) {
    for (auto it = events.rbegin(); it != events.rend() && it - events.rbegin() < 20; ++it)
      ImGui::Text("%9.1fms %5.1f%% %s @ %.2f,%.2f,%.2f", it->t_ms, it->output * 100.0f, it->what.c_str(), it->position.x, it->position.y, it->position.z);
    ImGui::TreePop();
  }
}

void Cutter::serialize(agent::JsonWriter& w) const {
  std::scoped_lock lock(mutex);
  auto vec = [&w](const std::string& k, const glm::vec3& v) {
    w.key(k); w.begin_object(); w.member("x", v.x); w.member("y", v.y); w.member("z", v.z); w.end_object();
  };

  w.begin_object();
  w.member("kind", kind == LASER ? "laser" : "spindle");
  w.member("output", output);                 // 0..1: what the tool puts out
  w.member("power", unit_power());            // In the configured unit
  w.member("unit", unit);
  w.member("power_unit", power_unit);         // Unit of M3/M4/G1 S values
  w.member("duty", duty);                     // The PWM duty, ignoring the enable pin
  w.member("enabled", enabled);
  w.member("enable_pin_driven", pins.ena < 0 || driven(pins.ena));
  w.member("reverse", reverse);
  if (kind == SPINDLE) {
    w.member("rpm", std::fabs(rpm));
    w.member("target_rpm", std::fabs(target_rpm()));
    w.member("spin_rate_rpm_s", spin_rate_rpm_s);
  }
  else {
    w.member("laser_watts", laser_watts);
    w.member("kerf_mm", kerf_mm);
    w.member("joules_per_mm3", joules_per_mm3);
    w.member("line_j_mm", line_j_mm);         // Energy per mm of path over the last ~10ms
    if (laser_fan >= 0) w.member("laser_fan", laser_fan);
    vec("offset", laser_offset);              // Laser point relative to the nozzle
  }
  if (kind == SPINDLE) { w.member("tool_diameter_mm", diameter_mm); w.member("tool_length_mm", length_mm); }
  w.member("sheet", sheet_present);
  w.member("sheet_thickness_mm", sheet_thickness);
  w.key("pins"); w.begin_object();
  w.member("enable", int64_t(pins.ena)); w.member("pwm", int64_t(pins.pwm)); w.member("dir", int64_t(pins.dir));
  w.end_object();
  w.key("aux"); w.begin_object();
  for (size_t i = 0; i < aux.size(); ++i) w.member(aux[i].name, bool(aux_on[i]));
  w.end_object();
  vec("position", position);
  w.member("speed_mm_s", speed_mm_s);

  w.member("dwell_threshold_ms", dwell_threshold_ms);
  w.member("on_ms", on_ms);
  // A dwell still going on (no step for longer than the threshold) counts already
  const bool dwelling = kind == LASER && last_ms - last_move_ms > dwell_threshold_ms && pending_on_ms >= dwell_threshold_ms;
  w.member("on_still_ms", on_still_ms + (dwelling ? pending_on_ms : 0.0));
  w.member("dwelling", dwelling);
  w.member("cut_mm", cut_mm);
  w.member("energy", energy);
  if (kind == SPINDLE) w.member("below_speed_mm", below_speed_mm);

  w.member("event_seq", event_seq);
  w.key("events"); w.begin_array();
  for (auto const& e : events) {
    w.begin_object();
    w.member("seq", e.seq); w.member("t_ms", e.t_ms); w.member("what", e.what);
    w.member("output", e.output); w.member("enabled", e.enabled); w.member("reverse", e.reverse);
    if (kind == SPINDLE) w.member("rpm", std::fabs(e.rpm));
    vec("position", e.position);
    w.end_object();
  }
  w.end_array();

  w.member("segment_seq", segment_seq);
  w.key("segments"); w.begin_array();
  auto seg = [&](const Segment& s, const bool open) {
    w.begin_object();
    w.member("seq", s.seq); w.member("output", s.output); w.member("open", open);
    vec("start", s.start); vec("end", s.end);
    w.member("length_mm", s.length_mm); w.member("t_start_ms", s.t_start_ms); w.member("t_end_ms", s.t_end_ms);
    w.end_object();
  };
  for (auto const& s : segments) seg(s, false);
  if (in_segment) seg(current, true);
  w.end_array();

  w.member("dwell_seq", dwell_seq);
  w.key("dwells"); w.begin_array();
  for (auto const& d : dwells) {
    w.begin_object();
    w.member("seq", d.seq); w.member("t_ms", d.t_ms); w.member("duration_ms", d.duration_ms); w.member("output", d.output);
    vec("position", d.position);
    w.end_object();
  }
  w.end_array();
  w.end_object();
}

// {"reset": true} clears the stats and logs. {"sheet": bool}, {"sheet_thickness_mm": mm}, {"dwell_threshold_ms": ms}.
// Laser: {"laser_watts": W}, {"kerf_mm": mm}, {"joules_per_mm3": J}, {"offset_x"/"offset_y"/"offset_z": mm},
// {"laser_fan": n} (fan-header laser). Spindle: {"spin_rate_rpm_s": n},
// {"tool_diameter_mm": 0.5-10}, {"tool_length_mm": mm}.
bool Cutter::apply(const agent::JsonValue& body, std::string& error) {
  std::scoped_lock lock(mutex);
  bool applied = false, flag;
  double v;
  if (body.get_bool("reset", flag) && flag) { reset_stats(); applied = true; }
  if (body.get_bool("sheet", flag)) { sheet_present = flag; applied = true; }
  if (body.get_double("laser_fan", v)) {
    if (laser_fan < 0) { error = "'laser_fan' is only for a fan-header laser (LASER_SYNCHRONOUS_M106_M107)"; return false; }
    if (!(v >= 0 && v < fan_pins.size())) { error = "'laser_fan' must be 0 to " + std::to_string(fan_pins.size() - 1); return false; }
    select_fan(int(v)); applied = true;
  }
  {
    double ox, oy, oz;
    const bool hx = body.get_double("offset_x", ox), hy = body.get_double("offset_y", oy), hz = body.get_double("offset_z", oz);
    if (hx || hy || hz) {
      if (kind != LASER) { error = "'offset_x/y/z' are for a laser"; return false; }
      if (hx) laser_offset.x = float(ox);
      if (hy) laser_offset.y = float(oy);
      if (hz) laser_offset.z = float(oz);
      applied = true;
    }
  }
  auto positive = [&](const char* key, float& out, const float lo, const float hi) {
    if (!body.get_double(key, v)) return true;
    if (!(v >= lo && v <= hi)) { error = std::string("'") + key + "' must be " + std::to_string(lo) + " to " + std::to_string(hi); return false; }
    out = float(v); applied = true; return true;
  };
  if (!positive("sheet_thickness_mm", sheet_thickness, 0.1f, 100.0f)) return false;
  if (!positive("laser_watts", laser_watts, 0.01f, 200.0f)) return false;
  if (!positive("kerf_mm", kerf_mm, 0.01f, 2.0f)) return false;
  if (!positive("joules_per_mm3", joules_per_mm3, 0.001f, 100.0f)) return false;
  if (!positive("tool_diameter_mm", diameter_mm, 0.5f, 10.0f)) return false;
  if (!positive("tool_length_mm", length_mm, 1.0f, 100.0f)) return false;
  if (body.get_double("spin_rate_rpm_s", v)) {
    if (v < 0) { error = "'spin_rate_rpm_s' must be 0 (instant) or more"; return false; }
    spin_rate_rpm_s = float(v); applied = true;
  }
  if (body.get_double("dwell_threshold_ms", v)) {
    if (!(v > 0)) { error = "'dwell_threshold_ms' must be greater than 0"; return false; }
    dwell_threshold_ms = float(v); applied = true;
  }
  if (!applied) error = "expected 'reset', 'sheet', 'laser_fan', 'offset_x/y/z', 'sheet_thickness_mm', 'laser_watts', 'kerf_mm', 'joules_per_mm3', 'spin_rate_rpm_s', 'tool_diameter_mm', 'tool_length_mm' or 'dwell_threshold_ms'";
  return applied;
}
