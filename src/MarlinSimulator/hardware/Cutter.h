#pragma once

//
// A laser or spindle (Marlin's LASER_FEATURE / SPINDLE_FEATURE "cutter"), as seen on its pins.
//
// The cutter is driven by up to three pins: an enable pin (SPINDLE_LASER_ENA_PIN, active at
// SPINDLE_LASER_ACTIVE_STATE), a PWM power pin (SPINDLE_LASER_PWM_PIN, inverted by
// SPINDLE_LASER_PWM_INVERT) and a spindle direction pin (SPINDLE_DIR_PIN). Their levels give the
// power the tool really puts out, which is the ground truth for checking Marlin's cutter code:
// standard M3/M4/M5, inline (M3 I / M4 I) power from the planner, LASER_POWER_SYNC, trapezoid power
// and the safety timeout all end up on these pins.
//
// The output is followed against the tool position from the kinematic update, so the simulator can
// say WHERE the laser burned, at what power, and for how long it fired without moving (a dwell burn,
// the mark left by power that comes on before the move starts or stays on after it ends). A spindle
// has a simple run-up model (a fixed rate in RPM/s), so moving while it is still coming up to speed is
// measured too. Auxiliary outputs (air assist, air evacuation, coolant mist and flood) are reported
// as on/off.
//
// Times are Marlin's clock (Kernel::TimeControl), positions are Marlin's frame in mm.
//

#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "Gpio.h"
#include "../virtual_printer.h"

class Cutter : public VirtualPrinter::Component {
public:
  enum Kind { LASER, SPINDLE };

  struct Pins {
    pin_type ena = -1;          // -1 = no enable pin
    bool ena_active = false;    // Level that turns the tool on
    pin_type pwm = -1;          // -1 = on/off only
    bool pwm_invert = false;    // PWM duty goes down as power goes up
    pin_type dir = -1;          // -1 = no direction pin
    bool dir_reverse = false;   // Level that means reverse (counter-clockwise, M4)
  };

  // A digital output that goes with the cutter (air assist, coolant...)
  struct Aux { std::string name; pin_type pin; bool active; };

  // max_power / power_floor / unit: the configured range (SPEED_POWER_MAX, the floor of SpindleLaser::power_floor).
  // power_unit: CUTTER_POWER_UNIT, the unit of M3/M4/G1 S values (PWM255, PERCENT or RPM).
  Cutter(Kind kind, const Pins& pins, std::vector<Aux> aux, float max_power, float power_floor, const char* unit, const char* power_unit);

  // A laser on a fan header (LASER_SYNCHRONOUS_M106_M107): the PWM pin of every fan, and the one the laser
  // is plugged into. Marlin syncs all fans, and the host picks the laser's fan with M106 P<n> (P0 by default).
  void set_fan_pins(const std::vector<pin_type>& fans, const size_t laser_fan);
  ~Cutter() override;

  // From the kinematic update: the tool position (Marlin frame, mm)
  static void observe(const glm::vec3& position);

  // For the viewport: is there a cutter, what kind, is it cutting now and how hard (0..1)
  static bool present();
  static bool is_laser();
  static bool cutting(float& power);
  static float level();          // 0..1: the laser's output, or the speed the spindle has reached

  // The work: a sheet of material (4mm MDF by default) lying on the bed
  static bool sheet(float& thickness);   // Is there a sheet, and how thick (mm)
  static float work_surface();           // Z (mm) of the top of the work (the bed if there is no sheet)

  // How deep the cut is (mm into the work) with the tool at this tip position:
  //  laser:   from the energy put into each mm of path (laser watts x output / speed), so slow or strong passes burn deeper
  //  spindle: how far the turning tool tip is below the work surface
  static float cut_depth(const glm::vec3& tip);

  // Spindle tool, until Marlin knows its tools: set in the sim (UI / agent)
  static float tool_diameter();
  static float tool_length();

  // Laser: where the laser point is relative to the nozzle (Marlin XYZ mm, like HOTEND_OFFSET). Marlin knows
  // nothing of it: a laser beside the nozzle is set up with G92 in the job's start G-code. Default 0,0,0
  // (a laser module that takes the hotend's place). Applied to the drawing and the ground truth.
  static glm::vec3 offset();
  void set_offset(const glm::vec3& o);

  // Laser: the next dwell burn (firing in one spot) after 'seen', with how deep it burned. False when there's none.
  static bool next_dwell(uint64_t& seen, glm::vec3& at, float& depth);

  void ui_widget() override;
  void serialize(agent::JsonWriter& writer) const override;
  bool apply(const agent::JsonValue& body, std::string& error) override;

private:
  struct Event {
    uint64_t seq;
    double t_ms;          // Marlin clock
    float output;         // 0..1
    bool enabled;         // The enable pin is at its active level (or there is no enable pin)
    bool reverse;
    float rpm;            // Spindle: the speed it has reached
    glm::vec3 position;
    std::string what;     // What changed
  };

  struct Segment {        // A stretch cut at one power
    uint64_t seq;
    glm::vec3 start, end;
    double length_mm, t_start_ms, t_end_ms;
    float output;
  };

  struct Dwell {          // Laser: firing without moving, longer than dwell_threshold_ms
    uint64_t seq;
    glm::vec3 position;
    double t_ms, duration_ms;
    float output;
  };

  static Cutter* instance;

  void pin_changed(GpioEvent& ev);
  void select_fan(int fan);
  void read_pins(float& output, bool& enabled, bool& reverse, float& duty) const;
  void advance(double now_ms, const glm::vec3& pos, bool moved);
  void sample(const std::string& what);
  void end_segment(double now_ms);
  void flush_dwell(double gap_ms);
  float unit_power() const;
  float target_rpm() const;
  void reset_stats();
  static double now_ms();

  const Kind kind;
  Pins pins;
  std::vector<pin_type> fan_pins;   // Fan laser: every fan's PWM pin
  int laser_fan = -1;               // ...and the fan the laser is on (-1: not a fan laser)
  const std::vector<Aux> aux;
  const float max_power, power_floor;
  const std::string unit, power_unit;

  mutable std::mutex mutex;

  // Present state
  float output = 0, duty = 0;
  bool enabled = false, reverse = false;
  std::vector<bool> aux_on;
  float rpm = 0;                      // Spindle speed reached
  glm::vec3 position {};
  bool have_position = false;
  double last_ms = 0;
  double speed_mm_s = 0;
  glm::vec3 speed_from {};
  double speed_from_ms = 0;

  // Settings (UI / agent)
  float spin_rate_rpm_s = 10000;     // Spindle run-up / run-down rate. 0 = instant.
  bool sheet_present = true;         // A sheet of material on the bed
  float sheet_thickness = 4.0f;      // ...this thick (mm)
  float laser_watts = 5.0f;          // Laser optical power at full output
  float joules_per_mm3 = 7.0f;       // Material: energy to burn away 1 mm^3. MDF: 5W cuts 4mm at about 1.2 mm/s in one pass.
  float kerf_mm = 0.2f;              // Laser: the width it burns
  float diameter_mm = 3.175f;        // Spindle tool (1/8" end mill)
  float length_mm = 20.0f;           // ...sticking out of the collet
  glm::vec3 laser_offset {};         // Laser point relative to the nozzle
  float dwell_threshold_ms = 20;     // Firing in place longer than this is a dwell burn
  float at_speed_fraction = 0.95f;   // Spindle: "at speed" when within this fraction of the target

  // Ground truth
  double on_ms = 0;                  // Time the output was above 0
  double on_still_ms = 0;            // ...of which not moving
  double cut_mm = 0;                 // Distance moved with the output above 0
  double energy = 0;                 // Sum of output x ms (full power for 1 ms = 1)
  double below_speed_mm = 0;         // Spindle: distance moved while short of the target speed
  double win_joules = 0, win_mm = 0, win_start_ms = 0;  // Laser: energy and path over the present ~10ms window
  float line_j_mm = 0;               // Laser: energy per mm of path, from the last full window
  uint64_t event_seq = 0, segment_seq = 0, dwell_seq = 0;
  std::deque<Event> events;          // Last 500
  std::deque<Segment> segments;      // Last 2000
  std::deque<Dwell> dwells;          // Last 200
  bool in_segment = false;
  Segment current {};
  double last_move_ms = 0;           // The last step that moved the tool
  double pending_on_ms = 0;          // Firing time since then
  float pending_output = 0;          // ...at up to this output
  glm::vec3 still_at {};             // ...from here
};
