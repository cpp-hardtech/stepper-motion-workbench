#include <charconv>
#include <climits>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>

#include "FasTimed.h"
#include "naxis_sim_port.h"

namespace {
constexpr uint16_t min_period_ticks = 80;
constexpr uint32_t acceleration = 100000000;

bool read_line(std::istream& input, std::string& line) {
  if (!std::getline(input, line)) {
    return false;
  }
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  return true;
}

bool parse_row(const std::string& line, int (&fields)[3]) {
  const char* next = line.data();
  const char* end = next + line.size();
  for (int i = 0; i < 3; ++i) {
    const auto result = std::from_chars(next, end, fields[i]);
    if (result.ec != std::errc{}) {
      return false;
    }
    next = result.ptr;
    if (i != 2) {
      if (next == end || *next != ',') {
        return false;
      }
      ++next;
    }
  }
  return next == end;
}

int row_error(size_t line, const char* message) {
  std::cerr << "line " << line << ": " << message << '\n';
  return 1;
}

int check_recipe(std::istream& input) {
  std::string line;
  if (!read_line(input, line)) {
    return row_error(1, "expected header x_delta,y_delta,ticks");
  }
  constexpr std::string_view utf8_bom = "\xef\xbb\xbf";
  if (line.compare(0, utf8_bom.size(), utf8_bom) == 0) {
    line.erase(0, utf8_bom.size());
  }
  if (line != "x_delta,y_delta,ticks") {
    return row_error(1, "expected header x_delta,y_delta,ticks");
  }

  SimPort x(min_period_ticks);
  SimPort y(min_period_ticks);
  x.setAcceleration(acceleration);
  y.setAcceleration(acceleration);
  TestStepperMotionEngine engine;
  FasTimed<2, 1, SimPort, TestStepperMotionEngine> plan(engine);
  if (!plan.addAxis(0, &x) || !plan.addAxis(1, &y)) {
    std::cerr << "Could not initialize simulated axes\n";
    return 1;
  }
  plan.syncFromSteppers();

  size_t segments = 0;
  while (read_line(input, line)) {
    const size_t line_number = segments + 2;
    int fields[3];
    if (!parse_row(line, fields)) {
      return row_error(line_number, "expected x_delta,y_delta,ticks integers");
    }
    if (fields[0] < -128 || fields[0] > 128 || fields[1] < -128 ||
        fields[1] > 128 || fields[2] < MIN_CMD_TICKS || fields[2] > UINT16_MAX) {
      return row_error(line_number, "step delta or tick count out of range");
    }
    // Each segment can advance each simulator's signed queue index twice.
    if (segments == INT_MAX / 2) {
      return row_error(line_number, "too many segments for the simulated queue");
    }
    const int64_t x_target = static_cast<int64_t>(x.position()) + fields[0];
    const int64_t y_target = static_cast<int64_t>(y.position()) + fields[1];
    if (x_target < INT32_MIN || x_target > INT32_MAX || y_target < INT32_MIN ||
        y_target > INT32_MAX) {
      return row_error(line_number, "cumulative position out of range");
    }

    const int16_t delta[] = {static_cast<int16_t>(fields[0]),
                             static_cast<int16_t>(fields[1])};
    const auto ticks = static_cast<uint16_t>(fields[2]);
    const auto result = plan.addDeltaExact(delta, ticks);
    if (result != TimedAdd::Ok) {
      return row_error(line_number, result == TimedAdd::TimingNotAchievable
                                        ? "exact timing not achievable"
                                        : "planner rejected the segment");
    }
    if (plan.pump() != TimedStatus::Running) {
      return row_error(line_number, "could not start simulated commands");
    }
    const auto x_ticks = x.drain();
    const auto y_ticks = y.drain();
    if (x_ticks != ticks || y_ticks != ticks || x.position() != x_target ||
        y.position() != y_target || plan.pump() != TimedStatus::Idle) {
      return row_error(line_number, "simulated displacement or timing mismatch");
    }
    ++segments;
  }
  if (!input.eof() || input.bad()) {
    std::cerr << "Could not read the complete CSV\n";
    return 1;
  }
  if (segments == 0) {
    std::cerr << "No timed segments in the CSV\n";
    return 1;
  }

  std::cout << "segments=" << segments << " ticks=" << plan.actualTicks64()
            << " x=" << x.position() << " y=" << y.position() << '\n';
  if (!std::cout.flush()) {
    std::cerr << "Could not write the simulation result\n";
    return 1;
  }
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " <recipe.csv>\n";
    return 1;
  }
  std::ifstream input(argv[1]);
  if (!input) {
    std::cerr << "Could not open " << argv[1] << '\n';
    return 1;
  }
  return check_recipe(input);
}
