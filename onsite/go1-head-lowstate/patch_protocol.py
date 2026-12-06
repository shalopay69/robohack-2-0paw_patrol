from pathlib import Path
import sys

path = Path(sys.argv[1])
source = path.read_text(encoding="utf-8")

def update(old, new):
    global source
    if source.count(old) != 1:
        raise ValueError(f"Unexpected base driver around {old!r}")
    source = source.replace(old, new, 1)

update("#include <cmath>", "#include <algorithm>\n#include <cmath>")
update("constexpr std::size_t kStateMotorSize = 32;", """constexpr std::size_t kStateMotorSize = 32;
constexpr std::array<uint8_t, 13> kLowStateTrailer{0xFE, 0xEF};
constexpr auto kWrappedLowStateSize = kLowStateSize + kLowStateTrailer.size();

bool has_low_state_trailer(const uint8_t * data, std::size_t len)
{
  return len == kWrappedLowStateSize && data[0] == 0xFE &&
         data[1] == 0xEF && data[2] == 0xFF &&
         std::memcmp(data + kLowStateSize, kLowStateTrailer.data(), kLowStateTrailer.size()) == 0;
}""")
update("""std::optional<LowState> decode_low_state(const uint8_t * p, std::size_t len)
{
  if (len != kLowStateSize""","""std::optional<LowState> decode_low_state(const uint8_t * p, std::size_t len)
{
  if (len == kWrappedLowStateSize) {
    if (!has_low_state_trailer(p, len) || check_state_crc(p, kLowStateSize) != CrcCheck::Plain) {
      return std::nullopt;
    }
    len = kLowStateSize;
  }
  if (len != kLowStateSize""")
update("""  LowState s;
  read_header(p, s);
  for""","""  LowState s;
  read_header(p, s);
  const auto finite = [](const auto & values) {
    return std::all_of(values.begin(), values.end(), [](float value) {return std::isfinite(value);});
  };
  if (!finite(s.imu.quaternion) || !finite(s.imu.gyroscope) ||
    !finite(s.imu.accelerometer) || !finite(s.imu.rpy))
  {
    return std::nullopt;
  }
  for""")
update("""    s.motor[i].dq = get<float>(m, 5);
    s.motor[i].ddq = static_cast<float>""","""    s.motor[i].dq = get<float>(m, 5);
    if (!std::isfinite(s.motor[i].q) || !std::isfinite(s.motor[i].dq)) {
      return std::nullopt;
    }
    s.motor[i].ddq = static_cast<float>""")
update("""CrcCheck check_state_crc(const uint8_t * data, std::size_t len)
{
  if (len < 8)""","""CrcCheck check_state_crc(const uint8_t * data, std::size_t len)
{
  if (len == kWrappedLowStateSize) {
    if (!has_low_state_trailer(data, len)) {
      return CrcCheck::Mismatch;
    }
    len = kLowStateSize;
  }
  if (len < 8)""")
path.write_text(source, encoding="utf-8")
