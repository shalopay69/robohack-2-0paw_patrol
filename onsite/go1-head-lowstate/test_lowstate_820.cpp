#include "go1_driver/protocol.hpp"

#include <array>
#include <cstring>
#include <iostream>
#include <limits>

int main()
{
  std::array<uint8_t, 820> frame{};
  frame[0] = frame[807] = 0xFE;
  frame[1] = frame[808] = 0xEF;
  frame[2] = 0xFF;
  const float orientation_w = 1.0f;
  const float joint_angle = 0.1f;
  const uint32_t tick = 3158978u;
  std::memcpy(frame.data() + 22, &orientation_w, sizeof(orientation_w));
  std::memcpy(frame.data() + 76, &joint_angle, sizeof(joint_angle));
  std::memcpy(frame.data() + 755, &tick, sizeof(tick));
  const uint32_t valid_crc = go1::crc32_words(frame.data(), 800);
  std::memcpy(frame.data() + 803, &valid_crc, sizeof(valid_crc));
  const auto decoded = go1::decode_low_state(frame.data(), frame.size());
  if (!decoded || decoded->tick != tick ||
    go1::check_state_crc(frame.data(), frame.size()) != go1::CrcCheck::Plain)
  {
    std::cerr << "820-byte LowState did not pass CRC validation\n";
    return 1;
  }
  const auto legacy = go1::decode_low_state(frame.data(), go1::kLowStateSize);
  if (!legacy || legacy->tick != decoded->tick ||
    decoded->motor[0].q != legacy->motor[0].q ||
    decoded->imu.quaternion != legacy->imu.quaternion)
  {
    std::cerr << "807-byte payload fields changed\n";
    return 1;
  }
  for (const auto offset : {76, 803, 807, 819}) {
    auto corrupt = frame;
    corrupt[offset] ^= 0x01;
    if (go1::decode_low_state(corrupt.data(), corrupt.size())) {
      std::cerr << "corrupt frame was accepted at byte " << offset << "\n";
      return 1;
    }
  }
  auto nonfinite = frame;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(nonfinite.data() + 76, &nan, sizeof(nan));
  const uint32_t crc = go1::crc32_words(nonfinite.data(), 800);
  std::memcpy(nonfinite.data() + 803, &crc, sizeof(crc));
  if (go1::decode_low_state(nonfinite.data(), nonfinite.size())) {
    std::cerr << "nonfinite joint state was accepted\n";
    return 1;
  }
  std::cout << "820-byte frame, legacy layout, corruption and nonfinite cases passed\n";
}
