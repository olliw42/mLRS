// Fixed-channel bench: normal V1 frames at privacy level zero, no commands.
#include "../../mLRS/Common/frame_types.h"
#include "../../mLRS/modules/fastmavlink/c_library/lib/fastmavlink_crc.h"
#include <cstring>
static_assert(sizeof(tTxFrame) == 91 && sizeof(tRxFrame) == 91);
constexpr uint32_t bench_id = 0x5a31b847;
static uint16_t crc(const void *ptr, unsigned n) {
  return fmav_crc_calculate((uint8_t *)ptr, n);
}
extern "C" uint16_t sync16() { return crc(&bench_id, 4); }
extern "C" bool pack_serial(uint8_t *out, int index, bool down,
                            const uint8_t *payload, unsigned len) {
  if (len > (down ? FRAME_RX_PAYLOAD_LEN : FRAME_TX_PAYLOAD_LEN))
    return false;
  auto fill = [&](auto &f) {
    f.sync_word = sync16();
    f.status.seq_no = index & 7;
    f.status.ack = 1;
    f.status.frame_type = down ? FRAME_TYPE_RX : FRAME_TYPE_TX;
    f.status.payload_len = len;
    if (payload) {
      std::memcpy(f.payload, payload, len);
      return;
    }
    for (unsigned j = 0; j < sizeof f.payload; j++)
      f.payload[j] = (index * 37 + j * 17 + down) & 255;
  };
  if (down) {
    tRxFrame f{};
    fill(f);
    f.crc = crc(&f, 89);
    std::memcpy(out, &f, 91);
  } else {
    tTxFrame f{};
    fill(f);
    auto &r = f.rcV1;
    r.ch0 = 768 + (index % 512);
    r.ch1 = r.ch3 = r.ch4 = r.ch5 = r.ch6 = r.ch7 = 1024;
    r.ch2 = 172;
    r.ch8 = r.ch9 = r.ch10 = r.ch11 = 128;
    r.ch12 = r.ch13 = r.ch14 = r.ch15 = 1;
    r.crc1 = crc(&f, FRAME_TX_RX_HEADER_LEN + FRAME_TX_RC1_V1_LEN);
    f.crc = crc(&f, 89);
    std::memcpy(out, &f, 91);
  }
  return true;
}
extern "C" void build(uint8_t *out, int index, bool down) {
  pack_serial(out, index, down, nullptr,
              down ? FRAME_RX_PAYLOAD_LEN : FRAME_TX_PAYLOAD_LEN);
}
extern "C" bool valid_frame(const uint8_t *data, bool down) {
  if (down) {
    tRxFrame f;
    std::memcpy(&f, data, 91);
    return f.sync_word == sync16() && f.status.frame_type == FRAME_TYPE_RX &&
           f.status.payload_len <= FRAME_RX_PAYLOAD_LEN &&
           f.crc == crc(data, 89);
  }
  tTxFrame f;
  std::memcpy(&f, data, 91);
  return f.sync_word == sync16() && f.status.frame_type == FRAME_TYPE_TX &&
         !f.status.is_32channels &&
         f.status.payload_len <= FRAME_TX_PAYLOAD_LEN &&
         f.rcV1.crc1 == crc(data, 13) && f.crc == crc(data, 89);
}
