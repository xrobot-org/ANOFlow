#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "ANOFlow.hpp"
#include "libxr_pipe.hpp"
#include "libxr_system.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "thread.hpp"
#include "uart.hpp"

namespace
{
class LoopbackUART : public LibXR::UART
{
 public:
  LoopbackUART(LibXR::ReadPort* rx, LibXR::WritePort* tx) : LibXR::UART(rx, tx) {}

  LibXR::ErrorCode SetConfig(Configuration, bool) override
  {
    return LibXR::ErrorCode::OK;
  }
};

void WriteBytes(LibXR::WritePort& port, const uint8_t* data, size_t size)
{
  LibXR::WritePort::Stream stream(port);
  assert(stream.Write(LibXR::ConstRawData{data, size}) == LibXR::ErrorCode::OK);
  assert(stream.Commit() == LibXR::ErrorCode::OK);
}

std::vector<uint8_t> BuildFrame(uint8_t id, const std::vector<uint8_t>& payload)
{
  std::vector<uint8_t> frame;
  frame.push_back(0xAA);
  frame.push_back(0x05);
  frame.push_back(id);
  frame.push_back(static_cast<uint8_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());
  uint8_t s1 = 0;
  uint8_t s2 = 0;
  for (uint8_t b : frame)
  {
    s1 = static_cast<uint8_t>(s1 + b);
    s2 = static_cast<uint8_t>(s2 + s1);
  }
  frame.push_back(s1);
  frame.push_back(s2);
  return frame;
}
}  // namespace

int main()
{
  LibXR::PlatformInit();

  LibXR::Pipe rx_pipe(256);
  LibXR::Pipe tx_pipe(64);
  LoopbackUART uart(&rx_pipe.GetReadPort(), &tx_pipe.GetWritePort());
  LibXR::RamFS ramfs("anoflow_test");

  ANOFlow flow(uart, ramfs, "ano_flow_data", 65536U);
  LibXR::Topic::ASyncSubscriber<ANOFlow::Data> sub("ano_flow_data");
  sub.StartWaiting();

  // Before any frame arrives, boot-time health must not report alive.
  LibXR::Thread::Sleep(30);
  if (sub.Available())
  {
    const auto d = sub.GetData();
    sub.StartWaiting();
    assert(!d.link_alive && !d.flow_valid && !d.alt_valid && !d.work_alive);
  }

  // A non-flow/non-alt frame (IMU 0x01) must set link_alive only, never
  // flow_valid/alt_valid/work_alive within the first 500 ms after boot.
  const auto imu_frame = BuildFrame(0x01, std::vector<uint8_t>(12, 0));
  WriteBytes(rx_pipe.GetWritePort(), imu_frame.data(), imu_frame.size());
  bool got_link_only = false;
  for (int i = 0; i < 100; ++i)
  {
    if (sub.Available())
    {
      const auto d = sub.GetData();
      sub.StartWaiting();
      assert(d.link_alive);
      assert(!d.flow_valid && !d.alt_valid && !d.work_alive);
      got_link_only = true;
      break;
    }
    LibXR::Thread::Sleep(2);
  }
  assert(got_link_only);

  // Mode 1 optical-flow frame: vel_x=100, vel_y=-50, quality=80.
  const auto flow_frame = BuildFrame(0x51, {1, 1, 100, 0, 0xCE, 0xFF, 80});
  // Altitude frame: alt_cm=123.
  const auto alt_frame = BuildFrame(0x34, {0, 0, 0, 123, 0, 0, 0});

  WriteBytes(rx_pipe.GetWritePort(), flow_frame.data(), flow_frame.size());
  bool got_flow = false;
  for (int i = 0; i < 100; ++i)
  {
    if (sub.Available())
    {
      const auto d = sub.GetData();
      sub.StartWaiting();
      if (d.flow_update_count >= 1U)
      {
        assert(d.vel_x_cmps == 100);
        assert(d.vel_y_cmps == -50);
        assert(d.quality == 80);
        assert(d.link_alive && d.flow_valid && !d.alt_valid && !d.work_alive);
        got_flow = true;
        break;
      }
    }
    LibXR::Thread::Sleep(2);
  }
  assert(got_flow);

  WriteBytes(rx_pipe.GetWritePort(), alt_frame.data(), alt_frame.size());
  bool got_alive = false;
  for (int i = 0; i < 100; ++i)
  {
    if (sub.Available())
    {
      const auto d = sub.GetData();
      sub.StartWaiting();
      if (d.alt_update_count >= 1U && d.link_alive && d.flow_valid && d.alt_valid &&
          d.work_alive)
      {
        assert(d.alt_cm == 123U);
        got_alive = true;
        break;
      }
    }
    LibXR::Thread::Sleep(2);
  }
  assert(got_alive);

  // Short frames with valid checksums must be ignored without reading stale buffer tail
  // bytes or bumping flow/altitude update counters.
  const auto short_flow = BuildFrame(0x51, {2, 0});
  const auto short_alt = BuildFrame(0x34, {1, 2});
  WriteBytes(rx_pipe.GetWritePort(), short_flow.data(), short_flow.size());
  WriteBytes(rx_pipe.GetWritePort(), short_alt.data(), short_alt.size());
  LibXR::Thread::Sleep(20);
  if (sub.Available())
  {
    const auto d = sub.GetData();
    sub.StartWaiting();
    assert(d.flow_update_count == 1U);
    assert(d.alt_update_count == 1U);
  }

  // Continuous invalid bytes must still let the 500 ms health timeout expire.
  const uint8_t noise[8] = {0x55, 0x66, 0x77, 0x88, 0x11, 0x22, 0x33, 0x44};
  bool got_expired = false;
  for (int i = 0; i < 40; ++i)
  {
    WriteBytes(rx_pipe.GetWritePort(), noise, sizeof(noise));
    LibXR::Thread::Sleep(20);
    if (sub.Available())
    {
      const auto d = sub.GetData();
      sub.StartWaiting();
      if (!d.link_alive && !d.flow_valid && !d.alt_valid && !d.work_alive)
      {
        got_expired = true;
        break;
      }
    }
  }
  assert(got_expired);

  std::fflush(nullptr);
  std::_Exit(0);
}
