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

void Send(LibXR::WritePort& port, const uint8_t* data, size_t size)
{
  LibXR::WritePort::Stream s(port);
  assert(s.Write(LibXR::ConstRawData{data, size}) == LibXR::ErrorCode::OK);
  assert(s.Commit() == LibXR::ErrorCode::OK);
}

std::vector<uint8_t> Frame(uint8_t id, const std::vector<uint8_t>& payload)
{
  std::vector<uint8_t> f = {0xAA, 0x05, id, static_cast<uint8_t>(payload.size())};
  f.insert(f.end(), payload.begin(), payload.end());
  uint8_t s1 = 0, s2 = 0;
  for (uint8_t b : f)
  {
    s1 = static_cast<uint8_t>(s1 + b);
    s2 = static_cast<uint8_t>(s2 + s1);
  }
  f.push_back(s1);
  f.push_back(s2);
  return f;
}

template <typename Pred>
ANOFlow::Data WaitFor(LibXR::Topic::ASyncSubscriber<ANOFlow::Data>& sub, Pred pred)
{
  for (int i = 0; i < 100; ++i)
  {
    if (sub.Available())
    {
      const auto d = sub.GetData();
      sub.StartWaiting();
      if (pred(d))
      {
        return d;
      }
    }
    LibXR::Thread::Sleep(2);
  }
  assert(false && "timeout waiting for ANOFlow sample");
  return {};
}
}  // namespace

int main()
{
  LibXR::PlatformInit();
  LibXR::Pipe rx(256), tx(64);
  LoopbackUART uart(&rx.GetReadPort(), &tx.GetWritePort());
  LibXR::RamFS ramfs("anoflow_test");
  ANOFlow flow(uart, ramfs, "ano_flow_data", 65536U);
  LibXR::Topic::ASyncSubscriber<ANOFlow::Data> sub("ano_flow_data");
  sub.StartWaiting();

  // Boot-time <500 ms must stay offline before any valid frame.
  LibXR::Thread::Sleep(30);
  if (sub.Available())
  {
    const auto d = sub.GetData();
    sub.StartWaiting();
    assert(!d.link_alive && !d.flow_valid && !d.alt_valid && !d.work_alive);
  }

  // Non-flow/non-alt frame (0x01) lights link_alive only.
  const auto imu = Frame(0x01, std::vector<uint8_t>(12, 0));
  Send(rx.GetWritePort(), imu.data(), imu.size());
  const auto d1 = WaitFor(sub, [](const auto& d) { return d.link_alive; });
  assert(!d1.flow_valid && !d1.alt_valid && !d1.work_alive);

  // Mode-1 flow + altitude frames decode and bring work_alive up.
  const auto fl = Frame(0x51, {1, 1, 100, 0, 0xCE, 0xFF, 80});
  Send(rx.GetWritePort(), fl.data(), fl.size());
  const auto d2 = WaitFor(sub, [](const auto& d) { return d.flow_update_count == 1U; });
  assert(d2.vel_x_cmps == 100 && d2.vel_y_cmps == -50 && d2.quality == 80);
  assert(d2.link_alive && d2.flow_valid && !d2.alt_valid && !d2.work_alive);

  const auto alt = Frame(0x34, {0, 0, 0, 123, 0, 0, 0});
  Send(rx.GetWritePort(), alt.data(), alt.size());
  const auto d3 = WaitFor(sub, [](const auto& d) { return d.work_alive; });
  assert(d3.alt_update_count == 1U && d3.alt_cm == 123U);

  // Truncated valid-checksum frames must not decode stale buffer bytes or bump counts.
  const auto sf = Frame(0x51, {2, 0}), sa = Frame(0x34, {1, 2});
  Send(rx.GetWritePort(), sf.data(), sf.size());
  Send(rx.GetWritePort(), sa.data(), sa.size());
  LibXR::Thread::Sleep(20);
  if (sub.Available())
  {
    const auto d = sub.GetData();
    sub.StartWaiting();
    assert(d.flow_update_count == 1U && d.alt_update_count == 1U);
  }

  // Continuous noise must still expire health flags after 500 ms.
  const uint8_t noise[8] = {0x55, 0x66, 0x77, 0x88, 0x11, 0x22, 0x33, 0x44};
  bool expired = false;
  for (int i = 0; i < 40 && !expired; ++i)
  {
    Send(rx.GetWritePort(), noise, sizeof(noise));
    LibXR::Thread::Sleep(20);
    if (sub.Available())
    {
      const auto d = sub.GetData();
      sub.StartWaiting();
      expired = (!d.link_alive && !d.flow_valid && !d.alt_valid && !d.work_alive);
    }
  }
  assert(expired);
  std::fflush(nullptr);
  std::_Exit(0);
}
