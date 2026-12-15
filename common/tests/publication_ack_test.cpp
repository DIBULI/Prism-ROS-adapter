#ifdef NDEBUG
#undef NDEBUG
#endif
#include "prism_ros_adapter/publication_ack.hpp"
#include <cassert>
#include <iostream>

struct LegacyPublisher {};
struct AckPublisher { bool wait_for_all_acked(std::chrono::milliseconds) const; };
static_assert(!prism_ros_adapter::HasPublicationAckWait<LegacyPublisher>::value);
static_assert(prism_ros_adapter::HasPublicationAckWait<AckPublisher>::value);

int main() {
  using prism_ros_adapter::PublicationAckWindow;
  using Result = prism_ros_adapter::PublicationAckResult;
  using namespace std::chrono_literals;
  const PublicationAckWindow::Clock::time_point start{};
  bool invalid=false;
  try { PublicationAckWindow zero(0); } catch(const std::invalid_argument&) {invalid=true;}
  assert(invalid);
  unsigned calls=0;
  auto ack=[&](auto timeout){assert(timeout==std::chrono::milliseconds(100));++calls;return true;};
  PublicationAckWindow imu(64);
  for(unsigned n=1;n<=192;++n){assert(imu.published(true,1,ack) ==
      (n%64 ? Result::WindowPending : Result::Confirmed));assert(calls==n/64);}
  PublicationAckWindow camera(1);
  for(unsigned n=0;n<10;++n)assert(camera.published(true,1,ack)==Result::Confirmed);
  assert(calls==13);
  auto before=calls;
  for(unsigned n=0;n<200;++n){assert(camera.published(false,1,ack)==Result::NotRequired);
    assert(imu.published(true,0,ack)==Result::NotRequired);}
  assert(calls==before); // Best-effort/no-subscriber never waits.
  for(unsigned n=0;n<63;++n)assert(imu.published(true,1,ack)==Result::WindowPending);
  auto timeout=[&](auto ms){assert(ms==std::chrono::milliseconds(100));++calls;return false;};
  assert(imu.published(true,1,timeout,start)==Result::TimedOut);
  assert(imu.unconfirmed());
  assert(imu.published(true,1,timeout,start+1ms)==Result::Deferred);
  assert(imu.unconfirmed()); // A skipped check is neither success nor recovery.
  assert(imu.published(true,1,ack,start+1s)==Result::Confirmed);
  assert(!imu.unconfirmed());
  before=calls;
  for(unsigned n=0;n<63;++n)assert(imu.published(true,1,ack)==Result::WindowPending);
  assert(calls==before && imu.published(true,1,ack)==Result::Confirmed && calls==before+1);

  // A stale DDS reader with 50 batches/s must not impose 50 * 100 ms waits/s.
  // Model the middleware consuming its full allowance, with deterministic time.
  PublicationAckWindow batch;
  auto elapsed=start;
  auto blocked=0ms;
  unsigned failures=0, deferred=0;
  for(unsigned n=0;n<100;++n) {
    auto result=batch.published(true,1,[&](auto budget) {
      assert(budget==100ms); blocked+=budget; elapsed+=budget; return false;
    },elapsed);
    failures+=result==Result::TimedOut;
    deferred+=result==Result::Deferred;
    assert(batch.unconfirmed());
    elapsed+=20ms;
  }
  assert(failures==3 && deferred==97 && blocked==300ms);

  // FAST-LIVO exits but a recorder remains: never call this delivery confirmed
  // just because the count decreased. A fresh ACK must arrive for recovery.
  PublicationAckWindow paired;
  assert(paired.published(true,2,timeout,start)==Result::TimedOut);
  assert(paired.published(true,1,ack,start+100ms)==Result::Deferred);
  assert(paired.unconfirmed());
  assert(paired.published(true,1,ack,start+1s)==Result::Confirmed);
  assert(!paired.unconfirmed());
  // Last reader detached: inactive rather than a fabricated final ACK.
  assert(paired.published(true,1,timeout,start+2s)==Result::TimedOut);
  before=calls;
  assert(paired.published(true,0,ack,start+2100ms)==Result::NotRequired);
  assert(!paired.unconfirmed() && calls==before);
  assert(paired.published(true,1,ack,start+2200ms)==Result::Confirmed);
  assert(calls==before+1); // Reconnect is checked immediately.

  // Exceptions are bounded too, and other topic windows remain independent.
  bool threw=false;
  try { paired.published(true,1,[&](auto)->bool {throw std::runtime_error("middleware error");},start+3s); }
  catch(const std::runtime_error&) {threw=true;}
  assert(threw && paired.unconfirmed());
  before=calls;
  assert(paired.published(true,1,ack,start+3100ms)==Result::Deferred && calls==before);
  assert(camera.published(true,1,ack,start+3100ms)==Result::Confirmed);
  assert(paired.published(true,1,ack,start+4s)==Result::Confirmed && !paired.unconfirmed());
  assert(paired.published(true,1,timeout,start+5s)==Result::TimedOut);
  assert(paired.published(false,1,ack,start+5100ms)==Result::NotRequired && !paired.unconfirmed());
  std::cout<<"PASS ACK healthy windows, bounded failure waits, remaining recorder, detach/reconnect, exceptions and recovery\n";
}
