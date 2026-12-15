#ifndef FUSION_ENGINE_DRIVER__UTILS__CHRONY_SHM_HPP_
#define FUSION_ENGINE_DRIVER__UTILS__CHRONY_SHM_HPP_

#include <sys/ipc.h>
#include <sys/shm.h>

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <string>

namespace art
{

/// Feeds time samples to chronyd's SHM refclock (`refclock SHM <unit>:perm=0666`), the ntpd
/// shared-memory protocol, so chronyd disciplines the system clock to them. chronyd creates the
/// segment, so it must be running before this attaches. A Unix-socket (SOCK) refclock would be
/// root-only: chronyd creates that socket as root under the service's umask.
class ChronyShm
{
public:
  /// The segment layout of chronyd's refclock_shm.c (ntpd driver 28).
  struct ShmTime
  {
    int mode;
    volatile int count;
    time_t clockTimeStampSec;
    int clockTimeStampUSec;
    time_t receiveTimeStampSec;
    int receiveTimeStampUSec;
    int leap;
    int precision;
    int nsamples;
    volatile int valid;
    int clockTimeStampNSec;
    int receiveTimeStampNSec;
    int dummy[8];
  };

  static constexpr key_t kKeyBase = 0x4e545030;  // "NTP0"

  explicit ChronyShm(int unit)
  {
    const int id = shmget(kKeyBase + unit, sizeof(ShmTime), 0);
    if (id == -1) {
      throw std::runtime_error(
        "no chronyd SHM segment for unit " + std::to_string(unit) + " (" +
        std::strerror(errno) + "); is chronyd running with `refclock SHM " +
        std::to_string(unit) + ":perm=0666`?");
    }
    void * addr = shmat(id, nullptr, 0);
    if (addr == reinterpret_cast<void *>(-1)) {
      throw std::runtime_error(
        "cannot attach chronyd SHM unit " + std::to_string(unit) + ": " + std::strerror(errno));
    }
    shm_ = static_cast<ShmTime *>(addr);
  }

  ~ChronyShm() {shmdt(shm_);}

  ChronyShm(const ChronyShm &) = delete;
  ChronyShm & operator=(const ChronyShm &) = delete;

  /// One sample: `system_ns` is an instant on the system clock, `true_ns` the same instant in
  /// true (UTC) time, both in ns since the Unix epoch.
  void write(int64_t system_ns, int64_t true_ns)
  {
    constexpr int64_t kNsPerSec = 1000000000;

    // Mode 1: chronyd drops the sample if `count` changes while it copies the segment.
    shm_->mode = 1;
    shm_->valid = 0;
    shm_->count++;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    shm_->clockTimeStampSec = static_cast<time_t>(true_ns / kNsPerSec);
    shm_->clockTimeStampNSec = static_cast<int>(true_ns % kNsPerSec);
    shm_->clockTimeStampUSec = shm_->clockTimeStampNSec / 1000;
    shm_->receiveTimeStampSec = static_cast<time_t>(system_ns / kNsPerSec);
    shm_->receiveTimeStampNSec = static_cast<int>(system_ns % kNsPerSec);
    shm_->receiveTimeStampUSec = shm_->receiveTimeStampNSec / 1000;
    shm_->leap = 0;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    shm_->count++;
    shm_->valid = 1;
  }

private:
  ShmTime * shm_;
};

}  // namespace art

#endif  // FUSION_ENGINE_DRIVER__UTILS__CHRONY_SHM_HPP_
