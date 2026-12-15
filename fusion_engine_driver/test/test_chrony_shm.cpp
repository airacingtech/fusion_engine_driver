#include <sys/ipc.h>
#include <sys/shm.h>
#include <unistd.h>

#include <cstdint>
#include <stdexcept>

#include <gtest/gtest.h>

#include "chrony_shm.hpp"

namespace
{
// Far above the units chronyd configs use, and per process so parallel runs don't collide.
int test_unit() {return 0x10000 + getpid() % 0x10000;}

// Stands in for chronyd: owns the segment for the test's lifetime.
class Segment
{
public:
  explicit Segment(int unit)
  {
    id_ = shmget(art::ChronyShm::kKeyBase + unit, sizeof(art::ChronyShm::ShmTime),
        IPC_CREAT | IPC_EXCL | 0600);
    if (id_ == -1) {throw std::runtime_error("test segment exists or cannot be created");}
    shm_ = static_cast<art::ChronyShm::ShmTime *>(shmat(id_, nullptr, 0));
  }
  ~Segment()
  {
    shmdt(shm_);
    shmctl(id_, IPC_RMID, nullptr);
  }
  const art::ChronyShm::ShmTime & read() const {return *shm_;}

private:
  int id_;
  art::ChronyShm::ShmTime * shm_;
};
}  // namespace

TEST(ChronyShm, WritesASampleChronydAccepts)
{
  const Segment segment(test_unit());
  art::ChronyShm chrony(test_unit());

  const int64_t system_ns = 1797320633123456789;
  const int64_t true_ns = system_ns + 12345678;
  chrony.write(system_ns, true_ns);

  const auto & s = segment.read();
  EXPECT_EQ(s.mode, 1);
  EXPECT_EQ(s.valid, 1);
  EXPECT_EQ(s.count, 2);
  EXPECT_EQ(s.leap, 0);
  EXPECT_EQ(s.receiveTimeStampSec, 1797320633);
  EXPECT_EQ(s.receiveTimeStampNSec, 123456789);
  EXPECT_EQ(s.clockTimeStampSec, 1797320633);
  EXPECT_EQ(s.clockTimeStampNSec, 135802467);
  // chronyd reads the ns fields only when they agree with the us fields.
  EXPECT_EQ(s.receiveTimeStampUSec, s.receiveTimeStampNSec / 1000);
  EXPECT_EQ(s.clockTimeStampUSec, s.clockTimeStampNSec / 1000);
}

TEST(ChronyShm, EachWriteAdvancesTheCountByTwo)
{
  const Segment segment(test_unit());
  art::ChronyShm chrony(test_unit());

  chrony.write(1000000000, 1000000000);
  chrony.write(2000000000, 2000000000);

  EXPECT_EQ(segment.read().count, 4);
  EXPECT_EQ(segment.read().receiveTimeStampSec, 2);
}

TEST(ChronyShm, ThrowsWhenChronydHasNoSegment)
{
  EXPECT_THROW(art::ChronyShm chrony(test_unit()), std::runtime_error);
}
