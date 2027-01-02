// map_shelf.hh: the ground map's cells from one process to others on the same computer, through POSIX shared memory. The
// header (system.drive GroundMapHeader) goes as a message and says by seq and t_ns which cells belong to it.
//
// Why not ara::rds: it needs the broker process, which does not run on the chair, and whose end would take the map with it.
// Here nobody stands between writer and reader, either may start, stop and come back at any time, and neither ever waits.
// Four places in turn; each has a counter that is odd while it is written. A reader copies, then looks whether the counter is
// still the same: a place written over meanwhile is refused, never half used. At 15 maps a second it has a fifth of a second.
#pragma once
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>

namespace ground {

constexpr const char* kShelf = "/chariot.ground_map";

namespace shelf {
constexpr uint32_t kMagic = 0x314D4743;                          // "CGM1"
constexpr uint32_t kPlaces = 4, kBytes = 3 * 160 * 160;
struct Place { std::atomic<uint32_t> turn; uint32_t seq; uint64_t t_ns; uint32_t bytes, spare; alignas(64) uint8_t cells[kBytes]; };
struct Shelf { std::atomic<uint32_t> magic; uint32_t size; alignas(64) Place place[kPlaces]; };
static_assert(std::atomic<uint32_t>::is_always_lock_free, "shared between processes");

class Mapping {
public:
    ~Mapping() { close(); }
    Mapping() = default;
    Mapping(const Mapping&) = delete;
    Mapping& operator=(const Mapping&) = delete;
protected:
    void close() { if (s_) { ::munmap(s_, sizeof(Shelf)); s_ = nullptr; } }
    bool map(int fd, bool write) {
        void* p = ::mmap(nullptr, sizeof(Shelf), write ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, 0);
        if (p == MAP_FAILED) return false;
        s_ = static_cast<Shelf*>(p); return true;
    }
    Shelf* s_ = nullptr;
};
}  // namespace shelf

// One writer. A second one at the same time is a fault of the composition and is refused (the lock ends with the process).
class MapWriter : public shelf::Mapping {
public:
    ~MapWriter() { if (fd_ >= 0) ::close(fd_); }
    bool open(const char* name = kShelf) {
        if (s_) return true;
        for (int i = 0; i < 2 && !s_; ++i) {
            fd_ = ::shm_open(name, O_RDWR | O_CREAT | O_CLOEXEC, 0640);
            if (fd_ < 0) return false;
            struct stat st{};
            if (::flock(fd_, LOCK_EX | LOCK_NB) != 0 ||      // not fcntl's lock: a reader in this process would end it
                 ::fstat(fd_, &st) != 0) return drop();
            if (st.st_size != 0 && st.st_size != off_t(sizeof(shelf::Shelf))) {      // another version's: its readers keep theirs
                drop(); ::shm_unlink(name); continue;
            }
            if (::ftruncate(fd_, off_t(sizeof(shelf::Shelf))) != 0 || !map(fd_, true)) return drop();
        }
        if (!s_) return false;
        for (auto& p : s_->place) {                              // what an earlier writer left, perhaps half written, is nobody's any more
            const uint32_t t = p.turn.load(std::memory_order_relaxed) | 1u;
            p.turn.store(t, std::memory_order_relaxed); std::atomic_thread_fence(std::memory_order_release);
            p.seq = 0; p.t_ns = 0; p.bytes = 0;
            p.turn.store(t + 1, std::memory_order_release);
        }
        s_->size = sizeof(shelf::Shelf); s_->magic.store(shelf::kMagic, std::memory_order_release);
        return true;
    }
    // Before its header is sent. seq and t_ns: the header's, both not 0.
    bool put(uint32_t seq, uint64_t t_ns, const uint8_t* cells, uint32_t bytes) {
        if (!s_ || !seq || !t_ns || !cells || !bytes || bytes > shelf::kBytes) return false;
        shelf::Place& p = s_->place[seq % shelf::kPlaces];
        const uint32_t t = p.turn.load(std::memory_order_relaxed) | 1u;
        p.turn.store(t, std::memory_order_relaxed); std::atomic_thread_fence(std::memory_order_release);
        p.seq = seq; p.t_ns = t_ns; p.bytes = bytes; std::memcpy(p.cells, cells, bytes);
        p.turn.store(t + 1, std::memory_order_release);
        return true;
    }
private:
    bool drop() { if (fd_ >= 0) ::close(fd_); fd_ = -1; return false; }
    int fd_ = -1;
};

class MapReader : public shelf::Mapping {
public:
    explicit MapReader(std::string name = kShelf) : name_(std::move(name)) {}
    // The cells of the map whose header said seq, t_ns and bytes, into `out`. false: they are not there (any more), or not whole;
    // then there is no map, and the last one goes on ageing.
    bool take(uint32_t seq, uint64_t t_ns, uint32_t bytes, uint8_t* out) {
        if (!seq || !t_ns || !bytes || bytes > shelf::kBytes || !out) return false;
        if (s_ && copy(seq, t_ns, bytes, out)) return true;
        close();                                                 // perhaps the writer has made a new one
        const int fd = ::shm_open(name_.c_str(), O_RDONLY | O_CLOEXEC, 0);
        if (fd < 0) return false;
        struct stat st{};
        const bool ok = ::fstat(fd, &st) == 0 && st.st_size == off_t(sizeof(shelf::Shelf)) && map(fd, false);
        ::close(fd);
        return ok && copy(seq, t_ns, bytes, out);
    }
private:
    bool copy(uint32_t seq, uint64_t t_ns, uint32_t bytes, uint8_t* out) const {
        if (s_->magic.load(std::memory_order_acquire) != shelf::kMagic) return false;
        const shelf::Place& p = s_->place[seq % shelf::kPlaces];
        const uint32_t t = p.turn.load(std::memory_order_acquire);
        if (t & 1u || p.seq != seq || p.t_ns != t_ns || p.bytes != bytes) return false;
        std::memcpy(out, p.cells, bytes);
        std::atomic_thread_fence(std::memory_order_acquire);
        return p.turn.load(std::memory_order_relaxed) == t;
    }
    std::string name_;
};

}  // namespace ground
