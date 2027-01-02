// The cells between two processes: never torn, never another map's, and either side may go and come back.
#include <signal.h>
#include <sys/wait.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "ground/map_shelf.hh"

using namespace ground;
static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("%d: %s\n", __LINE__, #c); } } while (0)
constexpr uint32_t N = shelf::kBytes;
static uint64_t now() { return uint64_t(std::chrono::steady_clock::now().time_since_epoch().count()); }

static uint32_t newest(const std::string& name) {
    const int fd = shm_open(name.c_str(), O_RDONLY, 0); if (fd < 0) return 0;
    void* p = mmap(nullptr, sizeof(shelf::Shelf), PROT_READ, MAP_SHARED, fd, 0); close(fd); if (p == MAP_FAILED) return 0;
    uint32_t n = 0; for (auto& q : static_cast<const shelf::Shelf*>(p)->place) n = std::max(n, q.seq);
    munmap(p, sizeof(shelf::Shelf)); return n;
}

int main() {
    const std::string name = "/chariot.map_test." + std::to_string(getpid());
    std::vector<uint8_t> in(N), out(N);
    MapReader r(name);
    CHECK(!r.take(1, 5, N, out.data()));                         // no writer yet
    {
        MapWriter w; CHECK(!w.put(1, 5, in.data(), N)); CHECK(w.open(name.c_str()));
        std::fill(in.begin(), in.end(), 9); CHECK(w.put(1, 5, in.data(), N)); CHECK(r.take(1, 5, N, out.data())); CHECK(out == in);
        CHECK(!r.take(2, 5, N, out.data())); CHECK(!r.take(1, 6, N, out.data())); CHECK(!r.take(1, 5, N - 1, out.data())); CHECK(!r.take(0, 5, N, out.data()));
        CHECK(!w.put(0, 5, in.data(), N)); CHECK(!w.put(1, 0, in.data(), N)); CHECK(!w.put(1, 5, in.data(), N + 1));
        for (uint32_t s = 2; s < 6; ++s) CHECK(w.put(s, s, in.data(), N));
        CHECK(!r.take(1, 5, N, out.data())); CHECK(r.take(2, 2, N, out.data()));      // four are kept
        const pid_t p = fork(); if (!p) { MapWriter second; _exit(second.open(name.c_str()) ? 1 : 0); }
        int st = 0; waitpid(p, &st, 0); CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);         // one writer only
    }
    { MapWriter w; CHECK(w.open(name.c_str())); CHECK(!r.take(5, 5, N, out.data())); CHECK(w.put(5, 7, in.data(), N)); CHECK(r.take(5, 7, N, out.data())); }   // after a restart the old ones are gone
    {   // another process writes as fast as it can, is killed in the middle, and another takes over
        int whole = 0, torn = 0;
        for (int round = 0; round < 3; ++round) {
            const pid_t p = fork();
            if (!p) { MapWriter w; std::vector<uint8_t> c(N); if (!w.open(name.c_str())) _exit(1); for (uint32_t s = 1;; ++s) { std::memset(c.data(), int(s % 251), N); w.put(s, s, c.data(), N); } }
            // the newest number, which a header would have said, is read off the shelf itself
            for (int i = 0; i < 2000 && !newest(name); ++i) usleep(1000);
            const uint64_t end = now() + 700000000ull;
            for (int before = whole; now() < end || (whole == before && now() < end + 10000000000ull);) {
                const uint32_t s = newest(name); if (!s || !r.take(s, s, N, out.data())) continue;
                ++whole; for (uint32_t i = 0; i < N; i += 61) torn += out[i] != uint8_t(s % 251);
            }
            kill(p, SIGKILL); waitpid(p, nullptr, 0);
        }
        std::printf("%d maps taken from a writer that never pauses, %d torn bytes\n", whole, torn); CHECK(torn == 0); CHECK(whole > 0);
    }
    {   // one of another size: not read, and replaced by the writer
      shm_unlink(name.c_str()); const int fd = shm_open(name.c_str(), O_RDWR | O_CREAT, 0600); CHECK(fd >= 0 && ftruncate(fd, 100) == 0); close(fd);
      MapReader q(name); CHECK(!q.take(1, 1, N, out.data())); MapWriter w; CHECK(w.open(name.c_str())); CHECK(w.put(1, 1, in.data(), N)); CHECK(q.take(1, 1, N, out.data())); }
    shm_unlink(name.c_str());
    std::printf(bad ? "%d FAILED\n" : "ok\n", bad);
    return bad != 0;
}
