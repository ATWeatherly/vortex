// rt_timing.h — host-side runtime timing (program plan S0.3: per-launch overhead), enabled by VX_RT_TIMING=1.
// Header-only: named accumulators (count, total ns) registered on first use; RTT_SCOPE(name) times a scope,
// RTT_ADD(name, ns) adds a measured interval. The table is printed to stderr at process exit
// ("[rt-timing] <name>: n=.. total_ms=.. us_each=.."). Zero cost beyond one branch when disabled.
#pragma once
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace vortex { namespace rtt {

struct Slot { const char* name; std::atomic<uint64_t> n{0}, ns{0}; };
constexpr int kMax = 128;
inline Slot g_slots[kMax];
inline std::atomic<int> g_nslots{0};
inline std::mutex g_mu;

inline void dump() {
    const int n = g_nslots.load();
    if (n == 0) return;
    fprintf(stderr, "[rt-timing] host runtime timing (VX_RT_TIMING=1), %d slots\n", n);
    for (int i = 0; i < n; ++i) {
        const uint64_t c = g_slots[i].n.load(), t = g_slots[i].ns.load();
        fprintf(stderr, "[rt-timing] %-28s n=%-10llu total_ms=%-12.3f us_each=%.2f\n", g_slots[i].name,
                (unsigned long long)c, t / 1e6, c ? t / 1e3 / c : 0.0);
    }
    fflush(stderr);
}

inline bool on() {
    static const bool v = [] {
        const char* e = getenv("VX_RT_TIMING");
        const bool b = e && *e && atoi(e) != 0;
        if (b) atexit(dump);
        return b;
    }();
    return v;
}

inline int reg(const char* name) {
    std::lock_guard<std::mutex> g(g_mu);
    const int n = g_nslots.load();
    for (int i = 0; i < n; ++i) if (strcmp(g_slots[i].name, name) == 0) return i;
    if (n >= kMax) return kMax - 1;
    g_slots[n].name = strdup(name);
    g_nslots.store(n + 1);
    return n;
}

inline uint64_t now() {
    return (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline void add(int i, uint64_t ns) { g_slots[i].n.fetch_add(1, std::memory_order_relaxed); g_slots[i].ns.fetch_add(ns, std::memory_order_relaxed); }

struct Scope {
    int i; uint64_t t0;
    explicit Scope(int idx) : i(idx), t0(idx >= 0 ? now() : 0) {}
    ~Scope() { if (i >= 0) add(i, now() - t0); }
};

}}  // namespace vortex::rtt

#define RTT_CAT2(a, b) a##b
#define RTT_CAT(a, b) RTT_CAT2(a, b)
// static slot index per call site (name must be a literal at that site)
#define RTT_SCOPE(name) \
    static const int RTT_CAT(rtt_i_, __LINE__) = ::vortex::rtt::on() ? ::vortex::rtt::reg(name) : -1; \
    ::vortex::rtt::Scope RTT_CAT(rtt_s_, __LINE__)(RTT_CAT(rtt_i_, __LINE__))
#define RTT_ADD(name, ns) do { if (::vortex::rtt::on()) ::vortex::rtt::add(::vortex::rtt::reg(name), (ns)); } while (0)
