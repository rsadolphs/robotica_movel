#ifndef PERFORMANCELOG_HPP
#define PERFORMANCELOG_HPP

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>

namespace tp1_performance_log
{
struct PerformanceLogState
{
    std::mutex mutex;
    std::ofstream file;
    std::uint64_t rows = 0;
    bool failed = false;
};

inline PerformanceLogState& performanceLogState()
{
    static PerformanceLogState state;
    return state;
}
}

inline void recordPerformanceSample(
    const char* source,
    const char* metric,
    std::uint64_t durationMicroseconds)
{
    tp1_performance_log::PerformanceLogState& state =
        tp1_performance_log::performanceLogState();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (state.failed)
        return;

    if (!state.file.is_open())
    {
        const char* configuredPath = std::getenv("TP1_PERF_LOG");
        const char* path = configuredPath && configuredPath[0] != '\0'
            ? configuredPath
            : "/tmp/tp1_performance.csv";
        state.file.open(path, std::ios::out | std::ios::app);
        if (!state.file)
        {
            std::cerr << "Nao foi possivel abrir o log de desempenho: "
                      << path << '\n';
            state.failed = true;
            return;
        }
        if (state.file.tellp() == std::streampos(0))
            state.file << "timestamp_unix_seconds,source,metric,duration_us\n";
    }

    const double timestamp =
        std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
    state.file << timestamp << ',' << source << ',' << metric << ','
               << durationMicroseconds << '\n';
    if (++state.rows % 300 == 0)
        state.file.flush();
    if (!state.file)
    {
        std::cerr << "Falha ao gravar o log de desempenho.\n";
        state.failed = true;
    }
}

#endif // PERFORMANCELOG_HPP
