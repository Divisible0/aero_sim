/* --- This was made by Claude --- */

#pragma once
#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

// Calls work(i) for every number below count, shared between the cores, which take a block at once
template <typename Work>
void forEach(int count, const Work& work, int block = 2048) {
    std::atomic<int> next(0);
    auto takeBlocks = [&] {
        for (int first = next.fetch_add(block); first < count; first = next.fetch_add(block)) {
            int end = std::min(first + block, count);
            for (int i = first; i < end; i++) work(i);
        }
    };
    int helpers = std::min(int(std::thread::hardware_concurrency()), count / block) - 1;
    std::vector<std::thread> threads;
    for (int i = 0; i < helpers; i++) threads.emplace_back(takeBlocks);
    takeBlocks();
    for (std::thread& thread : threads) thread.join();
}

// The sums of the blocks are added in the same order every time, so the result doesn't depend on the number of cores
template <typename Value>
double sumOf(int count, const Value& value) {
    static const int block = 4096;
    std::vector<double> sums((count + block - 1) / block, 0.0);
    auto sumBlock = [&](int b) {
        for (int i = b * block; i < std::min((b + 1) * block, count); i++) sums[b] += value(i);
    };
    forEach(int(sums.size()), sumBlock, 1);
    double total = 0.0;
    for (double sum : sums) total += sum;
    return total;
}

template <typename Value>
float largestOf(int count, const Value& value) {
    std::atomic<float> largest(0.0f);
    forEach(count, [&](int i) {
        float next = value(i);
        float before = largest.load(std::memory_order_relaxed);
        while (next > before && !largest.compare_exchange_weak(before, next)) {}
    });
    return largest;
}
