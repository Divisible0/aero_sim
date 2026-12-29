/* --- This was made by Claude --- */

#include "engine/parallel.h"
#include <chrono>

// A thread looks this long for new work before it sleeps, because the next loop often follows right away
static const auto lookingTime = std::chrono::microseconds(200);

ThreadPool& threadPool() {
    static ThreadPool pool;
    return pool;
}

// One thread less than cores, because the caller works too
ThreadPool::ThreadPool() {
    int count = int(std::thread::hardware_concurrency()) - 1;
    for (int i = 0; i < count; i++) threads.emplace_back([this, i] { help(i); });
}

ThreadPool::~ThreadPool() {
    {
        std::lock_guard<std::mutex> lock(mutex);
        isStopping = true;
        job++;
    }
    wake.notify_all();
    for (std::thread& thread : threads) thread.join();
}

// noexcept: the helpers use the work until they are done, so nothing may leave here before that
void ThreadPool::run(int helpers, const std::function<void()>& task) noexcept {
    helpers = std::min(helpers, int(threads.size()));
    if (helpers <= 0 || isBusy.exchange(true)) {
        task();
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex);
        work = &task;
        wanted = helpers;
        unfinished = helpers;
        job++;
    }
    wake.notify_all();
    task();
    while (unfinished > 0) std::this_thread::yield();
    isBusy = false;
}

// What each thread does until the program ends
void ThreadPool::help(int number) {
    int seen = 0; // the last job
    while (true) {
        auto until = std::chrono::steady_clock::now() + lookingTime;
        while (job == seen && std::chrono::steady_clock::now() < until) std::this_thread::yield();

        const std::function<void()>* task = nullptr;
        {
            std::unique_lock<std::mutex> lock(mutex);
            wake.wait(lock, [&] { return job != seen; });
            if (isStopping) return;
            seen = job;
            if (number < wanted) task = work;
        }
        if (!task) continue;
        (*task)();
        unfinished--;
    }
}
