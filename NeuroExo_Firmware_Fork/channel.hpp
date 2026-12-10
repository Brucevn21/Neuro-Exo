#ifndef CHANNEL_HPP
#define CHANNEL_HPP

#include <iostream>
#include <thread>
#include <atomic>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <chrono>

// This class implements a channel to allow producers to send data (EEG) to consumers safely and during parallel execution.
// The consumer/reciever is blocked until new data is sent or the stop() method is called.
template <typename T> // generalized
class Channel
{
public:
    void send(const T &value)
    {
        std::lock_guard<std::mutex> lock(mtx); // Lock while modifying the queue
        if (!running)
            return;      // Don't accept new data if stopped
        q.push(value);   // Add value to queue
        cv.notify_one(); // Wake one waiting receiver
    }

    bool receive(T &out)
    {
        std::unique_lock<std::mutex> lock(mtx);
        // Wait until there’s data in the queue or the channel is stopped
        cv.wait(lock, [&]
                { return !q.empty() || !running; });
        if (q.empty())
            return false;
        out = q.front();
        q.pop();
        return true;
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mtx);
            running = false;
        }
        cv.notify_all(); // Wake up all waiting threads so they can exit
    }

    void start()
    {
        std::lock_guard<std::mutex> lock(mtx);
        // Clear any previous data
        while (!q.empty())
        {
            q.pop();
        }
        running = true;
        cv.notify_all(); // Wake up threads so they can start/resume
    }

    bool isRunning() const
    {
        return running;
    }

private:
    std::queue<T> q;                 // Stores the sent data
    std::mutex mtx;                  // Ensures thread-safe access to the queue
    std::condition_variable cv;      // Used to signal between sender/receiver
    std::atomic<bool> running{true}; // Controls the channel’s active state
};

#endif // CHANNEL_HPP
