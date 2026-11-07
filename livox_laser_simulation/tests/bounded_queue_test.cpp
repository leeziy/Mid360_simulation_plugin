#include "livox_laser_simulation/bounded_queue.h"
#include <future>
#include <chrono>
#include <iostream>
using namespace std::chrono_literals;
void require(bool value) { if (!value) throw std::runtime_error("queue check failed"); }
int main() {
    gazebo::BoundedQueue<int> queue(1);
    require(queue.Push(11));
    auto producer = std::async(std::launch::async, [&]{return queue.Push(22);});
    require(producer.wait_for(30ms) == std::future_status::timeout);
    int value;
    require(queue.Pop(value) && value == 11);
    require(producer.get());
    queue.Close();
    require(!queue.Push(33));
    require(queue.Pop(value) && value == 22);
    require(!queue.Pop(value));
    gazebo::BoundedQueue<int> empty(1);
    auto consumer = std::async(std::launch::async, [&]{int v; return empty.Pop(v);});
    require(consumer.wait_for(30ms) == std::future_status::timeout);
    empty.Close();
    require(!consumer.get());
    gazebo::BoundedQueue<int> full(1);
    require(full.Push(1));
    auto blocked = std::async(std::launch::async, [&]{return full.Push(2);});
    require(blocked.wait_for(30ms) == std::future_status::timeout);
    full.Close();
    require(!blocked.get());
    std::cout << "FIFO, backpressure, drain and shutdown checks passed\n";
}
