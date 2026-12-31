#include "latest_capture.hpp"
#include <future>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

struct Packet {
    int color, depth, timestamp;
};

int main() {
    std::promise<void> resume, published, fail;
    auto next = resume.get_future();
    auto done = published.get_future();
    auto disconnect = fail.get_future();
    int id = 0;
    LatestCapture<Packet> capture([&] {
        ++id;
        if (id == 2) next.wait();
        if (id == 5) {
            published.set_value(); // Packets 2 through 4 have all been offered.
            disconnect.wait();
            throw std::runtime_error("camera disconnected");
        }
        return Packet{id, id * 10, id * 100};
    });
    auto first = capture.takeFor(1s);
    resume.set_value();
    done.wait();
    auto latest = capture.takeFor(1s);
    auto duplicate = capture.takeFor(1ms);
    fail.set_value();
    if (!first || first->color != 1 || first->depth != 10 || !latest ||
        latest->color != 4 || latest->depth != 40 || latest->timestamp != 400 || duplicate)
        return 1;
    try {
        capture.takeFor(1s);
    } catch (const std::runtime_error &e) {
        return std::string(e.what()) == "camera disconnected" ? 0 : 2;
    }
    return 3;
}
