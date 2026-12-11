#include "board_port.hpp"
#include <chrono>
#include <thread>
#include <csignal>

namespace {
volatile std::sig_atomic_t quitting=0;
void signal_stop(int) { quitting=1; }
}
// 实板入口在适配层中调用本函数。设备读取应有超时，启动后先静止约 1s 标定。
// 每轮用真实单调时间计算 dt。显示限速到 5Hz，按键扫描不能阻塞。
// 如果显示或 I/O 卡住，硬件驱动还应具备独立的失联停机超时保护。
int run_board(BoardPort& board) {
    if (!board.init()) return 1;
    struct StopOnExit { BoardPort& b; ~StopOnExit(){ b.motors(Drive()); } } guard{board};
    if (!board.motors(Drive())) return 2;
    std::signal(SIGINT,signal_stop); std::signal(SIGTERM,signal_stop);
    using Clock=std::chrono::steady_clock;
    const auto period=std::chrono::milliseconds(10);
    auto last=Clock::now(), next=last+period, last_draw=last;
    Car car;
    Menu menu("chuhe.cfg");
    while (!quitting) {
        std::this_thread::sleep_until(next);
        auto now=Clock::now();
        const double dt=std::chrono::duration<double>(now-last).count();
        const double seconds=std::chrono::duration<double>(now.time_since_epoch()).count();
        last=now; next=now+period;
        Panel p=board.poll_panel();
        if (p.stop) car.stop();
        if (car.mode==Mode::Stopped) {
            menu.select_gear(p.gear);
            if (p.has_key) menu.key(p.key);
        }
        if (p.start && !p.stop && car.mode==Mode::Stopped && car.calibrated) {
            if (p.requested==Mode::Vision) car.follow_vision();
            else if (p.requested==Mode::Waypoint) car.go_to(p.goal_x,p.goal_y);
        }
        Sample s{};
        if (!board.sensors(s,dt) || !valid_sample(s,dt)) return 3;
        car.vision=board.latest_vision();
        Drive drive=car.tick(s,seconds,dt,menu.gains());
        if (!board.motors(quitting ? Drive() : drive)) return 4;
        if (now-last_draw>=std::chrono::milliseconds(200)) {
            board.draw((!car.calibrated ? "CALIBRATE\n" : car.mode==Mode::Stopped ? "STOP\n" : "RUN\n")+menu.screen());
            last_draw=now;
        }
    }
    return 0;
}
