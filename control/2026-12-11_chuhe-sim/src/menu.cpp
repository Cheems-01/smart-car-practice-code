#include "menu.hpp"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cstdio>
#include <utility>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

namespace {
const char* names[] = {"Speed P", "Speed I", "Yaw P", "Yaw D", "PWM cap", "Cruise m/s"};
const int minimum[] = {0,0,0,0,1,0};
const int maximum[] = {9999,9999,9999,9999,1000,2000};
const int place[] = {1000,100,10,1};
}
Menu::Menu(std::string file) : path(std::move(file)) {
    for (auto& b : banks) b = {{800,1500,180,2,650,280}};
    // 文件缺失使用默认值；损坏时整份拒绝，避免只有部分档位生效。
    std::ifstream in(path);
    if (!in) { status = "DEFAULT"; return; }
    auto candidate = banks;
    std::string tag;
    if (!(in >> tag) || tag != "CHUHE_V1") { status = "BAD CONFIG"; return; }
    for (auto& b : candidate) for (int i=0; i<6; ++i) {
        if (!(in >> b[i]) || b[i]<minimum[i] || b[i]>maximum[i]) { status="BAD CONFIG"; return; }
    }
    if (in >> tag) { status = "BAD CONFIG"; return; }
    banks = candidate;
    status = "SAVED";
}
bool Menu::save() const {
    // 写完临时文件才替换旧配置，重启时读到完整的一套值。
    const auto tmp = path + ".tmp";
    std::ofstream out(tmp, std::ios::trunc);
    out << "CHUHE_V1\n";
    for (const auto& b : banks) {
        for (auto value : b) out << value << ' ';
        out << '\n';
    }
    out.close();
    if (!out) return false;
#ifdef _WIN32
    return MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
#else
    return std::rename(tmp.c_str(), path.c_str()) == 0;
#endif
}
void Menu::select_gear(int index) {
    if (index < 0 || index >= 16 || index == gear) return;
    gear = index;
    editing = false;
    status = "GEAR CHANGED";
}
void Menu::key(Key k) {
    if (!editing) {
        if (k == Key::Up) row = (row+5)%6;
        if (k == Key::Down) row = (row+1)%6;
        if (k == Key::Left) select_gear((gear+15)%16);
        if (k == Key::Right) select_gear((gear+1)%16);
        if (k == Key::Ok) { editing=true; draft=banks[gear][row]; digit=0; status="EDIT"; }
        return;
    }
    if (k == Key::Left) digit = (digit+3)%4;
    if (k == Key::Right) digit = (digit+1)%4;
    if (k == Key::Up || k == Key::Down) {
        const int old = draft/place[digit]%10;
        const int next = (old + (k==Key::Up ? 1 : 9))%10;
        draft += (next-old)*place[digit];
        status = "UNSAVED";
    }
    if (k == Key::Ok) {
        if (draft<minimum[row] || draft>maximum[row]) { status="OUT OF RANGE"; return; }
        const int old = banks[gear][row];
        banks[gear][row] = draft;
        if (!save()) { banks[gear][row]=old; status="SAVE FAILED"; return; }
        editing=false;
        status="SAVED";
    }
}
Gains Menu::gains() const {
    const auto& v = banks[gear];
    Gains g;
    g.speed_p=v[0]*0.001; g.speed_i=v[1]*0.001;
    g.rate_p=v[2]*0.001; g.rate_d=v[3]*0.001;
    g.pwm_cap=v[4]*0.001; g.cruise=v[5]*0.001;
    return g;
}
std::string Menu::screen() const {
    std::ostringstream out;
    out << "GEAR " << gear << "  " << status << '\n' << std::fixed << std::setprecision(3);
    if (editing) {
        out << names[row] << '\n' << draft*0.001 << '\n' << std::string(digit+(digit>0), ' ') << "^\n";
    } else for (int i=0;i<6;++i) {
        out << (i==row ? "> " : "  ") << names[i] << ' ' << banks[gear][i]*0.001 << '\n';
    }
    return out.str();
}
