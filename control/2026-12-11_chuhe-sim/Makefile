# WSL: make ; ./chuhe --sim ; ./chuhe --menu
CXXFLAGS := -std=c++11 -O2 -Wall -Wextra -Wpedantic -Icode
CORE := $(wildcard code/*.cpp)
HEADERS := $(wildcard code/*.hpp)
CROSS ?= loongarch64-linux-gnu-g++

chuhe: $(CORE) $(HEADERS) user/main.cpp
	$(CXX) $(CXXFLAGS) $(CORE) user/main.cpp -pthread -o $@

# 板端也可先运行同样的仿真和菜单，用于独立验证部署链路
chuhe_loongarch: $(CORE) $(HEADERS) user/main.cpp
	$(CROSS) $(CXXFLAGS) $(CORE) user/main.cpp -pthread -o $@

# 完成实际的 BoardPort 适配后：make board PORT=/path/to/my_board.cpp
# 在该文件中定义 main 与具体驱动；板级库可通过 CPPFLAGS/LDLIBS 传入。
.PHONY: board check
board:
	@test -n "$(PORT)" || (echo "Set PORT to your board adapter source"; exit 1)
	$(CROSS) $(CXXFLAGS) $(CPPFLAGS) $(CORE) "$(PORT)" -pthread $(LDLIBS) -o chuhe_board

check: chuhe
	$(CXX) $(CXXFLAGS) $(CORE) tests/check.cpp -pthread -o chuhe_check
	./chuhe_check
