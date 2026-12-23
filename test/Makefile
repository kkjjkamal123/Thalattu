.PHONY: test
test: test_logic test_firmware
	./test_logic
	./test_firmware

test_logic: test_logic.cpp ../firmware/thalattu/thalattu_logic.h
	c++ -std=c++17 -Wall -Wextra -O1 -o $@ test_logic.cpp

# The real sketch, minus its #include lines: test_firmware.cpp supplies a fake board instead.
test_firmware: test_firmware.cpp ../firmware/thalattu/thalattu.ino ../firmware/thalattu/thalattu_logic.h
	sed '/^#include /d' ../firmware/thalattu/thalattu.ino > sketch.inc
	c++ -std=c++17 -Wall -Wextra -O1 -o $@ test_firmware.cpp
