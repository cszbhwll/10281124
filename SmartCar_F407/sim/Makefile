# 电脑端模拟器：在 sim 目录下执行 make，然后 ./sim
# Windows 可用 MSYS2/MinGW 的 gcc，或 WSL。
# 全场仿真独立于实机调试模式；不改变单片机编译配置。
CC      ?= gcc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Wno-unused-parameter
CPPFLAGS += -D_DEFAULT_SOURCE -DSERVO_TEST_MODE=0 -DUSE_MPU6050=0 -DSIM_HAS_IMU -DSIM_HAS_TOF -I../Core/Inc -I.
LDLIBS += -lm
ifeq ($(OS),Windows_NT)
LDLIBS += -lshell32
endif
APP_SRC  = imu_mpu6050.c sys.c field.c motor_drv.c chassis.c nav.c bus_servo.c arm.c vision.c display.c task_code.c mission.c integrated.c console.c obstacle.c tof_vl53l0x.c
SRC      = $(addprefix ../Core/Src/,$(APP_SRC)) world.c port_sim.c sim_main.c
TEST_SRC = $(addprefix ../Core/Src/,task_code.c) test_task.c

all: sim test_task

sim: $(SRC) $(wildcard ../Core/Inc/*.h) sim.h replay_template.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(SRC) $(LDLIBS)

.PHONY: integrated
integrated:
	$(CC) $(filter-out -DSERVO_TEST_MODE=0,$(CPPFLAGS)) -DSERVO_TEST_MODE=1 $(CFLAGS) -o sim_car $(SRC) $(LDLIBS)
	./sim_car --integrated

test_task: $(TEST_SRC)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(TEST_SRC) $(LDLIBS)

clean:
	rm -f sim sim_car test_task
