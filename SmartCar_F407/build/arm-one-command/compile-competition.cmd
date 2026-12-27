@echo off
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cl /nologo /std:c11 /utf-8 /I. /FIsim-msvc.h /O2 /D_USE_MATH_DEFINES /D_CRT_SECURE_NO_WARNINGS /DSERVO_TEST_MODE=0 /DUSE_MPU6050=0 /DSIM_HAS_IMU /DSIM_HAS_TOF /Dstrdup=_strdup /I"..\..\Core\Inc" /I"..\..\sim" /Fe:sim-competition-check.exe "..\..\Core\Src\imu_mpu6050.c" "..\..\Core\Src\sys.c" "..\..\Core\Src\field.c" "..\..\Core\Src\motor_drv.c" "..\..\Core\Src\chassis.c" "..\..\Core\Src\nav.c" "..\..\Core\Src\bus_servo.c" "..\..\Core\Src\arm.c" "..\..\Core\Src\vision.c" "..\..\Core\Src\display.c" "..\..\Core\Src\task_code.c" "..\..\Core\Src\mission.c" "..\..\Core\Src\console.c" "..\..\Core\Src\obstacle.c" "..\..\Core\Src\tof_vl53l0x.c" "..\..\sim\world.c" "..\..\sim\port_sim.c" "..\..\sim\sim_main.c" shell32.lib
exit /b %errorlevel%


