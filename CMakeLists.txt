CMAKE_MINIMUM_REQUIRED(VERSION 3.10)

SET(CMAKE_SYSTEM_NAME Generic)
SET(CMAKE_SYSTEM_PROCESSOR cortex-m7)
#SET(CMAKE_VERBOSE_MAKEFILE ON)

SET(CMAKE_EXPORT_COMPILE_COMMANDS ON)

SET(CMAKE_C_COMPILER "E:/AAA/env/env_release/env-windows-v2.0.0-venv/env-windows/tools/bin/../../tools/gnu_gcc/arm_gcc/mingw/bin/arm-none-eabi-gcc.exe")
SET(CMAKE_ASM_COMPILER "E:/AAA/env/env_release/env-windows-v2.0.0-venv/env-windows/tools/bin/../../tools/gnu_gcc/arm_gcc/mingw/bin/arm-none-eabi-gcc.exe")
SET(CMAKE_C_FLAGS " -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -Dgcc -O0 -gdwarf-2 -g -std=c99")
SET(CMAKE_ASM_FLAGS " -c -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -x assembler-with-cpp -Wa,-mimplicit-it=thumb  -gdwarf-2")
SET(CMAKE_C_COMPILER_WORKS TRUE)

SET(CMAKE_CXX_COMPILER "E:/AAA/env/env_release/env-windows-v2.0.0-venv/env-windows/tools/bin/../../tools/gnu_gcc/arm_gcc/mingw/bin/arm-none-eabi-g++.exe")
SET(CMAKE_CXX_FLAGS " -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -Dgcc -O0 -gdwarf-2 -g -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections -Wl,--gc-sections")
SET(CMAKE_CXX_COMPILER_WORKS TRUE)

SET(CMAKE_OBJCOPY "E:/AAA/env/env_release/env-windows-v2.0.0-venv/env-windows/tools/bin/../../tools/gnu_gcc/arm_gcc/mingw/bin/arm-none-eabi-objcopy.exe")
SET(CMAKE_SIZE "E:/AAA/env/env_release/env-windows-v2.0.0-venv/env-windows/tools/bin/../../tools/gnu_gcc/arm_gcc/mingw/bin/arm-none-eabi-size.exe")

SET(CMAKE_EXE_LINKER_FLAGS " -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -Wl,--gc-sections,-Map=rtthread.map,-cref,-u,Reset_Handler -T ${CMAKE_SOURCE_DIR}/board/linker_scripts/link.lds -Wl,--gc-sections,--print-memory-usage")

SET(CMAKE_C_STANDARD 99)
SET(CMAKE_CXX_STANDARD 17)

PROJECT(rtthread C CXX ASM)

INCLUDE_DIRECTORIES(
	.
	applications
	board
	board/CubeMX_Config/Inc
	Drivers/IMU/icm42688
	Drivers/MAG/ist8310
	Drivers/DEPTH/ms5837
	Drivers/SONAR/sf0012
	Drivers/SENSOR/ina226
	Drivers/SENSOR/sht30
	Drivers/Dronecan
	Drivers/Dronecan/dronecan_esc
	hal/IMU
	hal/Systick
	hal/MAG
	hal/Depth
	hal/SONAR
	hal/SENSOR
	hal/MOTOR
	libraries/CMSIS-Core/Include
	libraries/CMSIS-DSP/Include
	libraries/CMSIS-DSP/Include/dsp
	libraries/CMSIS-DSP/PrivateInclude
	libraries/STM32H7_CMSIS_Driver/Include
	libraries/STM32H7_HAL_Driver/Inc
	libraries/STM32H7_HAL_Driver/Inc/Legacy
	libraries/HAL_Drivers/drivers
	libraries/HAL_Drivers/drivers/config
	libraries/HAL_Drivers/drivers/drv_flash
	libraries/HAL_Drivers
	Module/calibration
	Module/control
	Module/filter
	Module/fms
	Module/ins
	Module/ipc
	Module/libcanard
	Module/math
	Module/mavlink
	Module/mavlink/standard
	Module/monitor
	Module/param
	Module/PID
	Module/sensor
	Module/sysio
	Module/system
	Task/mavlink
	Task/vehicle/Pipe_robot
	third_party/agile_console-latest/examples
	third_party/agile_console-latest/inc
	third_party/agile_telnet-v2.0.3/inc
	third_party/EasyFlash-v4.1.0/inc
	third_party/i2c-tools-latest
	third_party/i2c-tools-latest/src
	third_party/ota_downloader-v1.0.0
	third_party/webclient-v2.2.0/inc
	rt-thread/include
	rt-thread/libcpu/arm/common
	rt-thread/libcpu/arm/cortex-m7
	rt-thread/components/dfs/dfs_v1/include
	rt-thread/components/dfs/dfs_v1/filesystems/devfs
	rt-thread/components/drivers/include
	rt-thread/components/drivers/phy
	rt-thread/components/drivers/smp_call
	rt-thread/components/drivers/spi
	rt-thread/components/drivers/spi/sfud/inc
	rt-thread/components/fal/inc
	rt-thread/components/finsh
	rt-thread/components/libc/compilers/common/include
	rt-thread/components/libc/compilers/newlib
	rt-thread/components/libc/cplusplus
	rt-thread/components/libc/posix/io/epoll
	rt-thread/components/libc/posix/io/eventfd
	rt-thread/components/libc/posix/io/poll
	rt-thread/components/libc/posix/io/stdio
	rt-thread/components/libc/posix/ipc
	rt-thread/components/net/lwip/lwip-2.0.3/src/include
	rt-thread/components/net/lwip/lwip-2.0.3/src/include/ipv4
	rt-thread/components/net/lwip/lwip-2.0.3/src/include/netif
	rt-thread/components/net/lwip/port
	rt-thread/components/net/netdev/include
	rt-thread/components/net/sal/include
	rt-thread/components/net/sal/include/socket
	rt-thread/components/net/sal/impl
	rt-thread/components/net/sal/include/dfs_net
	rt-thread/components/net/sal/include/socket/sys_socket
)

ADD_DEFINITIONS(
	-DSTM32H743xx
	-DUSE_HAL_DRIVER
	-D__RTTHREAD__
	-DRT_USING_NEWLIBC
	-DRT_USING_LIBC
	-D_POSIX_C_SOURCE=1
)

# Library source files
SET(RT_AGILE_CONSOLE_SOURCES
	third_party/agile_console-latest/examples/agile_console_serial_be.c
	third_party/agile_console-latest/src/agile_console.c
)

SET(RT_AGILE_TELNET_SOURCES
	third_party/agile_telnet-v2.0.3/src/agile_telnet.c
)

SET(RT_APPLICATIONS_SOURCES
	applications/main.c
	applications/canesc.c
	applications/unit_test.c
	applications/dronecan_test.c
)

SET(RT_CMSIS-CORE_SOURCES
)

SET(RT_CMSIS_DSP_SOURCES
	libraries/CMSIS-DSP/Source/CommonTables/CommonTables.c
	libraries/CMSIS-DSP/Source/CommonTables/CommonTables.c
	libraries/CMSIS-DSP/Source/CommonTables/CommonTablesF16.c
	libraries/CMSIS-DSP/Source/CommonTables/CommonTablesF16.c
	libraries/CMSIS-DSP/Source/FastMathFunctions/FastMathFunctions.c
	libraries/CMSIS-DSP/Source/FastMathFunctions/FastMathFunctions.c
	libraries/CMSIS-DSP/Source/FastMathFunctions/FastMathFunctionsF16.c
	libraries/CMSIS-DSP/Source/FastMathFunctions/FastMathFunctionsF16.c
)

SET(RT_COMPILER_SOURCES
	rt-thread/components/libc/compilers/common/cctype.c
	rt-thread/components/libc/compilers/common/cstdlib.c
	rt-thread/components/libc/compilers/common/cstring.c
	rt-thread/components/libc/compilers/common/ctime.c
	rt-thread/components/libc/compilers/common/cunistd.c
	rt-thread/components/libc/compilers/common/cwchar.c
	rt-thread/components/libc/compilers/newlib/syscalls.c
)

SET(RT_CPP_SOURCES
	rt-thread/components/libc/cplusplus/cxx_crt_init.c
	rt-thread/components/libc/cplusplus/cxx_crt.cpp
)

SET(RT_DEVICEDRIVERS_SOURCES
	rt-thread/components/drivers/can/dev_can.c
	rt-thread/components/drivers/core/device.c
	rt-thread/components/drivers/i2c/dev_i2c_bit_ops.c
	rt-thread/components/drivers/i2c/dev_i2c_core.c
	rt-thread/components/drivers/i2c/dev_i2c_dev.c
	rt-thread/components/drivers/ipc/completion_comm.c
	rt-thread/components/drivers/ipc/completion_up.c
	rt-thread/components/drivers/ipc/condvar.c
	rt-thread/components/drivers/ipc/dataqueue.c
	rt-thread/components/drivers/ipc/pipe.c
	rt-thread/components/drivers/ipc/ringblk_buf.c
	rt-thread/components/drivers/ipc/ringbuffer.c
	rt-thread/components/drivers/ipc/waitqueue.c
	rt-thread/components/drivers/ipc/workqueue.c
	rt-thread/components/drivers/misc/rt_drv_pwm.c
	rt-thread/components/drivers/phy/phy.c
	rt-thread/components/drivers/pin/dev_pin.c
	rt-thread/components/drivers/serial/dev_serial.c
	rt-thread/components/drivers/spi/dev_qspi_core.c
	rt-thread/components/drivers/spi/dev_spi.c
	rt-thread/components/drivers/spi/dev_spi_core.c
	rt-thread/components/drivers/spi/dev_spi_flash_sfud.c
	rt-thread/components/drivers/spi/sfud/src/sfud.c
	rt-thread/components/drivers/spi/sfud/src/sfud_sfdp.c
)

SET(RT_DRIVERS_SOURCES
	board/CubeMX_Config/Src/stm32h7xx_hal_msp.c
	board/board.c
	libraries/HAL_Drivers/drivers/drv_eth.c
	libraries/HAL_Drivers/drivers/drv_eth.c
	libraries/HAL_Drivers/drivers/drv_fdcan.c
	libraries/HAL_Drivers/drivers/drv_fdcan.c
	libraries/HAL_Drivers/drivers/drv_flash/drv_flash_h7.c
	libraries/HAL_Drivers/drivers/drv_flash/drv_flash_h7.c
	libraries/HAL_Drivers/drivers/drv_gpio.c
	libraries/HAL_Drivers/drivers/drv_gpio.c
	libraries/HAL_Drivers/drivers/drv_hard_i2c.c
	libraries/HAL_Drivers/drivers/drv_hard_i2c.c
	libraries/HAL_Drivers/drivers/drv_mpu.c
	libraries/HAL_Drivers/drivers/drv_mpu.c
	libraries/HAL_Drivers/drivers/drv_pwm.c
	libraries/HAL_Drivers/drivers/drv_pwm.c
	libraries/HAL_Drivers/drivers/drv_qspi.c
	libraries/HAL_Drivers/drivers/drv_qspi.c
	libraries/HAL_Drivers/drivers/drv_spi.c
	libraries/HAL_Drivers/drivers/drv_spi.c
	libraries/HAL_Drivers/drivers/drv_spi_device.c
	libraries/HAL_Drivers/drivers/drv_spi_device.c
	libraries/HAL_Drivers/drivers/drv_systick.c
	libraries/HAL_Drivers/drivers/drv_systick.c
	libraries/HAL_Drivers/drivers/drv_tim.c
	libraries/HAL_Drivers/drivers/drv_tim.c
	libraries/HAL_Drivers/drivers/drv_usart.c
	libraries/HAL_Drivers/drivers/drv_usart.c
	libraries/HAL_Drivers/drv_common.c
	libraries/HAL_Drivers/drv_common.c
)

SET(RT_DRIVERS_DEPTH_MS5837_SOURCES
	Drivers/DEPTH/ms5837/ms5837.c
)

SET(RT_DRIVERS_DRONECAN_SOURCES
	Drivers/Dronecan/dronecan.c
)

SET(RT_DRIVERS_IMU_ICM42688_SOURCES
	Drivers/IMU/icm42688/icm42688.c
)

SET(RT_DRIVERS_MAG_IST8310_SOURCES
	Drivers/MAG/ist8310/ist8310.c
)

SET(RT_DRIVERS_MOTOR_DRONECAN_ESC_SOURCES
	Drivers/Dronecan/dronecan_esc/dronecan_esc.c
)

SET(RT_DRIVERS_SENSOR_INA226_SOURCES
	Drivers/SENSOR/ina226/ina226.c
)

SET(RT_DRIVERS_SENSOR_SHT30_SOURCES
	Drivers/SENSOR/sht30/sht30.c
)

SET(RT_DRIVERS_SONAR_SF0012_SOURCES
	Drivers/SONAR/sf0012/sf0012.c
)

SET(RT_EASYFLASH_SOURCES
	third_party/EasyFlash-v4.1.0/src/ef_env.c
	third_party/EasyFlash-v4.1.0/src/ef_log.c
	third_party/EasyFlash-v4.1.0/src/easyflash.c
	third_party/EasyFlash-v4.1.0/src/ef_utils.c
	third_party/EasyFlash-v4.1.0/src/ef_env_legacy_wl.c
	third_party/EasyFlash-v4.1.0/src/ef_iap.c
	third_party/EasyFlash-v4.1.0/src/ef_env_legacy.c
	third_party/EasyFlash-v4.1.0/src/ef_cmd.c
	third_party/EasyFlash-v4.1.0/src/ef_fal_port.c
)

SET(RT_FAL_SOURCES
	rt-thread/components/fal/samples/porting/fal_flash_sfud_port.c
	rt-thread/components/fal/src/fal_partition.c
	rt-thread/components/fal/src/fal_flash.c
	rt-thread/components/fal/src/fal.c
	rt-thread/components/fal/src/fal_rtt.c
)

SET(RT_FILESYSTEM_SOURCES
	rt-thread/components/dfs/dfs_v1/filesystems/devfs/devfs.c
	rt-thread/components/dfs/dfs_v1/src/dfs.c
	rt-thread/components/dfs/dfs_v1/src/dfs_file.c
	rt-thread/components/dfs/dfs_v1/src/dfs_fs.c
	rt-thread/components/dfs/dfs_v1/src/dfs_posix.c
)

SET(RT_FINSH_SOURCES
	rt-thread/components/finsh/msh.c
	rt-thread/components/finsh/msh_parse.c
	rt-thread/components/finsh/shell.c
	rt-thread/components/finsh/cmd.c
	rt-thread/components/finsh/msh_file.c
)

SET(RT_HAL_DEPTH_DEV_SOURCES
	hal/Depth/dev_depth.c
)

SET(RT_HAL_IMU_DEV_SOURCES
	hal/IMU/dev_imu.c
)

SET(RT_HAL_MAG_DEV_SOURCES
	hal/MAG/dev_mag.c
)

SET(RT_HAL_MOTOR_DEV_SOURCES
	hal/MOTOR/dev_motor.c
)

SET(RT_HAL_SENSOR_DEV_SOURCES
	hal/SENSOR/dev_sensor.c
)

SET(RT_HAL_SONAR_DEV_SOURCES
	hal/SONAR/dev_sonar.c
)

SET(RT_HAL_SYSTICK_SOURCES
	hal/Systick/systick.c
)

SET(RT_I2C-TOOLS_SOURCES
	third_party/i2c-tools-latest/src/i2c_utils.c
	third_party/i2c-tools-latest/src/i2c_tools.c
)

SET(RT_KERNEL_SOURCES
	rt-thread/src/clock.c
	rt-thread/src/components.c
	rt-thread/src/cpu_up.c
	rt-thread/src/defunct.c
	rt-thread/src/idle.c
	rt-thread/src/ipc.c
	rt-thread/src/irq.c
	rt-thread/src/kservice.c
	rt-thread/src/mem.c
	rt-thread/src/mempool.c
	rt-thread/src/object.c
	rt-thread/src/scheduler_comm.c
	rt-thread/src/scheduler_up.c
	rt-thread/src/thread.c
	rt-thread/src/timer.c
)

SET(RT_KLIBC_SOURCES
	rt-thread/src/klibc/kerrno.c
	rt-thread/src/klibc/kstring.c
	rt-thread/src/klibc/rt_vsscanf.c
	rt-thread/src/klibc/kstdio.c
	rt-thread/src/klibc/rt_vsnprintf_std.c
)

SET(RT_LIBCPU_SOURCES
	rt-thread/libcpu/arm/common/atomic_arm.c
	rt-thread/libcpu/arm/common/div0.c
	rt-thread/libcpu/arm/common/showmem.c
	rt-thread/libcpu/arm/cortex-m7/context_gcc.S
	rt-thread/libcpu/arm/cortex-m7/cpu_cache.c
	rt-thread/libcpu/arm/cortex-m7/cpuport.c
)

SET(RT_LWIP_SOURCES
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/api_lib.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/api_msg.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/err.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/netbuf.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/netdb.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/netifapi.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/sockets.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/api/tcpip.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/apps/ping/ping.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/def.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/dns.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/inet_chksum.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/init.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ip.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/autoip.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/dhcp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/etharp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/icmp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/igmp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/ip4.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/ip4_addr.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/ipv4/ip4_frag.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/memp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/netif.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/pbuf.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/raw.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/stats.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/sys.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/tcp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/tcp_in.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/tcp_out.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/timeouts.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/core/udp.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/netif/ethernet.c
	rt-thread/components/net/lwip/lwip-2.0.3/src/netif/lowpan6.c
	rt-thread/components/net/lwip/port/ethernetif.c
	rt-thread/components/net/lwip/port/sys_arch.c
)

SET(RT_MAVLINK_SOURCES
)

SET(RT_MAVLINK_TASK_SOURCES
	Task/mavlink/mavlink_send_hub.c
	Task/mavlink/mavlink_tcp.c
)

SET(RT_MODULE_CALIBRATION_SOURCES
	Module/calibration/level_calib.c
	Module/calibration/rtGetNaN.c
	Module/calibration/gyro_calib.c
	Module/calibration/sensor_calib_cmd.c
	Module/calibration/calibration.c
	Module/calibration/rtGetlnf.c
	Module/calibration/sensor_calib_common.c
	Module/calibration/accel_calib.c
	Module/calibration/rt_nonfinite.c
	Module/calibration/calibration_param.c
	Module/calibration/mag_calib.c
)

SET(RT_MODULE_CONTROL_SOURCES
	Module/control/control_interfaces.c
	Module/control/controller.c
		Module/control/control_cmd.c
)

SET(RT_MODULE_FILTER_SOURCES
	Module/filter/butter.c
	Module/fms/FMS.c
	Module/fms/fms_interface.c
)

SET(RT_MODULE_INS_SOURCES
	Module/ins/ins_interface.c
	Module/ins/ekf_math.c
	Module/ins/ekf_update_depth.c
	Module/ins/ekf_predict.c
	Module/ins/ekf_code.c
	Module/ins/ins.c
	Module/ins/ekf_update_mag.c
	Module/ins/ekf_update_dvl.c
)

SET(RT_MODULE_IPC_SOURCES
	Module/ipc/uMCN.c
)

SET(RT_MODULE_LIBCANARD_SOURCES
	Module/libcanard/uavcan.equipment.safety.ArmingStatus.c
	Module/libcanard/uavcan.equipment.esc.RawCommand.c
	Module/libcanard/canard.c
	Module/libcanard/uavcan.protocol.NodeStatus.c
	Module/libcanard/uavcan.equipment.esc.Status.c
	Module/libcanard/ardupilot.indication.SafetyState.c
)

SET(RT_MODULE_MATH_SOURCES
	Module/math/rotation.c
	Module/math/conversion.c
	Module/math/light_matrix.c
)

SET(RT_MODULE_MONITOR_SOURCES
	Module/monitor/monitor.c
)

SET(RT_MODULE_PARAM_SOURCES
	Module/param/param.c
)

SET(RT_MODULE_PID_SOURCES
	Module/PID/pid.c
)

SET(RT_MODULE_SENSOR_SOURCES
	Module/sensor/sensor_hub.c
	Module/sensor/sensor_imu.c
	Module/sensor/sensor_mag.c
	Module/sensor/sensor_sensor.c
	Module/sensor/sensor_depth.c
	Module/sensor/sensor_sonar.c
)

SET(RT_MODULE_SYSIO_SOURCES
	Module/sysio/actuator_cmd.c
)

SET(RT_MODULE_SYSTEM_SOURCES
	Module/system/systime.c
)

SET(RT_OTA_DOWNLOADER_SOURCES
	third_party/ota_downloader-v1.0.0/src/http_ota.c
)

SET(RT_POSIX_SOURCES
	rt-thread/components/libc/posix/io/poll/poll.c
	rt-thread/components/libc/posix/io/poll/select.c
	rt-thread/components/libc/posix/io/stdio/stdio.c
)

SET(RT_SAL_SOURCES
	rt-thread/components/net/netdev/src/netdev.c
	rt-thread/components/net/netdev/src/netdev_ipaddr.c
	rt-thread/components/net/sal/dfs_net/dfs_net.c
	rt-thread/components/net/sal/impl/af_inet_lwip.c
	rt-thread/components/net/sal/socket/net_netdb.c
	rt-thread/components/net/sal/socket/net_sockets.c
	rt-thread/components/net/sal/src/sal_socket.c
)

SET(RT_STM32H7-CMSIS_SOURCES
	libraries/STM32H7_CMSIS_Driver/Source/Templates/gcc/startup_stm32h743xx.s
	libraries/STM32H7_CMSIS_Driver/Source/Templates/gcc/startup_stm32h743xx.s
	libraries/STM32H7_CMSIS_Driver/Source/Templates/system_stm32h7xx.c
	libraries/STM32H7_CMSIS_Driver/Source/Templates/system_stm32h7xx.c
)

SET(RT_STM32H7-HAL_SOURCES
	libraries/STM32H7_HAL_Driver/Src/Legacy/stm32h7xx_hal_eth.c
	libraries/STM32H7_HAL_Driver/Src/Legacy/stm32h7xx_hal_eth.c
	libraries/STM32H7_HAL_Driver/Src/Legacy/stm32h7xx_hal_eth_ex.c
	libraries/STM32H7_HAL_Driver/Src/Legacy/stm32h7xx_hal_eth_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cec.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cec.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_comp.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_comp.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cortex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cortex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_crc.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_crc.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_crc_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_crc_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cryp.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cryp.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cryp_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_cryp_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_dma.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_dma.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_flash.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_flash.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_gpio.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_gpio.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_i2c.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_i2c.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_lptim.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_lptim.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_mdma.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_mdma.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_pwr.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_pwr.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_qspi.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_qspi.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_rcc.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_rcc.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_rng.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_rng.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_spi.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_spi.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_sram.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_sram.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_tim.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_tim.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_uart.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_uart.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_usart.c
	libraries/STM32H7_HAL_Driver/Src/stm32h7xx_hal_usart.c
)

SET(RT_TASK_VEHICLE_SOURCES
	Task/vehicle/Pipe_robot/task_vehicle_pipe_robot.c
)

SET(RT_UTESTCASES_SOURCES
)

SET(RT_WEBCLIENT_SOURCES
	third_party/webclient-v2.2.0/src/webclient.c
)

# Library search paths
# Library local macro definitions
SET(RT_DEVICEDRIVERS_DEFINES
	__RT_IPC_SOURCE__
)

SET(RT_KERNEL_DEFINES
	__RT_KERNEL_SOURCE__
)

# Library dependencies
SET(RT_COMPILER_LIBS
	c
	m
)

# Libraries
ADD_LIBRARY(rtt_agile_console OBJECT ${RT_AGILE_CONSOLE_SOURCES})
ADD_LIBRARY(rtt_agile_telnet OBJECT ${RT_AGILE_TELNET_SOURCES})
ADD_LIBRARY(rtt_CMSIS_DSP OBJECT ${RT_CMSIS_DSP_SOURCES})
ADD_LIBRARY(rtt_Compiler OBJECT ${RT_COMPILER_SOURCES})
ADD_LIBRARY(rtt_CPP OBJECT ${RT_CPP_SOURCES})
ADD_LIBRARY(rtt_DeviceDrivers OBJECT ${RT_DEVICEDRIVERS_SOURCES})
ADD_LIBRARY(rtt_Drivers OBJECT ${RT_DRIVERS_SOURCES})
ADD_LIBRARY(rtt_Drivers_DEPTH_MS5837 OBJECT ${RT_DRIVERS_DEPTH_MS5837_SOURCES})
ADD_LIBRARY(rtt_Drivers_DRONECAN OBJECT ${RT_DRIVERS_DRONECAN_SOURCES})
ADD_LIBRARY(rtt_Drivers_IMU_ICM42688 OBJECT ${RT_DRIVERS_IMU_ICM42688_SOURCES})
ADD_LIBRARY(rtt_Drivers_MAG_IST8310 OBJECT ${RT_DRIVERS_MAG_IST8310_SOURCES})
ADD_LIBRARY(rtt_Drivers_MOTOR_DRONECAN_ESC OBJECT ${RT_DRIVERS_MOTOR_DRONECAN_ESC_SOURCES})
ADD_LIBRARY(rtt_Drivers_Sensor_INA226 OBJECT ${RT_DRIVERS_SENSOR_INA226_SOURCES})
ADD_LIBRARY(rtt_Drivers_Sensor_SHT30 OBJECT ${RT_DRIVERS_SENSOR_SHT30_SOURCES})
ADD_LIBRARY(rtt_Drivers_SONAR_SF0012 OBJECT ${RT_DRIVERS_SONAR_SF0012_SOURCES})
ADD_LIBRARY(rtt_EasyFlash OBJECT ${RT_EASYFLASH_SOURCES})
ADD_LIBRARY(rtt_Fal OBJECT ${RT_FAL_SOURCES})
ADD_LIBRARY(rtt_Filesystem OBJECT ${RT_FILESYSTEM_SOURCES})
ADD_LIBRARY(rtt_Finsh OBJECT ${RT_FINSH_SOURCES})
ADD_LIBRARY(rtt_HAL_DEPTH_DEV OBJECT ${RT_HAL_DEPTH_DEV_SOURCES})
ADD_LIBRARY(rtt_HAL_IMU_DEV OBJECT ${RT_HAL_IMU_DEV_SOURCES})
ADD_LIBRARY(rtt_HAL_MAG_DEV OBJECT ${RT_HAL_MAG_DEV_SOURCES})
ADD_LIBRARY(rtt_HAL_MOTOR_DEV OBJECT ${RT_HAL_MOTOR_DEV_SOURCES})
ADD_LIBRARY(rtt_HAL_SENSOR_DEV OBJECT ${RT_HAL_SENSOR_DEV_SOURCES})
ADD_LIBRARY(rtt_HAL_SONAR_DEV OBJECT ${RT_HAL_SONAR_DEV_SOURCES})
ADD_LIBRARY(rtt_HAL_Systick OBJECT ${RT_HAL_SYSTICK_SOURCES})
ADD_LIBRARY(rtt_i2c-tools OBJECT ${RT_I2C-TOOLS_SOURCES})
ADD_LIBRARY(rtt_Kernel OBJECT ${RT_KERNEL_SOURCES})
ADD_LIBRARY(rtt_klibc OBJECT ${RT_KLIBC_SOURCES})
ADD_LIBRARY(rtt_libcpu OBJECT ${RT_LIBCPU_SOURCES})
ADD_LIBRARY(rtt_lwIP OBJECT ${RT_LWIP_SOURCES})
ADD_LIBRARY(rtt_mavlink_task OBJECT ${RT_MAVLINK_TASK_SOURCES})
ADD_LIBRARY(rtt_Module_calibration OBJECT ${RT_MODULE_CALIBRATION_SOURCES})
ADD_LIBRARY(rtt_Module_control OBJECT ${RT_MODULE_CONTROL_SOURCES})
ADD_LIBRARY(rtt_Module_filter OBJECT ${RT_MODULE_FILTER_SOURCES})
ADD_LIBRARY(rtt_Module_ins OBJECT ${RT_MODULE_INS_SOURCES})
ADD_LIBRARY(rtt_MODULE_ipc OBJECT ${RT_MODULE_IPC_SOURCES})
ADD_LIBRARY(rtt_Module_libcanard OBJECT ${RT_MODULE_LIBCANARD_SOURCES})
ADD_LIBRARY(rtt_Module_math OBJECT ${RT_MODULE_MATH_SOURCES})
ADD_LIBRARY(rtt_Module_monitor OBJECT ${RT_MODULE_MONITOR_SOURCES})
ADD_LIBRARY(rtt_Module_param OBJECT ${RT_MODULE_PARAM_SOURCES})
ADD_LIBRARY(rtt_Module_PID OBJECT ${RT_MODULE_PID_SOURCES})
ADD_LIBRARY(rtt_Module_sensor OBJECT ${RT_MODULE_SENSOR_SOURCES})
ADD_LIBRARY(rtt_Module_sysio OBJECT ${RT_MODULE_SYSIO_SOURCES})
ADD_LIBRARY(rtt_Module_system OBJECT ${RT_MODULE_SYSTEM_SOURCES})
ADD_LIBRARY(rtt_ota_downloader OBJECT ${RT_OTA_DOWNLOADER_SOURCES})
ADD_LIBRARY(rtt_POSIX OBJECT ${RT_POSIX_SOURCES})
ADD_LIBRARY(rtt_SAL OBJECT ${RT_SAL_SOURCES})
ADD_LIBRARY(rtt_STM32H7-CMSIS OBJECT ${RT_STM32H7-CMSIS_SOURCES})
ADD_LIBRARY(rtt_STM32H7-HAL OBJECT ${RT_STM32H7-HAL_SOURCES})
ADD_LIBRARY(rtt_TASK_vehicle OBJECT ${RT_TASK_VEHICLE_SOURCES})
ADD_LIBRARY(rtt_WebClient OBJECT ${RT_WEBCLIENT_SOURCES})

# Interface libraries
ADD_LIBRARY(rtt_CMSIS-Core INTERFACE)
ADD_LIBRARY(rtt_mavlink INTERFACE)
ADD_LIBRARY(rtt_utestcases INTERFACE)

# Private macros
TARGET_COMPILE_DEFINITIONS(rtt_DeviceDrivers PRIVATE ${RT_DEVICEDRIVERS_DEFINES})
TARGET_COMPILE_DEFINITIONS(rtt_Kernel PRIVATE ${RT_KERNEL_DEFINES})

# Interface library search paths
TARGET_LINK_LIBRARIES(rtt_Compiler INTERFACE ${RT_COMPILER_LIBS})

ADD_EXECUTABLE(${CMAKE_PROJECT_NAME}.elf ${RT_APPLICATIONS_SOURCES})
TARGET_LINK_LIBRARIES(${CMAKE_PROJECT_NAME}.elf
	rtt_agile_console
	rtt_agile_telnet
	rtt_CMSIS_DSP
	rtt_Compiler
	rtt_CPP
	rtt_DeviceDrivers
	rtt_Drivers
	rtt_Drivers_DEPTH_MS5837
	rtt_Drivers_DRONECAN
	rtt_Drivers_IMU_ICM42688
	rtt_Drivers_MAG_IST8310
	rtt_Drivers_MOTOR_DRONECAN_ESC
	rtt_Drivers_Sensor_INA226
	rtt_Drivers_Sensor_SHT30
	rtt_Drivers_SONAR_SF0012
	rtt_EasyFlash
	rtt_Fal
	rtt_Filesystem
	rtt_Finsh
	rtt_HAL_DEPTH_DEV
	rtt_HAL_IMU_DEV
	rtt_HAL_MAG_DEV
	rtt_HAL_MOTOR_DEV
	rtt_HAL_SENSOR_DEV
	rtt_HAL_SONAR_DEV
	rtt_HAL_Systick
	rtt_i2c-tools
	rtt_Kernel
	rtt_klibc
	rtt_libcpu
	rtt_lwIP
	rtt_mavlink_task
	rtt_Module_calibration
	rtt_Module_control
	rtt_Module_filter
	rtt_Module_ins
	rtt_MODULE_ipc
	rtt_Module_libcanard
	rtt_Module_math
	rtt_Module_monitor
	rtt_Module_param
	rtt_Module_PID
	rtt_Module_sensor
	rtt_Module_sysio
	rtt_Module_system
	rtt_ota_downloader
	rtt_POSIX
	rtt_SAL
	rtt_STM32H7-CMSIS
	rtt_STM32H7-HAL
	rtt_TASK_vehicle
	rtt_WebClient
	rtt_CMSIS-Core
	rtt_mavlink
	rtt_utestcases
)

ADD_CUSTOM_COMMAND(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD 
	COMMAND ${CMAKE_OBJCOPY} -O binary ${CMAKE_PROJECT_NAME}.elf rtthread.bin
	COMMAND ${CMAKE_SIZE} ${CMAKE_PROJECT_NAME}.elf
)

# if custom.cmake is exist, add it
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/custom.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/custom.cmake)
endif()
