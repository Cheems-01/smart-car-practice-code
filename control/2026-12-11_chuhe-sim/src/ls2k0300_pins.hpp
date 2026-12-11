#pragma once

// SeekFree LS2K0300 motherboard V2.0, schematic sheet 3.
// Numbers are SoC Pxx signal numbers. Linux device IDs are assigned by the BSP.
namespace ls2k0300 {
struct MotorPins { int dir, pwm; };
struct EncoderPins { int a, b; };
struct SpiPins { int sck, mosi, miso, cs; };

constexpr MotorPins brushed_motor_1{73, 86};
constexpr MotorPins brushed_motor_2{76, 87};
constexpr EncoderPins encoder_1{28, 29};
constexpr EncoderPins encoder_2{34, 35};
constexpr SpiPins imu_spi{60, 62, 61, 63};
constexpr int imu_int1 = 25;
constexpr int imu_int2 = 27;
constexpr int keys[] = {77, 78, 79, 80};
constexpr int display_sck = 82, display_mosi = 84, display_rst = 81;
constexpr int display_dc = 74, display_cs = 85, display_blk = 75;
}
