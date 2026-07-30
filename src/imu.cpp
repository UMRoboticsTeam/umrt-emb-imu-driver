#include "imu.h"
#include <boost/log/trivial.hpp>
#include <fcntl.h>
#include <stdexcept> 
#include <sys/ioctl.h>
#include "register_map.h"
extern "C" {
    #include <linux/i2c-dev.h>
    #include <i2c/smbus.h>
}

using std::int16_t;
using std::uint32_t;
using std::uint8_t;
using std::runtime_error; 

Imu_Interface::Imu_Interface(const std::string& file_addr, uint8_t slave_addr) {
    fd = open(file_addr.c_str(), O_RDWR);
    if (fd < 0) {
        BOOST_LOG_TRIVIAL(error) << "[x] i2c file not found, using " << file_addr;
        throw runtime_error("[x] could not find i2c file");
    }

    // Set slave address
    if (ioctl(fd, I2C_SLAVE, slave_addr) < 0) {
        BOOST_LOG_TRIVIAL(error) << "[x] Could not set I2C slave address";
        throw runtime_error("[x] could not set I2C slave address");
    }

    // Verify chip ID
    int32_t chip_id = i2c_smbus_read_byte_data(fd, CHIP_ID_REG);
    if (chip_id != CHIP_ID_VAL) {
        BOOST_LOG_TRIVIAL(error) << "[x] Invalid chip ID: " << (int)chip_id << ", expected " << CHIP_ID_VAL;
        throw runtime_error("[x] Invalid chip ID for imu sensor");
    }

    // Perform power-on reset
    if (i2c_smbus_write_byte_data(fd, SYS_TRIGGER_REG, SYS_TRIGGER_RESET_VALUE) < 0) {
        BOOST_LOG_TRIVIAL(error) << "[x] Failed to trigger IMU reset";
        throw runtime_error("[x] failed to trigger IMU reset");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(650)); // Wait for reset

    // Set operating mode to IMU
    if (i2c_smbus_write_byte_data(fd, OPR_MODE_REG, OPR_MODE_IMU) < 0) {
        BOOST_LOG_TRIVIAL(error) << "[x] Failed to set IMU operating mode";
        throw runtime_error("[x] failed to set IMU operating mode");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(650)); // Wait for mode switch

    BOOST_LOG_TRIVIAL(info) << "[o] IMU calibration complete";
}

Imu_Interface::~Imu_Interface() {
    if(fd >= 0){
        close(fd);   
    }
    fd = -1; 
}

bool Imu_Interface::has_valid_calibration()
{
    int32_t c = i2c_smbus_read_byte_data(fd, CALIB_STAT_REG);
    if (c < 0) return false;

    // uint8_t sys  = (c >> 6) & 0x03;
    uint8_t gyr  = (c >> 4) & 0x03;
    uint8_t acc  = (c >> 2) & 0x03;
    // uint8_t mag  = (c >> 0) & 0x03;

    return (gyr == 3 && acc == 3);
}


bool Imu_Interface::read_registers(uint8_t start_register, uint8_t* buffer, uint8_t length){
    int result = i2c_smbus_read_i2c_block_data(fd, start_register, length, buffer);
    return result == length;
}


bool Imu_Interface::write_registers(uint8_t start_register, const uint8_t* buffer, uint8_t length){
    int result = i2c_smbus_write_i2c_block_data(fd, start_register, length, const_cast<uint8_t*>(buffer));
    return result >= 0;
}

int16_t Imu_Interface::read_16_bit_reg(const uint8_t& reg_l) {
    if(fd == -1){
         BOOST_LOG_TRIVIAL(error) << "[x] i2c file not found, using fd:"<<fd; 
         throw runtime_error("[x] i2c file not found, using fd:"); 
    }
    size_t retries{3};
    uint8_t val[2]; 
    for(size_t i{}; i< retries; i++) {   //retry i2c read n times then report fail 
        int testval = i2c_smbus_read_i2c_block_data(fd,reg_l,2,val); 
        if (testval==2){ 
            last_read_ok = true;   // This read succeeded       
            return (static_cast<int16_t>((val[1]) << 8) | val[0]);
        }
        BOOST_LOG_TRIVIAL(warning) << "[o] I2C block read retry starting from register" << (int)reg_l;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    BOOST_LOG_TRIVIAL(error) << "[x] Failed to read registers ";
    last_read_ok = false;   // All retries exhausted, this read failed
    return 0;
}

std::array<int16_t,3> Imu_Interface::get_mag_xyz_raw() {
    int16_t mag_x_full{read_16_bit_reg(MAG_X_REG_L)}; 
    int16_t mag_y_full{read_16_bit_reg(MAG_Y_REG_L)}; 
    int16_t mag_z_full{read_16_bit_reg(MAG_Z_REG_L)}; 
    std::array<int16_t, 3> mag_xyz_raw{mag_x_full, mag_y_full, mag_z_full};
    return mag_xyz_raw; 
}

std::array<double,3> Imu_Interface::get_mag_xyz(){
    std::array<int16_t,3> raw_mag = get_mag_xyz_raw(); 
    std::array<double,3> scaled_mag{raw_mag[0]*MAG_SCALE_VAL,raw_mag[1]*MAG_SCALE_VAL,raw_mag[2]*MAG_SCALE_VAL}; 
    return scaled_mag; 
}

std::array<int16_t,3> Imu_Interface::get_acc_xyz_raw() {
    int16_t acc_x_full{read_16_bit_reg(ACC_X_REG_L)}; 
    int16_t acc_y_full{read_16_bit_reg(ACC_Y_REG_L)}; 
    int16_t acc_z_full{read_16_bit_reg(ACC_Z_REG_L)}; 
    std::array<int16_t, 3> acc_xyz_raw{acc_x_full, acc_y_full, acc_z_full};
    return acc_xyz_raw; 
}

std::array<double,3> Imu_Interface::get_acc_xyz(){
    std::array<int16_t,3> raw_acc = get_acc_xyz_raw(); 
    std::array<double,3> scaled_acc = {raw_acc[0]*ACC_SCALE_VAL,raw_acc[1]*ACC_SCALE_VAL,raw_acc[2]*ACC_SCALE_VAL}; 
    return scaled_acc; 
}

std::array<int16_t,3> Imu_Interface::get_gyr_xyz_raw() {
    int16_t gyr_x_full{read_16_bit_reg(GYR_X_REG_L)};  
    int16_t gyr_y_full{read_16_bit_reg(GYR_Y_REG_L)};  
    int16_t gyr_z_full{read_16_bit_reg(GYR_Z_REG_L)};  
    std::array<int16_t, 3> gyr_xyz_raw{gyr_x_full, gyr_y_full, gyr_z_full};
    return gyr_xyz_raw; 
}

std::array<double,3> Imu_Interface::get_gyr_xyz(){
    std::array<int16_t,3> raw_gyr{get_gyr_xyz_raw()}; 
    std::array<double,3> scaled_gyr{raw_gyr[0]*GYR_SCALE_VAL,raw_gyr[1]*GYR_SCALE_VAL,raw_gyr[2]*GYR_SCALE_VAL}; 
    return scaled_gyr; 
}


std::array<int16_t,3> Imu_Interface::get_lin_acc_xyz_raw() {
    int16_t lin_acc_x_full{read_16_bit_reg(LIN_ACC_X_REG_L)}; 
    int16_t lin_acc_y_full{read_16_bit_reg(LIN_ACC_Y_REG_L)}; 
    int16_t lin_acc_z_full{read_16_bit_reg(LIN_ACC_Z_REG_L)}; 
    std::array<int16_t, 3> lin_acc_xyz_raw{lin_acc_x_full, lin_acc_y_full, lin_acc_z_full};
    return lin_acc_xyz_raw; 

}

std::array<double,3> Imu_Interface::get_lin_acc_xyz(){
    std::array<int16_t,3> raw_lin_acc{get_lin_acc_xyz_raw()}; 
    std::array<double,3> scaled_lin_acc{raw_lin_acc[0]*ACC_SCALE_VAL,raw_lin_acc[1]*ACC_SCALE_VAL,raw_lin_acc[2]*ACC_SCALE_VAL}; 
    return scaled_lin_acc; 
}

std::array<int16_t,4> Imu_Interface::get_qua_xyzw_raw(){
    int16_t qua_x_full{read_16_bit_reg(QUA_X_REG_L)}; 
    int16_t qua_y_full{read_16_bit_reg(QUA_Y_REG_L)}; 
    int16_t qua_z_full{read_16_bit_reg(QUA_Z_REG_L)}; 
    int16_t qua_w_full{read_16_bit_reg(QUA_W_REG_L)}; 
    std::array<int16_t, 4> qua_xyzw_raw{qua_x_full, qua_y_full, qua_z_full, qua_w_full};
    return qua_xyzw_raw; 
}

std::array<double,4> Imu_Interface::get_qua_xyzw(){
    std::array<int16_t,4> raw_qua_xyzw{get_qua_xyzw_raw()}; 
    std::array<double,4> scaled_qua_xyzw{raw_qua_xyzw[0]/QUAT_SCALE_VAL,raw_qua_xyzw[1]/QUAT_SCALE_VAL,raw_qua_xyzw[2]/QUAT_SCALE_VAL,raw_qua_xyzw[3]/QUAT_SCALE_VAL}; 
    return scaled_qua_xyzw; 
}

std::array<int16_t,3> Imu_Interface::get_eul_rph_raw(){
    int16_t eul_roll_full{read_16_bit_reg(EUL_ROLL_REG_L)}; 
    int16_t eul_pitch_full{read_16_bit_reg(EUL_PITCH_REG_L)}; 
    int16_t eul_head_full{read_16_bit_reg(EUL_HEAD_REG_L)};  
    std::array<int16_t, 3> eul_rph_raw{eul_roll_full, eul_pitch_full, eul_head_full};
    return eul_rph_raw; 
}

std::array<double,3> Imu_Interface::get_eul_rph(){
    std::array<int16_t,3> raw_eul_rph{get_eul_rph_raw()}; 
    std::array<double,3> scaled_eul_rph{raw_eul_rph[0]*EUL_SCALE_VAL,raw_eul_rph[1]*EUL_SCALE_VAL,raw_eul_rph[2]*EUL_SCALE_VAL}; 
    return scaled_eul_rph; 
}

double Imu_Interface::get_roll() {
    int16_t roll_full{read_16_bit_reg(EUL_ROLL_REG_L)};
    double roll_deg{roll_full * EUL_SCALE_VAL}; // Convert to degrees
    return roll_deg;
}

double Imu_Interface::get_pitch() {
    int16_t pitch_full{read_16_bit_reg(EUL_PITCH_REG_L)};
    double pitch_deg{pitch_full * EUL_SCALE_VAL}; // Convert to degrees
    return pitch_deg;
}

double Imu_Interface::get_head() {
    int16_t head_full{read_16_bit_reg(EUL_HEAD_REG_L)};
    double head_deg{head_full * EUL_SCALE_VAL}; // Convert to degrees
    return head_deg;
}

