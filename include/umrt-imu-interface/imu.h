#ifndef IMU_H
#define IMU_H


#include <iostream>
#include <array> 
#include <cstdint> 
#include <chrono>
#include <cstring>
#include <thread>

/**
 * Manages communication with the Adafruit BN0O5 IMU connected over I2C to the SBC.
 */
class Imu_Interface {
private:
    int fd{-1};
     /**
     * Reads 2 IMU 8-bit register using i2c block read 
     * @param reg_l low register . 
     * @param i2c device file descriptor  
     */

    bool last_read_ok{true};   // Tracks whether the most recent 16-bit register read succeeded


    int16_t read_16_bit_reg(const uint8_t& reg_l); 
    /**
     * Stalls IMU untill gyroscope and accelerometer are fully calibrated
     */


public:
    
    Imu_Interface() = delete;  
      /**
     * Initializes IMU, and begins calibration and device configuration checks
     * @param file_addr file address for the i2c i/o device . 
     * @param slave_addr_param address of the IMU device  
     */
    Imu_Interface(const std::string& file_addr, uint8_t slave_addr_param); 
    Imu_Interface(const Imu_Interface&) = delete;
  
    ~Imu_Interface(); 
    Imu_Interface& operator=(const Imu_Interface&) = delete;

    /**
     * Get scaled magnetometer 3-axis values
     *  @return {mag_x , mag_y, mag_z}
     */ 
    std::array<double, 3> get_mag_xyz(); 


    /**
     * Get raw magnetometer 3-axis values
     *  @return {mag_x , mag_y, mag_z} 
     */  
    std::array<int16_t,3> get_mag_xyz_raw(); 


    /**
     * Get scaled accelerometer 3-axis values
     *  @return {acc_x , acc_y, acc_z} 
     */ 
    std::array<double, 3> get_acc_xyz(); 


    /**
     * Get raw accelerometer 3-axis values
     *  @return {acc_x , acc_y, acc_z} 
     */
    std::array<int16_t,3> get_acc_xyz_raw();


    /**
     * Get scaled gyroscope 3-axis values
     * @return {gyr_x , gyr_y, gyr_z} 
     */ 
    std::array<double, 3> get_gyr_xyz();


    /**
     * Get raw gyroscope 3-axis values
     *  @return {gyr_x , gyr_y, gyr_z} 
     */ 
    std::array<int16_t,3> get_gyr_xyz_raw();


    /**
     * Get scaled linear acceleration 3-axis values
     *  @return {lin_x , lin_y, lin_z} 
     */  
    std::array<double,3> get_lin_acc_xyz(); 


    /**
     * Get raw linear acceleration 3-axis values
     * @return {lin_x , lin_y, lin_z} 
     */ 
    std::array<int16_t,3> get_lin_acc_xyz_raw(); 


    /**
     * Get scaled euler 3-axis values
     * @return {eul_x , eul_y, eul_z} 
     */
    std::array<double,3> get_eul_rph(); 


    /**
     * Get raw euler 3-axis values
     * @return {eul_x , eul_y, eul_z}
     */
    std::array<int16_t,3> get_eul_rph_raw(); 


    /**
     * Get scaled quaternion 4-axis values
     *  @return {quaternion_x , quaternion_y, quaternion_z, quaternion_w}  
     */
    std::array<double,4> get_qua_xyzw(); 

    /**
     * Get raw quaternion 4-axis values
     * @return {quaternion_x , quaternion_y, quaternion_z, quaternion_w}  
     */
    std::array<int16_t,4> get_qua_xyzw_raw();

    /**
     * Get raw pitch
     * @return double value 
     */
    double get_pitch(); 

    /**
     * Get raw roll
     * @return double value 
     */
    double get_roll(); 

    /**
     * Get raw head
     * @return double value 
     */
    double get_head();

    
    bool has_valid_calibration();
    bool read_registers(uint8_t start_register, uint8_t* buffer, uint8_t length);
    bool write_registers(uint8_t start_register, const uint8_t* buffer, uint8_t length);
    bool is_last_read_ok() const { return last_read_ok; }   // Returns false if the most recent 16-bit register read failed after all retries.

};

#endif