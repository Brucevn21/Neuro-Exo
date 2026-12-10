/**
 * PURPOSE: To provide a header file that will allow the transfer and set up of IMU device used for Brain-eNet project.
 * BY: Lianne Sánchez-Rodríguez & José J. González-España
 * INSTITUTION: University of Houston
 **/

#ifndef imu_hpp
#define imu_hpp

/// The includes below are needed to compile and execute all the methods in the class.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <linux/ioctl.h>
#include <linux/types.h>
#include <linux/spi/spidev.h>
#include <string>
#include <iostream>
#include <fstream>
#include <list>
#include <time.h>
using std::string;
using namespace std;

/// The following define establishes the SPI bus to be used in the following format (bus.chip_select)
/// Options for buses in the BeagleBone Black Wireless (BBB-W) is 0 & 1.
/// Options for chip_select go from 0-max; depending on GPIO CS that can be accessed.
#define SPI_DEVICE_2 "/dev/spidev1.1"

class Imu
{
public:
    /// Global variables to set up the transfer and receiver buffers of length 13. The length was decided because of the specific need for the application
    uint32_t len_data = 13;
    uint8_t tx_buff_2[13];
    uint8_t rx_buff_2[13];
    uint8_t class_buff[13];
    int32_t spi_speed = 15000000;
    uint32_t scratch32;
    struct spi_ioc_transfer trx;
    int fs;
    int ret;

    /// The following arrays are data structures to save the values brought and sent to the receiver buffer. Since the receiver buffers change from instant to instant.
    uint8_t hexes[13] = {0x06, 0xC1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    /// List to save all of the voltages that will later be saved in the final txt file. String variables to save temporarily the different string values of data.
    list<string> s = {};
    string result;
    string r;

    /// Variables to save the accelerometer and gyroscope sentivities.
    float sensAcc;
    float sensGyr;

    /// Variable  needed for time accesss for documentation.
    time_t tiempo;

    /// Main functionality methods below:
    void changeBuff(uint8_t hex[], int fs, spi_ioc_transfer *transfer, uint8_t tx[], uint8_t rx[]);
    void imuSetUp(uint8_t rx_buff_2[], uint8_t tx_buff_2[], int fs, spi_ioc_transfer *transfer);
    void collectData(uint8_t rx_buff_2[], uint8_t tx_buff_2[], int fs, spi_ioc_transfer *transfer);
    string transform();
    void startImu();

    /// Helper methods below:
    void imuSet();
    void collect();
    void closeFile();

    /// Below are the setters and getters for specific sensotivity variables.
    void setSensGyr(float sensitivity);
    float getSensGyr();
    void setSensAcc(float sensitivity);
    float getSensAcc();
};
#endif /* imu_hpp */
