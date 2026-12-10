/**
 * PURPOSE: To provide a class that will allow the transfer and set up of IMU device used for Brain-eNet project.
 * BY: Lianne Sánchez-Rodríguez & José J. González-España
 * INSTITUTION: University of Houston
 **/

/// The includes below are needed to compile and execute all the methods in the class.
// #include <stdio.h>
// #include <stdlib.h>
// #include <string.h>
// #include <stdint.h>
// #include <errno.h>
// #include <fcntl.h>
// #include <unistd.h>
// #include <sys/ioctl.h>
// #include <sys/stat.h>
// #include <linux/ioctl.h>
// #include <linux/types.h>
// #include <linux/spi/spidev.h>
// #include <string>
// #include <iostream>
// #include <fstream>
// #include <list>
// #include <time.h>
#include "imu.hpp"
// using std::string;
// using namespace std;

/// The following define establishes the SPI bus to be used in the following format (bus.chip_select)
/// Options for buses in the BeagleBone Black Wireless (BBB-W) is 0 & 1.
/// Options for chip_select go from 0-max; depending on GPIO CS that can be accessed.
// #define SPI_DEVICE_2          "/dev/spidev1.1"

// class Imu{

// public:

/// Global variables to set up the transfer and receiver buffers of length 13. The length was decided because of the specific need for the application
//  uint32_t len_data = 13;
// uint8_t tx_buff_2[len_data];
// uint8_t rx_buff_2[len_data];
//  uint8_t class_buff[len_data];
//  uint32_t spi_speed = 15000000;
//  uint32_t scratch32;
// struct spi_ioc_transfer trx;
// int fs;
// int ret;

/// The following arrays are data structures to save the values brought and sent to the receiver buffer. Since the receiver buffers change from instant to instant.
// uint8_t hexes[len_data] = {0x06, 0xC1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

/// List to save all of the voltages that will later be saved in the final txt file. String variables to save temporarily the different string values of data.
//  list<string> s = {};
//  string result;
//   string r;

/// Variables to save the accelerometer and gyroscope sentivities.
// float sensAcc;
// float sensGyr;

/// Variable  needed for time accesss for documentation.
//  time_t tiempo;

/***
 * METHOD: The changeBuff() method is used to communicate via SPI to the amplifier using the command ioctl.
 * PARAMETERS:  uint8_t hex[] - Array that has all the values to be communicated to the amplifier.
 *              int fs - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * 				uint8_t tx[] - transfer buffer
 * 				uint8_t rx[] - receiver buffer
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Imu::changeBuff(uint8_t hex[], int fs, spi_ioc_transfer *transfer, uint8_t tx[], uint8_t rx[])
{
  /// The printf statement clears the buffer to be able to send and print the items.
  printf("\r\n");

  /// For loop to move into transfer buffer the hexadecimals needed to be transferred.
  for (int l = 0; l < len_data; l++)
  {
    tx[l] = hex[l];
  }

  /// "ioctl" is a system call for device specific input/output. This will transfer into the device the data.
  ioctl(fs, SPI_IOC_MESSAGE(1), transfer);
}

/***
 * METHOD: The imuSetUp() method executes the commands needed to set up the IMU.
 * PARAMETERS:  uint8_t rx_buff_2[] - receiver buffer
 * 				uint8_t tx_buff_2[] - transfer buffer
 *              int fs - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Imu::imuSetUp(uint8_t rx_buff_2[], uint8_t tx_buff_2[], int fs, spi_ioc_transfer *transfer)
{
  /// The sequence is to write operation on register 0x06: Reset device and put it in sleep mode. Allows system to select best clock source.
  hexes[0] = 0x06;
  hexes[1] = 0xC1;
  changeBuff(hexes, fs, transfer, tx_buff_2, rx_buff_2);
  sleep(0.05);

  /// The sequence is to read operation from reguster 0x06. The expected value would be 0x41.
  hexes[0] = 0x86;
  hexes[1] = 0x00;
  changeBuff(hexes, fs, transfer, tx_buff_2, rx_buff_2);
  sleep(0.05);

  /// The sequence is to write operation on register 0x06: Wake up the chip. Let system select best clock source
  hexes[0] = 0x06;
  hexes[1] = 0x01;
  changeBuff(hexes, fs, transfer, tx_buff_2, rx_buff_2);
  sleep(0.05);

  /// The sequence is to read operation from reguster 0x06. The expected value would be 0x01.
  hexes[0] = 0x86;
  hexes[1] = 0x00;
  changeBuff(hexes, fs, transfer, tx_buff_2, rx_buff_2);
  sleep(0.05);
}

/***
 * METHOD: The collectData() method executes the commands needed to collect the IMU data via the SPI bus. Later calls the transform() method to change the data from hexadecimal to decimal values.
 * PARAMETERS:  uint8_t rx_buff_2[] - receiver buffer
 * 				uint8_t tx_buff_2[] - transfer buffer
 *              int fs - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Imu::collectData(uint8_t rx_buff_2[], uint8_t tx_buff_2[], int fs, spi_ioc_transfer *transfer)
{
  /// For IMU this command needs to be sent all at once (Read operation starting in register 2D, which corresponds to ACCEL_XOUT_H, and going until register 38 GYRO_ZOUT_L.
  hexes[0] = 0xAD;
  hexes[1] = 0x00;

  /// Transfer the data from hexes to transfer data buffer.
  for (int l = 0; l < len_data; l++)
  {
    tx_buff_2[l] = hexes[l];
  }

  /// "ioctl" is a system call for device specific input/output. This will transfer into the device the data.
  ioctl(fs, SPI_IOC_MESSAGE(1), transfer);

  /// The value is pushed into the list after being transformed.
  s.push_back(transform());
}

/***
 * METHOD: The transform() method transforms a 2 byte hexadecimal number into a decimal number using the 2's complement method.
 * PARAMETERS:  None
 * RETURN: This method returns a string with all the values.
 ***/
string Imu::transform()
{
  /// Local variables that will temporarily save hexadecimal values, decimal conversions, gyroscope, accelerometer, and indexes for results array.
  uint16_t hex;
  uint16_t hexadecimal;
  int dec;
  float gyr_acc[6];
  int index = 0;

  for (int i = 1; i <= 12; i = i + 2)
  {
    /// Accessing the receiver buffers by shifting it with the symbol "<<" and concatenating "|" the two hexadecimal numbers to create one.
    hex = rx_buff_2[i] << 8 | rx_buff_2[i + 1];

    /// If/else statement to define whether the number is negative or positive looking at the Most Signitificant Bit.
    if (rx_buff_2[i] > 0x7F)
    {
      /// We perform a 2's complement by calculating the inverse of the hexadecimal and addition of one.
      hexadecimal = ~hex + 1;

      /// We cast the hexadecimal inyo an integer for the decimal.
      dec = (int)hexadecimal;

      /// Multiply the number by -1 since we decided that the number os negatove.
      dec = dec * -1;
    }
    else
    {
      /// If the number is positive no changes need to be made.
      hexadecimal = hex;
      dec = (int)hexadecimal;
    }

    /// This if/else statement is to decide the sensitivity whether that is from the accelerometer or the gyroscope and add them to the list of gyroscopes and accelerometer values.
    if (i > 6)
    {
      gyr_acc[index] = dec / this->sensGyr;
    }
    else
    {
      gyr_acc[index] = dec / this->sensAcc;
    }
    index++;
  }

  //// Getting time variables to add to the string.
  //	tiempo = time(NULL);
  //	r = ctime(&tiempo);

  /// Concatenation of string value of gyroscope and accelerometer into a string and time of the data taken.
  result = "IMU: " + std::to_string(gyr_acc[0]) + " " + std::to_string(gyr_acc[1]) + " " + std::to_string(gyr_acc[2]) + " " + std::to_string(gyr_acc[3]) + " " + std::to_string(gyr_acc[4]) + " " + std::to_string(gyr_acc[5]) + " "; //+ r;
  return result;
}

/***
 * METHOD: The startImu() method is the start and set up the SPI bus and file.
 * PARAMETERS:  None
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Imu::startImu()
{
  /// Define the transfer buffers for SPI communication.
  trx.tx_buf = (unsigned long)tx_buff_2;
  trx.rx_buf = (unsigned long)rx_buff_2;

  /// Define the bits per word, speed, delay, and length of the SPI communication buffers.
  trx.bits_per_word = 0;
  trx.speed_hz = spi_speed;
  trx.delay_usecs = 0;
  trx.len = len_data;

  /// Open the file where SPI communication buffer will happen in.
  fs = open(SPI_DEVICE_2, O_RDWR);

  /// The if statement returns whether the file/buffer pointer can be accessed or not. If not an error might come up.
  if (fs < 0)
  {
    printf("Could not open the SPI device...\r\n");
    exit(EXIT_FAILURE);
  }

  /// The if statement is to check if the read mode can be accessed. If not error will be shown in terminal.
  ret = ioctl(fs, SPI_IOC_RD_MODE32, &scratch32);
  if (ret != 0)
  {
    printf("Could not read SPI mode...\r\n");
    close(fs);
    exit(EXIT_FAILURE);
  }

  /// The following statements are to set up writing mode for SPI bus. If not error will show up in the terminal.
  scratch32 |= SPI_MODE_0;
  ret = ioctl(fs, SPI_IOC_WR_MODE32, &scratch32);
  if (ret != 0)
  {
    printf("Could not write SPI mode...\r\n");
    close(fs);
    exit(EXIT_FAILURE);
  }

  /// The statements below are to verify if the speed of the buffer can be observed. If not error will show up in terminal.
  ret = ioctl(fs, SPI_IOC_RD_MAX_SPEED_HZ, &scratch32);
  if (ret != 0)
  {
    printf("Could not read the SPI max speed...\r\n");
    close(fs);
    exit(EXIT_FAILURE);
  }

  /// The statement is to write the SPI speed. If not possible the error will show up in the terminal.
  scratch32 = 15000000;
  ret = ioctl(fs, SPI_IOC_WR_MAX_SPEED_HZ, &scratch32);
  if (ret != 0)
  {
    printf("Could not write the SPI max speed...\r\n");
    close(fs);
    exit(EXIT_FAILURE);
  }
}

/***
 * METHOD: The imuSet() method is a helper method that calls imuSetUp().
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Imu::imuSet()
{
  imuSetUp(rx_buff_2, tx_buff_2, fs, &trx);
}

/***
 * METHOD: The collect() method is a helper method that calls collectData().
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Imu::collect()
{
  collectData(rx_buff_2, tx_buff_2, fs, &trx);
}

/***
 * METHOD: The closeFile() method is a helper method that closes the SPI file.
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Imu::closeFile()
{
  close(fs);
}

/***
 * METHOD: The setSensGyr() setter method to change the gyroscope sensitivity.
 * PARAMETERS:  float sensitivity - float that establishes the sensitivity of the gyroscope.
 * RETURN: None
 ***/
void Imu::setSensGyr(float sensitivity)
{
  this->sensGyr = sensitivity;
}

/***
 * METHOD: The setSensGyr() getter method to access  the gyroscope's sensitivity.
 * PARAMETERS:	None
 * RETURN: The sensitivity of the gyroscope.
 ***/
float Imu::getSensGyr()
{
  return this->sensGyr;
}

/***
 * METHOD: The setSensAcc() setter method to change the acceleremoter sensitivity.
 * PARAMETERS:  float sensitivity - float that establishes the sensitivity of the acceleremoter.
 * RETURN: None
 ***/
void Imu::setSensAcc(float sensitivity)
{
  this->sensAcc = sensitivity;
}

/***
 * METHOD: The setSensAcc() getter method to access  the accelerometer's sensitivity.
 * PARAMETERS:	None
 * RETURN: The sensitivity of the accelerometer.
 ***/
float Imu::getSensAcc()
{
  return this->sensAcc;
}

//};
