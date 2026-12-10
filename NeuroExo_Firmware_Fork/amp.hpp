/**
 * PURPOSE: To provide a header file that will allow the transfer and set up of amplifier device used for Brain-eNet project.
 * BY: Lianne SÃ¡nchez-RodrÃ­guez & JosÃ© J. GonzÃ¡lez-EspaÃ±a
 * INSTITUTION: University of Houston
 **/

#ifndef AMP_HPP
#define AMP_HPP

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
#include <math.h>
#include <iostream>
#include <fstream>
#include <string>
#include <list>
#include <chrono>
#include <time.h>
#include "FIR-filter-class/filt.h"
#include <vector>
#include <iomanip>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>

// Socket includes for BLE communication
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

using std::string;
using namespace std;
using namespace Eigen;

/// The following define establishes the SPI bus to be used in the following format (bus.chip_select)
/// Options for buses in the BeagleBone Black Wireless (BBB-W) is 0 & 1.
/// Options for chip_select go from 0-max; depending on GPIO CS that can be accessed.
#define SPI_DEVICE "/dev/spidev1.0"

class Amplifier
{
public:
    /// Global variables to set up the transfer and receiver buffers of length 27. The length was decided because of the specific need for the application.
    uint32_t len_data = 27;
    uint8_t tx_buff_2[27];
    uint8_t rx_buff_2[27];
    uint32_t spi_speed = 16000000;
    int fd;
    int ret;
    struct spi_ioc_transfer trx;
    uint32_t scratch32;

    /// The following arrays are data structures to save the values  brought  in by the receiver buffer. Since the receiver buffers change from instant to instant.
    uint8_t hexes[27] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t postH[27] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    /// gainValues array contains the array gain/amplification values to be divided and map to the hex values in gainHexValues to send through command line.
    int gainValues[7] = {1, 2, 4, 6, 8, 12, 24};
    uint8_t gainHexValues[7] = {0x08, 0x18, 0x28, 0x38, 0x48, 0x58, 0x68};
    int ampEog;
    int ampEeg;

    /// List to save all of the voltages that will later be saved in the final txt file.
    list<string> s;
    // list<VectorXd> filtered;

    /// The following data structures are to save temporarily the hex number to conver to voltages and the voltages themselves for each channel.
    uint8_t num_to_convert[4];
    double voltages[8] = {0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00};
    double filtered_volt[8] = {0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00};

    struct FilterResult
    {
        VectorXd shsh;
        MatrixXd Pt;
        MatrixXd wh;
    };

    /// Nicknames to shorten declaration of matrices
    typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> MatrixXd;
    typedef Eigen::Matrix<double, Eigen::Dynamic, 1> VectorXd;
    typedef Eigen::Matrix<double, 1, Eigen::Dynamic> VectorXd2;
    list<VectorXd> filtered;

    list<int> times;

    VectorXd eeg_data = VectorXd(5, 1);
    VectorXd2 eog_data = VectorXd2(1, 3);

    MatrixXd Pt1 = MatrixXd(3 * 5, 3);

    MatrixXd Pt = Pt1.block<3, 3>(0, 0, 3, 3);
    MatrixXd wh = MatrixXd(3, 32); // Initialize wh matrix

    /// Filter for the specific class instance.
    Filter *filtering;
    Filter *high_pass;

    /// Variable  needed for time accesss for documentation.
    time_t tiempo;
    string r;

    /// Intialize parameters
    double hinf_q_init = 1e-10;
    double hinf_p0_init = 0.5;
    double q = hinf_q_init;
    double gamma = 1.15;

    Amplifier::FilterResult Hinf_RT_Filter_v2016_2_11(VectorXd Yf, VectorXd Rf, double gamma, MatrixXd Pt, MatrixXd wh, double q);
    void changeBuff(uint8_t hex[], int fd, spi_ioc_transfer *transfer);
    void startUpSequence(int fd, spi_ioc_transfer *transfer);
    void toVoltage(uint8_t number[]);
    void startEegStream(int fd, spi_ioc_transfer *transfer);
    void testEegStream(int fd, spi_ioc_transfer *transfer);
    void collectEeg();
    void stopStream(int fd, spi_ioc_transfer *transfer);
    void resumeStream(int fd, spi_ioc_transfer *transfer);
    void measureImpedance(int fd, spi_ioc_transfer *transfer);
    void startAmp();

    /// Helper methods below:
    void startUp();
    void impedance();
    void closeFile();
    void testAmp();

    /// Getters and setters below to change important variables such as amplification of channels:
    void setAmpEog(int amplification);
    int getAmpEog();
    void setAmpEeg(int amplification);
    int getAmpEeg();
    Eigen::MatrixXd FilterVoltage(const Eigen::MatrixXd &voltageMatrix, double LowBound, double HighBound);
    double ConvertToOhms(const Eigen::MatrixXd &matrix);
    double volts[8]; // Stores converted voltages per channel
    void sendCommand(const uint8_t *command);
    const uint8_t *getRawRx() const; // Optional: lets you access rx_buff_2 externally
    Eigen::MatrixXd getRawSampleAsMatrix();
    // Socket communication to Python BLE server
    int pythonSocket;
    bool pythonConnected;

    void connectToPythonServer();
    void sendImpedanceToApp(double impedances[8]);
    void disconnectPython();
    bool impedanceStreamActive = false;
    void stopImpedance();
};
#endif /* amp_hpp */
