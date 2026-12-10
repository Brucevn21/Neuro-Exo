#ifndef CALIBRATION_COLLECTION_HPP
#define CALIBRATION_COLLECTION_HPP

#include <cstdint>
#include <string>
#include <list>
#include <linux/spi/spidev.h>
#include "FIR-filter-class/filt.h"
#include <eigen3/Eigen/Dense>
#include <vector>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <eigen3/Eigen/Core>
#include "channel.hpp"            //contains class to act as EEG channel between submodules
#include "Hardware_Interface.hpp" //contains class with common functions used to collect EEG/impedance data, set up arm, debug eeg/arm
#include <thread>
#include <future>
#include <atomic>
#define SPI_DEVICE "/dev/spidev1.0"

using namespace std;
using namespace Eigen;

class Calibration
{
public:
    /// Nicknames to shorten declaration of matrices
    typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> MatrixXd;
    typedef Eigen::Matrix<double, Eigen::Dynamic, 1> VectorXd;
    typedef Eigen::Matrix<double, 1, Eigen::Dynamic> VectorXd2;

    // Internal Values
    double maxPosition;
    int samplingRate = 50;
    // std::atomic<bool> impedanceComplete{false}; // ONLY FOR TEST
    std::atomic<bool> protocolComplete{false};
    //  Submodules-----------------------------------------------------------
    void Protocol_Calibration();
    void saveCalibrationData();
    // Helpers
    vector<double> computeTargetsArray();
    double getRandomNum(int max);
    vector<string> getFiles(std::filesystem::path path);
    //--------------------------------------------------------------------------------

    // Execution functions---------------
    void executeModule();
    void endModule();
    //-------------------------------------------

    // Debug function
    void debugModuleMode();

    // Object handle to access hardware interface functions
    Hardware_Interface hI;

private:
    std::atomic<bool> running{false};
    bool debug = false;
    std::vector<std::thread> threads;
    // EEG Channel Connections
    Channel<Eigen::MatrixXd> filterToSaveCal;
};

#endif // CALIBRATION_COLLECTION_HPP