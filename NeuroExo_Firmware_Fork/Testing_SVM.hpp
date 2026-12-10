#ifndef TESTING_SVM_HPP
#define TESTING_SVM_HPP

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
#include <filesystem>

using namespace std;
using namespace Eigen;

// -------------------- Model Record structs --------------------
struct performance
{
    int trueNegatives = 0;
    int falseNegatives = 0;
    int truePositives = 0;
    int falsePositives = 0;
    double accuracy = 0.0;
    double precision = 0.0;
    double f_score = 0.0;
};

struct hyperParameters
{
    string kernelType;
    MatrixXd alpha_idx;
    MatrixXd training_idx;
    MatrixXd label_idx;
    MatrixXd w;
    double b = 0.0;
    performance performance_i;
    double gamma_opt = 0.0;
    double C_opt = 0.0;
};

struct modelRecord
{
    hyperParameters hyperParameters_i;
    int windowSize = 0;
    double doubVal = 0.0;
    MatrixXd dataBuffer;
};

// -------------------- Testing Class Definition --------------------
class Testing
{
public:
    /// Nicknames to shorten declaration of matrices
    typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> MatrixXd;
    typedef Eigen::Matrix<double, Eigen::Dynamic, 1> VectorXd;
    typedef Eigen::Matrix<double, 1, Eigen::Dynamic> VectorXd2;

    // Internal Values
    // std::atomic<bool> impedanceComplete{false}; // IMPORTANT TODO: REMOVE ONCE TEST IS OVER
    std::atomic<bool> protocolComplete{false};
    double maxPosition = 0;
    vector<double> targetArray;
    double curLvl;
    int Task;
    int windowSize;
    vector<int> Channel_selection;
    modelRecord optimalModelParameters;
    hyperParameters hyperP;
    vector<vector<double>> timeArray;
    vector<double> timeWindow;
    vector<vector<double>> covMatrix;
    vector<double> goEpochMeans;
    std::filesystem::path resultingFolderPath;

    //--------------------------------------------------------------------------------------------------

    // Main functions
    void executeModule(); // Starts execution of the testing svm module, creates threads for parallel execution of certain submodules
    void endModule();     // Stop execution of testing svm module, stops all threads and closes channels
    // SubModules + Helper Functions -----------------------------------------------
    // SUBMODULES
    void grabTargetLevelMode();
    void openOptimalModel();
    void openSaveFolder();
    void saveTestingData();
    void grabOptimalModelParams();
    void predictOnWindow();
    void protocolTesting();
    void spatialMean();
    // HELPERS
    vector<double> computeTargetsArray();
    double getRandomNum(int max);
    MatrixXd parse1DArray(const string &arrayStr);
    MatrixXd parse2DArray(const string &arrayStr);
    // MatrixXd extractRowsByIndices(const MatrixXd &matrix, const MatrixXd &indices);
    double calcLevel(string LEVEL, string MODE);
    vector<string> getFiles(std::filesystem::path path);
    void debugModuleMode();

    void synchronEnable(); // added 1/22/26 for iPad test
    void synchronDisable();
    //--------------------------------------------------------------------------------------

    // Object handle to access hardware interface functions
    Hardware_Interface hI;

private:
    std::atomic<bool> running{false};
    bool debug = false;
    std::atomic<bool> criticalError{false};
    std::vector<std::thread> threads;
    bool synchronTest = false; // added 1/22/26 to use for iPad test -> turns off some modules
    // EEG Channel Connections
    Channel<Eigen::MatrixXd> filterToSpatialMean;
    Channel<Eigen::MatrixXd> filterToSaveTestData;
    Channel<Eigen::MatrixXd> spatialMeanToPredictOnWindow;
};

#endif // TESTING_SVM_HPP