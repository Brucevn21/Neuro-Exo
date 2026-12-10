#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <iostream>
#include <cstdio>
#include "FIR-filter-class/filt.h"
#include "Testing_SVM.hpp"
#include "globalVariables.hpp" //includes global variable struct
#include <string>
#include <iomanip>
#include <sstream>
#include <regex>
#include <vector>
#include <algorithm> // for std::remove
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <errno.h>
#include <random>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <chrono>  // For std::chrono
#include <cstdlib> // for rand() and srand()
#include <ctime>   // for time()
#include <stdint.h>
using namespace std;

// Name: Grab Target Level Mode
// Desc: Computes the values of curLvl, MODE(X), Task, targetArray, and HAND(X)
void Testing::grabTargetLevelMode()
{
    cout << "[RUNNING] Grab Target Level Mode" << endl;
    // Inputs
    // int errorIn;
    // Outputs
    // int errorOut;

    // Determine current level output
    if (gV.MODE == "assistive" || gV.MODE == "resistive")
    {
        curLvl = calcLevel(gV.LEVEL, gV.MODE);
    }
    else //(gV.MODE == "follow") // default
    {
        curLvl = 1.5;
    }

    // Compute Target Array
    targetArray = computeTargetsArray();

    // Compute Task int output
    if (gV.TASK == "tracking") // default
        Task = 0;
    else if (gV.TASK == "flexion")
        Task = 3;
    else if (gV.TASK == "extension")
        Task = 2;
    else if (gV.TASK == "centerout")
        Task = 1;
}

// Name: Open Optimal Model
// Desc: Opens the optimal model csv file created after an SVM has been trained.
void Testing::openOptimalModel()
{
    cout << "[RUNNING] Open Optimal Model" << endl;
    // Inputs
    // int errorIn;

    // Outputs
    // int errorOut;

    // Path (constant property)
    filesystem::path path = "/home/debian/Desktop/subject_model";

    // Get list of files from path
    vector<string> files;
    files = getFiles(path); // files ordered as newest to oldest so take 0th index

    // Reverse array/vector     -> no need to do this anymore
    // reverse(files.begin(), files.end());

    // Get file at 0 index of vector
    string zeroIndexFile;
    if (files.size() != 0)
        zeroIndexFile = files[0];
    else
        throw std::runtime_error("Failed to find a open optimal file in: " + path.string());

    // Compute appended path
    filesystem::path appendedPath = path / zeroIndexFile;
    cout << "[openOptimalModel] Reading from the following file: " << appendedPath << endl;

    // Get sub string within the file name containing information on which channels are active
    size_t lastUnderscore = zeroIndexFile.rfind('_');
    size_t secondLastUnderscore = zeroIndexFile.rfind('_', lastUnderscore - 1);

    // Extract substring between the last two underscores
    string channels = zeroIndexFile.substr(secondLastUnderscore + 1, lastUnderscore - secondLastUnderscore - 1);

    // For loop to compute Channel_selection output (5 iterations)
    for (int i = 0; i < 5; i++)
    {
        if (stoi(channels.substr(i, 1)) == 1)
        {
            Channel_selection.push_back(i);
        }
    }

    // Open csv file and read data values -> set them in modelRecord instance : optimalModelParameters
    ifstream inFile(appendedPath);
    if (!inFile.is_open())
        throw runtime_error("Failed to open file: " + appendedPath.string());
    string line;
    // Disregard first line
    getline(inFile, line);
    MatrixXd trainingIndices;
    MatrixXd vectors;
    optimalModelParameters.windowSize = 20; // DEFAULT value
    while (getline(inFile, line))
    {
        stringstream ss(line);
        string section = "", parameter = "", value = "";
        // parse line
        getline(ss, section, ',');
        getline(ss, parameter, ',');
        getline(ss, value); // rest of line

        // remove whitespace
        value.erase(0, value.find_first_not_of(" \t\n\r"));
        value.erase(value.find_last_not_of(" \t\n\r") + 1);

        if (parameter == "Kernel Type")
            optimalModelParameters.hyperParameters_i.kernelType = value;
        else if (parameter == "C_opt")
            optimalModelParameters.hyperParameters_i.C_opt = stod(value);
        else if (parameter == "gamma_opt")
            optimalModelParameters.hyperParameters_i.gamma_opt = stod(value);
        else if (parameter == "Accuracy")
            optimalModelParameters.hyperParameters_i.performance_i.accuracy = stod(value);
        else if (parameter == "Precision")
            optimalModelParameters.hyperParameters_i.performance_i.precision = stod(value);
        else if (parameter == "F-score")
            optimalModelParameters.hyperParameters_i.performance_i.f_score = stod(value);
        else if (parameter == "True Negatives")
            optimalModelParameters.hyperParameters_i.performance_i.trueNegatives = stoi(value);
        else if (parameter == "False Negatives")
            optimalModelParameters.hyperParameters_i.performance_i.falseNegatives = stoi(value);
        else if (parameter == "True Positives")
            optimalModelParameters.hyperParameters_i.performance_i.truePositives = stoi(value);
        else if (parameter == "False Positives")
            optimalModelParameters.hyperParameters_i.performance_i.falsePositives = stoi(value);
        else if (parameter == "w (coef_)")
            optimalModelParameters.hyperParameters_i.w = parse1DArray(value);
        else if (parameter == "Vectors")
            vectors = parse2DArray(value);
        else if (parameter == "b (intercept_)")
        {
            string bVal = value;                          // fail safe
            if (value.size() > 2)                         // more than 2 characters
                bVal = value.substr(1, value.size() - 2); // remove brackets, should just be a singular number such as [123.23]
            optimalModelParameters.hyperParameters_i.b = stod(bVal);
        }
        else if (parameter == "label_idx")
            optimalModelParameters.hyperParameters_i.label_idx = parse1DArray(value);
        // else if (parameter == "training_idx")
        //     trainingIndices = parse1DArray(value);
        else if (parameter == "alpha_idx")
            optimalModelParameters.hyperParameters_i.alpha_idx = parse1DArray(value);
        else if (parameter == "After outlier removal")
            optimalModelParameters.dataBuffer = parse2DArray(value);
    }

    // Extract the training vectors
    // if (vectors.rows() > 0 && trainingIndices.rows() > 0)
    // {
    //     optimalModelParameters.hyperParameters_i.training_idx = extractRowsByIndices(vectors, trainingIndices);
    // }

    // Now setting training_idx equal to the support vector
    optimalModelParameters.hyperParameters_i.training_idx = vectors;
}

// Name: Open Save Folder
// Desc: Creates a (Block) save folder to store testing data results after therapy trials have concluded.
void Testing::openSaveFolder()
{
    cout << "[RUNNING] Open Save Folder" << endl;
    //  Inputs

    filesystem::path saveFolderPath = "/home/debian/Desktop/subject_test"; // placed outside of this submodule and in testing_svm case
    if (synchronTest)
        saveFolderPath = "/home/debian/Desktop/synchron";
    //  Outputs
    // std::filesystem::path resultingFolderPath;

    // Get date
    auto startBlock = chrono::system_clock::now();
    time_t t = chrono::system_clock::to_time_t(startBlock);

    char dateBuf[20];
    strftime(dateBuf, sizeof(dateBuf), "%Y-%m-%d", localtime(&t));
    string date = dateBuf;

    char timeBuf[20];
    strftime(timeBuf, sizeof(timeBuf), "%H:%M:%S", localtime(&t));
    string time = timeBuf;
    replace(time.begin(), time.end(), ':', '-');

    // Add 'Block_' to start of date and time string
    string saveFolder = "Block_" + date + "_" + time;

    // Compute Save Folder Path
    resultingFolderPath = saveFolderPath / saveFolder;
    // cout << "Resulting folder path: " << resultingFolderPath << endl; // TEST

    // Create save folder
    try
    {
        std::filesystem::create_directories(resultingFolderPath);
    }
    catch (const std::filesystem::filesystem_error &e)
    {
        std::cerr << "Error creating folder: " << e.what() << std::endl;
    }
}

// Name: Save Testing Data
// Desc: Stores testing data as csv file into a (Block) save folder path. Constantly reads EEG stream until it has concluded.
void Testing::saveTestingData()
{
    cout << "[RUNNING] Save Testing Data" << endl;

    // Send save folder path to python
    send_csv_directory(resultingFolderPath.string());
    // TODO: GET DATA FROM EEG CHANNEL
    MatrixXd filteredEEG;
    // int maxPosition = this->maxPosition;  // comment this out
    bool stopLoop = false; // do while so this is okay
    vector<double> savedEEGVector;
    MatrixXd savedTrialData;

    bool baselineFileDone = false; // flag used to make the first file saved be done in the baseline file format
    if (synchronTest)
        baselineFileDone = true; // set this to true since a baseline file is not created during synchron test

    while (running && filterToSaveTestData.receive(filteredEEG) && !stopLoop)
    {
        // TEST(PRINT CONTENTS OF SENT MATRIX)------------------------------------------------------
        // cout << "PRINTING MATRIX SENT TO SAVE TESTING DATA" << endl;
        // for (int i = 0; i < filteredEEG.rows(); i++)
        // {
        //     for (int j = 0; j < filteredEEG.cols(); j++)
        //     {
        //         cout << filteredEEG(i, j) << " ";
        //     }
        //     cout << endl;
        // }
        // cout << endl;
        //---------------------------------------------------------
        stopLoop = (gV.END_STAGE || gV.EMERGENCY_STOP);

        if (filteredEEG.size() > 0) // not empty
        {
            // savedEEGVector = filteredEEG;
            savedEEGVector.assign(filteredEEG.row(0).data(), filteredEEG.row(0).data() + filteredEEG.cols());
            VectorXd revCol0;
            if (savedTrialData.size() != 0)
            {
                VectorXd col0 = savedTrialData.col(0);
                revCol0 = col0.reverse();
            }
            else
                revCol0 = VectorXd::Zero(1); // put a dummy value of 0
            if (revCol0[0] != savedEEGVector[0])
            {
                // safely add new row to the matrix
                if (savedTrialData.size() == 0)
                    savedTrialData = Eigen::Map<RowVectorXd>(savedEEGVector.data(), savedEEGVector.size());
                else
                {
                    int curRows = savedTrialData.rows();
                    savedTrialData.conservativeResize(curRows + 1, savedTrialData.cols()); // conservative resize to not destroy existing data
                    savedTrialData.row(curRows) = Eigen::Map<RowVectorXd>(savedEEGVector.data(), savedEEGVector.size());
                }
            }

            int curRows = savedTrialData.rows();
            if ((curRows > 0 && (savedTrialData(curRows - 1, 0) == 9999) && (curRows > 60)) || (synchronTest && stopLoop)) // REMOVE THE OR PART, ONLY HERE TO CHECK IMU DATA DURING SYNCHRON TEST
            {
                MatrixXd transMatrix = savedTrialData.transpose();
                // Remove the entire column at index (curRows-1)
                int colToRemove = curRows - 1;
                if ((colToRemove) >= 0 && (colToRemove) < transMatrix.cols())
                {
                    // New matrix with a column less
                    MatrixXd newMatrix(transMatrix.rows(), transMatrix.cols() - 1);
                    // Copy all cols before the one to delete
                    if (colToRemove > 0)
                        newMatrix.leftCols(colToRemove) = transMatrix.leftCols(colToRemove);
                    // Copy all cols after the one to delete
                    if (colToRemove < transMatrix.cols() - 1)
                        newMatrix.rightCols(transMatrix.cols() - colToRemove - 1) = transMatrix.rightCols(transMatrix.cols() - colToRemove - 1);
                    transMatrix = newMatrix;
                }
                // Remove first 2 columns of transMatrix safely
                if (transMatrix.cols() > 2)
                {
                    MatrixXd temp = transMatrix.rightCols(transMatrix.cols() - 2);
                    savedTrialData = temp;
                }
                else
                {
                    // All columns deleted, create an empty matrix with 0 columns  (should never run IDEALLY)
                    savedTrialData = MatrixXd(transMatrix.rows(), 0);
                }

                // Get files from the provided path
                vector<string> savedFiles = getFiles(resultingFolderPath);
                string trialNumber = to_string(savedFiles.size());
                string home = (gV.TASK == "centerout") ? "50" : gV.HOME;
                // FILE NAME FORMAT IS THE FOLLOWING:
                string fileName;
                if (!baselineFileDone)
                    fileName = "baselineFile"; // can be modified here
                else if (synchronTest)
                    fileName = "SynchronTest_1";                                                                                // need to change file name IF this is desired
                else                                                                                                            // regular trial files
                    fileName = "Trial_" + trialNumber + "_" + home + "_" + gV.TARGET + "_" + to_string((int)this->maxPosition); // use class maxPosition

                // Saving data in a csv file rather than a tdms file (method being done in labVIEW)
                // Each row in savedTrialData corresponds to a channel (this is how they are referred to in labVIEW)
                // 'Channels' are:
                // EEG1, EEG2, EEG3, EEG4, EEG5, Position, move_pr, Imagine, Move
                vector<string> channels;
                if (!baselineFileDone) // do this if baseline file has not been created yet
                {
                    channels = {"EEG1", "EEG2", "EEG3", "EEG4", "EEG5", "EOG1", "EOG2", "EOG3", "ACCEL_X", "ACCEL_Y", "ACCEL_Z"};
                    baselineFileDone = true; // no more baseline now
                }
                else
                {
                    channels = {"EEG1", "EEG2", "EEG3", "EEG4", "EEG5", "EOG1", "EOG2", "EOG3", "ACCEL_X", "ACCEL_Y", "ACCEL_Z", "Position", "move_pr", "Imagine", "Move"};
                }
                int length = channels.size();

                ofstream file(resultingFolderPath / (fileName + ".csv"));
                if (!file.is_open())
                {
                    cerr << "Failed to open/create file: " << fileName << endl;
                    return;
                }
                // Write header row with channel names
                for (int i = 0; i < length; i++)
                {
                    file << channels[i];
                    if (i < length - 1)
                        file << ","; // separate headers with comma
                }
                file << "\n";

                // Write data rows (transpose the data)
                for (int j = 0; j < savedTrialData.cols(); j++)
                {
                    for (int i = 0; i < length; i++) // only use amount required
                    {
                        file << savedTrialData(i, j);
                        if (i < length - 1)
                            file << ","; // separate elements with comma
                    }
                    file << "\n";
                }

                file.close();
                cout << "CSV file named " << fileName << " has been created" << endl;
                savedTrialData.resize(0, 0); // clear matrix to be empty
            } // if (curRows > 0 && (savedTrialData(curRows - 1, 0) == 9999) && (curRows > 60))

        } // if (!filteredEEG.empty())
    }
    cout << "[ENDING] SAVE TESTING DATA IS ENDING" << endl;
}

// Name: Grab Optimal Model Params
// Desc: Parses fields within model parameters struct to retrieve hyper parameters and window size. Also computes the covariance matrix, go epoch means, time array, and time window (vectors).
void Testing::grabOptimalModelParams()
{
    cout << "[RUNNING] Grab Optimal Model Params" << endl;
    // Input
    // struct modelRecord optimalModelParameters;

    // Get Window Size
    windowSize = optimalModelParameters.windowSize;

    // Get hyper parameters
    hyperP = optimalModelParameters.hyperParameters_i;

    // Compute covariance matrix V and mean vector from data buffer

    int N = optimalModelParameters.dataBuffer.rows(); // number of observations (rows)
    int M = optimalModelParameters.dataBuffer.cols(); // number of variables (columns)

    VectorXd meanVec = optimalModelParameters.dataBuffer.colwise().mean(); // mean vector
    // Create GO Epoch Means array
    vector<double> goEpochMeans_placeholder(meanVec.data(), meanVec.data() + meanVec.size());

    MatrixXd centered = optimalModelParameters.dataBuffer.rowwise() - meanVec.transpose();

    MatrixXd covMat = (centered.transpose() * centered) / double(N - 1);
    vector<vector<double>> covMatrix_placeholder(covMat.rows(), vector<double>(covMat.cols()));
    // Create Covariance Matrix
    for (int i = 0; i < M; i++)
    {
        for (int j = 0; j < M; j++)
        {
            covMatrix_placeholder[i][j] = covMat(i, j);
        }
    }

    // Create Zeros Array with window size
    vector<vector<double>> timeArray_placeholder(windowSize, vector<double>(1, 0));

    // Create Time Window Array
    double defaultArray[21] = {0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95, 1};
    vector<double> timeWindow_placeholder(defaultArray, defaultArray + windowSize);

    // Set globals equal to local
    timeArray = timeArray_placeholder;
    timeWindow = timeWindow_placeholder;
    covMatrix = covMatrix_placeholder;
    goEpochMeans = goEpochMeans_placeholder;
    cout << "[ENDING] grab optimal params done" << endl;
}

// Name: Predict on Window
// Desc: Computes Prediction array from GO Epoch Means, Covariance Matrix, Spatial Mean Value, Minimum Imagine Limit,
//       Protocol waiting period, and Time Window (Array).
//       Determines whether a movement was predicted.
void Testing::predictOnWindow()
{
    cout << "[RUNNING] Predict On Window" << endl;
    // Calculated Inputs
    double protocolWaitperiod = 55;
    int fixateLimit;
    try
    {
        fixateLimit = stoi(gV.FIXATION_PERIOD) * 1000;
    }
    catch (...)
    {
        std::cerr << "stoi FAILED. Value of FIXATION_PERIOD was: " << gV.FIXATION_PERIOD << endl;
    }
    double minImagineLimit = ((windowSize / 20) * 1000) + fixateLimit;
    // cout << "[TEST]Predict on window calculated minImagineLimit / protocolWaitperiod to be: " << minImagineLimit / protocolWaitperiod << endl;
    // gV.TEST_PROTOCOL_ITERATION = "92";
    // cout << "[TEST]Test protocol iteration has been set to: " << gV.TEST_PROTOCOL_ITERATION << endl;
    // Code contained within a while loop
    double savedDoub;
    MatrixXd savedMatrix;
    MatrixXd spatialMean;
    bool stopLoop = false;

    // For Synchron
    int consecutiveGOs = 0;
    bool shortClick = false; // requires 3-9 Gos
    bool longClick = false;  // requires 9 Gos

    // Add delay before starting  -> Comment this out if test is done 
    if (synchronTest)
    {
        cout << "[Synchron TEST]Delaying before starting" << endl;
        usleep(minImagineLimit * 1000);
        // TEST CODE--------------------------------------------
        cout << "[PREDICT ON WINDOW]Sending the letter I (6 times) to iPad as a TEST" << endl;
        send_capital_I();
        usleep(2000000); // 2 second delay between I
        send_capital_I();
        usleep(2000000); // 2 second delay between I
        send_capital_I();
        usleep(2000000); // 2 second delay between I
        send_capital_I();
        usleep(2000000); // 2 second delay between I
        send_capital_I();
        usleep(2000000); // 2 second delay between I
        send_capital_I();
        usleep(2000000); // 2 second delay between I
        cout << "[PREDICT ON WINDOW]Sent the letter I (6 times) to iPad, TEST concluded" << endl;
        //-------------------------------------------------------------------------------------------------
    }

    while (running && spatialMeanToPredictOnWindow.receive(spatialMean) && !stopLoop)
    {
        // TEST(PRINT CONTENTS OF PASSED MATRIX)------------------------------------------------------
        // cout << "PRINTING MATRIX PASSED TO PREDICT ON WINDOW" << endl;
        // for (int i = 0; i < spatialMean.rows(); i++)
        // {
        //     for (int j = 0; j < spatialMean.cols(); j++)
        //     {
        //         cout << spatialMean(i, j) << " ";
        //     }
        //     cout << endl;
        // }
        // cout << endl;
        //---------------------------------------------------------

        stopLoop = (gV.END_STAGE || gV.EMERGENCY_STOP);
        if (stopLoop)
            break;
        // TODO: USE SPATIAL MEAN IN TO DETERMINE END OF LOOP (1D ARRAY) [DONE]

        // SubVI_SVM_Features.vi----------------------------------------------------------------------------------------------------
        // ([input]dt, MU, Sigma, Sliding_window, window_time, scale [output] Features_array)
        double dt = 0.05;
        // MU = GO EPOCH MEANS
        // Sigma = COVARIANCE MATRIX
        // vector<double> slidingWindow = {1, 2, 3, 4, 5, 6, 7, 8, 9}; // PLACEHOLDER TODO: REPLACE WITH OUTPUT OF SPATIAL MEAN CHANNEL THING [DONE]
        // Set equal to col 0 of spatial mean matrix
        vector<double> slidingWindow;
        for (int i = 0; i < spatialMean.rows(); ++i)
        {
            slidingWindow.push_back(spatialMean(i, 0));
        }
        // window TIME = TIME WINDOW

        bool scale = true;

        int arraySize = slidingWindow.size();

        double val1 = (slidingWindow[arraySize - 1] - slidingWindow[0]) / (timeWindow[arraySize - 1] - timeWindow[0]);
        double minSlidingWindow = *min_element(slidingWindow.begin(), slidingWindow.end());

        // Trapezoidal Rule integration on slidingWindow vector
        double integralVal = 0.0;
        for (int i = 1; i < slidingWindow.size(); i++)
        {
            integralVal += (slidingWindow[i] + slidingWindow[i - 1]) * 0.5 * dt;
        }

        // Sliding window array minus GO Epoch Means array
        vector<double> minusArray;
        for (int i = 0; i < slidingWindow.size(); i++)
        {
            minusArray.push_back(slidingWindow[i] - goEpochMeans[i]);
        }
        // Divide minus array by covariance matrix
        vector<double> calcArray;
        for (int i = 0; i < minusArray.size(); i++)
        {
            calcArray.push_back(minusArray[i] / covMatrix[0][i]); // divide by values in row 0 of covariance matrix
        }

        double Mahibolobis = calcArray[0] * minusArray[0]; // alternative method (different than done in LabVIEW)
        double slope, min_val, trap_integrate;
        if (scale)
        {
            double multiplier = pow(10, 6);
            slope = multiplier * val1;
            min_val = multiplier * minSlidingWindow;
            trap_integrate = multiplier * integralVal;
        }
        else
        {
            slope = val1;
            min_val = minSlidingWindow;
            trap_integrate = integralVal;
        }
        MatrixXd testData(1, 4); // 1x4 Matrix
        testData(0, 0) = slope;
        testData(0, 1) = min_val;
        testData(0, 2) = trap_integrate;
        testData(0, 3) = Mahibolobis;

        // cout << "[POW] slidingWindow first/last: " << slidingWindow[0] << " / " << slidingWindow[slidingWindow.size() - 1] << endl;
        // cout << "[POW] features - slope: " << slope << " min: " << min_val << " trap: " << trap_integrate << " mah: " << Mahibolobis << endl;

        // SubVI_SVM_test_Craik.vi---------------------------------------------------------------------------------------------------------------
        // vector<vector<double>> prediction;
        MatrixXd prediction;

        if (hyperP.kernelType == "Gaussian" || hyperP.kernelType == "rbf") // rbf and Gaussian are equivalent
        {
            MatrixXd squaredTest = testData.array() * testData.array();
            MatrixXd sumSquaredTest = squaredTest.rowwise().sum(); // print this out to test

            MatrixXd squaredTraining = hyperP.training_idx.array() * hyperP.training_idx.array();
            MatrixXd sumSquaredTraining = squaredTraining.rowwise().sum(); // print this out to test

            MatrixXd oneMatrix(testData.rows(), 1); // same rows as test data, 1 c olumn
            oneMatrix.setConstant(1.0);

            MatrixXd result = oneMatrix * sumSquaredTraining.transpose();

            MatrixXd testXTransTraining = testData * hyperP.training_idx.transpose();
            testXTransTraining = testXTransTraining.array() * 2;

            result = result - testXTransTraining;

            MatrixXd oneMatrix2(1, result.cols());
            oneMatrix2.setConstant(1.0);

            MatrixXd result2 = sumSquaredTest * oneMatrix2;
            result2 = result2 + result;

            double calcVal = exp(-1 / (pow(5, 2) * 2));
            prediction.resize(testData.rows(), result.cols());
            prediction.setConstant(0.0);
            for (int i = 0; i < static_cast<int>(testData.rows()); i++)
            {
                for (int j = 0; j < static_cast<int>(result.cols()); j++)
                {
                    prediction(i, j) = pow(calcVal, result2(i, j));
                }
            }
            MatrixXd temp(prediction.rows(), 1);
            temp.setConstant(1.0);
            MatrixXd temp2 = (temp * hyperP.label_idx.transpose()).eval();
            MatrixXd temp3 = (temp * hyperP.alpha_idx.transpose()).eval();
            MatrixXd temp_pred = (prediction.array() * temp2.array()).eval();
            prediction = (temp_pred.array() * temp3.array()).eval();

            double total = prediction.sum();
            prediction.resize(1, 1);
            prediction(0, 0) = total;

            MatrixXd temp_pred2 = prediction.transpose();
            prediction = temp_pred2;
            // Round values
            for (int i = 0; i < static_cast<int>(prediction.rows()); i++)
            {
                if (prediction(i, 0) <= 0)
                {
                    prediction(i, 0) = 0;
                }
                else
                {
                    prediction(i, 0) = 1;
                }
            }
        }
        else // if (hyperP.kernelType == "Linear") // default
        {
            prediction = testData * hyperP.w;
            prediction = prediction.array() + hyperP.b;
            int iterations = static_cast<int>(prediction.rows());
            for (int i = 0; i < iterations; i++)
            {
                if (prediction(i, 0) <= 0)
                {
                    prediction(i, 0) = 0;
                }
                else
                {
                    prediction(i, 0) = 1;
                }
            }
        }

        // Synchron test addition
        if (prediction(0, 0) == 1) // most recent addition, should only be 1 element in this matrix anyways
        {
            consecutiveGOs += 1;
            if (consecutiveGOs >= 3 && consecutiveGOs < 9) // if at >=3 but less than 9, short click
            {
                // cout << "Short click has been registered" << endl;
                shortClick = true;
            }
            else if (consecutiveGOs == 9) // if at 9, long click, then do a reset
            {
                longClick = true;
                consecutiveGOs = 0; // reset
                cout << "Long click has been registered" << endl;
                // TODO: SEND TO IPAD  -> done with function below
                send_capital_I();
            }
            else // out of range 3-9, so not a short click and not a long click
            {
                shortClick = false;
                longClick = false;
            }
        }
        else // if a 0 then consecutive GOs break
        {
            consecutiveGOs = 0;
            shortClick = false;
            longClick = false;
        }
        // cout << "[TEST]Consecutive GOs value: " << consecutiveGOs << ", current prediction value: " << prediction(0, 0) << endl;

        //----------------------------------------------------------------------------------

        // First check is savedMatrix is empty
        if (savedMatrix.size() != 0)
        {
            // Combine prediction and savedMatrix
            MatrixXd futureSaved(prediction.rows() + savedMatrix.rows(), prediction.cols());
            futureSaved.topRows(prediction.rows()) = prediction;
            futureSaved.bottomRows(savedMatrix.rows()) = savedMatrix;

            // Remove the 4th row safely
            if (futureSaved.rows() > 3)
            {
                int rowsBefore = 3;                     // rows to keep before 4th
                int rowsAfter = futureSaved.rows() - 4; // rows after 4th
                MatrixXd futureSaved2(rowsBefore + rowsAfter, futureSaved.cols());

                // Copy first 3 rows
                futureSaved2.topRows(rowsBefore) = futureSaved.topRows(rowsBefore);

                // Copy rows after 4th
                if (rowsAfter > 0)
                    futureSaved2.bottomRows(rowsAfter) = futureSaved.block(4, 0, rowsAfter, futureSaved.cols());

                savedMatrix = futureSaved2;
            }
            else
            {
                savedMatrix = futureSaved;
            }
        }
        else
        {
            savedMatrix = prediction;
        }

        // Compute secondFlag
        double meanVal = savedMatrix.col(0).mean();
        bool secondFlag = (meanVal >= 0.95) || shortClick; // to avoid floating point rounding, meanVal is checked to be greater than 0.95 [if this is the case it is 1] -> adding or short click as another catch

        // Determine MOVEMENT_PREDICTED value
        double value1 = minImagineLimit / protocolWaitperiod;
        bool outerCheck;
        try
        {
            outerCheck = (stoi(gV.TEST_PROTOCOL_ITERATION) <= value1);
        }
        catch (...)
        {
            std::cerr << "stoi FAILED. Value of TEST_PROTOCOL_ITERATION was: " << gV.TEST_PROTOCOL_ITERATION << endl;
        }
        if ((stoi(gV.TEST_PROTOCOL_ITERATION) <= 10) || gV.END_OF_TRIAL)
        {
            gV.MOVEMENT_PREDICTED = false; // added this so that it gets reset after every trial -> just in case
        }

        if (outerCheck)
        {
            gV.MOVEMENT_PREDICTED = false;
        }
        else // Removed the random savedInt variable that labview had because it serves no purpose
        {
            if (secondFlag)
            {
                cout << "[TEST] MOVEMENT PREDICTED SET TO TRUE" << endl;
                gV.MOVEMENT_PREDICTED = true;
            }
            else
            {
                // gV.MOVEMENT_PREDICTED = true; // commented this out so that it doesnt become true if secondFlag fails
            }
        }
    } // end of while loop
    cout << "[ENDING] Predict On Window" << endl;
}

// Name: Protocol Testing
// Desc: Computes Prediction array from GO Epoch Means, Covariance Matrix, Spatial Mean Value, Minimum Imagine Limit,
//       Protocol waiting period, and Time Window (Array).
//       Determines whether a movement was predicted.
void Testing::protocolTesting()
{
    cout << "[RUNNING] Protocol Testing" << endl;
    protocolComplete = false;
    // Input
    // int errorIn;
    double fixateLimit;            // calculated
    double imagineMinWind;         // Imagine Minimum Window
    double maxPos = maxPosition;   // from arm set up
    unsigned int milliToWait = 55; // milliseconds to wait
    double moveLimit = 20000;
    double ATAN_Limit = 1.5;
    int restPeriod = 6000;
    double MidOut_Proportion; // calculated
    string ARM = gV.HAND;
    //  Output
    int errorOut;

    // The following calculations occur outside of the LabVIEW module----------------------
    // Calculate MidOut Proportion
    MidOut_Proportion = (((maxPos * maxPos) * 0.004079) + (maxPos * -0.6926) + 34.25 + 50) / 100;
    // cout << MidOut_Proportion << endl;

    // Calculate Fixate Limit
    fixateLimit = stoi(gV.FIXATION_PERIOD) * 1000;
    // cout << fixateLimit << endl;

    // Calculate Image Minimum
    imagineMinWind = ((windowSize / 20) * 1000) + fixateLimit;
    // cout << imagineMinWind << endl;
    //-------------------------------------------------------------------------------------------------------
    //  Entire module in a big while loop
    bool endMainLoop = false;
    int iteration = 0;
    double mainLoopSavedVal = 0; // shown as shift register on main loop -> placed outside
    // GET TIME AT START OF BLOCK
    auto startBlock = chrono::system_clock::now();
    time_t t = chrono::system_clock::to_time_t(startBlock);
    char timeBuf[20];
    strftime(timeBuf, sizeof(timeBuf), "%H:%M:%S", localtime(&t));
    string timeStr = timeBuf;
    // Send block start time to app
    sendUpdateToPython("start_block_time", timeStr);

    while (!endMainLoop)
    {
        // Calculate rest period / milliseconds to wait
        double restDivWait = ((double)restPeriod) / milliToWait;

        gV.TRIAL_NUMBER = to_string(iteration); // set trial number to current iteration value
        // Determine if changes to targetArray must be made
        switch (Task)
        {
        case 0:
            for (int i = 0; i < targetArray.size(); i++)
            {
                targetArray[i] /= 100;
            }
            break;
        case 1: // keep as normal
            break;
        case 2: // this case disregards the passed targetArray and passes an entirely new one
            for (int i = 0; i < 100; i++)
            {
                targetArray[i] = 0.02; // fill targetArray with 100 elements of 0.02
            }
            break;
        case 3: // this case disregards the passed targetArray and passes an entirely new one
            for (int i = 0; i < 100; i++)
            {
                targetArray[i] = 0.95; // fill targetArray with 100 elements of 0.95
            }
            break;
        }

        // Get 2 elements from targetArray at locations "iteration" and "iteration+1"
        double element0 = targetArray[iteration];
        double element1 = targetArray[iteration + 1];
        double out;
        // Determine the value of out (passed into inner while loop)
        switch (Task)
        {
        case 0:
            out = element0;
            break;
        case 1:
            out = MidOut_Proportion;
            break;
        case 2:
            out = 0.97;
            break;
        case 3:
            out = 0.02;
        }

        // Compute the value of global string HOME
        double temp = out * 100;
        bool compareTemp = (temp > 100);
        int homeVal = compareTemp ? 100 : temp;
        gV.HOME = to_string(homeVal);

        // Compute the value of global string TARGET
        temp = element1 * 100;
        compareTemp = (temp > 100);
        int targetVal = compareTemp ? 100 : temp;
        gV.TARGET = to_string(targetVal);

        // Send updated target to app
        sendUpdateToPython("target", gV.TARGET);

        // Check if MODE is free
        bool freeMode = (gV.MODE == "free");

        // Arm multiplier
        int armMultiplier = (ARM == "Left") ? -1 : 1; // assumes if ARM is not left then it is right

        //  Determine whether to end main loop
        bool check1 = gV.END_STAGE;
        bool check2 = gV.EMERGENCY_STOP;

        // Compute values passed into inner while loop
        int innerSavedInt = 0; // shown as shift register on labview
        // error in
        // Current level
        double maxPosXOut = maxPos * out;
        // Imagine Minimum Window
        // Fixate Limit
        int16_t moveLimitI = static_cast<int16_t>(moveLimit);
        double innerSavedDoub = 0;
        // double mainLoopSavedVal = 0; // shown as shift register on main loop -> placed outside
        // freeMode
        // ATAN Limit
        double maxPosXElmnt1 = maxPos * element1;
        // milliseconds to wait
        // Max position
        // checkMainItrn
        // armMultiplier
        bool endInnerLoop = false;
        int innerIteration = 0;
        double congratsCheck;

        // GET TIME AT START OF TRIAL
        auto startTrial = chrono::system_clock::now();
        time_t t = chrono::system_clock::to_time_t(startTrial);
        char timeBuf[20];
        strftime(timeBuf, sizeof(timeBuf), "%H:%M:%S", localtime(&t));
        string timeStr = timeBuf;
        // Send trial start time to app
        sendUpdateToPython("start_trial_time", timeStr);
        while (!endInnerLoop)
        {
            // Sleep the inner loop for milliToWait amount of time
            usleep(milliToWait * 1000);

            gV.TEST_PROTOCOL_ITERATION = to_string(innerIteration);

            // Calculate congratsCheck value to be used later
            congratsCheck = maxPosXElmnt1 - mainLoopSavedVal;

            // Determine therapy stage
            double temp1, temp2;
            temp1 = imagineMinWind / milliToWait;
            temp2 = fixateLimit / milliToWait;
            bool opt1 = (innerIteration < temp1);
            bool choice = !(innerIteration > temp2);
            bool flag1;
            if (choice)
            {
                gV.THERAPY_STAGE = "fixate";
                gV.FIXATE = choice;
                flag1 = false;
            }
            else
            {
                bool temp = (!gV.MOVEMENT_PREDICTED) || opt1;
                gV.THERAPY_STAGE = temp ? "imagine" : "move";
                flag1 = !temp;
                gV.MOVE = flag1;
                gV.IMAGINE_MOVEMENT = temp;
            }

            // Send updated therapy_stage to app
            sendUpdateToPython("therapy_stage", gV.THERAPY_STAGE);

            // Perform needed calculations
            temp2 = nearbyint(750 / milliToWait); // reassigning value of temp2
            int16_t temp2_16t = static_cast<int16_t>(temp2);
            double calcExpVal = exp(log(0.01) / temp2_16t); // calculated value in inner loop

            // Nested checks (flag1, temp2_16t, innerSavedInt, freeMode)
            int out1, out2;
            if (flag1)
            {
                if (freeMode)
                {
                    if (innerSavedInt >= temp2_16t)
                    {
                        if (temp2_16t == innerSavedInt)
                        {
                            // SubVI_Set_37_arm
                            // cout << "[TESTING SVM] Running set 37 arm" << endl;
                            do
                            {
                                string msgToSend = "3\t0.500000\t\n";
                                hI.sendWithTimeout(hI.sock, msgToSend, 5000); // only timeout this send  (method in Hardware_Interface)

                                std::string response;
                                if (hI.recvImmediate(hI.sock, response, 5000, 1000)) // method in Hardware_Interface
                                {
                                    // cout << "First receive from protocol successful\n";
                                }
                                else
                                {
                                    cerr << "No data received or error occurred\n";
                                }

                                string msgToSendtwo = "7\t0.500000\t\n";
                                hI.sendWithTimeout(hI.sock, msgToSendtwo, 5000); // only timeout this send (method in Hardware_Interface)

                                string responseTwo;
                                if (hI.recvImmediate(hI.sock, responseTwo, 5000, 1000)) // method in Hardware_Interface
                                {
                                    // cout << "Second receive from protocol successful\n";
                                }
                                else
                                {
                                    cerr << "No data received or error occurred\n";
                                }

                                // check first two characters only
                                if (responseTwo.size() >= 2 && responseTwo.substr(0, 2) == "34")
                                {
                                    break; // exit loop
                                }

                            } while (true);
                        }
                        // Do this regardless of true/false
                        out1 = innerSavedInt + 1;
                        innerSavedInt += 1;
                        out2 = 0;
                    }
                    else
                    {
                        out1 = innerSavedInt + 1;
                        innerSavedInt += 1;
                        out2 = 1;
                    }
                }
                else
                {
                    out1 = innerSavedInt;
                    out2 = 1;
                }
            }
            else
            {
                out1 = innerSavedInt;
                out2 = 1;
            }
            // Second set of checks (currentlevel, maxPosXOut, innerSavedDoub, mainLoopSavedVal, ATAN LIMIT, maxPosXElmnt1, calcExpVal, out1, temp2_16t, freeMode, flag1, max pos, tcp, arm multiplier)
            double outputValue;
            bool outputFlag2;
            double pi = 3.1415926535897932;
            if (flag1)
            {
                double multiplier = maxPosXElmnt1 - mainLoopSavedVal;
                outputFlag2 = (abs(multiplier) <= 5); // determine outputflag2
                if (freeMode)
                {
                    if (out1 >= temp2_16t)
                    {
                        outputValue = 0;
                    }
                    else
                    {
                        outputValue = innerSavedDoub * calcExpVal;
                    }
                }
                else
                {
                    double degreesVal = multiplier * ATAN_Limit;
                    double radiansVal = (degreesVal / 180.0) * pi;
                    double atanVal = atan(radiansVal);
                    outputValue = curLvl * atanVal * armMultiplier;
                }
            }
            else
            {
                double degreesVal = (maxPosXOut - mainLoopSavedVal) * ATAN_Limit;
                double radiansVal = (degreesVal / 180.0) * pi;
                double atanVal = atan(radiansVal);
                outputValue = atanVal * 1.2 * armMultiplier;
                outputFlag2 = false;
            }
            // Update saved value
            innerSavedDoub = outputValue;

            // Determine output values
            int loopIterations;
            double outputDVal3;
            if ((maxPos - mainLoopSavedVal) <= 3)
            {
                loopIterations = 10;
                outputDVal3 = 0;
            }
            else
            {
                loopIterations = 1;
                outputDVal3 = outputValue;
            }

            // Determine end of trial
            bool checkflag1 = (innerIteration >= (moveLimitI / milliToWait));
            bool checkflag2 = (gV.END_STAGE || gV.EMERGENCY_STOP);
            bool checkMainItrn;
            try
            {
                checkMainItrn = (iteration >= (stoi(gV.TRIALS_PER_BLOCK))); // iteration increments at the end
            }
            catch (...)
            {
                std::cerr << "stoi FAILED. Value of TRIALS_PER_BLOCK was: " << gV.TRIALS_PER_BLOCK << endl;
            }
            if (checkflag2 || checkflag1 || checkMainItrn || outputFlag2)
            {
                usleep(40 * 1000); // 40 ms
                gV.END_OF_TRIAL = true;
                endInnerLoop = true;
                // cout << "Trial has ended" << endl;
                //  break;
            }

            // Perform TCP Write and TCP Read
            string response;
            for (int i = 0; i < loopIterations; i++)
            {
                ostringstream msg;
                msg << out2 << "\t" << outputDVal3 << "\t\n";
                string msgToSend = msg.str();
                hI.sendWithTimeout(hI.sock, msgToSend, 5000);      // method in Hardware_Interface
                if (hI.recvImmediate(hI.sock, response, 5000, 50)) // method in Hardware_Interface
                {
                    // cout << "Sent -> For loop in Protocol Testing\n";
                }
                else
                {
                    cerr << "No data received or error occured -> Protocol Testing\n";
                }
            }

            // Perform string operations on response
            response.erase(std::remove(response.begin(), response.end(), '\r'), response.end());
            response.erase(std::remove(response.begin(), response.end(), '\n'), response.end());

            // Replace ".." with "."
            size_t pos = 0;
            while ((pos = response.find("..", pos)) != std::string::npos)
            {
                response.replace(pos, 2, ".");
                pos += 1;
            }

            // Extract third value
            std::string thirdValue = hI.extractThirdToken(response); // method in Hardware_Interface

            // Calculate global position value
            double tempCalc = (stod(thirdValue) / maxPos) * 100;
            if (tempCalc > 100)
            {
                gV.POSITION = "100";
            }
            else
            {
                gV.POSITION = to_string(tempCalc);
            }
            // SEND UPDATE TO APP
            sendUpdateToPython("position", gV.POSITION);
            // Update saved value -> passed out of inner while loop
            mainLoopSavedVal = stod(thirdValue);
            innerIteration++;
        } // end of inner while loop
        // GET TIME AT END OF TRIAL
        auto endTrial = chrono::system_clock::now();
        time_t t2 = chrono::system_clock::to_time_t(endTrial);
        char timeBuf2[20];
        strftime(timeBuf2, sizeof(timeBuf2), "%H:%M:%S", localtime(&t2));
        string timeStr2 = timeBuf2;
        // Send trial end time to app
        sendUpdateToPython("end_trial_time", timeStr2);

        // Get elapsed time of trial
        chrono::duration<double> elapsed = endTrial - startTrial;
        double seconds = elapsed.count();
        sendUpdateToPython("elapsed_trial_time", to_string(seconds));
        cout << "[TRIAL] Elapsed time: " << seconds << endl;

        // Wait
        usleep(milliToWait * 1000);

        // Determine CONGRATS_LEVEL value
        if (abs(congratsCheck) >= 20)
        {
            gV.CONGRATS_LEVEL = "1";
        }
        else if (abs(congratsCheck) >= 10)
        {
            gV.CONGRATS_LEVEL = "2";
        }
        else if (abs(congratsCheck) >= 5)
        {
            gV.CONGRATS_LEVEL = "3";
        }
        else
        {
            gV.CONGRATS_LEVEL = "4";
        }
        // Set global values
        gV.THERAPY_STAGE = "next";
        gV.END_OF_TRIAL = false;
        gV.POSITION = (0 > 100) ? "100" : "0"; // first input set to 0 directly
        gV.IMAGINE_MOVEMENT = false;
        gV.MOVE = false;
        gV.FIXATE = false;
        gV.REST = true;
        // SEND UPDATED VALUES TO APP
        sendUpdateToPython("position", gV.POSITION);
        sendUpdateToPython("therapy_stage", gV.THERAPY_STAGE);

        double initialSavedMainVal = mainLoopSavedVal; // does not change
        // Update iteration
        iteration++;
        bool checkMainItrn;
        try
        {
            checkMainItrn = (iteration >= (stoi(gV.TRIALS_PER_BLOCK))); // iteration increments at the end
        }
        catch (...)
        {
            std::cerr << "stoi FAILED. Value of TRIALS_PER_BLOCK was: " << gV.TRIALS_PER_BLOCK << endl;
        }
        for (int i = 0; i < static_cast<int>(restDivWait); i++)
        {
            usleep(milliToWait * 1000);
            if ((i == 0) && freeMode)
            {
                // SubVI_Set_47_arm
                // cout << "[TESTING SVM] Running arm set 47" << endl;
                do
                {
                    string msgToSend = "4\t0.500000\t\n";
                    hI.sendWithTimeout(hI.sock, msgToSend, 5000); // only timeout this send (method in Hardware_Interface)

                    std::string response;
                    if (hI.recvImmediate(hI.sock, response, 5000, 1000)) // method in Hardware_Interface
                    {
                        // cout << "First receive from protocol successful -> set 47\n";
                    }
                    else
                    {
                        cerr << "No data received or error occurred\n";
                    }

                    string msgToSendtwo = "7\t0.500000\t\n";
                    hI.sendWithTimeout(hI.sock, msgToSendtwo, 5000); // only timeout this send (method in Hardware_Interface)

                    string responseTwo;
                    if (hI.recvImmediate(hI.sock, responseTwo, 5000, 1000)) // method in Hardware_Interface
                    {
                        // cout << "Second receive from protocol successful -> set 47\n";
                    }
                    else
                    {
                        cerr << "No data received or error occurred\n";
                    }

                    // check first character only
                    if (responseTwo.size() >= 1 && responseTwo.substr(0, 1) == "0")
                    {
                        break; // exit loop
                    }

                } while (true);
            } // end if
            // TCP Writes and Reads
            double pi = 3.1415926535897932;
            double degreesVal = (initialSavedMainVal - mainLoopSavedVal) * (ATAN_Limit);
            double radiansVal = (degreesVal / 180.0) * pi;
            double atanVal = atan(radiansVal);
            double doubleComp = (atanVal * 1.5) * armMultiplier;

            ostringstream msg;
            int intComp = 1;
            msg << intComp << "\t" << doubleComp << "\n";
            string msgToSend = msg.str();
            hI.sendWithTimeout(hI.sock, msgToSend, 5000); // method in Hardware_Interface
            string response;
            if (hI.recvImmediate(hI.sock, response, 5000, 50)) // method in Hardware_Interface
            {
                // cout << "Sent\n";
            }
            else
            {
                cerr << "No data received or error occured -> Protocol Testing\n";
            }

            // Perform string operations on response
            response.erase(std::remove(response.begin(), response.end(), '\r'), response.end());
            response.erase(std::remove(response.begin(), response.end(), '\n'), response.end());

            // Replace ".." with "."
            size_t pos = 0;
            while ((pos = response.find("..", pos)) != std::string::npos)
            {
                response.replace(pos, 2, ".");
                pos += 1;
            }

            // Extract third value
            std::string thirdValue = hI.extractThirdToken(response); // method in Hardware_Interface
            // Update saved value 3
            mainLoopSavedVal = stod(thirdValue);
            if (gV.END_STAGE || gV.EMERGENCY_STOP || checkMainItrn) // condition to end for loop
                break;
        } // end for loop
        gV.REST = false; // update after for loop has ended

        endMainLoop = check1 || check2 || checkMainItrn;
        if (endMainLoop)
        {
            cout << "Protocol Testing Main Loop is ending" << endl;
            break;
        }
    } // end of main loop
    // Get end time of block and send to app
    auto endBlock = chrono::system_clock::now();
    time_t t2 = chrono::system_clock::to_time_t(endBlock);
    char timeBuf2[20];
    strftime(timeBuf2, sizeof(timeBuf2), "%H:%M:%S", localtime(&t2));
    string timeStr2 = timeBuf2;
    // Send last time to app
    sendUpdateToPython("end_block_time", timeStr2);

    gV.THERAPY_STAGE = "done"; // update after main/outer while loop has ended
    // Send updated therapy_stage to app
    sendUpdateToPython("therapy_stage", gV.THERAPY_STAGE);

    protocolComplete = true;
}

// Name: Spatial Mean
// Desc: Computes the spatial mean value based on EEG data, channel selection, time array, and window size.
void Testing::spatialMean()
{
    cout << "[RUNNING] Spatial Mean" << endl;
    // FILTERED EEG OUT(get from filter EEG)
    // While loop
    bool stopLoop = false;
    vector<double> savedEEGVector;
    vector<vector<double>> spatialMeanOut(timeArray); // create local copy
    MatrixXd filteredEEG;
    while (running && filterToSpatialMean.receive(filteredEEG) && !stopLoop)
    {
        // TODO: FILTERED EEG OUT/IN TO DETERMINE END OF LOOP [DONE]
        // TODO: GET DATA FROM EEG CHANNEL [DONE]
        stopLoop = (gV.END_STAGE || gV.EMERGENCY_STOP);
        if (stopLoop)
            break;

        // Get values from savedEEGVector
        vector<double> tempMean;
        double mean = 0.0;
        for (int i = 0; i < Channel_selection.size(); i++)
        {
            if (Channel_selection[i] < savedEEGVector.size()) // prevent illegal index
                tempMean.push_back(savedEEGVector[Channel_selection[i]]);
        }
        // Compute mean value from saved EEG data
        if (!tempMean.empty())
        {
            double sum = 0;
            for (double val : tempMean)
                sum += val;
            mean = sum / tempMean.size();
        }
        vector<double> col0;
        for (const auto &row : spatialMeanOut) // get column 0 values of spatialMeanOut / timeArray
        {
            if (!row.empty())
            {
                col0.push_back(row[0]); // first element of each row in 2D spatialMeanOut vector
            }
        }

        if (filteredEEG.size() > 0)
        {
            // get sub array at index 0, length 5 (if possible) -> update savedEEGVector
            size_t length = min((size_t)5, (size_t)filteredEEG.size());
            savedEEGVector.assign(filteredEEG.data(), filteredEEG.data() + length); // update for next iteration
        }
        // TEST(PRINT CONTENTS OF PASSED MATRIX)------------------------------------------------------
        // cout << "PRINTING EEG OF MATRIX PASSED TO SPATIAL MEAN" << endl;
        // for (int i = 0; i < savedEEGVector.size(); i++)
        // {
        //     cout << savedEEGVector[i] << " " << endl;
        // }
        // cout << endl;
        //---------------------------------------------------------
        bool nonEqual = false; // default in case col0 is empty
        if (!col0.empty())     // do this if col0 is not empty
        {
            reverse(col0.begin(), col0.end()); // reverse vector
            nonEqual = (col0[0] != mean);
        }

        if (nonEqual)
        {
            vector<double> newRow;
            newRow.push_back(mean);
            spatialMeanOut.push_back(newRow);

            spatialMeanOut.erase(spatialMeanOut.begin()); // remove first row of 2D vector
        }
        // Converting to MatrixXd type since channel expects this
        MatrixXd spatialOut(spatialMeanOut.size(), spatialMeanOut[0].size());
        for (size_t i = 0; i < spatialMeanOut.size(); ++i)
        {
            for (size_t j = 0; j < spatialMeanOut[i].size(); ++j)
            {
                spatialOut(i, j) = spatialMeanOut[i][j];
            }
        }

        // TEST PRINTS
        // cout << "[SPATIAL MEAN] nonEqual: " << nonEqual << ", mean: " << mean << endl;
        // cout << "[SPATIAL MEAN] col0[0] (last val): " << (col0.empty() ? 0 : col0[0]) << endl;
        // TODO: BROADCAST SPATIAL MEAN VALUES THROUGH A CHANNEL [DONE]
        spatialMeanToPredictOnWindow.send(spatialOut);
    }
    spatialMeanToPredictOnWindow.stop(); // stop this channel to let predict on window end
    cout << "[ENDING] Spatial Mean" << endl;
}
//-------------------------------------------------------------------------------------------------------------------------

// Helper functions -----------------------------------------------------------------------------------------------
// Used to get the training_idx vector
// MatrixXd Testing::extractRowsByIndices(const MatrixXd &matrix, const MatrixXd &indices)
// {
//     // indices is a column vector (nx1), extract as integers
//     int numIndices = indices.rows();
//     int numCols = matrix.cols();

//     MatrixXd result(numIndices, numCols);

//     for (int i = 0; i < numIndices; i++)
//     {
//         int rowIndex = static_cast<int>(indices(i, 0));

//         // Safety check: ensure index is within bounds
//         if (rowIndex >= 0 && rowIndex < matrix.rows())
//         {
//             result.row(i) = matrix.row(rowIndex);
//         }
//         else
//         {
//             // Handle out of bounds - fill with zeros or throw error
//             result.row(i).setZero();
//             // Or: throw std::out_of_range("Index out of bounds");
//         }
//     }

//     return result;
// }

// Parse 1D array string into a column vector (MatrixXd with 1 column)
MatrixXd Testing::parse1DArray(const string &arrayStr)
{
    if (arrayStr.empty())
        return MatrixXd::Zero(1, 1); // Return 1x1 matrix with value 0

    // Clean input string: remove brackets
    string cleaned = arrayStr;
    cleaned.erase(remove(cleaned.begin(), cleaned.end(), '['), cleaned.end());
    cleaned.erase(remove(cleaned.begin(), cleaned.end(), ']'), cleaned.end());

    vector<double> values;
    stringstream ss(cleaned);
    string token;

    while (getline(ss, token, ','))
    {
        // Remove spaces
        token.erase(remove_if(token.begin(), token.end(), ::isspace), token.end());

        // Remove stray quotes
        token.erase(remove(token.begin(), token.end(), '\"'), token.end());
        token.erase(remove(token.begin(), token.end(), '\''), token.end());

        if (token.empty())
            continue;

        try
        {
            values.push_back(stod(token));
        }
        catch (const exception &e)
        {
            cerr << "Warning: invalid token skipped -> \"" << token << "\"" << endl;
        }
    }

    // Handle empty arrays safely
    if (values.empty())
        return MatrixXd::Zero(1, 1);

    // Create column vector (n x 1 matrix)
    MatrixXd result(values.size(), 1);
    for (size_t i = 0; i < values.size(); i++)
    {
        result(i, 0) = values[i];
    }

    return result;
}

// Parse 2D array string into MatrixXd
MatrixXd Testing::parse2DArray(const string &arrayStr)
{
    // Remove outer brackets
    string cleaned = arrayStr;
    if (cleaned.front() == '[')
        cleaned = cleaned.substr(1);
    if (cleaned.back() == ']')
        cleaned = cleaned.substr(0, cleaned.length() - 1);

    vector<vector<double>> rows;

    // Parse each row
    size_t pos = 0;
    while (pos < cleaned.length())
    {
        // Find next row (starts with '[')
        size_t rowStart = cleaned.find('[', pos);
        if (rowStart == string::npos)
            break;

        size_t rowEnd = cleaned.find(']', rowStart);
        if (rowEnd == string::npos)
            break;

        // Extract row content
        string rowStr = cleaned.substr(rowStart + 1, rowEnd - rowStart - 1);

        // Parse values in this row
        vector<double> rowValues;
        stringstream ss(rowStr);
        string token;

        while (getline(ss, token, ','))
        {
            token.erase(0, token.find_first_not_of(" \t\n\r"));
            token.erase(token.find_last_not_of(" \t\n\r") + 1);

            if (token.empty())
                continue;

            // Optional: remove stray brackets if any remain
            if (token.front() == '[')
                token.erase(0, 1);
            if (!token.empty() && token.back() == ']')
                token.pop_back();

            try
            {
                rowValues.push_back(stod(token));
            }
            catch (const std::exception &e)
            {
                cerr << "Failed to convert token: [" << token << "] (" << e.what() << ")\n";
            }
        }

        if (!rowValues.empty())
        {
            rows.push_back(rowValues);
        }

        pos = rowEnd + 1;
    }

    // Convert to MatrixXd
    int numRows = rows.size();
    int numCols = rows[0].size();

    MatrixXd result(numRows, numCols);
    for (int i = 0; i < numRows; i++)
    {
        for (int j = 0; j < numCols; j++)
        {
            result(i, j) = rows[i][j];
        }
    }

    return result;
}

// Retrieves files from a given path
vector<string> Testing::getFiles(std::filesystem::path path)
{
    std::vector<std::filesystem::directory_entry> files;

    for (const auto &entry : std::filesystem::directory_iterator(path))
    {
        if (entry.is_regular_file())
        {
            files.push_back(entry);
        }
    }

    std::sort(files.begin(), files.end(),
              [](const std::filesystem::directory_entry &a,
                 const std::filesystem::directory_entry &b)
              {
                  return std::filesystem::last_write_time(a) > std::filesystem::last_write_time(b);
              });

    std::vector<std::string> result;

    for (const auto &file : files)
    {
        result.push_back(file.path().filename().string());
    }

    return result;
}

double Testing::calcLevel(string LEVEL, string MODE)
{
    if (MODE == "assistive")
    {
        if (LEVEL == "medium")
            return 0.9;
        else if (LEVEL == "high")
            return 1.2;
        else //(LEVEL == "low") // default
            return 0.6;
    }
    else if (MODE == "resistive")
    {
        if (LEVEL == "medium")
            return 0.2;
        else if (LEVEL == "high")
            return 0.1;
        else //(LEVEL == "low") // default
            return 0.3;
    }
    return 0;
}

// Compute the targets array
vector<double> Testing::computeTargetsArray()
{
    srand(time(0));
    int number_of_trials;
    try
    {
        number_of_trials = stoi(gV.TRIALS_PER_BLOCK);
    }
    catch (...)
    {
        std::cerr << "stoi FAILED. Value of TRIALS_PER_BLOCK was: " << gV.TRIALS_PER_BLOCK << endl;
    }

    // double targets_array[number_of_trials];
    vector<double> targets_array(number_of_trials);
    targets_array[0] = 0;
    double position_min_difference = 0.30; // for task: Tracking
    double lower_half_range_end = 0.2;     // for task: Center-Out
    double upper_half_range_start = 0.8;   // for task: Center-out

    if (gV.TASK == "tracking")
    {
        for (int i = 1; i < number_of_trials; i++)
        {
            double d = getRandomNum(100);
            while (abs(d - targets_array[i - 1]) < position_min_difference || d > 97 || d < 2)
            {
                d = getRandomNum(100);
            }
            targets_array[i] = d;
        }
    }
    else if (gV.TASK == "centerout")
    {
        for (int i = 1; i < number_of_trials; i++)
        {
            int d = getRandomNum(2);
            // while (d > 97 || d < 2)
            // {
            //     d = getRandomNum(100);
            // }
            if (d == 1)
            {
                targets_array[i] = 0.9;
            }
            else
            {
                targets_array[i] = 0.02;
            }
            // cout << "targetArray[" << i << "] = " << d << endl;
        }
    }
    else if (gV.TASK == "flexion")
    {
        for (int i = 0; i < number_of_trials; i++)
        {
            double d = getRandomNum(90);
            while (d < position_min_difference)
            {
                d = getRandomNum(90);
            }
            targets_array[i] = d;
        }
    }
    else if (gV.TASK == "extension")
    {
        for (int i = 0; i < number_of_trials; i++)
        {
            double d = getRandomNum(97);
            while (d > (1 - position_min_difference))
            {
                d = getRandomNum(97);
            }
            targets_array[i] = d;
        }
    }

    return targets_array;
}
// Return a random number
double Testing::getRandomNum(int max)
{
    return static_cast<double>(rand()) / RAND_MAX * max;
}

void Testing::debugModuleMode()
{
    debug = true;
    hI.debugMode();
    cout << "Running Testing SVM in debug mode" << endl;
}

void Testing::synchronEnable()
{
    synchronTest = true;
}

void Testing::synchronDisable()
{
    synchronTest = false;
}

//------------------------------------------------------------------------------------------------------------------------

// Main Function(s)---------------------------------------------------------------------------------------------------------------------
void Testing::executeModule()
{
    running = true;
    // Start up channels
    filterToSpatialMean.start();
    filterToSaveTestData.start();
    spatialMeanToPredictOnWindow.start();
    // Set module in helper class
    hI.setModule("testing_svm");
    // Add small delay to ensure channels and running flag are ready
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Create a promise/future pair for grabOptimalModelParams completion
    std::promise<void> paramsReadyPromise;
    std::shared_future<void> paramsReadyFuture(paramsReadyPromise.get_future());

    // Promise for arm setup completion
    std::promise<void> armSetupReadyPromise;
    std::shared_future<void> armSetupReadyFuture(armSetupReadyPromise.get_future());

    // Promise for save folder completion
    std::promise<void> saveFolderReadyPromise;
    std::shared_future<void> saveFolderReadyFuture(saveFolderReadyPromise.get_future());

    // Promise for protocol testing completion
    std::promise<void> protocTestPromise;
    std::shared_future<void> protocTestReadyFuture(protocTestPromise.get_future());

    // Promise for eeg/eog/imu baseline completion
    std::promise<void> baselinePromise;
    std::shared_future<void> baselineReadyFuture(baselinePromise.get_future());

    // BASELINE: Start EEG and EOG data collection immediatly for the 1 minute EEG/EOG/IMU baseline
    threads.emplace_back([this, promise = std::move(baselinePromise)]() mutable
                         {
                         try {
                             // Do callEEG with only the filterToSaveTestData channel
                             if(!synchronTest) // do not do baseline during synchron test
                             {
                                cout << "[RUNNING] BASELINE IS EXECUTING" <<endl;
                                hI.callEEG(nullptr,  // not sending anything to filterToSpatialMean YET
                                            &filterToSaveTestData);
                             }
                            promise.set_value(); // signal that baseline is done
                         } catch (const std::exception& e) {
                            std::cerr << "callEEG thread (baseline) exiting due to error: " << e.what() << std::endl;
                             return; // Exit the thread safely
                         } });

    // Start EEG and EOG data collection once arm setup is done    -> this second thread is required since the spatial mean function is now going so second channel can be used
    threads.emplace_back([this, armSetupReadyFuture]()
                         {
                         try {
                             armSetupReadyFuture.wait();
                             // Once ready, call EEG
                             cout << "[RUNNING] EEG AND EOG IS EXECUTING" <<endl;
                             hI.callEEG(&filterToSpatialMean,
                                        &filterToSaveTestData);
                         } catch (const std::exception& e) {
                            std::cerr << "callEEG thread (regular) exiting due to error: " << e.what() << std::endl;
                             return; // Exit the thread safely
                         } });

    // Sequential dependent setup (open optimal model then grab optimal model params)
    threads.emplace_back([this, promise = std::move(paramsReadyPromise)]() mutable
                         {
                         try  // try statement used to check if open optimal model function failed
                         {
                             openOptimalModel();
                             grabOptimalModelParams();
                             promise.set_value(); // signal that model params are ready
                         }
                         catch(const std::exception &e)
                         {
                            std::cerr << "Open Optimal Model FAILED: " << e.what() << std::endl;
                            promise.set_exception(std::current_exception());
                            running = false;
                            criticalError = true; // setting error flag
                            return;
                         } });

    // Sequential setup: openSaveFolder (depends on paramsReadyFuture)
    threads.emplace_back([this, promise = std::move(saveFolderReadyPromise), paramsReadyFuture]() mutable
                         {
                         try {
                             paramsReadyFuture.get(); // Wait for params to be ready, throw if failed
                             //if(!synchronTest)  // dont run if doing iPad test  -> actually do run
                                openSaveFolder();
                             promise.set_value(); // Signal that save folder is ready
                             cout << "[EXECUTE]Open save folder thread is done" <<endl;
                         } catch (const std::exception& e) {
                             std::cerr << "openSaveFolder thread exiting due to error: " << e.what() << std::endl;
                             promise.set_exception(std::current_exception()); // Propagate error to saveTestingData
                             return;
                         } });

    // Arm_setup (runs independently) -> Function is located in Hardware_Interface object                 -> WAIT UNTIL BASELINE HAS FINISHED
    threads.emplace_back([this, promise = std::move(armSetupReadyPromise), baselineReadyFuture]() mutable
                         {
                            try{
                             if (!synchronTest)             // dont run if doing iPad test
                             {
                                baselineReadyFuture.get(); // Wait for baseline to finish
                                hI.Arm_setup(maxPosition); // method inside Hardware_Interface -> requires passing maxPosition
                             }
                             promise.set_value();           // Signal that arm is ready
                            }catch (const std::exception& e) {
                             std::cerr << "Arm_Setup thread exiting due to error: " << e.what() << std::endl;
                             promise.set_exception(std::current_exception()); // Propagate error
                             return;
                        } });

    // spatial mean (wait for params to be ready)  + BASELINE COMPLETION
    threads.emplace_back([this, paramsReadyFuture, baselineReadyFuture]()
                         {
                         try {
                             paramsReadyFuture.get(); // Use .get() - will throw if openOptimalModel failed
                             baselineReadyFuture.get(); // Wait for baseline to finish
                             spatialMean();           // Only runs if successful
                         } catch (const std::exception& e) {
                             std::cerr << "spatialMean thread exiting due to error: " << e.what() << std::endl;
                             return; // Exit thread immediately
                         } });

    // PREDICT ON WINDOW (wait for params to be ready)  + BASELINE COMPLETION
    threads.emplace_back([this, paramsReadyFuture, baselineReadyFuture]()
                         {
                         try {
                             paramsReadyFuture.get(); // Use .get() - will throw if openOptimalModel failed
                             baselineReadyFuture.get(); // Wait for baseline to finish
                             predictOnWindow();       // Only runs if successful
                         } catch (const std::exception& e) {
                             std::cerr << "predictOnWindow thread exiting due to error: " << e.what() << std::endl;
                             return; // Exit thread immediately
                         } });

    // saveTestingData: waits for save folder to finish
    // threads.emplace_back([this, armSetupReadyFuture, saveFolderReadyFuture]()   // REMOVING THE DEPENDENCY ON ARM SETUP TO FINISH
    threads.emplace_back([this, saveFolderReadyFuture]()
                         {
                         try {
                             saveFolderReadyFuture.get(); // Now will throw if openSaveFolder failed due to params error
                             //if(!synchronTest)  // dont run if doing iPad test -> actually do run
                                saveTestingData();
                            cout << "[EXECUTE]Save testing data thread is done" <<endl;
                         } catch (const std::exception& e) {
                             std::cerr << "saveTestingData thread exiting due to error: " << e.what() << std::endl;
                             return;
                         } });

    // protocolTesting: waits for BOTH arm setup AND grab target/level/mode
    threads.emplace_back([this, promise = std::move(protocTestPromise), armSetupReadyFuture, paramsReadyFuture]() mutable
                         {
                         try {
                             armSetupReadyFuture.wait(); // Wait for Arm_setup to complete
                             grabTargetLevelMode();      // Runs after arm is ready
                             paramsReadyFuture.get();    // Use .get() - will throw if openOptimalModel failed
                             if(!synchronTest)  // dont run if doing iPad test
                                protocolTesting();          // Only runs if successful
                             promise.set_value();       // Signal that protocol test is done
                             cout << "[EXECUTE]Protocol testing thread is done" <<endl;
                         } catch (const std::exception& e) {
                             std::cerr << "protocolTesting thread exiting due to error: " << e.what() << std::endl;
                             return; // Exit thread immediately
                         } });

    // close tcp connection: runs after protocol testing ends
    threads.emplace_back([this, protocTestReadyFuture]()
                         {
                         try {
                             protocTestReadyFuture.wait(); // Wait for protocol testing to complete
                             if(!synchronTest)  // dont run if doing iPad test
                                hI.closeTCPConnection();  // close the tcp connection to arm
                            cout << "[EXECUTE]Close tcp connection thread is done" <<endl;
                         } catch (const std::exception& e) {
                             std::cerr << "closeTCPConnection thread exiting due to error: " << e.what() << std::endl;
                             return; // Exit thread immediately
                         } });

    std::cout << "Submodules and EEG pipeline have started" << std::endl;

    // Checking for open optimal fail after some time
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (criticalError)
    {
        std::cerr << "Critical Error detected. Module is shutting down" << std::endl;
        // endModule();
    }

    // Wait for all threads to finish -> causes this function to be blocking now
    for (auto &t : threads)
    {
        if (t.joinable())
            t.join();
    }

    cout << "Execute module threads have ended" << endl;
}

void Testing::endModule()
{

    running = false;
    // impedanceComplete = false; // set to false so next run doesnt stop immediatly
    //  Stop channels
    filterToSpatialMean.stop();
    filterToSaveTestData.stop();
    spatialMeanToPredictOnWindow.stop();
    // std::cout << "DEBUG endModule: Channels stopped" << std::endl;

    // Give threads time to see the stop signal
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::cout << "Submodules and EEG pipeline have ended" << std::endl;
}

//------------------------------------------------------------------------------------------------------------------------