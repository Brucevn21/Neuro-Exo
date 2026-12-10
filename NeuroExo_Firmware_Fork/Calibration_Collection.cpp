#include "Calibration_Collection.hpp"
#include "globalVariables.hpp" //includes global variable struct
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <iostream>
#include <cstdio>
#include "FIR-filter-class/filt.h"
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

void Calibration::Protocol_Calibration()
{
    protocolComplete = false;
    cout << "[RUNNING] PROTOCOL CALIBRATION IS EXECUTING" << endl;
    // TEST------------------------
    // cout << "[RUNNING] PROTOCOL CALIBRATION IS EXECUTING" << endl;
    // if (debug)
    // {
    //     cout << "[DEBUG] Protocol calibration is ending without running" << endl;
    //     return;
    // }
    //------------------------------------
    int i = 0;
    double Current_level = 1.0;

    double end_of_fixate;
    try
    {
        end_of_fixate = std::stoi(gV.FIXATION_PERIOD) * 1000;
    }
    catch (...)
    {
        std::cerr << "stoi FAILED. Value of FIXATION_PERIOD was: " << gV.FIXATION_PERIOD << endl;
    }
    int end_of_imagine = 7500;
    int rest_period_length = 6000;
    int task;
    vector<double> temp_array = computeTargetsArray();
    vector<double> target_array;
    if (gV.TASK == "flexion")
    {
        for (int i = 0; i < temp_array.size(); i++)
        {
            target_array.push_back(0.97);
            task = 3;
        }
    }
    else // centerout (DEFAULT)
    {
        target_array = temp_array;
        task = 1;
    }
    int total_trial_length = 20000;
    double ATAN_scaler = 1.5;
    string ARM = gV.HAND;
    double arm;
    double register_one = 0.0;
    // int sock = socket(AF_INET, SOCK_STREAM, 0);
    bool flag_first = true;
    bool flag_second = true;
    double MidOut_proportion = ((((pow(maxPosition, 2) * 0.004079) + (maxPosition * (-0.6926))) + 34.25) + 50.0) / 100.0;
    // GET TIME AT START OF BLOCK
    auto startBlock = chrono::system_clock::now();
    time_t t = chrono::system_clock::to_time_t(startBlock);
    char timeBuf[20];
    strftime(timeBuf, sizeof(timeBuf), "%H:%M:%S", localtime(&t));
    string timeStr = timeBuf;
    // Send block start time to app
    sendUpdateToPython("start_block_time", timeStr);
    while (flag_first)
    {
        int i_two = 0;
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<double> dist(0.0, 1.0);
        double temp_random = dist(gen) * 1500.0;
        double number_one = ((end_of_imagine + (dist(gen) * 1500.0)) + temp_random);
        double random = (temp_random + end_of_fixate);
        double selector_one;
        double selector_two;
        bool indicator_two;
        double register_two = 0.0;
        int register_three = 0;

        switch (task)
        {
        case 0:
            selector_one = target_array[i];
            selector_two = target_array[i + 1];
            break;
        case 1:
            selector_one = MidOut_proportion;
            selector_two = selector_one;
            break;
        case 2:
            selector_one = 1.0;
            selector_two = 1.0;
            break;
        case 3:
            selector_one = 0;
            selector_two = selector_one;
            break;
        default:
            selector_one = MidOut_proportion;
            selector_two = selector_one;
            break;
        }
        double home_temp, target_temp;
        home_temp = ((100 * selector_two) > 100) ? 100 : (100 * selector_two);
        gV.HOME = to_string(home_temp);
        target_temp = (target_array[i + 1] * 100) > 100 ? 100 : target_array[i + 1] * 100;
        // cout << "[PROTOCOL CALIBRATION] target_temp is: " << target_temp << endl;
        gV.TARGET = to_string(target_temp);
        // Send target to app
        sendUpdateToPython("target", gV.TARGET);
        if (ARM == "Right")
        {
            arm = 1.0;
        }
        else
        {
            arm = -1.0;
        }

        if (gV.TRIALS_PER_BLOCK.empty())
        {
            indicator_two = (i - 1) >= 20;
        }
        else
        {
            int trials;
            try
            {
                trials = std::stoi(gV.TRIALS_PER_BLOCK);
            }
            catch (...)
            {
                std::cerr << "stoi FAILED. Value of TRIALS_PER_BLOCK was: " << gV.TRIALS_PER_BLOCK << "\"\n";
            }
            indicator_two = (i - 1) >= trials;
        }

        // GET TIME AT START OF TRIAL
        auto startTrial = chrono::system_clock::now();
        time_t t = chrono::system_clock::to_time_t(startTrial);
        char timeBuf[20];
        strftime(timeBuf, sizeof(timeBuf), "%H:%M:%S", localtime(&t));
        string timeStr = timeBuf;
        // Send trial start time to app
        sendUpdateToPython("start_trial_time", timeStr);
        // While loop for the trial
        while (flag_second)
        {
            double math_one = (maxPosition)*target_array[i + 1]; // maxPosition was the different input (original was MidOut_proportion)
            double number_two = (number_one - 250.0);
            bool indicator;
            bool choice = !(i_two > (random) / (samplingRate));
            gV.FIXATE = choice;
            gV.MOVE = !(i_two < ((number_one) / samplingRate));
            gV.IMAGINE_MOVEMENT = (i_two < ((number_one) / samplingRate) && (i_two > ((dist(gen) * 1500.0 + end_of_fixate) / samplingRate)));

            if (choice)
            {
                gV.THERAPY_STAGE = "fixate";
            }
            else
            {
                gV.THERAPY_STAGE = (i_two <= (number_two / samplingRate)) ? "imagine" : "move";
            }

            // Send therapy_stage to app
            sendUpdateToPython("therapy_stage", gV.THERAPY_STAGE);

            int rounded_one = static_cast<int>(std::nearbyint(random / samplingRate));
            int rounded_two = static_cast<int>(std::nearbyint(1500.0 / samplingRate));
            int out_first_integral;
            int out_second_integral;
            double out_first_db;
            double out_second_db;
            int outside_integral;
            double outside_db;

            if (i_two >= rounded_one)
            {
                indicator = (abs(math_one - register_one)) <= (maxPosition * 0.25);
                if (register_three < rounded_two)
                {
                    out_first_integral = 1;
                    out_second_integral = register_three + 1;
                    out_first_db = register_two * std::exp((std::log(0.01)) / (rounded_two));
                    out_second_db = out_first_db;
                }
                else
                {
                    out_first_integral = 0;
                    out_first_db = 0.0;
                    out_second_integral = register_three;
                    out_second_db = out_first_db;
                }
            }
            else
            {
                indicator = false;
                out_first_integral = 1;
                out_first_db = (atan(((selector_one * maxPosition) - register_one) * (ATAN_scaler) * (M_PI / 180.0)) * 1.2) * arm;
                out_second_db = out_first_db;
                out_second_integral = 0;
            }

            if ((maxPosition - register_one) <= (maxPosition * 0.05))
            {
                outside_integral = 10;
                outside_db = 0.0;
            }
            else
            {
                outside_integral = 1;
                outside_db = out_first_db;
            }

            if (i_two == (rounded_one + rounded_two))
            {
                do
                {
                    string msgToSend = "3\t0.500000\t\n";
                    hI.sendWithTimeout(hI.sock, msgToSend, 5000);

                    std::string response;
                    if (hI.recvImmediate(hI.sock, response, 5000, 1000))
                    {
                        // cout << "First receive from protocol successful\n";
                    }
                    else
                    {
                        cerr << "No data received or error occurred\n";
                    }

                    string msgToSendtwo = "7\t0.500000\t\n";
                    hI.sendWithTimeout(hI.sock, msgToSendtwo, 5000);

                    string responseTwo;
                    if (hI.recvImmediate(hI.sock, responseTwo, 5000, 1000))
                    {
                        // cout << "Second receive from protocol successful\n";
                    }
                    else
                    {
                        cerr << "No data received or error occurred\n";
                    }

                    if (responseTwo.size() >= 2 && responseTwo.substr(0, 2) == "34")
                    {
                        break;
                    }
                } while (true);
            }

            string receivedMsg;
            for (int j = 0; j < outside_integral; j++)
            {
                char msgOne[64];
                snprintf(msgOne, sizeof(msgOne), "%d\t%f\t\n", out_first_integral, outside_db);
                hI.sendWithTimeout(hI.sock, msgOne, 5000);
                if (hI.recvImmediate(hI.sock, receivedMsg, 5000, 50))
                {
                    // cout << "no error at receivedMsg -> outside_integral for loop" << endl;
                }
                else
                {
                    cout << "error at receivedMsg" << endl;
                }
            }

            receivedMsg.erase(std::remove(receivedMsg.begin(), receivedMsg.end(), '\r'), receivedMsg.end());
            receivedMsg.erase(std::remove(receivedMsg.begin(), receivedMsg.end(), '\n'), receivedMsg.end());

            size_t pos = 0;
            while ((pos = receivedMsg.find("..", pos)) != std::string::npos)
            {
                receivedMsg.replace(pos, 2, ".");
                pos += 1;
            }

            std::string thirdValue = hI.extractThirdToken(receivedMsg);
            // cout << "[thirdValue] value: [" << thirdValue << "]" << endl;
            double thirdNum = std::stod(thirdValue);
            gV.POSITION = to_string(((thirdNum / maxPosition) * 100) > 100 ? 100.0 : ((thirdNum / maxPosition) * 100));

            // Send updated position to app
            sendUpdateToPython("position", gV.POSITION);

            register_two = out_first_db;
            register_one = thirdNum;
            register_three = out_second_integral;
            i_two++;
            usleep(samplingRate * 1000);

            if (gV.END_STAGE || gV.EMERGENCY_STOP || (i_two >= (total_trial_length / samplingRate)) || indicator || indicator_two)
            {
                // TEST PRINTS
                // if (gV.EMERGENCY_STOP)
                //     cout << "[TRIAL ENDING] Ended because emergency stop was set" << endl;
                // else if (i_two >= (total_trial_length / samplingRate))
                //     cout << "[TRIAL ENDING] Ended because (i_two >= (total_trial_length / samplingRate))" << endl;
                // else if (indicator)
                //     cout << "[TRIAL ENDING] Ended because indicator" << endl;
                // else if (indicator_two)
                //     cout << "[TRIAL ENDING] Ended because indicator_two" << endl;
                flag_second = false;
                gV.END_OF_TRIAL = true;
                usleep(40 * 1000);
            }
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

        flag_second = true;

        usleep(samplingRate * 1000);

        double congratsCheck = (maxPosition) * (target_array[i + 1]) - register_one;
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

        gV.THERAPY_STAGE = "next";
        gV.END_OF_TRIAL = false;
        gV.POSITION = (0 > 100) ? "100" : "0";
        gV.IMAGINE_MOVEMENT = false;
        gV.MOVE = false;
        gV.FIXATE = false;
        gV.REST = true;

        // Send updated values to app
        sendUpdateToPython("position", gV.POSITION);
        sendUpdateToPython("therapy_stage", gV.THERAPY_STAGE);

        // Do this BEFORE entering for loop -> Julio bug xD
        double initial_num = register_one;
        for (int j = 0; j < (rest_period_length / samplingRate); j++)
        {
            if (j == 0)
            {
                do
                {
                    string msgToSend = "4\t0.500000\t\n";
                    hI.sendWithTimeout(hI.sock, msgToSend, 5000);

                    std::string response;
                    if (hI.recvImmediate(hI.sock, response, 5000, 1000))
                    {
                        // cout << "First receive from protocol successful\n";
                    }
                    else
                    {
                        cerr << "No data received or error occurred\n";
                    }

                    string msgToSendtwo = "7\t0.500000\t\n";
                    hI.sendWithTimeout(hI.sock, msgToSendtwo, 5000);

                    string responseTwo;
                    if (hI.recvImmediate(hI.sock, responseTwo, 5000, 1000))
                    {
                        // cout << "Second receive from protocol successful\n";
                    }
                    else
                    {
                        cerr << "No data received or error occurred\n";
                    }

                    if (responseTwo.size() >= 1 && responseTwo.substr(0, 1) == "0")
                    {
                        break;
                    }
                } while (true);
            }
            double msgtoconvert = (atan((((initial_num) - (register_one)) * ATAN_scaler) * (M_PI / 180.0)) * 2) * arm;
            int decimal = 1;
            char msgTwo[64];
            snprintf(msgTwo, sizeof(msgTwo), "%d\t%f\n", decimal, msgtoconvert);
            hI.sendWithTimeout(hI.sock, msgTwo, 5000);

            string two_recvMsg;
            if (hI.recvImmediate(hI.sock, two_recvMsg, 5000, 50))
            {
                // cout << "no error at receivedMsg" << endl;
            }
            else
            {
                cout << "error at receivedMsg" << endl;
            }

            two_recvMsg.erase(std::remove(two_recvMsg.begin(), two_recvMsg.end(), '\r'), two_recvMsg.end());
            two_recvMsg.erase(std::remove(two_recvMsg.begin(), two_recvMsg.end(), '\n'), two_recvMsg.end());

            size_t pos = 0;
            while ((pos = two_recvMsg.find("..", pos)) != std::string::npos)
            {
                two_recvMsg.replace(pos, 2, ".");
                pos += 1;
            }

            std::string thirdValue_last = hI.extractThirdToken(two_recvMsg);
            // cout << "[thirdValue_last] value: [" << thirdValue_last << "]" << endl;
            double thirdNum_last = std::stod(thirdValue_last);
            register_one = thirdNum_last;

            // ? SEND POSITION TO BLE DURING REST PERIOD
            // sendPositionToPython(thirdNum_last);

            usleep(samplingRate * 1000);
        }

        gV.REST = false;
        usleep(samplingRate * 1000);
        i++;

        string flag_check = gV.TRIALS_PER_BLOCK.empty() ? "20" : gV.TRIALS_PER_BLOCK;
        int flag_value;
        try
        {
            flag_value = std::stoi(flag_check);
        }
        catch (...)
        {
            std::cerr << "stoi FAILED. Value of flag_check was: " << flag_check << "\"\n";
        }

        int flag_one = (i) >= flag_value; // i is incremented before this check
        if (flag_one || gV.END_STAGE || gV.EMERGENCY_STOP)
        {
            flag_first = false;
        }
    }

    // Get end time of block and send to app
    auto endBlock = chrono::system_clock::now();
    time_t t2 = chrono::system_clock::to_time_t(endBlock);
    char timeBuf2[20];
    strftime(timeBuf2, sizeof(timeBuf2), "%H:%M:%S", localtime(&t2));
    string timeStr2 = timeBuf2;

    gV.THERAPY_STAGE = "done";
    // Send therapy_stage to app
    sendUpdateToPython("therapy_stage", gV.THERAPY_STAGE);
    cout << "[ENDING]Protocol calibration is ending" << endl;
    protocolComplete = true;
}

void Calibration::saveCalibrationData()
{
    // OPEN THE FOLDER FIRST
    cout << "[RUNNING] SAVE CALIBRATION DATA" << endl;
    //  Inputs
    filesystem::path saveFolderPath = "/home/debian/Desktop/subject";

    // Get date + time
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
    filesystem::path resultingFolderPath = saveFolderPath / saveFolder;
    // cout << "Resulting folder path: " << resultingFolderPath << endl;

    // Create save folder
    try
    {
        std::filesystem::create_directories(resultingFolderPath);
    }
    catch (const std::filesystem::filesystem_error &e)
    {
        std::cerr << "Error creating folder: " << e.what() << std::endl;
    }

    // Send directory to python
    send_csv_directory(resultingFolderPath.string());

    MatrixXd filteredEEG;
    // int maxPosition = this->maxPosition;  // not needed
    bool stopLoop = false;
    vector<double> savedEEGVector;
    MatrixXd savedTrialData;
    bool baselineFileDone = false; // flag used to make the first file saved be done in the baseline file format

    MatrixXd temp = savedTrialData.transpose();
    savedTrialData = temp;

    //------------------------------------------
    while (running && filterToSaveCal.receive(filteredEEG) && !stopLoop)
    {
        // TEST(PRINT CONTENTS OF SENT MATRIX)------------------------------------------------------
        // cout << "PRINTING MATRIX SENT TO SAVE CALIBRATION DATA" << endl;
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
            if (curRows > 0 && (savedTrialData(curRows - 1, 0) == 9999) && (curRows > 60))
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
                // FILE NAME FORMAT IS THE FOLLOWING: (FOR BASELINE AND FOR TRIAL DATA)
                string fileName;
                if (!baselineFileDone) // set file name to baselineFile if baseline hasnt been created yet
                {
                    fileName = "baselineFile";
                }
                else
                {
                    fileName = "Trial_" + trialNumber;
                }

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
                    channels = {"EEG1", "EEG2", "EEG3", "EEG4", "EEG5", "EOG1", "EOG2", "EOG3", "ACCEL_X", "ACCEL_Y", "ACCEL_Z", "Position", "Imagine", "Move"};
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
    cout << "[ENDING] SAVE CALIBRATION DATA IS ENDING" << endl;
}

// Helpers-----------------------------------------------------------------------------

// Retrieves files from a given path
vector<string> Calibration::getFiles(std::filesystem::path path)
{
    vector<string> temp;
    for (const auto &entry : std::filesystem::directory_iterator(path))
    {
        if (std::filesystem::is_regular_file(entry))
        {
            temp.push_back(entry.path().filename().string());
        }
    }
    return temp;
}
// Compute the targets array
vector<double> Calibration::computeTargetsArray()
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
    // cout << "[computeTargetsArray] The value of TASK is: " << gV.TASK << endl;
    if (gV.TASK == "tracking")
    {
        // cout << "[computeTargetsArray] TASK is tracking" << endl;
        for (int i = 1; i < number_of_trials; i++)
        {
            double d = getRandomNum(95);
            while (abs(d - targets_array[i - 1]) < position_min_difference || d > 97 || d < 2)
            {
                d = getRandomNum(95);
            }
            targets_array[i] = d;
        }
    }
    else if (gV.TASK == "centerout")
    {
        // cout << "[computeTargetsArray] TASK is centerout" << endl;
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
        // cout << "[computeTargetsArray] TASK is flexion" << endl;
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
        // cout << "[computeTargetsArray] TASK is extension" << endl;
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
double Calibration::getRandomNum(int max)
{
    return static_cast<double>(rand()) / RAND_MAX * max;
}

//------------------------------------------------------------------------------------------------------------------------------------

void Calibration::debugModuleMode()
{
    debug = true;
    hI.debugMode();
    cout << "Running Callibration Collection in debug mode" << endl;
}

// Main Function(s)---------------------------------------------------------------------------------------------------------------------
void Calibration::executeModule()
{
    running = true;
    // Start up channel
    filterToSaveCal.start();

    // Set module in helper class
    hI.setModule("callibration_collection");
    // Add small delay to ensure channels and running flag are ready
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Create a promise/future pair for arm setup completion
    std::promise<void> armSetupReadyPromise;
    std::shared_future<void> armSetupReadyFuture(armSetupReadyPromise.get_future());

    // Promise for protocol cal completion
    std::promise<void> protocCalPromise;
    std::shared_future<void> protocCalReadyFuture(protocCalPromise.get_future());

    // Promise for eeg/eog/imu baseline completion
    std::promise<void> baselinePromise;
    std::shared_future<void> baselineReadyFuture(baselinePromise.get_future());

    // BASELINE: Start EEG and EOG + IMU data collection immediately
    threads.emplace_back([this, promise = std::move(baselinePromise)]() mutable
                         {
            try {
                cout <<"[RUNNING] DOING BASELINE COLLECTION" <<endl;
                // Once ready, call EEG
                hI.callEEG(&filterToSaveCal,
                    nullptr);  //only uses 1 channel
                promise.set_value(); // signal that baseline is complete
            }
            catch (const std::exception& e) {
                std::cerr << "callEEG (baseline) thread exiting due to error: " << e.what() << std::endl;
                return; // Exit the thread safely
            } });

    // Start EEG and EOG data collection once arm setup is done
    threads.emplace_back([this, armSetupReadyFuture]()
                         {
            try {
                armSetupReadyFuture.wait();
                cout <<"[RUNNING] MEASURING EEG AND EOG" <<endl;
                // Once ready, call EEG
                hI.callEEG(&filterToSaveCal,
                    nullptr);  //only uses 1 channel
            }
            catch (const std::exception& e) {
                std::cerr << "callEEG (regular) thread exiting due to error: " << e.what() << std::endl;
                return; // Exit the thread safely
            } });

    // Save Calibration Data (runs independently)
    threads.emplace_back([this]()
                         {
                    try {
                        // This one runs immediately no dependencies
                        saveCalibrationData();
                    }
                    catch (const std::exception& e) {
                        std::cerr << "saveCalibrationData thread exiting due to error: " << e.what() << std::endl;
                        return; // Exit thread safely
                    } });

    // Arm_setup (WAITS FOR BASELINE) -> Function is located in Hardware_Interface object
    threads.emplace_back([this, promise = std::move(armSetupReadyPromise), baselineReadyFuture]() mutable
                         {
                            try{
                             baselineReadyFuture.wait();
                             hI.Arm_setup(maxPosition); // method inside Hardware_Interface -> requires passing maxPosition
                             promise.set_value();       // Signal that arm is ready
                            }catch (const std::exception& e) {
                             std::cerr << "Arm_Setup thread exiting due to error: " << e.what() << std::endl;
                             promise.set_exception(std::current_exception()); // Propagate error
                             return;
                            } });

    // protocol calibration: waits for arm setup to finish
    threads.emplace_back([this, promise = std::move(protocCalPromise), armSetupReadyFuture]() mutable
                         {
                            try {
                                armSetupReadyFuture.wait(); // Wait for Arm_setup to complete
                                Protocol_Calibration();          // Only runs if successful
                                promise.set_value();       // Signal end of protocol cal
                            }
                            catch (const std::exception& e) {
                                std::cerr << "Protocol_Calibration thread exiting due to error: " << e.what() << std::endl;
                                return; // Exit thread immediately
                            } });

    // close tcp connection: runs after protocol cal ends
    threads.emplace_back([this, protocCalReadyFuture]()
                         {
                         try {
                             protocCalReadyFuture.wait(); // Wait for protocol cal to complete
                             hI.closeTCPConnection();  // close the tcp connection to arm
                         } catch (const std::exception& e) {
                             std::cerr << "closeTCPConnection thread exiting due to error: " << e.what() << std::endl;
                             return; // Exit thread immediately
                         } });

    std::cout << "Submodules and EEG pipeline have started" << std::endl;

    // Wait for all threads to finish -> causes this function to be blocking now
    for (auto &t : threads)
    {
        if (t.joinable())
            t.join();
    }
}

void Calibration::endModule()
{

    running = false;
    // impedanceComplete = false; // set to false so next run doesnt stop immediatly
    //  Stop channels
    filterToSaveCal.stop();

    // std::cout << "DEBUG endModule: Channels stopped" << std::endl;

    // Give threads time to see the stop signal
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::cout << "Submodules and EEG pipeline have ended" << std::endl;
}

//------------------------------------------------------------------------------------------------------------------------