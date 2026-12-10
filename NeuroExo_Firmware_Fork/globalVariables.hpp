#ifndef GLOBAL_VARIABLES
#define GLOBAL_VARIABLES
#include <iostream>
#include <string>
using namespace std;
// Struct holding global variables used in interacton with mobile app
struct globalVals
{
    // Variables sent to C++
    string PAGE = "Index_U";
    bool EMERGENCY_STOP = false;
    bool END_STAGE = false;
    string SURVEY;
    string PROCEDURE = "Training";
    string TASK = "tracking";
    string MODE = "follow";
    string LEVEL = "medium";
    string DATE = "07212021-16:55:25";
    string TARGETS_ARRAY = "0.01,0.9,0.3,0.78,0.46,0.83,0.42,0.88,0.38,0.96,0.33,0.91,0.51,0.1,0.88,0.42,0.98,0.54,0,0.87,0.22,0.99,0.33,0.82,0.44,0.07,0.86,0.18,0.81,0.25,0.82,0.21,0.6,0.14,0.46,0.89,0.07,0.95,0.49,0.07,0.44,0.75,0.19,0.74,0.11,0.56,0.05,0.66,0.21,0.64,0.96,0.19,0.8,0.42,0.04,0.58,0.92,0.02,0.57,0.93,0.29,0.9,0.29,0.77,0.13,0.5,0.08,0.68,0,0.51,0.88,0.13,0.66,0.09,0.65,0.31,0.99,0.25,0.96,0.53,0.91,0.24,0.6,0.2,0.88,0.16,0.91,0.18,0.69,0.16,0.49,0.04,0.43,0,0.88,0.36,0.8,0.19,0.63,0.1";
    string HOME = "0";
    string TARGET = "100";
    string SYSTEM_STAGE = "pacman";
    // Variables sent to Mobile App
    string EEG_STREAM_CH1 = "19;9;9";
    string EEG_STREAM_CH2;
    string EEG_STREAM_CH3;
    string EEG_STREAM_CH4;
    string EEG_STREAM_CH5;
    string EEG_STREAM_CH6;
    string EEG_STREAM_CH7;
    string EEG_STREAM_CH8;
    // SVM SETINGS-------------------------
    string Prop = "0.1";
    string Max_p = "300";
    string Rem_meth = "Go only";
    string Opt_met = "accuracy";
    string Repeat_train = "No";
    string Ch_sel = "1,2,3,4,5";
    //--------------------------------------------
    string HAND = "right";
    string CHANNEL_SELECT_DEBUG = "follow";
    string TRIALS_PER_BLOCK = "20";
    string BLOCKS_PER_DAY = "10";
    string FIXATION_PERIOD = "4";
    string TEST_PROTOCOL_ITERATION = "0";
    string PROGRESS;
    string SVM_TRAINING_PROGRESS = "0";
    // string SVM_MODELS;
    string POSITION = "28";
    string CONGRATS_LEVEL = "6";
    string TRIAL_NUMBER;
    string VI_STREAM = "19;9;9";
    string VI_RUNNING = "0";
    string EEG_IMPEDANCES;
    string EOG_IMPEDANCES;
    string THERAPY_STAGE = "move";
    bool REDUCE_HEAD_MOVEMENT = false;
    bool END_OF_TRIAL = false;
    bool FIXATE = false;
    bool IMAGINE_MOVEMENT = false;
    bool MOVE = false;
    bool MOVEMENT_PREDICTED = false;
    bool REST = false;
};

// Socket communication to send csv directory of current block
void send_csv_directory(const std::string &directory_path);

// Send a specific file to app
bool send_specific_file(const std::string &file_path);

// Socket communication for receiving settings
void connectToSettingsServer();
void receiveSettingsFromPython();
void disconnectFromSettingsServer();

// Function to update a single global variable
void updateGlobalVariable(const std::string &key, const std::string &value);

// Function to parse settings string from app (format: "key1=value1;key2=value2")
void parseSettingsString(const std::string &settingsStr);

// Function to print all current settings
void printGlobalVariables();

// Socket handle (global)
extern int settingsSocket;
extern bool settingsConnected;
// NEW: Socket for sending updates to Python/app
extern int updateSocket;
extern bool updateConnected;

// NEW: Connect to Python update server
void connectToUpdateServer();

// NEW: Send a single update to Python/app
void sendUpdateToPython(const std::string &key, const std::string &value);

// NEW: Main function to update variable locally and send to app
void updateAndSend(const std::string &key, const std::string &value);
void sendMultipleUpdates();

// SYNCHRON PYTHON FUNCTION
bool send_capital_I();

// Declare single global variable as extern for all classes to access
extern globalVals gV;
#endif