#include "globalVariables.hpp"
#include <iostream>
#include <algorithm>
#include <sstream>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>

// Socket globals
int settingsSocket = -1;
bool settingsConnected = false;
// NEW: Socket globals for sending updates to app
int updateSocket = -1;
bool updateConnected = false;
// Function to update global variables dynamically
void updateGlobalVariable(const std::string &key, const std::string &value)
{
    cout << "Key is: " << key << ", the value is: " << value << endl;
    // The app sends "Tracking", "Assistive", "Low"...; the trial code compares lowercase.
    std::string lower = value;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    if (lower.rfind("free", 0) == 0)
        lower = "free"; // the settings screen's default is "Free move"
    if (lower == "bend elbow")
        lower = "flexion"; // the app's Task names for the trial code's flexion / extension
    else if (lower == "straighten elbow")
        lower = "extension";
    if (key == "PAGE")
        gV.PAGE = value;
    else if (key == "SURVEY")
        gV.SURVEY = value;
    // Therapy settings------------------------------------------------------------
    else if (key == "Procedure")
        gV.PROCEDURE = value; // updated to match what app sends
    else if (key == "Task")
        gV.TASK = lower;
    else if (key == "Mode")
        gV.MODE = lower;
    else if (key == "Level")
        gV.LEVEL = lower;
    else if (key == "DATE")
        gV.DATE = value;
    else if (key == "TARGETS_ARRAY")
        gV.TARGETS_ARRAY = value;
    else if (key == "HOME")
        gV.HOME = value;
    else if (key == "TARGET")
        gV.TARGET = value;
    else if (key == "SYSTEM_STAGE")
        gV.SYSTEM_STAGE = value;
    else if (key == "Hand")
        gV.HAND = value; // updated to match what app sends
    else if (key == "Random")
        gV.TRIALS_PER_BLOCK = value; // updated to match what app sends
    else if (key == "Blockspd")
        gV.BLOCKS_PER_DAY = value; // updated to match what app sends
    else if (key == "FixationPeriod")
        gV.FIXATION_PERIOD = value; // updated to match what app sends
    //------------------------------------------------------------------------
    // New additions for SVM settings-----------------------------------
    else if (key == "MaxPasses")
        gV.Max_p = value;
    else if (key == "RemovalMethod")
        gV.Rem_meth = value;
    else if (key == "ChannelSelection")
        gV.Ch_sel = value;
    else if (key == "RepeatTraining")
        gV.Repeat_train = value;
    else if (key == "ToRemove")
        gV.Prop = value;
    else if (key == "OptimizerMetric")
        gV.Opt_met = value;
    //--------------------------------------------------------------------
    else if (key == "TEST_PROTOCOL_ITERATION")
        gV.TEST_PROTOCOL_ITERATION = value;
    else if (key == "TRIAL_NUMBER")
        gV.TRIAL_NUMBER = value;
    else if (key == "PROGRESS")
        gV.PROGRESS = value;
    else if (key == "SVM_TRAINING_PROGRESS")
        gV.SVM_TRAINING_PROGRESS = value;
    else if (key == "POSITION")
        gV.POSITION = value;
    else if (key == "CONGRATS_LEVEL")
        gV.CONGRATS_LEVEL = value;
    else if (key == "THERAPY_STAGE")
        gV.THERAPY_STAGE = value;
    // Boolean values
    else if (key == "REDUCE_HEAD_MOVEMENT")
        gV.REDUCE_HEAD_MOVEMENT = (value == "1" || value == "true");
    else if (key == "END_OF_TRIAL")
        gV.END_OF_TRIAL = (value == "1" || value == "true");
    else if (key == "FIXATE")
        gV.FIXATE = (value == "1" || value == "true");
    else if (key == "IMAGINE_MOVEMENT")
        gV.IMAGINE_MOVEMENT = (value == "1" || value == "true");
    else if (key == "MOVE")
        gV.MOVE = (value == "1" || value == "true");
    else if (key == "MOVEMENT_PREDICTED")
        gV.MOVEMENT_PREDICTED = (value == "1" || value == "true");
    else if (key == "REST")
        gV.REST = (value == "1" || value == "true");
    else
    {
        std::cerr << "?? Unknown global variable: " << key << std::endl;
    }
}

// Function to parse settings string from app
// Expected format: "key1=value1;key2=value2;key3=value3"
void parseSettingsString(const std::string &settingsStr)
{
    std::stringstream ss(settingsStr);
    std::string pair;

    std::cout << "?? Parsing settings from app..." << std::endl;

    while (std::getline(ss, pair, ';')) // seperated by ;
    {
        size_t pos = pair.find('=');
        if (pos != std::string::npos)
        {
            std::string key = pair.substr(0, pos);
            std::string value = pair.substr(pos + 1);

            // Trim whitespace
            key.erase(0, key.find_first_not_of(" \t\n\r"));
            key.erase(key.find_last_not_of(" \t\n\r") + 1);
            value.erase(0, value.find_first_not_of(" \t\n\r"));
            value.erase(value.find_last_not_of(" \t\n\r") + 1);

            updateGlobalVariable(key, value);
        }
    }

    std::cout << "? Settings parsed successfully" << std::endl;
}

// Connect to Python settings server on port 65433
void connectToSettingsServer()
{
    settingsSocket = socket(AF_INET, SOCK_STREAM, 0);
    if (settingsSocket < 0)
    {
        std::cerr << "? Failed to create socket for settings server" << std::endl;
        settingsConnected = false;
        return;
    }

    sockaddr_in hint{};
    hint.sin_family = AF_INET;
    hint.sin_port = htons(65433); // Different port from TDMS server (65432)
    inet_pton(AF_INET, "127.0.0.1", &hint.sin_addr);

    std::cout << "?? Connecting to Python settings server (port 65433)..." << std::endl;

    if (connect(settingsSocket, (sockaddr *)&hint, sizeof(hint)) < 0)
    {
        std::cerr << "? Failed to connect to Python settings server on port 65433" << std::endl;
        std::cerr << "   Make sure server.py is running!" << std::endl;
        close(settingsSocket);
        settingsSocket = -1;
        settingsConnected = false;
        return;
    }

    std::cout << "? Connected to Python settings server on port 65433" << std::endl;
    settingsConnected = true;
}

// Receive settings string from Python and parse it
void receiveSettingsFromPython()
{
    if (!settingsConnected || settingsSocket < 0)
    {
        std::cerr << "? Not connected to settings server" << std::endl;
        return;
    }

    char buffer[4096];
    memset(buffer, 0, sizeof(buffer));

    std::cout << "? Waiting for settings from Python..." << std::endl;

    ssize_t received = recv(settingsSocket, buffer, sizeof(buffer) - 1, 0);

    if (received < 0)
    {
        std::cerr << "? Failed to receive settings from Python" << std::endl;
        settingsConnected = false;
        return;
    }

    if (received == 0)
    {
        std::cerr << "?? Connection closed by Python server" << std::endl;
        settingsConnected = false;
        return;
    }

    std::string settingsStr(buffer, received);

    // Remove trailing newline if present
    if (!settingsStr.empty() && settingsStr.back() == '\n')
    {
        settingsStr.pop_back();
    }

    std::cout << "?? Received settings string (" << settingsStr.length()
              << " characters)" << std::endl;

    // Parse the settings
    parseSettingsString(settingsStr);
}

// Disconnect from settings server
void disconnectFromSettingsServer()
{
    if (settingsSocket >= 0)
    {
        close(settingsSocket);
        settingsSocket = -1;
    }
    settingsConnected = false;
    std::cout << "?? Disconnected from Python settings server" << std::endl;
}

// Function to print all current settings
void printGlobalVariables()
{
    std::cout << "\n"
              << std::string(60, '=') << std::endl;
    std::cout << "?? CURRENT GLOBAL VARIABLES" << std::endl;
    std::cout << std::string(60, '=') << std::endl;

    std::cout << "\n?? SYSTEM SETTINGS:" << std::endl;
    std::cout << "  PAGE:                  " << gV.PAGE << std::endl;
    std::cout << "  SYSTEM_STAGE:          " << gV.SYSTEM_STAGE << std::endl;
    std::cout << "  DATE:                  " << gV.DATE << std::endl;
    std::cout << "  PROCEDURE:             " << gV.PROCEDURE << std::endl;

    std::cout << "\n?? THERAPY PARAMETERS:" << std::endl;
    std::cout << "  TASK:                  " << gV.TASK << std::endl;
    std::cout << "  MODE:                  " << gV.MODE << std::endl;
    std::cout << "  LEVEL:                 " << gV.LEVEL << std::endl;
    std::cout << "  HAND:                  " << gV.HAND << std::endl;
    std::cout << "  HOME:                  " << gV.HOME << std::endl;
    std::cout << "  TARGET:                " << gV.TARGET << std::endl;

    std::cout << "\n?? TRIAL CONFIGURATION:" << std::endl;
    std::cout << "  TRIALS_PER_BLOCK:      " << gV.TRIALS_PER_BLOCK << std::endl;
    std::cout << "  BLOCKS_PER_DAY:        " << gV.BLOCKS_PER_DAY << std::endl;
    std::cout << "  FIXATION_PERIOD:       " << gV.FIXATION_PERIOD << std::endl;
    std::cout << "  TRIAL_NUMBER:          " << gV.TRIAL_NUMBER << std::endl;

    std::cout << "\n?? TARGET ARRAY:" << std::endl;
    std::string targetPreview = gV.TARGETS_ARRAY.substr(0, 60);
    std::cout << "  TARGETS_ARRAY:         " << targetPreview
              << (gV.TARGETS_ARRAY.length() > 60 ? "..." : "") << std::endl;

    std::cout << "\n?? CONTROL FLAGS:" << std::endl;
    std::cout << "  EMERGENCY_STOP:        " << gV.EMERGENCY_STOP << std::endl;
    std::cout << "  END_STAGE:             " << gV.END_STAGE << std::endl;
    std::cout << "  THERAPY_STAGE:         " << gV.THERAPY_STAGE << std::endl;

    std::cout << "\n?? STATE FLAGS:" << std::endl;
    std::cout << "  FIXATE:                " << (gV.FIXATE ? "true" : "false") << std::endl;
    std::cout << "  IMAGINE_MOVEMENT:      " << (gV.IMAGINE_MOVEMENT ? "true" : "false") << std::endl;
    std::cout << "  MOVE:                  " << (gV.MOVE ? "true" : "false") << std::endl;
    std::cout << "  MOVEMENT_PREDICTED:    " << (gV.MOVEMENT_PREDICTED ? "true" : "false") << std::endl;
    std::cout << "  REST:                  " << (gV.REST ? "true" : "false") << std::endl;
    std::cout << "  END_OF_TRIAL:          " << (gV.END_OF_TRIAL ? "true" : "false") << std::endl;

    std::cout << "\n"
              << std::string(60, '=') << std::endl
              << std::endl;
}
// NEW: Connect to Python update server on port 65435
void connectToUpdateServer()
{
    updateSocket = socket(AF_INET, SOCK_STREAM, 0);
    if (updateSocket < 0)
    {
        std::cerr << "❌ Failed to create socket for update server" << std::endl;
        updateConnected = false;
        return;
    }

    sockaddr_in hint{};
    hint.sin_family = AF_INET;
    hint.sin_port = htons(65435); // New port for updates
    inet_pton(AF_INET, "127.0.0.1", &hint.sin_addr);

    // std::cout << "🔌 Connecting to Python update server (port 65435)..." << std::endl;

    if (connect(updateSocket, (sockaddr *)&hint, sizeof(hint)) < 0)
    {
        std::cerr << "⚠️ Failed to connect to Python update server on port 65435" << std::endl;
        std::cerr << "   Updates will be local only" << std::endl;
        close(updateSocket);
        updateSocket = -1;
        updateConnected = false;
        return;
    }

    std::cout << "✅ Connected to Python update server on port 65435" << std::endl;
    updateConnected = true;
}

// NEW: Send a single update to Python/app
void sendUpdateToPython(const std::string &key, const std::string &value)
{
    // Format: "UPDATE:key=value\n"
    std::string message = "UPDATE:" + key + "=" + value + "\n";

    if (!updateConnected || updateSocket < 0)
    {
        // Try to connect if not already connected
        connectToUpdateServer();

        if (!updateConnected)
        {
            std::cerr << "⚠️ Cannot send update - not connected to update server" << std::endl;
            return;
        }
    }

    ssize_t sent = send(updateSocket, message.c_str(), message.length(), 0);

    if (sent < 0)
    {
        std::cerr << "❌ Failed to send update to Python" << std::endl;
        updateConnected = false;
    }
    else
    {
        // std::cout << "📤 Sent update to app: " << key << " = " << value << std::endl;
    }
}

// NEW: Main function - update variable and send to app
void updateAndSend(const std::string &key, const std::string &value)
{
    std::cout << "\n"
              << std::string(60, '=') << std::endl;
    std::cout << "🔄 UPDATE AND SEND" << std::endl;
    std::cout << std::string(60, '=') << std::endl;

    // Update local variable
    std::cout << "📝 Updating local variable: " << key << " = " << value << std::endl;
    updateGlobalVariable(key, value);

    // Confirm update
    std::cout << "✅ Local update confirmed: " << key << " = ";

    // Print the actual value to confirm
    if (key == "TRIAL_NUMBER")
        std::cout << gV.TRIAL_NUMBER << std::endl;
    else if (key == "PROGRESS")
        std::cout << gV.PROGRESS << std::endl;
    else if (key == "TASK")
        std::cout << gV.TASK << std::endl;
    else if (key == "MODE")
        std::cout << gV.MODE << std::endl;
    else if (key == "LEVEL")
        std::cout << gV.LEVEL << std::endl;
    else if (key == "POSITION")
        std::cout << gV.POSITION << std::endl;
    else if (key == "THERAPY_STAGE")
        std::cout << gV.THERAPY_STAGE << std::endl;
    else if (key == "SVM_TRAINING_PROGRESS")
        std::cout << gV.SVM_TRAINING_PROGRESS << std::endl;
    else
        std::cout << value << std::endl;

    // Send to app
    std::cout << "📡 Sending to app..." << std::endl;
    sendUpdateToPython(key, value);

    std::cout << std::string(60, '=') << std::endl
              << std::endl;
}
// Add this function to globalVariables.cpp

// Send multiple updates at once to Python/app
void sendMultipleUpdates()
{
    std::cout << "\n"
              << std::string(60, '=') << std::endl;
    std::cout << "📦 SENDING MULTIPLE UPDATES" << std::endl;
    std::cout << std::string(60, '=') << std::endl;

    if (!updateConnected || updateSocket < 0)
    {
        connectToUpdateServer();
        if (!updateConnected)
        {
            std::cerr << "⚠️ Cannot send updates - not connected to update server" << std::endl;
            return;
        }
    }

    // Build single string with all VALUES separated by semicolons (no keys)
    std::stringstream updates;
    updates << "MULTI_UPDATE:";
    updates << (gV.END_OF_TRIAL ? "1" : "0") << ";";
    updates << gV.TRIAL_NUMBER << ";";
    updates << gV.HOME << ";";
    updates << (gV.FIXATE ? "1" : "0") << ";";
    updates << (gV.MOVE ? "1" : "0") << ";";
    updates << (gV.IMAGINE_MOVEMENT ? "1" : "0") << ";";
    updates << gV.THERAPY_STAGE << ";";
    updates << gV.TARGET << ";";
    updates << gV.POSITION << ";";
    updates << gV.CONGRATS_LEVEL << ";";
    updates << (gV.REST ? "1" : "0");
    updates << "\n";

    std::string message = updates.str();

    // Send the complete string
    ssize_t sent = send(updateSocket, message.c_str(), message.length(), 0);

    if (sent < 0)
    {
        std::cerr << "❌ Failed to send multiple updates to Python" << std::endl;
        updateConnected = false;
    }
    else
    {
        std::cout << "📤 Sent all updates in one message (values only):" << std::endl;
        std::cout << "   " << message.substr(13, message.length() - 14) << std::endl; // Remove prefix and \n for display
        std::cout << "   (" << (message.length() - 14) << " bytes)" << std::endl;
        std::cout << "\n📋 Order: END_OF_TRIAL;TRIAL_NUMBER;HOME;FIXATE;MOVE;IMAGINE_MOVEMENT;THERAPY_STAGE;TARGET;POSITION;CONGRATS_LEVEL;REST" << std::endl;
    }

    std::cout << "✅ Multiple updates sent" << std::endl;
    std::cout << std::string(60, '=') << std::endl
              << std::endl;
}

// Send the current csv directory to python to save files for a given trial/block
void send_csv_directory(const std::string &directory_path)
{
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0)
    {
        std::cerr << "Failed to create socket for csv directory" << std::endl;
        return;
    }

    struct sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(65436);
    inet_pton(AF_INET, "127.0.0.1", &server_addr.sin_addr);

    if (connect(sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
    {
        std::cerr << "Connection failed for csv directory" << std::endl;
        close(sock);
        return;
    }

    send(sock, directory_path.c_str(), directory_path.length(), 0);
    close(sock);

    // std::cout << "Sent CSV directory: " << directory_path << std::endl;
}
// NEW STUFF ENIGHMA ADDED BELLOW
bool send_specific_file(const std::string &file_path)
{
    std::cout << "📤 Sending file to app via BLE: " << file_path << std::endl;

    try
    {
        int sock = socket(AF_INET, SOCK_STREAM, 0);
        if (sock < 0)
        {
            std::cerr << "❌ Failed to create socket for sending file" << std::endl;
            return false;
        }

        struct sockaddr_in server_addr;
        server_addr.sin_family = AF_INET;
        server_addr.sin_port = htons(65437);
        inet_pton(AF_INET, "127.0.0.1", &server_addr.sin_addr);

        // Set timeout for connect
        struct timeval timeout;
        timeout.tv_sec = 5;
        timeout.tv_usec = 0;
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

        if (connect(sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
        {
            std::cerr << "❌ Failed to connect to file server on port 65437" << std::endl;
            close(sock);
            return false;
        }

        // Send file path
        std::string message = file_path + "\n";
        ssize_t sent = send(sock, message.c_str(), message.length(), 0);

        if (sent < 0)
        {
            std::cerr << "❌ Failed to send file path" << std::endl;
            close(sock);
            return false;
        }

        std::cout << "✅ Sent file path to Python (" << sent << " bytes)" << std::endl;

        // Wait for confirmation
        char response[16];
        ssize_t received = recv(sock, response, sizeof(response) - 1, 0);

        if (received > 0)
        {
            response[received] = '\0';
            std::string resp(response);

            if (resp.find("OK") != std::string::npos)
            {
                std::cout << "✅ Python confirmed file transmission started" << std::endl;
                close(sock);
                return true;
            }
            else
            {
                std::cerr << "⚠️ Python failed to send file" << std::endl;
            }
        }
        else
        {
            std::cerr << "⚠️ No response from Python" << std::endl;
        }

        close(sock);
        return false;
    }
    catch (const std::exception &e)
    {
        std::cerr << "❌ Error sending file: " << e.what() << std::endl;
        return false;
    }
}

// SYNCHRON FUNCTION
bool send_capital_I()
{
    const char *SOCKET_PATH = "/tmp/hid_keyboard.sock";

    int sock = socket(AF_UNIX, SOCK_STREAM, 0);
    if (sock < 0)
    {
        std::cerr << "Failed to create socket\n";
        return false;
    }

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, SOCKET_PATH, sizeof(addr.sun_path) - 1);

    if (connect(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        std::cerr << "Failed to connect to BLE keyboard socket\n";
        close(sock);
        return false;
    }

    // Capital I = key 0x0c with Shift modifier 0x02
    const char *command = "press:0x0c:0x02\n";
    ssize_t sent = write(sock, command, strlen(command));

    close(sock);

    if (sent > 0)
    {
        std::cout << "✅ Sent capital I to iPhone\n";
        return true;
    }
    return false;
}