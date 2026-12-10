/**
 * PURPOSE: To provide a class that will allow the transfer and set up of amplifier device used for Brain-eNet project.
 * BY: Lianne Sánchez-Rodríguez & José J. González-España
 * INSTITUTION: University of Houston
 **/
#include "amp.hpp"
#include <iomanip>
#include <sstream>
#include <iostream>
#include "FIR-filter-class/filt.h"
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <chrono>  // For std::chrono
#include <cstdlib> // for rand() and srand()
#include "globalVariables.hpp"
/***
 * METHOD: The changeBuff() method is used to communicate via SPI to the amplifier using the command ioctl.
 * PARAMETERS:  uint8_t hex[] - Array that has all the values to be communicated to the amplifier.
 *              int fd - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
extern std::atomic<bool> stopRequested;
void Amplifier::changeBuff(uint8_t hex[], int fd, spi_ioc_transfer *transfer)
{
    /// The printf statement clears the buffer to be able to send and print the items.
    printf("\r\n");

    /// For loop to move into transfer buffer the hexadecimals needed to be transferred.
    for (int m = 0; m < len_data; m++)
    {
        tx_buff_2[m] = hex[m];
    }

    /// "ioctl" is a system call for device specific input/output. This will transfer into the device the data.
    ioctl(fd, SPI_IOC_MESSAGE(1), transfer);
    // printf("%.2x %.2x %.2x", rx_buff_2[0], rx_buff_2[1], rx_buff_2[2]);

    /// Additional structure to get data to filter later on.
    // for(int z=0;z<len_data;z++){postH[z]=rx_buff_2[z];}
}

/***
 * METHOD: The startUpSequence() is the sequence of commands needed to set up the amplifier for all data collection and interaction. Please look at the manual for each command's meaning.
 * PARAMETERS:  int fd - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Amplifier::startUpSequence(int fd, spi_ioc_transfer *transfer)
{
    /// "hexes" array is initially filled with 27 0x00's
    /// The 0x11 command stops the continuously reading if data.
    hexes[0] = 0x11;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Default BIAS estimation sequence.
    hexes[0] = 0x43;
    hexes[1] = 0x00;
    hexes[2] = 0xE0;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Defines sampling frequency at 0x95 = 500Hz, 0x96 = 250Hz. There is a discrepancy between this and the documentation.
    hexes[0] = 0x41;
    hexes[1] = 0x00;
    hexes[2] = 0x96;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// This sequence allows for NO TESTING SEQUENCE INTERNALLY. If need to change testing this is the line that might need to be changed.
    hexes[0] = 0x42;
    hexes[1] = 0x00;
    hexes[2] = 0xC0;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// This sequence establishes NO P-channel used for the BIAS estimation/derivation.
    hexes[0] = 0x4D;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// This sequence establishes NO N-channel used for the BIAS estimation/derivation.
    hexes[0] = 0x4E;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// This sequence established the amplifier inputs shorted.
    hexes[0] = 0x45;
    hexes[1] = 0x07;
    hexes[2] = 0x01;
    hexes[3] = 0x01;
    hexes[4] = 0x01;
    hexes[5] = 0x01;
    hexes[6] = 0x01;
    hexes[7] = 0x01;
    hexes[8] = 0x01;
    hexes[9] = 0x01;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// The sequence enables the "read data continously" mode.
    hexes[0] = 0x10;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    hexes[3] = 0x00;
    hexes[4] = 0x00;
    hexes[5] = 0x00;
    hexes[6] = 0x00;
    hexes[7] = 0x00;
    hexes[8] = 0x00;
    hexes[9] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// The sequence allows to start reading data from the amplifier.
    hexes[0] = 0x08;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// The 0x11 command stops the continuously reading of data.
    hexes[0] = 0x11;
    changeBuff(hexes, fd, transfer);
}
Eigen::MatrixXd Amplifier::FilterVoltage(const Eigen::MatrixXd &voltageMatrix, double LowBound, double HighBound)
{
    int rows = voltageMatrix.rows();
    int cols = voltageMatrix.cols();

    Eigen::MatrixXd filteredMatrix(rows, cols);
    Filter *filtering = new Filter(BPF, 2, 240.0, LowBound, HighBound);

    for (int i = 0; i < rows; i++)
    {
        for (int j = 0; j < cols; j++)
        {
            double filteredValue = filtering->do_sample(voltageMatrix(i, j));
            filteredMatrix(i, j) = filteredValue;
        }
    }
    delete filtering;
    return filteredMatrix;
}

double Amplifier::ConvertToOhms(const Eigen::MatrixXd &matrix)
{
    Eigen::MatrixXd transposed = matrix.transpose();
    double vMax = transposed.maxCoeff();
    double vMin = transposed.minCoeff();
    double result = ((vMax - vMin) * 1000000000 / (6)) * sqrt(2);
    return result;
}

/***
 * METHOD: The toVoltage() method transforms a 3 byte hexadecimal number into a decimal number using the 2's complement method and the gain value conversion (GVC) method.
 * PARAMETERS:  uint8_t number[] - An array that contains the 3 bytes that need to be concatenated and transformed into a decimal number.
 *              int index - The index refers to which index in the array the conversion should be inserted in; given that we have 8 channels.
 * RETURN: This method returns nothing.
 ***/
/***
 * METHOD: The toVoltage() method converts an array of bytes into voltages corresponding to 8 channels.
 *         It uses the 2's complement method to interpret signed data and applies the gain value conversion (GVC) to scale it to voltages.
 * PARAMETERS: uint8_t number[] - An array containing the raw byte data. Each channel has 3 bytes, making a total of 24 bytes for 8 channels.
 * RETURN: This method returns nothing. It stores the final voltage values in the local array 'volts'.
 ***/
void Amplifier::toVoltage(uint8_t number[])
{
    double gain = 24.0;
    double multiplier = (9.0 / gain) / pow(2, 24); // Conversion Factor

    for (int i = 0; i < 8; i++)
    {
        int index_one = i * 3;
        int index_two = index_one + 1;
        int index_three = index_one + 2;

        uint8_t number_one = number[index_one];
        uint8_t number_two = number[index_two];
        uint8_t number_three = number[index_three];

        bool is_positive = number_one <= 0x7F;

        uint8_t number_volts[4];
        number_volts[0] = is_positive ? 0x00 : 0xFF;
        number_volts[1] = number_one;
        number_volts[2] = number_two;
        number_volts[3] = number_three;

        // Combine into signed 32-bit int
        int32_t signed_value = (int32_t)((number_volts[0] << 24) |
                                         (number_volts[1] << 16) |
                                         (number_volts[2] << 8) |
                                         number_volts[3]);

        volts[i] = signed_value * multiplier;
    }
}

/***
 * METHOD: The startEegStream() is the sequence of commands needed to set up the amplifier for all data collection and interaction. Please look at the manual for each command's meaning.
 * PARAMETERS:  int fd - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Amplifier::startEegStream(int fd, spi_ioc_transfer *transfer)
{
    /// The following sequence  from line 218 until the next changeBuff() call will be to set up the gains of each EEG and EOG channel.
    ///  Ch 1-5 have a gain of 24 (0x68) and Ch6-8 have a gain of 1 (0x08)
    hexes[0] = 0x45;
    hexes[1] = 0x07;

    /// The lines access the setting inserted by the user on the command line. These can be hardcoded if needed.
    uint8_t a_eeg = this->gainHexValues[this->ampEeg];
    uint8_t a_eog = this->gainHexValues[this->ampEog];

    /// Ending the sequence of setting up the gains.
    hexes[2] = a_eeg;
    hexes[3] = a_eeg;
    hexes[4] = a_eeg;
    hexes[5] = a_eeg;
    hexes[6] = a_eeg;
    hexes[7] = a_eog;
    hexes[8] = a_eog;
    hexes[9] = a_eog;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    // The below lines are for reading the receiver buffer; This is for debugging purposes please do not DELETE only comment out.
    hexes[0] = 0x25;
    hexes[1] = 0x07;
    hexes[2] = 0x00;
    hexes[3] = 0x00;
    hexes[4] = 0x00;
    hexes[5] = 0x00;
    hexes[6] = 0x00;
    hexes[7] = 0x00;
    hexes[8] = 0x00;
    hexes[9] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Uncomment the following printf line to see the values intilized when doing set up.
    printf("%.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x", rx_buff_2[0], rx_buff_2[1], rx_buff_2[2], rx_buff_2[3], rx_buff_2[4], rx_buff_2[5], rx_buff_2[6], rx_buff_2[7], rx_buff_2[8], rx_buff_2[9], rx_buff_2[10], rx_buff_2[11], rx_buff_2[12], rx_buff_2[13], rx_buff_2[14], rx_buff_2[15], rx_buff_2[16], rx_buff_2[17], rx_buff_2[18], rx_buff_2[19], rx_buff_2[20], rx_buff_2[21], rx_buff_2[22], rx_buff_2[23], rx_buff_2[24], rx_buff_2[25], rx_buff_2[26]);

    /// The following sequence is to register to control if SRB1, reference, is connected to all inverting inputs. This is used in positive mode. In this case SRB1 is connected.
    hexes[0] = 0x55;
    hexes[1] = 0x00;
    hexes[2] = 0x20;
    hexes[3] = 0x00;
    hexes[4] = 0x00;
    hexes[5] = 0x00;
    hexes[6] = 0x00;
    hexes[7] = 0x00;
    hexes[8] = 0x00;
    hexes[9] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// All positive channels used for bias derivation. This can be adjusted depending on the case/application.
    hexes[0] = 0x4D;
    hexes[1] = 0x00;
    hexes[2] = 0xFF;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// All negative channels used for bias derivation. This can be adjusted depending on the case/application.
    hexes[0] = 0x4E;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Enable internal reference buffer for bias estimation. Bias internal estimation is enable. This can be adapted depending of application/case.
    hexes[0] = 0x43;
    hexes[2] = 0xEC; // CHANGE 2 JOSE
    changeBuff(hexes, fd, transfer);
    sleep(0.20);

    /// Read data discrete mode. Could be changed for 0x10 which would be reading data continously.
    hexes[0] = 0x10;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Command to start reading data.
    hexes[0] = 0x08;
    changeBuff(hexes, fd, transfer);
    usleep(20000);
}

void Amplifier::testEegStream(int fd, spi_ioc_transfer *transfer)
{
    /// The following sequence is to stop reading in continous mode.
    hexes[0] = 0x11;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    hexes[3] = 0x00;
    hexes[4] = 0x00;
    hexes[5] = 0x00;
    hexes[6] = 0x00;
    hexes[7] = 0x00;
    hexes[8] = 0x00;
    hexes[9] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// This sequence defines that the test signal is going to be generated internally. Notifying the corresponding register of the test mode.
    hexes[0] = 0x42;
    hexes[2] = 0xD0;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// The following sequence  from line 218 until the next changeBuff() call will be to set up the gains of each EEG and EOG channel.
    ///  Ch 1-5 have a gain of 24 (0x68) and Ch6-8 have a gain of 1 (0x08)
    hexes[0] = 0x45;
    hexes[1] = 0x07;

    /// The lines access the setting inserted by the user on the command line. These can be hardcoded if needed.
    uint8_t a_eeg = this->gainHexValues[this->ampEeg];
    uint8_t a_eog = this->gainHexValues[this->ampEog];

    /// Ending the sequence of setting up the gains.
    hexes[2] = a_eeg;
    hexes[3] = a_eeg;
    hexes[4] = a_eeg;
    hexes[5] = a_eeg;
    hexes[6] = a_eeg;
    hexes[7] = a_eog;
    hexes[8] = a_eog;
    hexes[9] = a_eog;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Print statement to verify the gains; can be uncommented if needed.
    //        printf("%.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x %.02x", rx_buff_2[0],rx_buff_2[1],rx_buff_2[2],rx_buff_2[3],rx_buff_2[4],rx_buff_2[5],rx_buff_2[6],rx_buff_2[7],rx_buff_2[8],rx_buff_2[9],rx_buff_2[10],rx_buff_2[11],rx_buff_2[12],rx_buff_2[13],rx_buff_2[14],rx_buff_2[15],rx_buff_2[16],rx_buff_2[17], rx_buff_2[18],rx_buff_2[19],rx_buff_2[20],rx_buff_2[21],rx_buff_2[22],rx_buff_2[23],rx_buff_2[24],rx_buff_2[25],rx_buff_2[26],rx_buff_2[27]);

    /// The following sequence is to start reading the data continously.
    hexes[0] = 0x10;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    hexes[3] = 0x00;
    hexes[4] = 0x00;
    hexes[5] = 0x00;
    hexes[6] = 0x00;
    hexes[7] = 0x00;
    hexes[8] = 0x00;
    hexes[9] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Start reading data
    hexes[0] = 0x08;
    changeBuff(hexes, fd, transfer);
    usleep(20000);
}
/***
 * METHOD: The collectEeg() method collects EEG signals from amplifier, calls the toVoltage() method to convert the values into voltage values, and transforms the results into a string to be moved into a .txt file.
 * PARAMETERS:  None
 * RETURN: This method returns nothing.
 ***/
void Amplifier::collectEeg()
{
    hexes[0] = 0x00;
    changeBuff(hexes, fd, &trx);
    int index = 0;

    // Step 1: Convert raw bytes to voltage (1 sample = 1 row, 8 columns)
    for (int k = 3; k < 27; k = k + 3)
    {
        num_to_convert[1] = postH[k];
        num_to_convert[2] = postH[k + 1];
        num_to_convert[3] = postH[k + 2];
        toVoltage(num_to_convert);
        index++;
    }

    // Step 2: Create 1x8 matrix to hold voltages
    Eigen::MatrixXd voltMatrix(1, 8);
    for (int i = 0; i < 8; i++)
    {
        voltMatrix(0, i) = volts[i];
    }

    // Step 3: Apply bandpass filter (e.g., 6–8 Hz range)
    Eigen::MatrixXd filtered = this->FilterVoltage(voltMatrix, 33.0, 30.0);

    // Step 4: Convert to ohms
    double impedance = this->ConvertToOhms(filtered);

    // Step 5: Print results
    std::cout << "Filtered Voltages: " << filtered << std::endl;
    std::cout << "Estimated Impedance (Ohms): " << impedance << std::endl;

    // Resume normal streaming if needed
    hexes[0] = 0x08;
    changeBuff(hexes, fd, &trx);
}

/***
 * METHOD: The stopStream() is the sequence of commands needed to stop streaming data.
 * PARAMETERS:  int fd - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Amplifier::stopStream(int fd, spi_ioc_transfer *transfer)
{
    /// This sequence is to stop reading data continously.
    hexes[0] = 0x11;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    hexes[3] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);
}

/***
 * METHOD: The resumeStream() is the sequence of commands needed to resume streaming data.
 * PARAMETERS:  int fd - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Amplifier::resumeStream(int fd, spi_ioc_transfer *transfer)
{
    /// This sequence defines that no internal testing sequence will be generated.
    hexes[0] = 0x42;
    hexes[1] = 0x00;
    hexes[2] = 0xC0;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Default BIAS estimation sequence.
    hexes[0] = 0x43;
    hexes[1] = 0x00;
    hexes[2] = 0xEC;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// Impedance mode deactivated. One might one to activate this sequence after finishing the impedance mode.
    hexes[0] = 0x44;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// P-lead off deactivated. This sequence establishes NO P-channel used for the BIAS estimation/derivation.
    hexes[0] = 0x4F;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    /// N-lead off deactivated. This sequence establishes NO N-channel used for the BIAS estimation/derivation.
    hexes[0] = 0x50;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);
}

/***
 * METHOD: The measureImpedance() is the sequence of commands needed to start streaming impedance.
 * PARAMETERS:  int fd - File that is being used for SPI purposes.
 *              spi_ioc_transfer *transfer - Transfer struct needed for SPI purposes.
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Amplifier::measureImpedance(int fd, spi_ioc_transfer *transfer)
{
    // Connect to Python for BLE transmission
    connectToPythonServer();

    if (!pythonConnected)
    {
        std::cerr << "❌ Failed to connect to Python server" << std::endl;
        // return;
    }
    // std::cout << "BEFORE calling changeBuff" << std::endl;
    // Configure amplifier for impedance mode
    hexes[0] = 0x42;
    hexes[1] = 0x00;
    hexes[2] = 0xD0;
    changeBuff(hexes, fd, transfer);
    usleep(20000);
    // std::cout << "AFTER calling changeBuff" << std::endl;
    hexes[0] = 0x43;
    hexes[1] = 0x00;
    hexes[2] = 0xE4;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    hexes[0] = 0x44;
    hexes[1] = 0x00;
    hexes[2] = 0x01;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    hexes[0] = 0x4F;
    hexes[1] = 0x00;
    hexes[2] = 0xFF;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    hexes[0] = 0x50;
    hexes[1] = 0x00;
    hexes[2] = 0x00;
    changeBuff(hexes, fd, transfer);
    usleep(20000);

    std::cout << "\n=== CONTINUOUS IMPEDANCE CHECK STARTING ===" << std::endl;
    // std::cout << "Streaming impedance values to app..." << std::endl;
    // std::cout << "Press Ctrl+C to stop\n"
    //   << std::endl;

    const int sampleCount = 25;
    impedanceStreamActive = true;
    double lastImpedances[8];
    // Loop continues while both flags are true
    while (impedanceStreamActive && !stopRequested && !gV.EMERGENCY_STOP) // removing && pythonConnected to let it run locally
    {
        Eigen::MatrixXd voltageMatrix(sampleCount, 8);
        double impedances[8];

        // Collect 25 samples
        for (int k = 0; k < sampleCount; k++)
        {
            memset(hexes, 0x00, sizeof(hexes));
            hexes[0] = 0x00;
            changeBuff(hexes, fd, transfer);
            usleep(4000); // 4ms = 250 Hz

            for (int b = 0; b < 24; b++)
            {
                num_to_convert[b] = rx_buff_2[3 + b];
            }
            toVoltage(num_to_convert);

            for (int l = 0; l < 8; l++)
            {
                voltageMatrix(k, l) = volts[l];
            }
        }

        // Compute impedance for each channel
        for (int ch = 0; ch < 8; ch++)
        {
            Eigen::VectorXd channelData = voltageMatrix.col(ch);
            Eigen::MatrixXd channelMatrix = channelData;
            Eigen::MatrixXd filtered = FilterVoltage(channelMatrix, 6.0, 8.0);
            impedances[ch] = ConvertToOhms(filtered);
        }

        // Print to console   -> Dont do this anymore, not needed
        // std::cout << "\r";
        // for (int ch = 0; ch < 5; ch++)
        // {
        //     std::cout << "EEG" << (ch + 1) << ":" << std::fixed << std::setprecision(0)
        //               << impedances[ch] << "Ω ";
        // }
        // for (int ch = 5; ch < 8; ch++)
        // {
        //     std::cout << "EOG" << (ch - 4) << ":" << std::fixed << std::setprecision(0)
        //               << impedances[ch] << "Ω ";
        // }
        // std::cout << std::flush;

        // Send to app via BLE
        if (pythonConnected)
        {
            sendImpedanceToApp(impedances);
        }
        // Save the last impedance
        for (int i = 0; i < 8; i++)
            lastImpedances[i] = impedances[i];
        usleep(900000); // ~1 second total
    }

    std::cout << "\n✅ Impedance measurement stopped" << std::endl;
    // Send the last impedance to app for storing purposes
    // if (pythonConnected)
    // {
    //     sendImpedanceToApp(lastImpedances);
    // }

    filesystem::path saveFolderPath = "/home/debian/Desktop/subject_impedance";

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

    // Add 'Impedance_' to start of date + time string
    string fileName = "Impedance_" + date + "_" + time;

    // Compute Save Folder Path
    string channels[] = {"EEG1", "EEG2", "EEG3", "EEG4", "EEG5", "EOG1", "EOG2", "EOG3"};
    ofstream file(saveFolderPath / (fileName + ".csv"));
    if (!file.is_open())
    {
        cerr << "Failed to open/create file: " << fileName << endl;
        return;
    }
    // Write header row with channel names
    for (int i = 0; i < 8; i++)
    {
        file << channels[i];
        if (i < 7)
            file << ","; // separate headers with comma
    }
    file << "\n";

    // Write data rows
    for (int i = 0; i < 8; i++)
    {
        file << lastImpedances[i];
        if (i < 7)
            file << ","; // separate elements with comma
    }
    file << "\n";
    file.close();
    cout << "[MEASURE IMPEDANCE]CSV file named " << fileName << " has been created" << endl;
}
/***
 * METHOD: The startAmp() method is the start and set up the SPI bus and file.
 * PARAMETERS:  None
 * RETURN: This method returns nothing, just sends the message to the appropriate bus.
 ***/
void Amplifier::startAmp()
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
    fd = open(SPI_DEVICE, O_RDWR);

    /// Create a filter with the parameters of 4th order, 250 sampling frequency, to filter between 7-8Hz.
    /// The filter will be used for the measure impedance method.
    filtering = new Filter(BPF, 4, 240.0, 6.0, 8.0);

    high_pass = new Filter(HPF, 4, 240.0, 0.5);

    wh.setZero();
    Pt1.setZero();
    for (int i = 0; i < Pt1.rows(); i += 3)
    {
        Pt1.block(i, 0, 3, 3).diagonal().setConstant(0.5);
    }

    /// The if statement returns whether the file/buffer pointer can be accessed or not. If not an error might come up.
    if (fd < 0)
    {
        printf("Could not open the SPI device...\r\n");
        exit(EXIT_FAILURE);
    }

    /// The if statement is to check if the read mode can be accessed. If not error will be shown in terminal.
    ret = ioctl(fd, SPI_IOC_RD_MODE32, &scratch32);
    if (ret != 0)
    {
        printf("Could not read SPI mode...\r\n");
        close(fd);
        exit(EXIT_FAILURE);
    }

    /// The following statements are to set up writing mode for SPI bus. If not error will show up in the terminal.
    scratch32 |= SPI_MODE_1;
    ret = ioctl(fd, SPI_IOC_WR_MODE32, &scratch32);
    if (ret != 0)
    {
        printf("Could not write SPI mode...\r\n");
        close(fd);
        exit(EXIT_FAILURE);
    }

    /// The statements below are to verify if the speed of the buffer can be observed. If not error will show up in terminal.
    ret = ioctl(fd, SPI_IOC_RD_MAX_SPEED_HZ, &scratch32);
    if (ret != 0)
    {
        printf("Could not read the SPI max speed...\r\n");
        close(fd);
        exit(EXIT_FAILURE);
    }

    /// The statement is to write the SPI speed. If not possible the error will show up in the terminal.
    scratch32 = 15000000;
    ret = ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &scratch32);
    if (ret != 0)
    {
        printf("Could not write the SPI max speed...\r\n");
        close(fd);
        exit(EXIT_FAILURE);
    }
}

/***
 * METHOD: The startUp() method is a helper method that calls startUpSequence() and startEegStream().
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Amplifier::startUp()
{
    startUpSequence(fd, &trx);
    startEegStream(fd, &trx);
}

/***
 * METHOD: The impedance() method is a helper method that calls measureImpedance().
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Amplifier::impedance()
{
    measureImpedance(fd, &trx);
}

/***
 * METHOD: The closeFile() method is a helper method that closes the SPI file.
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Amplifier::closeFile()
{
    close(fd);
    delete filtering;
}

/***
 * METHOD: The setAmpEog() setter method to change the EOG amplification.
 * PARAMETERS:  int amplification - integer referring to the index of the option from 0-6 where each number corresponds to an amplification.
 * RETURN: None
 ***/
void Amplifier::setAmpEog(int amplification)
{
    this->ampEog = amplification;
}
/***
 * METHOD: The getAmpEog() setter method to get the EOG amplification.
 * PARAMETERS:  None
 * RETURN: Integer value of the current EOG amplification
 ***/
int Amplifier::getAmpEog()
{
    return this->ampEog;
}
/***
 * METHOD: The setAmpEeg() setter method to change the EEG amplification.
 * PARAMETERS:  int amplification - integer referring to the index of the option from 0-6 where each number corresponds to an amplification.
 * RETURN: None
 ***/
void Amplifier::setAmpEeg(int amplification)
{
    this->ampEeg = amplification;
}
/***
 * METHOD: The getAmpEeg() setter method to get the EEG amplification.
 * PARAMETERS:  None
 * RETURN: Integer value of the current EEG amplification
 ***/
int Amplifier::getAmpEeg()
{
    return this->ampEeg;
}
/***
 * METHOD: The testAmp() helper method to get the EEG test mode activation.
 * PARAMETERS:  None
 * RETURN: None
 ***/
void Amplifier::testAmp()
{
    testEegStream(fd, &trx);
}
void Amplifier::sendCommand(const uint8_t *command)
{
    if (!command)
    {
        std::cerr << "Null command passed to sendCommand()" << std::endl;
        return;
    }

    for (int i = 0; i < 27; ++i)
    {
        tx_buff_2[i] = command[i];
    }

    if (fd < 0)
    {
        std::cerr << "Invalid file descriptor in sendCommand()" << std::endl;
        return;
    }

    ioctl(fd, SPI_IOC_MESSAGE(1), &trx);
}

const uint8_t *Amplifier::getRawRx() const
{
    return rx_buff_2;
}

Eigen::MatrixXd Amplifier::getRawSampleAsMatrix()
{
    hexes[0] = 0x00;             // Read command
    changeBuff(hexes, fd, &trx); // rx_buff_2 is filled

    // Extract channel data
    for (int i = 0; i < 24; ++i)
    {
        num_to_convert[i] = rx_buff_2[3 + i];
    }

    toVoltage(num_to_convert);

    // Copy to 1x8 Eigen matrix
    Eigen::MatrixXd voltMatrix(1, 8);
    for (int ch = 0; ch < 8; ++ch)
    {
        voltMatrix(0, ch) = volts[ch];
    }

    return voltMatrix;
}
void Amplifier::connectToPythonServer()
{
    pythonSocket = socket(AF_INET, SOCK_STREAM, 0);
    if (pythonSocket < 0)
    {
        std::cerr << "❌ Failed to create socket for Python server" << std::endl;
        pythonConnected = false;
        return;
    }

    sockaddr_in hint{};
    hint.sin_family = AF_INET;
    hint.sin_port = htons(65432);
    inet_pton(AF_INET, "127.0.0.1", &hint.sin_addr);

    if (connect(pythonSocket, (sockaddr *)&hint, sizeof(hint)) < 0)
    {
        std::cerr << "❌ Failed to connect to Python server" << std::endl;
        close(pythonSocket);
        pythonConnected = false;
        return;
    }

    pythonConnected = true;
}

void Amplifier::sendImpedanceToApp(double impedances[8])
{
    if (!pythonConnected || pythonSocket < 0)
        return;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    for (int i = 0; i < 8; i++)
    {
        oss << impedances[i];
        if (i < 7)
            oss << ";";
    }
    oss << "\n";

    std::string message = oss.str();

    // ADD THIS DEBUG LINE:  -> REMOVING, NOT NEEDED
    // std::cout << "\n?? Sending to Python: " << message << std::flush;

    ssize_t sent = send(pythonSocket, message.c_str(), message.size(), 0);

    if (sent < 0)
    {
        std::cerr << "? Failed to send impedance to Python" << std::endl;
    }
}
void Amplifier::disconnectPython()
{
    if (pythonSocket >= 0)
    {
        close(pythonSocket);
        pythonSocket = -1;
    }
    pythonConnected = false;
}
void Amplifier::stopImpedance()
{
    impedanceStreamActive = false;
}

//};