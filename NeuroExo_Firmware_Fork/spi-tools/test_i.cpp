/**
 * PURPOSE: To provide a main that uses IMU and AMPLIFIER classes.
 * BY: Lianne Sánchez-Rodríguez & José J. González-España
 * INSTITUTION: University of Houston
 **/

/// The includes below are needed to compile and execute all the methods in the class.
#include "imu.hpp"
#include "amp.hpp"
#include <stdio.h>
#include <sys/time.h>
#include <unistd.h>
#include <iostream>
#include <fstream>
#include <chrono>
#include <sstream>
#include <list>
#include <string.h>
#include <time.h>
#include "Calibration_Collection.hpp"
//#include <boost/algorithm/string.hpp>
using namespace std;

/// Libraries from libsoc that is for gpio management because of the interrupt.
#include <libsoc_gpio.h>
#include <libsoc_debug.h>

/// Define the GPIO that will be used for input and the interrupt in this case is GPIO 115 for the BBB-W
#define GPIO_INPUT 115

/// Global variables for amplifier object, interrupt, imu object, and file so that it can be used by the interrupt service routine.
gpio *gpio_input;
Amplifier amp;
Imu imu;
ofstream myfile;
ofstream cleanfile;
int samples=0;

/// Callback interrupt handler, this can be used if libsoc library is installed and imported.
int interrupt_count = 0;
int callback_interrupt_handler(void *args){
	/// Collect from amplifier and collect from IMU devices.
    	samples++;
	amp.collectEeg();
	imu.collect();
	return EXIT_SUCCESS;
}

int main(int argc, char** argv){
	struct timeval begin, end;
    time_t timeStructure;
    
    /// Set up variables for GPIO including input/output, edge.
	gpio_input = libsoc_gpio_request(GPIO_INPUT, LS_GPIO_SHARED);
	libsoc_gpio_set_direction(gpio_input, INPUT);
	libsoc_gpio_set_edge(gpio_input, FALLING);

    /// These variables are taken from the command line we have the accelerometer sensitivity, gyroscope sensitivity, gain of EOG, gain of EEG, and time of trial.
    float sens_acc = stof(argv[1]);
	float sens_gyr = stof(argv[2]);
	int amp_eog = std::stoi(argv[3]);
	int amp_eeg = std::stoi(argv[4]);
	int time_command = std::stoi(argv[5]);
    
	/// Initialize IMU object and set up.
	imu = Imu();
    	imu.startImu();
   	imu.imuSet();
	imu.setSensAcc(sens_acc);
	imu.setSensGyr(sens_gyr);
    	
	/// Intialize Amplifier object and set up.
	amp = Amplifier();
	amp.startAmp();
	amp.setAmpEeg(amp_eeg);
	amp.setAmpEog(amp_eog);
	amp.startUp();

    /// Variables to save what the user writes in the command line.
	string mystr;
	int command;
    
	string fileName="data_data_collected_";
    	int numberOfFile=0;
	string tempName;

	string cleanFileName = "data/CleanFileName.txt";
    
	//int sps[10]; 
	//int samples_to_record =1;
	//int sps[samples_to_record];

	while(1){
        /// Equivalent to scanning from the command line stream.
		cout<< "Enter command: ";
		getline(cin, mystr);
		stringstream(mystr)>>command;

		switch(command){
                
            /// Case 0 is for collection of data both IMU and amplifier data.
			case 0:{
                		/// Name the file to save data in and open the file to start writing on it.
                		///timeStructure = time(NULL);
                		//tempName = ctime(&timeStructure);
				//tempName = "%s", tempName;
				fileName = "data/data_collected.txt";

				std::cout << tempName << flush;
				//fileName = fileName + numberOfFile; //fileName.append(numberOfFile);//+".txt";//;"data/data_collected_"+ tempName+".txt";//+ tempName +".txt";
				
				//boost::erase_all(fileName, "$");
				//std::string::erase(fileName, '$');
				int i=0;

				myfile.open(fileName);
               			cleanfile.open(cleanFileName);
			       //for(i=0; i<samples_to_record;i++){	
                /// Start with chronometer the time passed and save the current time on start and link the interrupt handler.
				auto start = std::chrono::steady_clock::now();
				libsoc_gpio_callback_interrupt(gpio_input, &callback_interrupt_handler, (void *) &interrupt_count);
				
                /// Waste cycles of computer waiting for the devices to interrupt the routine.
				do{
				} while(std::chrono::steady_clock::now()-start<= std::chrono::seconds(time_command));
                
                /// Cancel the interrupt service routing that way the device will not keep interrupting reading the files and writing to them.
				libsoc_gpio_callback_interrupt_cancel(gpio_input);
				
                /// Go through the amplifiers data structures and write to file.
				while(amp.s.size()>=1){
					//std::cout << "AMP TRANSLATE" << flush;
					myfile<<amp.s.front() << endl;
					amp.s.pop_front();
				}

				while(imu.s.size()>=1){
					//std::cout << "IMU TRANSLATE" << flush;
					myfile <<imu.s.front() << endl;
					imu.s.pop_front();
				}

				//myfile.close();

				while(amp.filtered.size()>=1){
					//std::cout << "ALOH FILTERED" << flush;
					cleanfile << amp.filtered.front() << endl;
					amp.filtered.pop_front();
				}

				//std::cout << samples << endl;
				//sps[i]=samples;
				//std::cout << sps[i] << endl;
				//samples=0;
				//}

			       while(amp.times.size()>=1){
					//std::cout << amp.times.front()<<endl;
					amp.times.pop_front();
			       }
			       

			       // Calculate the samples per second average of the runs
			       
			       //std::cout << "------ AVERAGE SPS ------"<<endl;
			       //float sum_temp = 0;
			       //for(int j=0; j<samples_to_record; j++){
				//       std::cout << sum_temp << endl;
				 //      sum_temp = sum_temp+sps[j];
			       //}

			       //float average = sum_temp/i;
			       //std::cout << average << std::endl;
               	

			      //while(amp.times.size()>=1){
				//std::cout << amp.times.front()<<endl;
				//amp.times.pop_front();
				
			     // } 
                /// Close the file.
				cleanfile.close();
				myfile.close();
				numberOfFile++;
			}
                
				break;
                
            /// Case 1 is for collection of test data.
            case 1:{
                /// Name the file to save data in and open the file to start writing on it.
                timeStructure = time(NULL);
                tempName = ctime(&timeStructure);
                fileName = "data/data_collected_test"+ tempName +".txt";
                myfile.open(fileName);
                
                /// Change the set up of the amplifier to test mode.
                amp.testAmp();
                
                /// Start with chronometer the time passed and save the current time on start and link the interrupt handler.
                auto start = std::chrono::steady_clock::now();
                libsoc_gpio_callback_interrupt(gpio_input, &callback_interrupt_handler, (void *) &interrupt_count);
                
                /// Waste cycles of computer waiting for the devices to interrupt the routine.
                do{
                } while(std::chrono::steady_clock::now()-start<= std::chrono::seconds(time_command));
                
                /// Cancel the interrupt service routing that way the device will not keep interrupting reading the files and writing to them.
                libsoc_gpio_callback_interrupt_cancel(gpio_input);
                
                /// Go through the amplifiers data structures and write to file.
                while(amp.s.size()>=1){
                    myfile<<amp.s.front() << flush;
                    amp.s.pop_front();
                }

                /// Go through the imu data structures and write to file.
                while(imu.s.size()>=1){
                    myfile << imu.s.front() << flush;
                    imu.s.pop_front();
                }
                
                /// Close the file.
                myfile.close();
                numberOfFile++;
                }
                break;
                
            /// Case 2 is for measuring of impedance using the amplifier device.
			case 2:{
			       amp.impedance();	
                    }
                    break;
                
            /// Case 3 Exit and close every file.
			case 3:{
                /// Close imu and amplifier files.
				imu.closeFile();
				amp.closeFile();
				return 0;
                }
			       break;
			case 4: {
				std::cout << "Running SPI Read Test via CalibrationAmp..." << std::endl;
				
				Calibration cal;

				cal.startAmp();

				// Set EEG and EOG gain before testing (optional but recommended)
				cal.setAmpEeg(amp_eeg);  // Example gain
				cal.setAmpEog(amp_eog);

				// Example SPI command (adjust as needed for your protocol)
				uint8_t readCmd[27] = { 0x00 };  // Usually first byte is 0x00 for a read
				cal.sendCommand(readCmd);

				const uint8_t* data = cal.getRawRx();

				std::cout << "Raw SPI Response: ";
				for (int i = 0; i < 27; ++i) {
					printf("%02x ", data[i]);
				}
				std::cout << std::endl;
				break;
			}
		}
		

	
	}
	return 0;
}

