#include <iostream>
#include <string>
#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sstream>
#include <iomanip>
#include <thread>
#include <atomic>
#include <mutex>
#include <algorithm>
#include <cerrno>

class MockArmServer {
private:
    int serverSocket;
    int clientSocket;
    std::atomic<double> currentPosition;
    std::atomic<bool> running;
    std::mutex posMutex;
    bool inMaxPositionMode;
    bool printPositionUpdates;

public:
    MockArmServer() : serverSocket(-1), clientSocket(-1), currentPosition(0.0),
        running(true), inMaxPositionMode(false), printPositionUpdates(false) {
    }

    bool start(int port = 11999) {
        serverSocket = socket(AF_INET, SOCK_STREAM, 0);
        if (serverSocket < 0) {
            std::cerr << "Failed to create socket" << std::endl;
            return false;
        }

        int opt = 1;
        setsockopt(serverSocket, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        sockaddr_in serverAddr{};
        serverAddr.sin_family = AF_INET;
        serverAddr.sin_addr.s_addr = INADDR_ANY;
        serverAddr.sin_port = htons(port);

        if (bind(serverSocket, (sockaddr*)&serverAddr, sizeof(serverAddr)) < 0) {
            std::cerr << "Failed to bind to port " << port << std::endl;
            close(serverSocket);
            return false;
        }

        if (listen(serverSocket, 1) < 0) {
            std::cerr << "Failed to listen" << std::endl;
            close(serverSocket);
            return false;
        }

        std::cout << "🤖 Mock Arm Server listening on port " << port << std::endl;
        return true;
    }

    void run() {
        while (running) {
            std::cout << "⏳ Waiting for client connection..." << std::endl;

            sockaddr_in clientAddr{};
            socklen_t clientLen = sizeof(clientAddr);
            clientSocket = accept(serverSocket, (sockaddr*)&clientAddr, &clientLen);

            if (clientSocket < 0) {
                if (running) {
                    std::cerr << "Failed to accept connection" << std::endl;
                }
                continue;
            }

            std::cout << "✅ Client connected!" << std::endl;
            handleClient();

            close(clientSocket);
            clientSocket = -1;
            std::cout << "🔌 Client disconnected\n" << std::endl;
        }
    }

    void handleClient() {
        char buffer[1024];

        while (running) {
            memset(buffer, 0, sizeof(buffer));

            struct timeval tv;
            tv.tv_sec = 0;
            tv.tv_usec = 100000; // 100ms timeout
            setsockopt(clientSocket, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

            int bytesRead = recv(clientSocket, buffer, sizeof(buffer) - 1, 0);

            if (bytesRead < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    continue;
                }
                break;
            }

            if (bytesRead == 0) {
                break;
            }

            std::string command(buffer);
            if (printPositionUpdates) {
                std::cout << "📥 Received: " << command;
            }

            std::string response = processCommand(command);

            if (!response.empty()) {
                send(clientSocket, response.c_str(), response.length(), 0);
                if (printPositionUpdates) {
                    std::cout << "📤 Sent: " << response;
                }
            }
        }
    }

    std::string processCommand(const std::string& cmd) {
        std::istringstream iss(cmd);
        std::string commandNum, value;

        if (!(iss >> commandNum >> value)) {
            return "";
        }

        commandNum.erase(std::remove(commandNum.begin(), commandNum.end(), '\t'), commandNum.end());
        value.erase(std::remove(value.begin(), value.end(), '\t'), value.end());
        value.erase(std::remove(value.begin(), value.end(), '\n'), value.end());

        std::ostringstream response;
        double pos = currentPosition.load();

        try {
            int cmdNum = std::stoi(commandNum);

            switch (cmdNum) {
            case 0: // Read position (used during max position detection)
                // If in max position mode, gradually increase position
                if (inMaxPositionMode) {
                    pos += 0.5;  // Simulate gradual movement
                    if (pos > 100.0) pos = 100.0;  // Cap at 100
                    currentPosition.store(pos);
                }
                response << "0\t" << std::fixed << std::setprecision(6)
                    << pos << "\t" << pos << "\n";
                break;

            case 1: // Move arm (with velocity from command)
            {
                double velocity = std::stod(value);
                pos += velocity * 2.0;
                if (pos < 0.0) pos = 0.0;
                if (pos > 100.0) pos = 100.0;  // Changed from 150 to 100
                currentPosition.store(pos);
                response << "0\t" << std::fixed << std::setprecision(6)
                    << pos << "\t" << pos << "\n";
            }
            break;

            case 3: // Set mode (prepare) - indicates start of max position detection
                inMaxPositionMode = true;
                printPositionUpdates = false;  // Stop printing during fast updates
                std::cout << "\n🎯 Entering max position detection mode" << std::endl;
                std::cout << "   (Position updates hidden for cleaner output)" << std::endl;
                response << "34\t0.000000\t0.000000\n";
                break;

            case 4: // Reset/Home - return to middle for centerout
                // Reset to 50 (middle position for centerout task)
                currentPosition.store(50.0);
                inMaxPositionMode = false;
                printPositionUpdates = true;  // Resume printing
                std::cout << "\n🏠 Arm reset to middle position (50.0)" << std::endl;
                std::cout << "> ";
                response << "0\t0.000000\t0.000000\n";
                break;

            case 7: // Status check
                if (inMaxPositionMode) {
                    // During max position mode, return "34" to indicate ready
                    response << "34\t0.000000\t0.000000\n";
                }
                else if (pos < 1.0) {
                    response << "34\t0.000000\t0.000000\n";
                }
                else {
                    response << "0\t0.000000\t0.000000\n";
                }
                if (inMaxPositionMode) {
                    // End max position mode after status check
                    inMaxPositionMode = false;
                    printPositionUpdates = true;
                    std::cout << "\n✅ Max position detected: " << pos << std::endl;
                    std::cout << "> ";
                }
                break;
                break;

            default:
                response << "0\t" << std::fixed << std::setprecision(6)
                    << pos << "\t" << pos << "\n";
                break;
            }
        }
        catch (...) {
            response << "0\t0.000000\t0.000000\n";
        }

        return response.str();
    }

    void setPosition(double pos) {
        std::lock_guard<std::mutex> lock(posMutex);
        if (pos < 0.0) pos = 0.0;
        if (pos > 100.0) pos = 100.0;  // Changed from 150 to 100
        currentPosition.store(pos);
        std::cout << "✏️  Position manually set to: " << pos << std::endl;
        std::cout << "> ";
    }

    double getPosition() {
        return currentPosition.load();
    }

    void stop() {
        running = false;
        if (clientSocket >= 0) {
            shutdown(clientSocket, SHUT_RDWR);
            close(clientSocket);
        }
        if (serverSocket >= 0) {
            shutdown(serverSocket, SHUT_RDWR);
            close(serverSocket);
        }
    }

    ~MockArmServer() {
        stop();
    }
};

void inputThread(MockArmServer* server) {
    std::string input;
    std::cout << "\n" << std::string(60, '=') << std::endl;
    std::cout << "📝 COMMANDS:" << std::endl;
    std::cout << "   - Type a number (0-100) to set position" << std::endl;
    std::cout << "   - Type 'pos' or 'p' to see current position" << std::endl;
    std::cout << "   - Type 'quit' or 'q' to exit" << std::endl;
    std::cout << std::string(60, '=') << std::endl;
    std::cout << "\n> ";

    while (std::getline(std::cin, input)) {
        if (input.empty()) {
            std::cout << "> ";
            continue;
        }

        input.erase(0, input.find_first_not_of(" \t\n\r"));
        input.erase(input.find_last_not_of(" \t\n\r") + 1);

        if (input == "quit" || input == "q") {
            std::cout << "🛑 Shutting down server..." << std::endl;
            server->stop();
            break;
        }
        else if (input == "pos" || input == "p") {
            std::cout << "📍 Current position: " << server->getPosition() << std::endl;
            std::cout << "> ";
        }
        else {
            try {
                double pos = std::stod(input);
                if (pos > 100.0) {
                    std::cout << "❌ Position too high! Maximum is 100.0" << std::endl;
                    std::cout << "> ";
                }
                else {
                    server->setPosition(pos);
                }
            }
            catch (...) {
                std::cout << "❌ Invalid input. Enter a number between 0-100" << std::endl;
                std::cout << "> ";
            }
        }
    }
}

int main() {
    MockArmServer server;

    if (!server.start(11999)) {
        return 1;
    }

    std::cout << "🚀 Mock Arm Server started on port 11999" << std::endl;

    std::thread input(inputThread, &server);

    server.run();

    if (input.joinable()) {
        input.join();
    }

    std::cout << "✅ Server stopped" << std::endl;

    return 0;
}