#include <libplayerc++/playerc++.h>
#include <iostream>
#include <vector>

using namespace PlayerCc;

int main(int argc, char** argv) {
    try {
        // Connect to the Player server
        PlayerClient robot("localhost", 6665);
        LaserProxy laser(&robot, 0);  // Assumes the laser device is ID 0

        std::cout << "Connected to Player server. Streaming laser data..." << std::endl;

        while (true) {  // Infinite loop for continuous streaming
            robot.Read();  // Read data from the server

            if (laser.IsFresh()) {  // Check if laser data is fresh
                int range_count = laser.GetCount();  // Get the number of range data points

                // Print the ranges
                std::cout << "Laser Data: ";
                for (size_t i = 0; i < range_count; ++i) {
                    float range = laser.GetRange(i);  // Get the range at index 'i'
                    std::cout << range << " ";
                }
                std::cout << std::endl;
            } else {
                std::cout << "No fresh laser data received." << std::endl;
            }

            usleep(100000);  // Wait for a short time before reading again
        }

    } catch (PlayerError& e) {
        std::cerr << "Player error: " << e << std::endl;
        return -1;
    }

    return 0;
}
