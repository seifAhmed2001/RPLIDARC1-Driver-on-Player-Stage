#include "rplidar_driver.h"
#include <iostream>
#include <cstring>
#include <pthread.h>
#include <unistd.h>
#include <signal.h>
#include <cmath> // For M_PI

using namespace sl;

bool ctrl_c_pressed = false; // Flag for CTRL+C termination

// Define maximum number of laser samples
#define MAX_LASER_SAMPLES 8192



// Signal handler for CTRL+C
void ctrlc(int) {
    ctrl_c_pressed = true; // Set flag when SIGINT (CTRL+C) is received
}

extern "C" {
    int player_driver_init(DriverTable* table) {
        std::cout << "player_driver_init: Registering DPLIDAR C1..." << std::endl;
        lidar_Register(table);
        return 0;
    }
}

void lidar_Register(DriverTable* table) {
    table->AddDriver("rplidarc1", rplidar_init);
}

Driver* rplidar_init(ConfigFile* cf, int section) {
    return ((Driver*)(new RPLIDARC1(cf, section)));
}

RPLIDARC1::RPLIDARC1(ConfigFile* cf, int section)
    : ThreadedDriver(cf, section), drv(nullptr) {
    if (cf->ReadDeviceAddr(&laser_id, section, "provides", PLAYER_LASER_CODE, -1, "lidar")) {
        PLAYER_ERROR("Failed to register laser interface.");
        SetError(-1);
        return;
    }
    if (AddInterface(laser_id)) {
        PLAYER_ERROR("Failed to add laser interface.");
        SetError(-1);
        return;
    }
}

RPLIDARC1::~RPLIDARC1() {
    if (drv) {
        drv->stop();
        drv->setMotorSpeed(0);
        delete drv;
        drv = nullptr;
    }
}

int RPLIDARC1::MainSetup() {
    drv = *createLidarDriver();

    if (!drv) {
        PLAYER_ERROR("Error: Failed to create LIDAR driver");
        return -1;
    }

    printf("Connecting to LIDAR on %s at %u baud...\n", port, baudrate);

    IChannel* channel = *createSerialPortChannel(port, baudrate);
    if (!channel) {
        PLAYER_ERROR("Error: Failed to create serial port channel");
        delete drv;
        return -1;
    }

    if (!SL_IS_OK(drv->connect(channel))) {
        PLAYER_ERROR("Error: Could not connect to the LIDAR\n");
        delete drv;
        return -1;
    }

    sl_lidar_response_device_info_t devinfo;
    if (!SL_IS_OK(drv->getDeviceInfo(devinfo))) {
        PLAYER_ERROR("Error: Could not get device info\n");
        delete drv;
        return -1;
    }

    printf("Connected to LIDAR\n");
    printf("Serial Number: ");
    for (int i = 0; i < 16; i++) printf("%02X", devinfo.serialnum[i]);
    printf("\nFirmware Version: %d.%02d\n", devinfo.firmware_version >> 8, devinfo.firmware_version & 0xFF);
    printf("Hardware Version: %d\n", (int)devinfo.hardware_version);

    drv->setMotorSpeed();
    if (!SL_IS_OK(drv->startScan(0, 1))) {
        fprintf(stderr, "Error: Could not start scanning\n");
        delete drv;
        return -1;
    }

    signal(SIGINT, ctrlc);
    printf("Scanning... Press CTRL+C to stop\n");

    return 0;
}

void RPLIDARC1::MainQuit() {
    drv->stop();
    drv->setMotorSpeed(0);
    delete drv;
    drv = nullptr;
    PLAYER_MSG0(1, "\nStopping LIDAR...\n");
}

void RPLIDARC1::Main() {
    while (!ctrl_c_pressed) {
        pthread_testcancel();
        sl_lidar_response_measurement_node_hq_t nodes[MAX_LASER_SAMPLES];
        size_t count = sizeof(nodes) / sizeof(nodes[0]);

        if (SL_IS_OK(drv->grabScanDataHq(nodes, count))) {
            drv->ascendScanData(nodes, count);
            PublishLaserData(nodes, count);
        } else {
            PLAYER_ERROR("Error: Failed to grab scan data");
        }


        usleep(10000); // 10 ms delay
    }
}

int RPLIDARC1::PublishLaserData(sl_lidar_response_measurement_node_hq_t* nodes, size_t count) {
    player_laser_data_t laser_data;
    memset(&laser_data, 0, sizeof(laser_data));

    laser_data.min_angle= 0.0;
    laser_data.max_angle= 2 * M_PI;
    laser_data.resolution= (2*M_PI) / count;
    laser_data.ranges_count = count;

    // Safety check for `count`
    if (count > MAX_LASER_SAMPLES) {
        PLAYER_MSG0(0, "Error: Laser data count exceeds maximum limit. Truncating data.");
        count = MAX_LASER_SAMPLES; // Truncate to the maximum allowed
    }

    laser_data.ranges = new float[count];
    laser_data.intensity = new uint8_t[count];

    for (size_t i = 0; i < count; ++i) {
        laser_data.ranges[i] = nodes[i].dist_mm_q2 / 4.0f / 1000.0; // Convert distance to meters
        laser_data.intensity[i] = nodes[i].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT;
    }



    Publish(laser_id, PLAYER_MSGTYPE_DATA, PLAYER_LASER_DATA_SCAN, &laser_data);

    delete[] laser_data.ranges;
    delete[] laser_data.intensity;

    return 0;
}
