#ifndef RPLIDAR_DRIVER_H
#define RPLIDAR_DRIVER_H

#include <math.h>
#include <stdio.h>
#include <signal.h>
#include <unistd.h>
#include <sl_lidar.h>
#include <sl_lidar_driver.h>
#include <libplayercore/playercore.h>
#include <libplayerinterface/playerxdr.h>

using namespace sl;

extern "C" {
    int player_driver_init(DriverTable* table);
}

// Forward declarations
class RPLIDARC1;

void lidar_register(DriverTable* table);
Driver* rplidar_init(ConfigFile* cf, int section);

class RPLIDARC1 : public ThreadedDriver {
public:

    RPLIDARC1(ConfigFile* cf, int section);
    virtual ~RPLIDARC1();

    int MainSetup();
    void MainQuit();
    void Main();

    int publish_laser_data(sl_lidar_response_measurement_node_hq_t* nodes, size_t count);

private:
    ILidarDriver* drv;
    player_devaddr_t laser_id;
    // TODO: make the port number dynamic by checking init signals.
    const char* port = "/dev/ttyUSB0";
    const sl_u32 baudrate = 460800;
};

#endif // RPLIDAR_DRIVER_H
