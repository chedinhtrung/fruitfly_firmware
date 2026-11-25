#include "main.h"
#include "app.h"
#include "config.hpp"
#include "motors.hpp"
#include "imu.hpp"
#include "icm42688.hpp"
#include "shared_types.hpp"

void app(void) {

    ICM42688 imu_driver;
    ImuDevice imu(imu_driver);
    Motors motors;
    
    while(1){
        
    }
}