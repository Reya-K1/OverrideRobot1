#include "vex.h"

aivision::colordesc AISensor__BLUE(1, 31, 159, 192, 19, 0.42);
aivision::colordesc AISensor__RED(2, 238, 46, 43, 10, 0.15);

// Robot configuration code.
// AI Classification Competition Element IDs - Push Back
enum gameElementsPushBack {
  blueBlock,
  redBlock,
};

void test_HighAIVisionSensor() {
 
    if (HighAIVisionSensor.installed()) {
        Brain.Screen.clearScreen();
        Brain.Screen.print("Installed!");
    }

    while (1) {
        HighAIVisionSensor.takeSnapshot(aivision::ALL_AIOBJS);
        Brain.Screen.printAt(5,20, "Detected: %d", HighAIVisionSensor.objectCount);
        
        if (HighAIVisionSensor.objectCount > 0) {
            for (int i = 0; i < HighAIVisionSensor.objectCount; ++i) {
             //   Brain.Screen.printAt(6,40, HighAIVisionSensor.objects[i].id);
            }
            /*
            if (HighAIVisionSensor.objects[0].id == blueBlock) {
                Brain.Screen.printAt(6,40, "Blue Block");
            }
            if (HighAIVisionSensor.objects[0].id == redBlock) {
                Brain.Screen.printAt(6,40, "Red Block");
            }

            if (HighAIVisionSensor.largestObject.id == blueBlock) {
                Brain.Screen.printAt(6,40, "Blue Block Large");
            }
            if (HighAIVisionSensor.largestObject.id == redBlock) {
                Brain.Screen.printAt(6,40, "Red Block Large");
            }
            */
        }
        wait(0.5, seconds);
    }  



}


void test_LowOpticalSensor() {
    LowOpticalSensor.setLightPower(50, percent);
    LowOpticalSensor.setLight(ledState::on);

    Brain.Screen.clearScreen();

    Brain.Screen.printAt(5,20, "Installed: %d, hue: %f", LowOpticalSensor.installed(), LowOpticalSensor.hue());
    Brain.Screen.printAt(5,40, "brightness: %f", LowOpticalSensor.brightness());
    Brain.Screen.printAt(5,60, "color.hue: %f", LowOpticalSensor.color().hue());
    Brain.Screen.printAt(5,80, "isNearObject: %d", LowOpticalSensor.isNearObject());
    optical::rgbc data = LowOpticalSensor.getRgb(false);
    Brain.Screen.printAt(5,100, "getRgb: %f, %f, %f", data.red, data.green, data.blue);

}

