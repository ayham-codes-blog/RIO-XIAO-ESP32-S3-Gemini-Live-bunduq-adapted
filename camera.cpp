// Bunduq: no camera attached, so the sensor driver is never touched.
#include "camera.h"

bool cameraCaptureToMessage(size_t* outLen) {
    if (outLen != nullptr) {
        *outLen = 0;
    }
    Serial.println("[CAM] capture_image ignored: no camera attached");
    return false;   // nothing was built, nothing to send
}
