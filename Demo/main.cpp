#include "..\OpenADIRU\ADC.h"
#include "..\OpenADIRU\mag_offset.h"
void main() {
    
    double mach = get_mach_number(22699, 33000);
    double cas = get_calibrated_airspeed(22699, 33000);

    mag_offset mag( 101,RT_BITMAP);
    
    return;
}