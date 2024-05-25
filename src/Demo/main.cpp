#include "..\OpenADIRU\ADC.h"
void main() {
    
    double mach = get_mach_number(22699, 33000);
    double cas = get_calibrated_airspeed(22699, 33000);

    return;
}