#include "pch.h"
#include "CppUnitTest.h"
#include "../OpenADIRU/ADC.h"
#include "../OpenADIRU/converter.h"
#include "../OpenADIRU/IRU.h"
#include "../OpenADIRU/vincenty.h"
#include <iostream>
#include <iomanip>
using namespace std;
using namespace Microsoft::VisualStudio::CppUnitTestFramework;

namespace Test
{
	TEST_CLASS(IRU) {
		public:
            TEST_METHOD(TrueHeading)
            {
                for (double x = -180; x < 180; x += 1){
                    for (double y = -90; y < 90; y += 1){
                        for (double mh = 0; mh < 360; mh += 0.1){
                            double th = get_true_heading(x, y, mh);
                            Assert::IsTrue(th >= 0 && th < 360);
                        }
                    }
                }
            }
	};
	TEST_CLASS(ADC)
	{
	public:
		TEST_METHOD(SpeedTest) {
            double ambient_pressure = 30000;
            double total_pressure = 230000;
			double mach = get_mach_number(ambient_pressure, total_pressure);
			double cas = get_calibrated_airspeed(ambient_pressure, total_pressure);
			double eas = get_equivalent_airspeed(mach, ambient_pressure);
			double tas = get_true_airspeed(mach, 245.15);
            double sonic_speed = get_sonic_speed(313.15);
			std::ostringstream message;
			message << "MACH: " << mach << endl;
			message << "CAS: " << mps_to_knots(cas)<< " kt" << endl;
			message << "EAS: " << mps_to_knots(eas) << " kt" << endl;
			message << "TAS: " << mps_to_knots(tas) << " kt" << endl;
            message << "Speed of sound: " << sonic_speed << " m/s" << endl;
			Logger::WriteMessage(message.str().c_str());
		}

		TEST_METHOD(alt) {
			double result = get_pressure_altitude(70121,101325);
			std::ostringstream message;
			message << "PA: " << result;
			Logger::WriteMessage(message.str().c_str());
		}

		
	};
	TEST_CLASS(vincenty) {
	public:
        TEST_METHOD(direct) {
            double lat = 45.668;
            double lon = 105.885;
            double distance = 2000000;
            double Azimuth = 45;

            double lon2 = VincentyDirLon(lat, lon, Azimuth, distance);
            double lat2 = VincentyDirLat(lat, lon, Azimuth, distance);
            double Azimuth2 = VincentyDirRevAzimuth(lat, lon, Azimuth, distance, true);

            std::ostringstream message;
            message << "latitude: " << lat2 << endl;
            message << "Longitude: " << lon2 << endl;
            message << "RevAzimuth: " << Azimuth2 << endl;
            Logger::WriteMessage(message.str().c_str());
        }
        TEST_METHOD(inverse) {
            double lat1 = 43.76667;
            double lon1 = 87.68333;
            double lat2 = 30.66667;
            double lon2 = 104.06667;

            double distance = VincentyInvDistance(lat1, lon1, lat2, lon2);
            double fwd_azimuth = VincentyInvFwdAzimuth(lat1, lon1, lat2, lon2);
            double rev_azimuth = VincentyInvRevAzimuth(lat1, lon1, lat2, lon2,true);

            std::ostringstream message;
            message << "Distance: " << distance << endl;
            message << "Forward: " << fwd_azimuth << endl;
            message << "Reverse: " << rev_azimuth << endl;
            Logger::WriteMessage(message.str().c_str());
        }
    
	};
}
