#include "pch.h"
#include "CppUnitTest.h"
#include "../OpenADIRU/ADC.h"
#include "../OpenADIRU/converter.h"
#include "../OpenADIRU/IRU.h"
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
			double mach = get_mach_number(26098, 38350);
			double cas = get_calibrated_airspeed(26098,38350);
			double eas = get_equivalent_airspeed(mach, 26098);
			double tas = get_true_airspeed(mach, 245.15);
			std::ostringstream message;
			message << "MACH: " << mach << endl;
			message << "CAS: " << mps_to_knots(cas)<< " kt" << endl;
			message << "EAS: " << mps_to_knots(eas) << " kt" << endl;
			message << "TAS: " << mps_to_knots(tas) << " kt" << endl;
			Logger::WriteMessage(message.str().c_str());
		}

		TEST_METHOD(alt) {
			double result = get_pressure_altitude(70121,101325);
			std::ostringstream message;
			message << "PA: " << result;
			Logger::WriteMessage(message.str().c_str());
		}

		
	};
}
