using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace MagDataMaker
{


    public class MagneticPoint
    {
        public double Longitude {  get; set; }
        public double Latitude {  get; set; }
        public double Contour { get; set; }
        public string Descriptio { get; set; }

        public override string ToString()
        {
            string LongitudeString  =$"{Math.Round(Longitude, 0):F1}";
            string LatitudeString = $"{Math.Round(Latitude, 0):F1}";
            string ContourString = $"{Math.Round(Contour, 3):F3}";
            string DescriptionString;
            if (Descriptio == "Caution Zone")
            {
                DescriptionString = "CAUTION";
            }
            if (Descriptio == "Unreliable Zone")
            {
                DescriptionString = "UNRELIABLE";
            }
            else
            {
                DescriptionString = "NORMAL";
            }

            return $"{{{LongitudeString}, {LatitudeString}, {ContourString}, {DescriptionString}}}";
        }
    }
}
