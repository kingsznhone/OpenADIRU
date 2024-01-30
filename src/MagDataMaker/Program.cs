using CsvHelper;
using CsvHelper.Configuration;
using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;

namespace MagDataMaker
{
    internal class Program
    {
        static void Main(string[] args)
        {
            using (var reader = new StreamReader("./Resources/WMM2023.csv"))
            {
                using (var csv = new CsvReader(reader, CultureInfo.InvariantCulture))
                {
                    var records = csv.GetRecords<MagneticPoint>().ToList();
                    WriteHeader(records);
                    FindData(30.5, -90.5, records);
                }
            }
            Console.WriteLine("Data Header File Generated. Press Enter...");
            Console.ReadLine();
            
            string rootDirectory = System.AppDomain.CurrentDomain.BaseDirectory;
            //Process.Start("explorer.exe", $"/select,\"{Path.Combine(rootDirectory, "magnetic_data.h")}\"");
        }

        static void WriteHeader(List<MagneticPoint> data)
        {
            var headerfile =new StreamWriter("./magnetic_data.h");

            string prefix = "enum BLACKOUT_ZONE {\r\n    NORMAL,\r\n    CAUTION,\r\n    UNRELIABLE\r\n};\r\n\r\nstruct magnetic_point {\r\n    double longitude;\r\n    double latitude;\r\n    double contour;\r\n    enum BLACKOUT_ZONE boz;\r\n};\r\n\r\n";
            headerfile.Write(prefix);

            var datastring = string.Join(",\r\n        ", data.Select(x => x.ToString()));

            datastring = $"struct magnetic_point magnetic_data[] = {{\r\n        {datastring}\r\n}};";
            headerfile.Write(datastring);
            headerfile.Close();
        }

        static double FindData(double longitude, double latitude, List<MagneticPoint> data)
        {
            var xfloor =Math.Floor(longitude + 180);
            var yfloor =Math.Floor(latitude + 90);

            var dx = longitude + 180 - xfloor;
            var dy = latitude + 90 - yfloor;

            int index = Convert.ToInt32(xfloor + 361 * yfloor);
            //left bottom.
            MagneticPoint q11 = data[index];
            //right bottom
            MagneticPoint q21 = data[index + 1];

            index = Convert.ToInt32(xfloor + 361 * (yfloor + 1));
            //left top
            MagneticPoint q12 = data[index];
            //right top
            MagneticPoint q22 = data[index + 1];

            double interpolated = (1 - dx) * (1 - dy) * q11.Contour +
                                   dx * (1 - dy) * q21.Contour +
                                   (1 - dx) * dy * q12.Contour +
                                   dx * dy * q22.Contour;

            return interpolated;
        }
    }
}
