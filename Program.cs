using System.Diagnostics.Tracing;
using MathNet.Numerics.LinearAlgebra;
namespace Kinematics
{
    public class Program
    {
        //Forward Kinematics

        //The Cosine and Sine functions that take degrees as input
        static double C(double degrees)
        {
            return (double)Math.Cos(degrees * Math.PI / 180.0);
        }
        static double S(double degrees)
        {
            return (double)Math.Sin(degrees * Math.PI / 180.0);
        }

        //Convert the Atan2 output from radians to degrees
        static double Atan2(double rady,double radx) => (double)Math.Atan2(rady ,radx)* 180 / Math.PI;
        //Power function
        static double Pow(double baseNum, double exp) => (double)Math.Pow(baseNum, exp);

        //Denavit-Hartenberg Transformation Matrix
        static Matrix<double> DH__Matrix(double theta, double d, double a, double alpha)
        {
            var A = Matrix<double>.Build.DenseOfArray(new double[,] {
                {C(theta), -S(theta) * C(alpha), S(theta) * S(alpha), a * C(theta)},
                {S(theta), C(theta) * C(alpha), -C(theta) * S(alpha), a * S(theta)},
                {0,        S(alpha),             C(alpha),            d           },
                {0,        0,                     0,                  1           }
            });
            return A;
        }

        //Denavit-Hartenberg Parameters Matrix
        static Matrix<double> DHParams()
        {
            // joint variable in degrees
            double J1 = 0; 
            double J2 = 0;
            double J3 = 0;
            double J4 = 0;
            double J5 = 30;
            double J6 = 0;
            var A = Matrix<double>.Build.DenseOfArray(new double[,] {
                {J1,  395, 20, -90},
                {J2-90,   0, 345,   0},
                {J3,  0,  25, -90},
                {J4,  345,   0,   90},
                {J5,  0,   0,  -90},
                {J6-180, 82, 0,   0},
            });
            return A;
           
        }

        //Full Transformation Matrix Calculation
        static Matrix<double> Full_transformation_Matrix(Matrix<double> DH_params)
        {
            Matrix<double> full = Matrix<double>.Build.DenseIdentity(4);
            // Initialize identity
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    full[i, j] = (i == j) ? 1.0f : 0.0f;

            // Multiply all DH matrices
            foreach (var param in DH_params.EnumerateRows())
            {
                Matrix<double> T = DH__Matrix(param[0], param[1], param[2], param[3]);
                full = full * T;
            }

            return full;
        }  


         //Roll-Pitch-Yaw Angle Calculation, the end-effector orientation
        static Matrix<double> RPYAngle(Matrix<double> FT)
        {
            Console.WriteLine("Tool Orientation with RPY angle");
            if (Math.Abs(1 - Math.Abs(FT[2, 0])) > 0.001) // check if itis close to 1
            {
                //for -pi/2<R_y<pi/2 range
                Console.WriteLine("Solution for -pi/2<R_y<pi/2 range");
                double R_x=Math.Round(Atan2(FT[2,1],FT[2,2]), 2);
                Console.WriteLine("Rx="+ R_x+"°");
                double R_y=Math.Round(Atan2(-FT[2,0],Math.Sqrt(1-Math.Pow(FT[2,0],2))), 2);
                Console.WriteLine("Ry="+ R_y+"°");
                double R_z=Math.Round(Atan2(FT[1,0],FT[0,0]), 2);
                Console.WriteLine("Rz="+ R_z+"°");
                 //for pi/2<R_y<3pi/2 range  compute both, then discard whichever violates the joint's physical range of motion.
                Console.WriteLine("Solution for pi/2<R_y<pi/2 range");
                double R_x2=Math.Round(Atan2(-FT[2,1],-FT[2,2]), 2);
                Console.WriteLine("Rx2="+ R_x2+"°");
                double R_y2=Math.Round(Atan2(-FT[2,0],-Math.Sqrt(1-Math.Pow(FT[2,0],2))), 2);
                Console.WriteLine("Ry2="+ R_y2+"°");
                double R_z2=Math.Round(Atan2(-FT[1,0],-FT[0,0]), 2);
                Console.WriteLine("Rz2="+ R_z2+"°");
                return Matrix<double>.Build.DenseOfArray(new double[,] {
                {R_x},
                {R_y},
                {R_z},
                });
            }
            else
            {
                //for -pi/2<R_y<pi/2 range
                //Gimbal lock 
                double R_y=Math.Round(Atan2(-FT[2,1],Math.Sqrt(1-Math.Pow(FT[2,0],2))), 2);
                 Console.WriteLine("Ry="+ R_y+"°");
                double R_x;
                if (R_y == 90)
                {
                    R_x=Math.Round(Atan2(-FT[0,1],FT[1,1]), 2);
                    Console.WriteLine("Rx="+ R_x+"°");
                }
                else
                {
                    R_x=Math.Round(Atan2(FT[0,1],FT[1,1]), 2);
                    Console.WriteLine("Rx="+ R_x+"°");
                }
                double R_z=0; // by convention
                Console.WriteLine("Rz="+ R_z+"°");
                //One solution
                string R_x2=null;
                Console.WriteLine("Rx2="+ R_x2+"°");
                string R_y2=null;
                Console.WriteLine("Ry2="+ R_y2+"°");
                string R_z2= null;
                Console.WriteLine("Rz2="+ R_z2+"°");
                return Matrix<double>.Build.DenseOfArray(new double[,] {
                {R_x},
                {R_y},
                {R_z},
            });
            }
        }
        
        //Main Function
        static void Main(string[] args)
        {
            Matrix<double> DH_params = DHParams();
            Matrix<double> full_transform = Full_transformation_Matrix(DH_params);
            Console.WriteLine(full_transform.ToString());
            Console.WriteLine($"Tool Position:");
            double x = Math.Round(full_transform[0, 3], 2);
            double y = Math.Round(full_transform[1, 3], 2);
            double z = Math.Round(full_transform[2, 3], 2);
            Console.WriteLine($"x={x}");
            Console.WriteLine($"y={y}");    
            Console.WriteLine($"z={z}");
            //RPYAngle(full_transform); It wil be displayed with Inverse geometry function
            Inverse_Geometry(full_transform, RPYAngle(full_transform));
        }


    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////
    //Inverse Geometry 
        static void Inverse_Geometry(Matrix<double> FT, Matrix<double> RPY)
        {
            //Calculate the Wrist Center Point (WCP) position
            Matrix<double> O_Tool = Matrix<double>.Build.DenseOfArray(new double[,] {
                {500},
                {0.01},
                {325},
            });

            double R_x=177;
            double R_y=89;
            double R_z=90;
            //Orientation of the tool frame with respect to the base frame
            Matrix<double> OR_Tool = Matrix<double>.Build.DenseOfArray(new double[,] {
                { C(R_z)*C(R_y),     -S(R_z)*C(R_x)+C(R_z)*S(R_y)*S(R_x),    S(R_z)*S(R_x)+C(R_z)*S(R_y)*C(R_x)  },
                { S(R_z)*C(R_y),     C(R_z)*C(R_x)+S(R_z)*S(R_y)*S(R_x),     -C(R_z)*S(R_x)+S(R_z)*S(R_y)*C(R_x) },
                {-S(R_y),                    C(R_y)*S(R_x),                          C(R_y)*C(R_x)          }
            });
            //Wrist Center Point Calculation 
            Matrix<double> O_WCP = O_Tool - OR_Tool * Matrix<double>.Build.DenseOfArray(new double[,] {
                {0},
                {0},
                {82}
            });
            Double X=O_WCP[0,0];
            Double Y=O_WCP[1,0];   
            Double Z=O_WCP[2,0];
            double [,] Joints_Configs = new double[8,6];

            // Calculate joint angles for each configuration

            //Joint 1  Lefty and Righty configurations
            double J1_1 = Atan2(Y, X);
            for(int i=0;i<8;i++)Joints_Configs[i,0]=J1_1;
            double J1_2 = Atan2(Y, X) - 180;
            for(int i=4;i<8;i++)Joints_Configs[i,0]=J1_2;

            //Transform to Joint 2 Frame to simplify calculations because of the offset
            //We multiply by [0,0,0,1] in order to use the translatin Matrix only and then we take the first 3 rows and 1 column
            Matrix<double> O_J2_WCP=O_WCP-DH__Matrix(J1_1,395,20,-90).Multiply(Matrix<double>.Build.DenseOfArray(new double[,] {
                {0},
                {0},
                {0},
                {1}
            })).SubMatrix(0,3,0,1);
            X=O_J2_WCP[0,0];;
            Y=O_J2_WCP[1,0];        
            Z=O_J2_WCP[2,0];

            //Joint 3  for Elbow up and Elbow down configurations for joint J1_1
            double D=(-(Pow(Z,2)+Pow(X,2)+Pow(Y,2))+Pow(345,2)+Pow(25,2)+Pow(345,2))/(2*345*Math.Sqrt(Pow(25,2)+Pow(345,2)));
            double thi_1 = Atan2(Math.Sqrt(1-Pow(D,2)),D); 
            double phi_1=Atan2(345,25);
            double J3_1 =+180-phi_1-thi_1;
            for(int i=0;i<2;i++)Joints_Configs[i,2]=J3_1;
            double J3_2 =-180-phi_1+thi_1;
            for(int i=2;i<4;i++)Joints_Configs[i,2]=J3_2;
            //Joint 2 for Elbow up and Elbow down configurations for joint J1_1
            // We add 90 to J3 because of the -90 offset in RobotStudio previously applied
            
            double beta_1=Atan2(Math.Sqrt(Pow(25,2)+Pow(345,2))*S(J3_1+phi_1),345+Math.Sqrt(Pow(25,2)+Pow(345,2))*C(J3_1+phi_1));
            double alpha_1=Atan2(Z,Math.Sqrt(Pow(X,2)+Pow(Y,2))) ;
            
            double J2_1 = 90-alpha_1-beta_1; // Because of the -90 offset in RobotStudio
            for(int i=0;i<2;i++)Joints_Configs[i,1]=J2_1;
            beta_1=Atan2(Math.Sqrt(Pow(25,2)+Pow(345,2))*S(J3_2+phi_1),345+Math.Sqrt(Pow(25,2)+Pow(345,2))*C(J3_2+phi_1));
            double J2_2 = 90-alpha_1-beta_1; // Because of the -90 offset in RobotStudio
            for(int i=2;i<4;i++)Joints_Configs[i,1]=J2_2;

            //Repeat for joint J1_2
            O_J2_WCP=O_WCP-DH__Matrix(J1_2,395,20,-90).Multiply(Matrix<double>.Build.DenseOfArray(new double[,] {
                {0},
                {0},
                {0},
                {1}
            })).SubMatrix(0,3,0,1);
            X=O_J2_WCP[0,0];
            Y=O_J2_WCP[1,0];
            Z=O_J2_WCP[2,0];
            double D2=(-(Pow(Z,2)+Pow(X,2)+Pow(Y,2))+Pow(345,2)+Pow(25,2)+Pow(345,2))/(2*345*Math.Sqrt(Pow(25,2)+Pow(345,2)));
            double thi_2 = Atan2(Math.Sqrt(1-Pow(D2,2)),D2); 
            double phi_2=Atan2(345,25);
            double J3_3 =180-phi_2-thi_2; 
            for(int i=4;i<6;i++)Joints_Configs[i,2]=J3_3;
            double J3_4 =-180-phi_2+thi_2;
            for(int i=6;i<8;i++)Joints_Configs[i,2]=J3_4;
            //Joint 2 for Elbow up and Elbow down configurations for joint J1_1
            // We add 90 to J3 because of the -90 offset in RobotStudio previously applied
            /*double E2=(-Pow(25,2)-Pow(345,2)+Pow(345,2)+Pow(X,2)+Pow(Y,2)+Pow(Z,2))/(2*345*Math.Sqrt(Pow(X,2)+Pow(Y,2)+Pow(Z,2)));
            double beta_2=Atan2(Math.Sqrt(1-Pow(E2,2)),E2);
            double alpha_2=Atan2(Z,Math.Sqrt(Pow(X,2)+Pow(Y,2))) ;
            double J2_3 = -90+alpha_2-beta_2; 
            for(int i=4;i<6;i++)Joints_Configs[i,1]=J2_3;
            double J2_4 = -90+alpha_2+beta_2; 
            for(int i=6;i<8;i++)Joints_Configs[i,1]=J2_4;*/
            double beta_2=Atan2(Math.Sqrt(Pow(25,2)+Pow(345,2))*S(J3_3+phi_1),345+Math.Sqrt(Pow(25,2)+Pow(345,2))*C(J3_3+phi_1));
            double alpha_2=Atan2(Z,Math.Sqrt(Pow(X,2)+Pow(Y,2))) ;
            double J2_3 = -90+alpha_2-beta_2; 
            for(int i=4;i<6;i++)Joints_Configs[i,1]=J2_3;
            beta_2=Atan2(Math.Sqrt(Pow(25,2)+Pow(345,2))*S(J3_4+phi_1),345+Math.Sqrt(Pow(25,2)+Pow(345,2))*C(J3_4+phi_1));
            double J2_4 = -90+alpha_2-beta_2; 
            for(int i=6;i<8;i++)Joints_Configs[i,1]=J2_4;
            


            //Joints 4,5,6 Calculation
            for(int i=0;i<8;i+=2)
            {
                double J1=Joints_Configs[i,0];
                double J2=Joints_Configs[i,1];
                double J3=Joints_Configs[i,2];
                //Calculate the transformation matrix from base to joint 3
                Matrix<double> T0_3=DH__Matrix(J1,395,20,-90).Multiply(DH__Matrix(J2-90,0,345,0)).Multiply(DH__Matrix(J3,0,25,-90));
                //Calculate the rotation matrix from base to joint 3
                Matrix<double> R0_3=T0_3.SubMatrix(0,3,0,3);
                //Calculate the rotation matrix from joint 3 to tool
                Matrix<double> R3_Tool=R0_3.TransposeThisAndMultiply(OR_Tool);
                //Calculate joints 5
                double J5_1 = Atan2(Math.Sqrt(1-Pow(R3_Tool[2,2],2)),R3_Tool[2,2]);
                Joints_Configs[i,4]=J5_1;
                double J5_2 = Atan2(-Math.Sqrt(1-Pow(R3_Tool[2,2],2)),R3_Tool[2,2]);
                Joints_Configs[i+1,4]=J5_2;
                //Joints 4
                double J4_1 = Atan2(R3_Tool[1,2],R3_Tool[0,2]);
                Joints_Configs[i+1,3]=J4_1;
                double J4_2 = Atan2(-R3_Tool[1,2],-R3_Tool[0,2]);
                Joints_Configs[i,3]=J4_2;
                //Joints 6
                double J6_1 = Atan2(R3_Tool[2,1],-R3_Tool[2,0]);
                Joints_Configs[i,5]=J6_1;
                double J6_2 = Atan2(-R3_Tool[2,1],R3_Tool[2,0]);
                Joints_Configs[i+1,5]=J6_2;
            }
            //Display all 8 configurations
            int d=-1; ;
            for(int i = 0; i < 8; i++)
            { 
                for(int j = 0; j < 6; j++)
                {
                    if (i == 0 && j==0)
                    { 
                        for(int k=0;k<6;k++){
                            Console.Write($"{$"J{k+1}",12}");
                            if(k==5)Console.WriteLine(" ");}
                    }
                    
                     if ( i != d){
                        Console.WriteLine();
                        Console.Write($"{i} "); d=i;}
                    Console.Write($"  {Math.Round(Joints_Configs[i,j],2),8}° ");
                }
                
            }
        }
    }

}
