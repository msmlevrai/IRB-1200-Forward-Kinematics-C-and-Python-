#Use numpy for matrix operations
import numpy as np
import pandas as pd
#######################################################Function Definitions#############################################
#Standard function definition for cos(deg) to shorten equations- deg is given in degrees
def c(deg):
    return np.cos(np.radians(deg)) #convert the input deg to radians

#Standard function definition for sin(deg) to shorten equations- deg is given in degrees
def s(deg):
    return np.sin(np.radians(deg)) #convert the input deg to radians

#Define DH matrix
def DH_matrix(theta, d,a, alpha):
    DH_arr=np.array([
        [   c(theta),  -s(theta)*c(alpha), s(theta)*s(alpha),  a*c(theta)   ],
        [   s(theta),  c(theta)*c(alpha),  -c(theta)*s(alpha), a*s(theta)   ],
        [       0,          s(alpha),           c(alpha),           d       ],
        [       0,          0,                  0,                  1       ]
    ])
    return DH_arr

#Calculate the tranformation for the full kinematic chain
def full_transform(DH_parameters): #the input is the DH parameter table
    full_DH=np.eye(4,4) #Intilaize matrix (identity matrix)
    for i in range(len(DH_parameters)): #multiply DH matrices
        #use np.matmul() for matrix multiplication
        full_DH=np.matmul(full_DH, DH_matrix(DH_parameters[i,0], DH_parameters[i,1], DH_parameters[i,2], DH_parameters[i,3]))
    return full_DH
###########################################THE ACTUAL PROGRAM STARTS HERE###############################################
#Joint angle inputs (in degrees)
j1=0
j2=0
j3=0
j4=0
j5=30
j6=0

#DH paramter table for IRB1600 robot with 1.45m reach
DH_params=[
    [j1,395, 20, -90],
    [j2-90, 0,345, 0],
    [j3, 0,25,-90],
    [j4,345,0,90],
    [j5, 0,0,-90],
    [j6-180, 82,0,0]
]

#Caculate the full tranformation for the robot
res=full_transform(np.array(DH_params))

#Print the result to the console - the result is in Homegenious matrix form
print("Homogenious Transformation Matrix for the Full Kinematic Chain:")
print(res)
print()#print an empty line

#Print the tool coordinates
x=res[0,3]
y=res[1,3]
z=res[2,3]
print("Tool Position:")
print("x="+str(x)+"mm")
print("y="+str(y)+"mm")
print("z="+str(z)+"mm")
print("\n")

#Get RPY angles from the rotation matrix

#Rotation matrix for RPY angles for reference
# RPY_matrix=np.array([
#     [   c(R_z)*c(R_y),     -s(R_z)*c(R_x)+c(R_z)*s(R_y)*s(R_x),    s(R_z)*s(R_x)+c(R_z)*s(R_y)*c(R_x)  ],
#     [   s(R_z)*c(R_y),     c(R_z)*c(R_x)+s(R_z)*s(R_y)*s(R_x),     -c(R_z)*s(R_x)+s(R_z)*s(R_y)*c(R_x) ],
#     [       -s(R_y),                    c(R_y)*s(R_x),                          c(R_y)*c(R_x)          ]
# ])

#Check for Gimbal-Lock - r_13 close to 1
if abs(1-abs(res[2,0]))>0.001: #Normal Case
    #Solution for -pi/2<R_y<pi/2 range ##################################################################################################
    #Angle rotation around axis x: phi=arctan(r_33/r_32)
    R_x=np.degrees(np.arctan2(res[2,1],res[2,2]))#Convert to degrees
    #Angle rotation around axis y: theta=arcsin(-r_31)
    R_y=np.degrees(np.arctan2(-res[2,0],np.sqrt(1-res[2,0]**2))) #Convert to degrees
    #Angle rotation around axis z: phi=arctan(r_11/r_21)
    R_z=np.degrees(np.arctan2(res[1,0],res[0,0]))#Convert to degrees

    #Solution for pi/2<R_y<3pi/2 range ##################################################################################################
    #Angle rotation around axis x: phi=arctan(r_33/r_32)
    R_x2=np.round(np.degrees(np.arctan2(-res[2,1],-res[2,2])), decimals=2)#Convert to degrees with two decimal digit precision
    #Angle rotation around axis y: theta=arcsin(-r_31)
    R_y2=np.round(np.degrees(np.arctan2(-res[2,0],-np.sqrt(1-res[2,0]**2))), decimals=2) #Convert to degrees with two decimal digit precision
    #Angle rotation around axis z: phi=arctan(r_11/r_21)
    R_z2=np.round(np.degrees(np.arctan2(-res[1,0],-res[0,0])), decimals=2) #Convert to degrees with two decimal digit precision
else: #Gimbal Lock
  #Solution for -pi/2<R_y<pi/2 range ##################################################################################################
    # Gimbal lock — Ry is ±90°
    R_y=np.round(np.degrees(np.arctan2(-res[2,0],np.sqrt(1-res[2,0]**2))), decimals=2) #Convert to degrees with two decimal digit precision
    
    if R_y == 90:  # Ry = +90 deg
        R_x = np.round(np.degrees(np.arctan2(-res[0, 1], res[1, 1])),decimals=2)
    else:       # Ry = -90 deg
        R_x = np.round(np.degrees(np.arctan2(res[0, 1], res[1, 1])),decimals=2)
    #R_z fixed
    R_z=0 #R_z by convetion set to zero 
    #Only one solution
    R_y2=np.nan
    R_x2=np.nan
    R_z2=np.nan

print("Tool Orientation with Euler Angles (RPY):")
print("Solution for -pi/2<R_y<pi/2 range")
print("Rx="+ str(R_x)+"°")
print("Ry="+str(R_y)+"°")
print("Rz="+str(R_z)+"°")
print("Solution for pi/2<R_y<3pi/2 range")
print("Rx="+ str(R_x2)+"°")
print("Ry="+str(R_y2)+"°")
print("Rz="+str(R_z2)+"°")
print("\n")
##################################################################################################################################
