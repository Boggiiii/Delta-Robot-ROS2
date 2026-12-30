#ifndef DELTA_GEOMETRY_H
#define DELTA_GEOMETRY_H

#include <cmath>

// Robot geometry shared by direct_kinematics.h and inverse_kinematics.h.
// These values must match urdf/delta_robot.urdf and its meshes in
// delta_robot_description, which cannot read them from here.
const double l_pl_i = 50.0;  // proximal link length [mm]
const double l_dl_i = 93.0;  // distal link length [mm]
const double a_i = 28.0;     // base joint offset [mm]
const double b_i = 20.0;     // platform joint offset [mm]

// Arm angles around the base z axis.
const double alpha_1_deg = 0.0;
const double alpha_2_deg = 120.0;
const double alpha_3_deg = 240.0;
const double alpha_1 = alpha_1_deg*M_PI/180.0;  // [rad]
const double alpha_2 = alpha_2_deg*M_PI/180.0;
const double alpha_3 = alpha_3_deg*M_PI/180.0;

#endif // DELTA_GEOMETRY_H
