#ifndef DIRECT_KINEMATICS_H
#define DIRECT_KINEMATICS_H

#include <cmath>
#include <vector>
#include <delta_geometry.h>

// Computes the full joint state from the three motor angles (in degrees).
// The platform position is the lower intersection of three spheres of radius
// l_dl_i, centred on the elbows shifted inwards by the platform offset b_i.
//
// Returns 12 values, in the order of deltaLinkNames in delta_joint_pub.cpp:
//   [0..2]   platform x, y, z [m]; z is negative below the base
//   [3..11]  per arm: motor angle, then the two distal joint angles [rad]
inline std::vector<double> direct_kinematics(const double angles[3]) {
    std::vector<double> joint_states;

    double phi1_1 = angles[0]*M_PI/180.0;  // deg to rad
    double phi1_2 = angles[1]*M_PI/180.0;
    double phi1_3 = angles[2]*M_PI/180.0;

    // Shifted elbow of each arm, in the arm's own plane: distance outwards...
    double r1 = a_i-b_i+l_pl_i*cos(phi1_1);
    double r2 = a_i-b_i+l_pl_i*cos(phi1_2);
    double r3 = a_i-b_i+l_pl_i*cos(phi1_3);

    // ...and rotated around the base z axis to the arm's position.
    double x_B1 = r1*cos(alpha_1);
    double y_B1 = r1*sin(alpha_1);
    double z_B1 = -l_pl_i*sin(phi1_1);
    double x_B2 = r2*cos(alpha_2);
    double y_B2 = r2*sin(alpha_2);
    double z_B2 = -l_pl_i*sin(phi1_2);
    double x_B3 = r3*cos(alpha_3);
    double y_B3 = r3*sin(alpha_3);
    double z_B3 = -l_pl_i*sin(phi1_3);

    double w1 = pow(x_B1,2)+pow(y_B1,2)+pow(z_B1,2);
    double w2 = pow(x_B2,2)+pow(y_B2,2)+pow(z_B2,2);
    double w3 = pow(x_B3,2)+pow(y_B3,2)+pow(z_B3,2);

    double delta = (x_B1-x_B2)*y_B3+(x_B3-x_B1)*y_B2;
    double b2 = ((w2-w1)*y_B3+(w1-w3)*y_B2)/(2*delta);
    double b1 = ((w2-w1)*(x_B3-x_B1)+(w3-w1)*(x_B1-x_B2))/(2*delta);
    double a2 = ((z_B1-z_B2)*y_B3+(z_B3-z_B1)*y_B2)/delta;
    double a1 = ((z_B2-z_B1)*(x_B1-x_B3)+(z_B3-z_B1)*(x_B2-x_B1))/delta;
    double Cq = pow(b1,2)+pow(b2+x_B1,2)+pow(z_B1,2)-pow(l_dl_i,2);
    double Bq = 2*(a1*b1+a2*(b2+x_B1)-z_B1);
    double Aq = pow(a1,2)+pow(a2,2)+1;

    double pz = (-Bq-sqrt(pow(Bq,2)-4*Aq*Cq))/(2*Aq);
    double px = -(a2*pz+b2);
    double py = a1*pz+b1;

    joint_states.push_back(px/1000);  // mm to m
    joint_states.push_back(py/1000);
    joint_states.push_back(pz/1000);
    joint_states.push_back(phi1_1);
    joint_states.push_back(atan2(-pz-l_pl_i*sin(phi1_1), px*cos(alpha_1)+py*sin(alpha_1)-r1) - phi1_1);
    joint_states.push_back(acos((px*sin(alpha_1)-py*cos(alpha_1))/l_dl_i));
    joint_states.push_back(phi1_2);
    joint_states.push_back(atan2(-pz-l_pl_i*sin(phi1_2), px*cos(alpha_2)+py*sin(alpha_2)-r2) - phi1_2);
    joint_states.push_back(acos((px*sin(alpha_2)-py*cos(alpha_2))/l_dl_i));
    joint_states.push_back(phi1_3);
    joint_states.push_back(atan2(-pz-l_pl_i*sin(phi1_3), px*cos(alpha_3)+py*sin(alpha_3)-r3) - phi1_3);
    joint_states.push_back(acos((px*sin(alpha_3)-py*cos(alpha_3))/l_dl_i));

    // Convert the second distal angle of each arm to the URDF joint convention.
    joint_states[5] = M_PI_2 - joint_states[5];
    joint_states[8] = M_PI_2 - joint_states[8];
    joint_states[11] = M_PI_2 - joint_states[11];
    return joint_states;
}

#endif //DIRECT_KINEMATICS_H
