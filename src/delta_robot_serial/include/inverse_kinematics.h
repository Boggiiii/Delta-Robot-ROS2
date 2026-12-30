#ifndef INVERSE_KINEMATICS_H
#define INVERSE_KINEMATICS_H

#include <cmath>
#include <delta_geometry.h>

inline double deg2rad(double degree) {
    return degree*M_PI/180.0;
}

inline double rad2deg(double radians) {
    return radians*180.0/M_PI;
}

// Wraps an angle in degrees to (-180, 180].
inline double wrap180(double degree) {
    while (degree > 180.0) degree -= 360.0;
    while (degree <= -180.0) degree += 360.0;
    return degree;
}

// Solves the inverse kinematics for the single arm placed at alpha_i_deg.
//
// position: platform x, y, z [mm]; z is negative below the base
// phi:      output, 3 angles [deg]; all NaN if the position is unreachable
//   [0]  driven motor angle, the only value ikin_server uses
//   [1]  passive distal angle in the arm's plane, relative to phi[0]
//   [2]  passive angle between the distal link and the arm's plane normal
inline void inverse_kinematics(const double position[], double alpha_i_deg, double phi[]) {
    const double sa = sin(deg2rad(alpha_i_deg));
    const double ca = cos(deg2rad(alpha_i_deg));

    double acos_arg = (position[0]*sa - position[1]*ca) / l_dl_i;

    if (fabs(acos_arg) > 1.0) {
        phi[0] = NAN; phi[1] = NAN; phi[2] = NAN;
        return;
    }

    phi[2] = rad2deg(acos(acos_arg));

    // Planar two-link problem in the arm's plane: A is the horizontal distance
    // from the motor axis to the platform joint, B the distance downwards.
    double A = -a_i + b_i + position[0]*ca + position[1]*sa;
    double B = -position[2];
    double a = l_pl_i;
    double b = l_dl_i*sin(deg2rad(phi[2]));

    const double AB2 = A*A + B*B;

    double C_a = (AB2 + a*a - b*b)/(2*a);
    double disc_a = AB2 - C_a*C_a;

    if (disc_a < 0) {
        phi[0] = NAN; phi[1] = NAN; phi[2] = NAN;
        return;
    }

    // The servo range is not checked here: angles outside [0, 90] are returned
    // as they are, and ignored by the Arduino.
    phi[0] = wrap180(rad2deg(2*atan2(B - sqrt(disc_a), A + C_a)));

    // Passive distal angle: not used by any caller yet, kept for a possible full
    // joint-state output. Its disc_b check repeats the disc_a one above.
    double C_b = (AB2 + b*b - a*a)/(2*b);
    double disc_b = AB2 - C_b*C_b;

    if (disc_b < 0) {
        phi[0] = NAN; phi[1] = NAN; phi[2] = NAN;
        return;
    }

    phi[1] = wrap180(rad2deg(2*atan2(B + sqrt(disc_b), A + C_b)) - phi[0]);
}

#endif // INVERSE_KINEMATICS_H
