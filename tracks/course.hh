// course.hh: what a walker does just now: goes on, steps or turns to the left, to the right, or stops. Four Kalman
// filters at once, mixed by how well each explains the measured places (an IMM). The same mathematics as
// chariot-workbench cockpit/course.py, which is its reference in the test; here a measurement may have its own
// covariance, because a camera knows the direction far better than the distance.
#pragma once

namespace tracks {

enum class Mode { on = 0, left = 1, right = 2, stops = 3 };

struct Course {
    double x[4][4];                    // per motion: place, speed
    double p[4][4][4];
    double mu[4];                      // the belief in each
    double base[2];                    // the way they are on
    double age;
    bool wheels;                       // on wheels one turns, and does not step aside

    void start(double px, double py, double vx, double vy, bool on_wheels, double seen);
    // measured at (zx, zy) with the covariance rxx, rxy, ryy, dt seconds after the last time
    void see(double zx, double zy, double dt, double rxx, double rxy, double ryy);
    void at(double out[4]) const;
};

}  // namespace tracks
