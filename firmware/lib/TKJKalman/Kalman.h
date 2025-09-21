#pragma once

class Kalman {
public:
    Kalman() {
        Q_angle = 0.001;   // Process noise variance for the accelerometer
        Q_bias  = 0.003;   // Process noise variance for the gyro bias
        R_measure = 0.03;  // Measurement noise variance - this is actually the variance of the measurement noise

        angle = 0.0; // Reset the angle
        bias = 0.0;  // Reset bias

        P[0][0] = 0; P[0][1] = 0;
        P[1][0] = 0; P[1][1] = 0;
    }

    void setAngle(double newAngle) { angle = newAngle; }
    double getRate() const { return rate; }
    double getAngle() const { return angle; }

    void setQangle(double q) { Q_angle = q; }
    void setQbias(double q) { Q_bias = q; }
    void setRmeasure(double r) { R_measure = r; }

    double getQangle() const { return Q_angle; }
    double getQbias() const { return Q_bias; }
    double getRmeasure() const { return R_measure; }

    // newAngle: from accelerometer (deg), newRate: gyro rate (deg/s), dt: seconds
    double update(double newAngle, double newRate, double dt) {
        // Predict
        rate = newRate - bias;
        angle += dt * rate;

        P[0][0] += dt * (dt*P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] += -dt * P[1][1];
        P[1][0] += -dt * P[1][1];
        P[1][1] += Q_bias * dt;

        // Update
        double y = newAngle - angle; // innovation
        double S = P[0][0] + R_measure; // innovation covariance
        double K0 = P[0][0] / S;
        double K1 = P[1][0] / S;

        angle += K0 * y;
        bias  += K1 * y;

        double P00_temp = P[0][0];
        double P01_temp = P[0][1];

        P[0][0] -= K0 * P00_temp;
        P[0][1] -= K0 * P01_temp;
        P[1][0] -= K1 * P00_temp;
        P[1][1] -= K1 * P01_temp;

        return angle;
    }

private:
    double Q_angle, Q_bias, R_measure;
    double angle, bias, rate;
    double P[2][2];
};
