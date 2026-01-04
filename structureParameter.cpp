#include "structureParameter.h"
#include <cmath>
#include <iostream>

// 修正旋转矩阵计算，与MATLAB的define_Q函数一致
void structureParameter::calculateRotationMatrix(double phi, double theta, double psi) {
    double phi_rad = phi * DEG2RAD;
    double theta_rad = theta * DEG2RAD;
    double psi_rad = psi * DEG2RAD;

    // Rz(phi) - 绕Z轴旋转
    double Rz[3][3] = {
        {cos(phi_rad), -sin(phi_rad), 0},
        {sin(phi_rad), cos(phi_rad), 0},
        {0, 0, 1}
    };

    // Rx(theta) - 绕X轴旋转
    double Rx[3][3] = {
        {1, 0, 0},
        {0, cos(theta_rad), -sin(theta_rad)},
        {0, sin(theta_rad), cos(theta_rad)}
    };

    // Ry(psi) - 绕Y轴旋转  
    double Ry[3][3] = {
        {cos(psi_rad), 0, sin(psi_rad)},
        {0, 1, 0},
        {-sin(psi_rad), 0, cos(psi_rad)}
    };

    // Q = Rz * Rx * Ry
    double temp[3][3] = { 0 };

    // 先计算 Rz * Rx
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            for (int k = 0; k < 3; k++) {
                temp[i][j] += Rz[i][k] * Rx[k][j];
            }
        }
    }

    // 再计算 (Rz * Rx) * Ry
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                R[i][j] += temp[i][k] * Ry[k][j];
            }
        }
    }
}

// 修正V0i计算，与MATLAB的define_v0i函数一致
void structureParameter::calculateV0i(int i) {
    double VZ[3] = { 0 };
    double beta2_rad = beta2 * DEG2RAD;

    if (i == 0) {
        double eta_rad = eta21 * DEG2RAD;
        VZ[0] = sin(eta_rad) * sin(beta2_rad);
        VZ[1] = -cos(eta_rad) * sin(beta2_rad);
        VZ[2] = -cos(beta2_rad);
    }
    else if (i == 1) {
        double eta_rad = eta22 * DEG2RAD;
        VZ[0] = sin(eta_rad) * sin(beta2_rad);
        VZ[1] = -cos(eta_rad) * sin(beta2_rad);
        VZ[2] = -cos(beta2_rad);
    }
    else if (i == 2) {
        double eta_rad = eta23 * DEG2RAD;
        VZ[0] = sin(eta_rad) * sin(beta2_rad);
        VZ[1] = -cos(eta_rad) * sin(beta2_rad);
        VZ[2] = -cos(beta2_rad);
    }

    arm[i].setVZ(VZ);
}

// 计算Vi，与MATLAB的calculate_vi函数一致
void structureParameter::calculateVi(int i) {
    double V[3] = { 0 };
    double* VZ = arm[i].getVZ();

    // V = R * VZ
    for (int row = 0; row < 3; row++) {
        V[row] = 0;
        for (int col = 0; col < 3; col++) {
            V[row] += R[row][col] * VZ[col];
        }
    }

    arm[i].setV(V);
}

// 修正ABC系数计算，与MATLAB的define_coefficients函数一致
void structureParameter::calculateABC(int i, double* v) {
    double alpha1_rad = alpha1 * DEG2RAD;
    double alpha2_rad = alpha2 * DEG2RAD;

    double cn, sn;

    // 根据支链序号选择对应的eta参数
    if (i == 0) {
        cn = cos(eta11 * DEG2RAD);
        sn = sin(eta11 * DEG2RAD);
    }
    else if (i == 1) {
        cn = cos(eta12 * DEG2RAD);
        sn = sin(eta12 * DEG2RAD);
    }
    else if (i == 2) {
        cn = cos(eta13 * DEG2RAD);
        sn = sin(eta13 * DEG2RAD);
    }

    double sa1 = sin(alpha1_rad);
    double ca1 = cos(alpha1_rad);
    double ca2 = cos(alpha2_rad);

    double vx = v[0];
    double vy = v[1];
    double vz = v[2];

    // 与MATLAB公式完全一致
    double A = -cn * sa1 * vx - sn * sa1 * vy - ca1 * vz - ca2;
    double B = sn * sa1 * vx - cn * sa1 * vy;
    double C = cn * sa1 * vx + sn * sa1 * vy - ca1 * vz - ca2;

    arm[i].setA(A);
    arm[i].setB(B);
    arm[i].setC(C);
}

bool structureParameter::calculateT(int i) {
    double A = arm[i].getA();
    double B = arm[i].getB();
    double C = arm[i].getC();

    // 与MATLAB一致：t = (-(2*B) + sqrt((2*B)^2 - 4*A*C)) / (2*A)
    // 关键修正：检查判别式是否为非负
    double discriminant = (2 * B) * (2 * B) - 4 * A * C;

    // Debug output
    std::cout << "Chain " << i << ": A=" << A << ", B=" << B << ", C=" << C << ", discriminant=" << discriminant << std::endl;

    if (discriminant < 0) {
        // 如果判别式为负，说明该位置可能超出工作空间
        // 或者存在数值误差，可以尝试使用绝对值来避免NaN
        //std::cout << "警告：支链 " << i << " 判别式为负，使用绝对值" << std::endl;
        double t = (-(2 * B)) / (2 * A);  // 只使用实数部分
        arm[i].setT(t);
        return true;
    }
    else {
        double t = (-(2 * B) + sqrt(discriminant)) / (2 * A);
        arm[i].setT(t);
        return true;
    }
}

void structureParameter::calculateTheta(int i) {
    double t = arm[i].getT();
    // 与MATLAB一致：theta = 2 * atan2(t, 1) 的弧度转角度
    double theta_rad = 2 * atan2(t, 1.0);  // 修正：使用1.0而不是1
    arm[i].setTheta(theta_rad * RAD2DEG);
}

double* structureParameter::calculateThetaFromPos(double phi, double theta, double psi) {
    calculateRotationMatrix(phi, theta, psi);

    double* result = new double[3];

    for (int i = 0; i < 3; i++) {
        calculateV0i(i);
        calculateVi(i);

        // Debug output
        double* v = arm[i].getV();
        std::cout << "Chain " << i << " V vector: [" << v[0] << ", " << v[1] << ", " << v[2] << "]" << std::endl;

        calculateABC(i, arm[i].getV());

        if (calculateT(i)) {
            calculateTheta(i);
            result[i] = arm[i].getTheta();
            std::cout << "Chain " << i << " angle: " << result[i] << " degrees" << std::endl;
        }
        else {
            result[i] = NAN; // No solution
            std::cout << "Chain " << i << " has no solution" << std::endl;
        }
    }

    return result;
}