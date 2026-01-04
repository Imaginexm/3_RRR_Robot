#ifndef STRUCTUREPARAMETER
#define STRUCTUREPARAMETER
#include<iostream>
#include<stdio.h>
#include<math.h>
#include"armData.h"
#endif

const double PI = 3.141592653589;
const double DEG2RAD = PI / 180.0;
const double RAD2DEG = 180.0 / PI;

class structureParameter {
private:
    // 修正：与MATLAB中的eta参数对应
    double eta11 = 0;      // 对应MATLAB中的eta11
    double eta12 = 120;    // 对应MATLAB中的eta12  
    double eta13 = 240;    // 对应MATLAB中的eta13
    double eta21 = 0;      // 对应MATLAB中的eta21
    double eta22 = 120;    // 对应MATLAB中的eta22
    double eta23 = 240;    // 对应MATLAB中的eta23

    double alpha1 = 45;    // 物理参数，单位度
    double alpha2 = 60;    // 物理参数，单位度  
    double beta2 = 105;    // 物理参数，单位度

    double R[3][3]; // 旋转矩阵
    armData arm[3]; // 机械臂数据

    void calculateRotationMatrix(double phi, double theta, double psi);
    void calculateV0i(int i);
    void calculateVi(int i);
    void calculateABC(int i, double* v);
    bool calculateT(int i);
    void calculateTheta(int i);

public:
    structureParameter() {
        arm[0] = armData(0);
        arm[1] = armData(1);
        arm[2] = armData(2);
    };
    double* calculateThetaFromPos(double phi, double theta, double psi);
    double* calculatePosFormTheta(double theta1, double theta2, double theta3);
};