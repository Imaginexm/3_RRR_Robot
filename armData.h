#ifndef ARMDATA
#define ARMDATA
#include<iostream>
#include<stdio.h>
#endif

class armData{
  private:
    int index = -1;
    double VZ[3];
    double V[3];
    double A;
    double B;
    double C;
    double T;
    double theta;
  public:
    armData(int ind){
        index = ind;
    }
    armData(){}
    int getIndex(){ return index; }
    double* getVZ(){ return VZ; }
    double* getV(){ return V; }
    double getA(){ return A; }
    double getB(){ return B; }
    double getC(){ return C; }
    double getT(){ return T; }
    double getTheta(){ return theta; }
    void setVZ(double vz[3]){
        VZ[0] = vz[0];
        VZ[1] = vz[1];
        VZ[2] = vz[2];
    }
    void setV(double v[3]){
        V[0] = v[0];
        V[1] = v[1];
        V[2] = v[2];
    }
    void setA(double a){
        A = a;
    }
    void setB(double b){
        B = b;
    }
    void setC(double c){
        C = c;
    }
    void setT(double t){
        T = t;
    }
    void setTheta(double th){
        theta = th;
    }
};