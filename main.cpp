#include<iostream>
#include<stdio.h>
#include"structureParameter.h"
using namespace std;

int main() {
    printf("Program started\n");
    fflush(stdout);
    
    structureParameter robot;
    printf("Robot created\n");
    fflush(stdout);

    // Test 000 pose
    printf("Calculating inverse solution...\n");
    fflush(stdout);
    
    double* solution = robot.calculateThetaFromPos(0, 10, 0);
    
    if (solution != nullptr) {
        printf("\n=== Results ===\n");
        printf("Theta1: %.6f\n", solution[0]);
        printf("Theta2: %.6f\n", solution[1]);
        printf("Theta3: %.6f\n", solution[2]);
        fflush(stdout);
        
        delete[] solution;
        printf("Program completed!\n");
    } else {
        printf("Error: solution is null\n");
    }
    fflush(stdout);
    
    return 0;
}