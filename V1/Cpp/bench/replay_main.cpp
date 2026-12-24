#include <fstream>
#include <sstream>
#include <string>
#include <iostream>



int main() {
    std::ifstream takeoff_nominal("takeoff_nominal.csv");
    if (!takeoff_nominal.is_open()) {
        std::cerr << "Impossible to open file\n";
        return 1;
    }
} 