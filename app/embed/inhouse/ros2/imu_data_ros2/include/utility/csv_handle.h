/*
csv_handle.h
phronomorphz
*/


#ifndef CSV_HANDLE_H
#define CSV_HANDLE_H

#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <sstream>

class CSVHandle {
public:
    CSVHandle(const std::string& filename) : filename_(filename) {
        file_.open(filename_, std::ios::out | std::ios::trunc);
        if (!file_.is_open()) { 
            throw std::runtime_error("Could not open file: " + filename_);
        }
    }   

    ~CSVHandle() {
        if (file_.is_open()) {
            file_.close();
        }
    }

    void writeRow(const std::vector<std::string>& row) {
        if (!file_.is_open()) {
            throw std::runtime_error("File is not open: " + filename_);
        }
        for (size_t i = 0; i < row.size(); ++i) {
            file_ << row[i];
            if (i < row.size() - 1) {
                file_ << ",";
            }
        }
        file_ << "\n";
    }
private:
    std::string filename_;
    std::ofstream file_;
};

#endif // CSV_HANDLE_H