#ifndef _FILTER_H
#define _FILTER_H

#define MAX_NUM_FILTER_TAPS 1000

#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <inttypes.h>

// ✅ Add Eigen for the Hinf filter
#include <Eigen/Dense>
using namespace Eigen;

enum filterType { LPF, HPF, BPF };

// ✅ Define FilterResult structure here
struct FilterResult {
    Eigen::VectorXd shsh;
    Eigen::MatrixXd Pt;
    Eigen::MatrixXd wh;
};

class Filter {
private:
    filterType m_filt_t;
    int m_num_taps;
    int m_error_flag;
    double m_Fs;
    double m_Fx;
    double m_lambda;
    double* m_taps;
    double* m_sr;
    void designLPF();
    void designHPF();

    // Only needed for the bandpass filter case
    double m_Fu, m_phi;
    void designBPF();

public:
    Filter(filterType filt_t, int num_taps, double Fs, double Fx);
    Filter(filterType filt_t, int num_taps, double Fs, double Fl, double Fu);
    ~Filter();
    void init();
    double do_sample(double data_sample);
    int get_error_flag() { return m_error_flag; };
    void get_taps(double* taps);
    int write_taps_to_file(char* filename);
    int write_freqres_to_file(char* filename);
};

// ✅ Declare Hinf function OUTSIDE the class
FilterResult Hinf_RT_Filter_v2016_2_11(
    Eigen::MatrixXd Yf,
    Eigen::MatrixXd Rf,
    double gamma,
    Eigen::MatrixXd Pt,
    Eigen::MatrixXd wh,
    double q
);

#endif
