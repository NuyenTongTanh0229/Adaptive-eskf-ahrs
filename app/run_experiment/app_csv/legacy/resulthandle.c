#include "filter.h"
#include "csv_reader.h"

void Loc_corr(Filter * filter,int i,double *Loc_correction, double *gyro){
    double Rx[9], Ry[9], Rz[9];
    create_Rx(gyro[0], Rx);
    create_Ry(gyro[4], Ry);
    create_Rz(filter->x[4], Rz);
    double R_temp1[9], R_final[9];
    matrix_multiply(Ry, Rx, R_temp1, 3, 3, 3);      // R_temp1 = Ry * Rx
    matrix_multiply(Rz, R_temp1, R_final, 3, 3, 3); // R_final = Rz * (Ry * Rx)
    matrix_multiply(R_final, filter->tracker_pos, Loc_correction, 3, 3, 1);
}

void save_result(Filter * filter,char *save_ori,char *save_pro,int i, double time, double *gyro){
    double Loc_correction[3];
    Loc_corr(filter,i,Loc_correction,gyro);
    double results_save_ori[4];
    results_save_ori[0] = time;
    results_save_ori[1] = filter->x[0];
    results_save_ori[2] = filter->x[1];
    results_save_ori[3] = filter->x[4];
    
    double results_save_pro[4];
    results_save_pro[0] = time;
    results_save_pro[1] = filter->x[0] + Loc_correction[0] ;
    results_save_pro[2] = filter->x[1] + Loc_correction[1];
    results_save_pro[3] = filter->x[4];
    const char *column_names[] = {"time(s)", "x", "y","thetha",};
    save_params_to_csv(save_ori, results_save_ori, 4, i, column_names);
    save_params_to_csv(save_pro, results_save_pro, 4, i, column_names); 
}