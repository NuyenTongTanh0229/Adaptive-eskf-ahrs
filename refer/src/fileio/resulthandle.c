#include "filters.h"
#include "geometry.h"
#include "csv_reader.h"

void save_result(Filter * filter,char *save_ori,char *save_pro,int i, double time){
    double Loc_correction[3];
    quaternion_rotation(filter->attitude, filter->tracker_pos,Loc_correction);
    double results_save_ori[5];
    results_save_ori[0] = time;
    results_save_ori[1] = filter->x[0];
    results_save_ori[2] = filter->x[1];
    results_save_ori[3] = filter->x[2];
    results_save_ori[4] = filter->x[6];
    
    double results_save_pro[5];
    results_save_pro[0] = time;
    results_save_pro[1] = filter->x[0] + Loc_correction[0] ;
    results_save_pro[2] = filter->x[1] + Loc_correction[1];
    results_save_pro[3] = filter->x[2] + Loc_correction[2];
    results_save_pro[4] = filter->x[6];
    const char *column_names[] = {"time(s)", "x", "y","z","thetha",};
    save_params_to_csv(save_ori, results_save_ori, 5, i, column_names);
    save_params_to_csv(save_pro, results_save_pro, 5, i, column_names); 
}