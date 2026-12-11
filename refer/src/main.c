#include "run.h"
#include "filters.h"
#include "loader.h"
#include "option.h"

int main() {
    srand(time(NULL));
    const char* Method = getenv("METHOD");
    const char* Trajectory = getenv("TRAJECTORY");
    if (!Method || !Trajectory) {
        fprintf(stderr, "Please set METHOD and TRAJECTORY environment variables.\n");
        return 1;
    }

    char config_path[256] = {0};
    if (strcmp(Method, "EKF") == 0) {
        strcpy(config_path, "../config/config_ekf.yml");
    } else if (strcmp(Method, "AF") == 0) {
        strcpy(config_path, "../config/config_af.yml");
    }
    Filter filter;
    update_params_from_yaml(config_path, &filter);
    init_params(&filter);
    double heading_init = 0.0;
    int gnss_size;
    SensorDataList list = load_and_sync_all(&filter,Trajectory,0.01,&heading_init,&gnss_size);
    normalize_angle(heading_init,-PI , PI);
    double dq[4];
    dq[0] = cos(heading_init * 0.5);
    dq[1] = 0.0;
    dq[2] = 0.0;
    dq[3] = sin(heading_init * 0.5);
    double n = norm_vec(dq, 4);
    filter.attitude[0] = dq[0] / n;
    filter.attitude[1] = dq[1] / n;
    filter.attitude[2] = dq[2] / n;
    filter.attitude[3] = dq[3] / n;
    int count = gnss_size;
    Results *results = (Results *)malloc(sizeof(Results));
    results->size = count;
    results->innovs_gnss = (double **)malloc(count * sizeof(double *));
    results->innovs_odo = (double **)malloc(count * sizeof(double *));
    results->innovs_fus = (double **)malloc(count * sizeof(double *));
    for (int i = 0; i < count; i++) {
        results->innovs_gnss[i] = (double *)malloc((filter.dim_obs_gnss) * sizeof(double));
        results->innovs_odo[i] = (double *)malloc((filter.dim_obs_odo) * sizeof(double));
        results->innovs_fus[i] = (double *)malloc((filter.dim_obs_gnss) * sizeof(double));;
    }
    printf("Loaded and synchronized %d sensor entries\n", list.size);
    FilterEstimator(&filter,list,results,count,Method,Trajectory);
    return 0;
}

