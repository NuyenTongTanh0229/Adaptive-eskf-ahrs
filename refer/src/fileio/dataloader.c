#include <stdio.h>
#include <string.h>

#include "csv_reader.h"
#include "filters.h"
#include "loader.h"

// ==============================
// LOAD ALL SENSOR DATA
// ==============================
void load_data(Filter *filter,
               const char *Trajectory,
               DataTuple **gnss_data, int *gnss_size,
               DataTuple **headings_gnss, int *headings_size,
               DataTuple **imu_data,  int *imu_size,
               DataTuple **imu_data_projected,
               DataTuple **odo_data,  int *odo_size,
               double *heading_init)
{
    char gnss_path[2048] = {0};
    char odo_path[2048]  = {0};
    char imu_path[2048]  = {0};
    char gnss_corrected_path[2048]  = {0};
    char imu_projected_path[2048]  = {0};

    // Paths
    snprintf(gnss_path, sizeof(gnss_path), "%s/%s/%s",
             filter->base_path, Trajectory, filter->gnss_file);

    snprintf(gnss_corrected_path, sizeof(gnss_corrected_path), "%s/%s/%s",
             filter->base_path, Trajectory, filter->gnss_corrected_file);

    snprintf(odo_path, sizeof(odo_path), "%s/%s/%s",
             filter->base_path, Trajectory, filter->odo_file);

    snprintf(imu_path, sizeof(imu_path), "%s/%s/%s",
             filter->base_path, Trajectory, filter->imu_file);

    snprintf(imu_projected_path, sizeof(imu_projected_path), "%s/%s/%s",
             filter->base_path, Trajectory, filter->imu_projected_file);

    // CSV column specifications
    const char *imucols[] = {"0","1","2","3","4","5","6","7","8","9"};
    const char *gnss_mea_cols[] = {"time(s)", "x(m)", "y(m)", "z(m)", "std(m)", "fix\n"};
    const char *gnss_cols[] = {"0","3","6"};
    const char *odocols[] = {"0","1","2","3","4","5","6","7","8","9","10","11","12","13"};

    // Read CSV files
    *gnss_data = read_csv(gnss_path, gnss_size, gnss_mea_cols, 6, 1, 0);
    *headings_gnss = read_csv(gnss_corrected_path, headings_size, gnss_cols, 3, 1, 1);
    *imu_data  = read_csv(imu_path,  imu_size,  imucols, 10, 1, 1);
    *imu_data_projected  = read_csv(imu_projected_path, imu_size, imucols, 10, 1, 1);
    *odo_data  = read_csv(odo_path, odo_size, odocols, 14, 1, 1);

    // Initial heading
    *heading_init = (*headings_gnss)[0].value[0];  // th_z

    // Filtering GNSS: keep rows where time >= imu_data[0].time
    double time_init_imu = (*imu_data)[0].time;

    int count = 0;
    for (int i = 0; i < *gnss_size; i++) {
        if ((*gnss_data)[i].time >= time_init_imu) {
            count++;
        }
    }

    // Allocate filtered GNSS array
    DataTuple *filtered = malloc(count * sizeof(DataTuple));

    int idx = 0;
    for (int i = 0; i < *gnss_size; i++) {
        if ((*gnss_data)[i].time >= time_init_imu) {

            // Copy time
            filtered[idx].time = (*gnss_data)[i].time;

            // Copy values array
            filtered[idx].nb_values = (*gnss_data)[i].nb_values;
            size_t nb = filtered[idx].nb_values;

            filtered[idx].value = malloc(nb * sizeof(double));
            memcpy(filtered[idx].value,
                   (*gnss_data)[i].value,
                   nb * sizeof(double));

            idx++;
        }
    }

    // Replace old dataset
    *gnss_data = filtered;
    *gnss_size = count;
}

double **convert_tuple_to_array(DataTuple *data, int size)
{
    double **out = malloc(size * sizeof(double*));

    for (int i = 0; i < size; i++) {
        out[i] = malloc((data[i].nb_values + 1) * sizeof(double));

        out[i][0] = data[i].time;
        for (int k = 0; k < data[i].nb_values; k++)
            out[i][k+1] = data[i].value[k];
    }

    return out;
}
// ==============================
// SYNCHRONIZE IMU – GNSS – ODO
// ==============================
SensorDataList synchronize_data(
        double **imu_data,    int imu_size,
        double **gnss_data,   int gnss_size,
        double **odo_data,
        double **headings_gnss,
        double sync_threshold)
{
    SensorDataList list;
    list.items = malloc((imu_size + gnss_size) * sizeof(SensorData));
    list.size = 0;

    int i_imu = 0;
    int i_gnss = 0;

    while (i_imu < imu_size && i_gnss < gnss_size)
    {
        double imu_time  = imu_data[i_imu][0];
        double gnss_time = gnss_data[i_gnss][0];
        double diff = fabs(imu_time - gnss_time);

        // ============================
        // Case 1: synchronized
        // ============================
        if (diff <= sync_threshold)
        {
            SensorData d;
            d.timestamp = gnss_time;
            d.imu_data  = imu_data[i_imu];
            d.gnss_data = malloc( (6 + 2) * sizeof(double) );  // GNSS + heading + std
            d.odo_data  = odo_data[i_gnss];

            // Copy gnss (6 values)
            for (int k = 0; k < 5; k++)
                d.gnss_data[k] = gnss_data[i_gnss][k];

            // Add heading + std
            d.gnss_data[5]     = headings_gnss[i_gnss][1];
            d.gnss_data[6] = headings_gnss[i_gnss][2];
            list.items[list.size++] = d;

            i_imu++;
            i_gnss++;
        }

        // ============================
        // Case 2: IMU only
        // ============================
        else if (imu_time < gnss_time)
        {
            SensorData d;
            d.timestamp = imu_time;

            d.imu_data = imu_data[i_imu];
            d.gnss_data = NULL;
            d.odo_data = NULL;
            d.heading = 0;
            d.heading_std = 0;

            list.items[list.size++] = d;
            i_imu++;
        }

        // ============================
        // Case 3: GNSS only (rare)
        // ============================
        else
        {
            SensorData d;
            d.timestamp = gnss_time;

            d.imu_data = NULL;
            d.odo_data = odo_data[i_gnss];

            d.gnss_data = malloc( (6 + 2) * sizeof(double) );
            for (int k = 0; k < 5; k++)
                d.gnss_data[k] = gnss_data[i_gnss][k];

            d.heading     = headings_gnss[i_gnss][1];
            d.heading_std = headings_gnss[i_gnss][2];

            d.gnss_data[5] = d.heading;
            d.gnss_data[6] = d.heading_std;

            list.items[list.size++] = d;

            i_gnss++;
        }
    }

    return list;
}

SensorDataList load_and_sync_all(
        Filter *filter,
        const char *Trajectory,
        double sync_threshold,
        double *heading_init,
        int *out_gnss_size)
{
    // ================================================
    // 1. LOAD CSV bằng load_data()
    // ================================================
    DataTuple *gnss_data, *headings, *imu_data, *imu_proj, *odo_data;
    int gnss_size, headings_size, imu_size, odo_size;

    load_data(filter, Trajectory,
              &gnss_data, &gnss_size,
              &headings, &headings_size,
              &imu_data, &imu_size,
              &imu_proj,
              &odo_data, &odo_size,
              heading_init);
    if (out_gnss_size) {
        *out_gnss_size = gnss_size;
    }
    // ================================================
    // 2. CONVERT DataTuple → double** 
    // ================================================
    double **imu_arr   = convert_tuple_to_array(imu_data, imu_size);
    double **gnss_arr  = convert_tuple_to_array(gnss_data, gnss_size);
    double **odo_arr   = convert_tuple_to_array(odo_data, odo_size);
    double **head_arr  = convert_tuple_to_array(headings, headings_size);

    // ================================================
    // 3. SỬ DỤNG synchronize_data()
    // ================================================
    SensorDataList list = synchronize_data(
        imu_arr, imu_size,
        gnss_arr, gnss_size,
        odo_arr,
        head_arr,
        sync_threshold
    );

    return list;
}
