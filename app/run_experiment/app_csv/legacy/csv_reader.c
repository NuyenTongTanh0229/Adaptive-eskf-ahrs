#include "csv_reader.h"

// Compare column names
int column_name_to_index(const char *header, const char **column_names, int num_columns) {
    for (int i = 0; i < num_columns; i++) {
        if (strcmp(header, column_names[i]) == 0) {  
            return i;
        }
    }
    return -1; 
}

/**
 * Read a csv files with filtering columns.
 * @param filename: CSV filename
 * @param size: Nb lines read (Pointer).
 * @param column_names: Columns to keep.
 * @param num_columns: Nb columns to keep.
 * @return data.
 */
/**
 * @param use_column_index: Nếu =1 thì `column_names` là chỉ số cột (dạng chuỗi: "0", "1", ...),
 *                          ngược lại thì là tên cột.
 */
DataTuple *read_csv(const char *filename, int *size, const char **column_names, int num_columns, int has_header, int use_column_index) {
    FILE *file = fopen(filename, "r");
    if (!file) {
        perror("Error opening CSV file");
        return NULL;
    }

    char line[MAX_LINE_LENGTH];
    int line_count = 0;
    DataTuple *data = NULL;
    char *headers[MAX_LINE_LENGTH] = {0};

    // Đọc dòng tiêu đề nếu có
    if (has_header && fgets(line, sizeof(line), file)) {
        int col_index = 0;
        char *token = strtok(line, ",");
        while (token) {
            headers[col_index++] = strdup(token);
            token = strtok(NULL, ",");
        }
    }

    // Đọc dữ liệu dòng sau
    while (fgets(line, sizeof(line), file)) {
        line_count++;
        data = realloc(data, sizeof(DataTuple) * line_count);
        if (!data) {
            perror("Memory allocation error");
            fclose(file);
            return NULL;
        }

        data[line_count - 1].value = malloc(sizeof(double) * (num_columns - 1));
        if (!data[line_count - 1].value) {
            perror("Memory allocation error");
            fclose(file);
            free_csv_data(data, line_count - 1);
            return NULL;
        }

        char *token = strtok(line, ",");
        int col_index = 0;
        int selected_column = 0;

        while (token) {
            int idx = -1;
            if (use_column_index) {
                for (int i = 0; i < num_columns; i++) {
                    if (atoi(column_names[i]) == col_index) {
                        idx = i;
                        break;
                    }
                }
            } else {  // so sánh theo tên
                if (has_header)
                    idx = column_name_to_index(headers[col_index], column_names, num_columns);
            }

            if (idx != -1) {
                if (idx == 0) {
                    data[line_count - 1].time = strtold(token, NULL);
                } else {
                    data[line_count - 1].value[idx - 1] = strtod(token, NULL);
                }
                selected_column++;
            }

            col_index++;
            token = strtok(NULL, ",");
        }

        data[line_count - 1].nb_values = selected_column - 1;
    }

    fclose(file);
    *size = line_count;

    for (int i = 0; i < line_count; i++) {
        data[i].value = realloc(data[i].value, sizeof(double) * (num_columns - 1));
    }

    return data;
}


void free_csv_data(DataTuple *data, int size) {
    for (int i = 0; i < size; i++) {
        free(data[i].value);
    }
    free(data);
}

void save_params_to_csv(const char *filename, double *x, int x_size, int step, const char **column_names) {
    FILE *file = fopen(filename, step == 0 ? "w" : "a"); 
    if (file == NULL) {
        perror("not file");
        return;
    }
    if (step == 0) {
        fprintf(file, "Step"); 
        for (int j = 0; j < x_size; j++) {
            fprintf(file, ",%s", column_names[j]);
        }
        fprintf(file, "\n");
    }
    fprintf(file, "%d", step);
    for (int j = 0; j < x_size; j++) {
        fprintf(file, ",%lf", x[j]);
    }
    fprintf(file, "\n");

    fclose(file);
}
