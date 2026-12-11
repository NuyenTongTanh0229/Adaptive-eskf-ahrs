#include "option.h"
#include "filters.h"
// helper: parse YAML sequence of scalars into double array
static void parse_yaml_sequence_double(yaml_document_t *doc,
                                       yaml_node_t *seq,
                                       double *out, size_t max_out, size_t *out_len)
{
    *out_len = 0;
    if (!seq || seq->type != YAML_SEQUENCE_NODE) return;

    for (yaml_node_item_t *item = seq->data.sequence.items.start;
         item < seq->data.sequence.items.top && *out_len < max_out;
         item++)
    {
        yaml_node_t *n = yaml_document_get_node(doc, *item);
        if (n && n->type == YAML_SCALAR_NODE) {
            out[*out_len] = atof((char*)n->data.scalar.value);
            (*out_len)++;
        }
    }
}
// Function to update Params struct from YAML (scalar fields only)
int update_params_from_yaml(const char *filename, Filter *filter) {
    FILE *file = fopen(filename, "r");
    if (!file) {
        fprintf(stderr, "Cannot open file: %s\n", filename);
        return 1;
    }

    yaml_parser_t parser;
    yaml_document_t document;
    if (!yaml_parser_initialize(&parser)) {
        fprintf(stderr, "Failed to initialize parser\n");
        fclose(file);
        return 1;
    }

    yaml_parser_set_input_file(&parser, file);

    if (!yaml_parser_load(&parser, &document)) {
        fprintf(stderr, "Failed to parse YAML file\n");
        yaml_parser_delete(&parser);
        fclose(file);
        return 1;
    }

    // Get root node (should be a mapping)
    yaml_node_t *root = yaml_document_get_root_node(&document);
    if (!root || root->type != YAML_MAPPING_NODE) {
        fprintf(stderr, "Invalid YAML structure: Expected mapping node\n");
        yaml_document_delete(&document);
        yaml_parser_delete(&parser);
        fclose(file);
        return 1;
    }

    // Iterate through the mapping
    for (yaml_node_pair_t *pair = root->data.mapping.pairs.start; 
         pair < root->data.mapping.pairs.top; pair++) {
        yaml_node_t *key = yaml_document_get_node(&document, pair->key);
        yaml_node_t *value = yaml_document_get_node(&document, pair->value);

        if (key->type != YAML_SCALAR_NODE || !key->data.scalar.value) {
            continue; // Skip invalid keys
        }

        char *field = (char *)key->data.scalar.value;

        // ---------- scalar ----------
        if (value->type == YAML_SCALAR_NODE) {
            char *val = (char*)value->data.scalar.value;
        // Map scalar fields to struct members
            if (strcmp(field, "base_path") == 0) strncpy(filter->base_path, val, MAX_PATH-1);
            else if (strcmp(field, "save_path") == 0) strncpy(filter->save_path, val, MAX_PATH-1);
            else if (strcmp(field, "gnss_file") == 0) strncpy(filter->gnss_file, val, MAX_PATH-1);
            else if (strcmp(field, "odo_file") == 0) strncpy(filter->odo_file, val, MAX_PATH-1);
            else if (strcmp(field, "imu_file") == 0) strncpy(filter->imu_file, val, MAX_PATH-1);
            else if (strcmp(field, "gnss_corrected_file") == 0) strncpy(filter->gnss_corrected_file, val, MAX_PATH-1);
            else if (strcmp(field, "imu_projected_file") == 0) strncpy(filter->imu_projected_file, val, MAX_PATH-1);
            else if (strcmp(field, "n") == 0) filter->n = atoi(val);
            else if (strcmp(field, "dim_state") == 0) filter->dim_state = atoi(val);
            else if (strcmp(field, "dim_obs_gnss") == 0) filter->dim_obs_gnss = atoi(val);
            else if (strcmp(field, "dim_obs_odo") == 0) filter->dim_obs_odo = atoi(val);
            else if (strcmp(field, "presteps") == 0) filter->presteps = atoi(val);
            else if (strcmp(field, "num_innov") == 0) filter->num_innov = atoi(val);
            else if (strcmp(field, "anpha_cov") == 0) filter->anpha_cov = atof(val);
            else if (strcmp(field, "innovations_K") == 0) filter->innovations_K = atoi(val);
            else if (strcmp(field, "Apply_KF") == 0) filter->Apply_KF = (strcmp(val, "true") == 0);
            else if (strcmp(field, "N_KF") == 0) filter->N_KF = atoi(val);
            else if (strcmp(field, "KF_iterations") == 0) filter->KF_iterations = atoi(val);
            else if (strcmp(field, "estimate_Q") == 0) filter->estimate_Q = (strcmp(val, "true") == 0);
            else if (strcmp(field, "Q_store_size") == 0) filter->Q_store_size = atoi(val);
            else if (strcmp(field, "alpha_Q") == 0) filter->alpha_Q = atof(val);
            else if (strcmp(field, "check_gnss_innovation") == 0) filter->check_gnss_innovation = (strcmp(val, "true") == 0);
            else if (strcmp(field, "gnss_pos_threshold") == 0) filter->gnss_pos_threshold = atof(val);
            else if (strcmp(field, "check_gnss_noise") == 0) filter->check_gnss_noise = (strcmp(val, "true") == 0);
            else if (strcmp(field, "gnss_noise_threshold") == 0) filter->gnss_noise_threshold = atof(val);
            else if (strcmp(field, "gnss_noise_tau") == 0) filter->gnss_noise_tau = atof(val);
            else if (strcmp(field, "R_store_size") == 0) filter->R_store_size = atoi(val);
            else if (strcmp(field, "orientation_correction") == 0) filter->orientation_correction = (strcmp(val, "true") == 0);
            else if (strcmp(field, "Switch_KF") == 0) filter->Switch_KF = (strcmp(val, "true") == 0);
            else if (strcmp(field, "a") == 0) filter->spsa_a = atof(val);
            else if (strcmp(field, "c") == 0) filter->spsa_c = atof(val);
            else if (strcmp(field, "lb") == 0) filter->spsa_lb = atof(val);
            else if (strcmp(field, "ub") == 0) filter->spsa_ub = atof(val);
            else if (strcmp(field, "average_param") == 0) filter->average_param = (strcmp(val, "true") == 0);
            else if (strcmp(field, "average_param_factor") == 0) filter->average_param_factor = atof(val);
            else if (strcmp(field, "optimize_param_factor") == 0) filter->optimize_param_factor = (strcmp(val, "true") == 0);
            else if (strcmp(field, "average_grad") == 0) filter->average_grad = (strcmp(val, "true") == 0);
            else if (strcmp(field, "average_grad_factor") == 0) filter->average_grad_factor = atof(val);
            else if (strcmp(field, "normalize_grad") == 0) filter->normalize_grad = (strcmp(val, "true") == 0);
            else if (strcmp(field, "optimize_grad_factor") == 0) filter->optimize_grad_factor = (strcmp(val, "true") == 0);
        }
        // ---------- sequence ----------
        else if (value->type == YAML_SEQUENCE_NODE) {

            if (strcmp(field, "Q_diag") == 0) {
                parse_yaml_sequence_double(&document, value,
                                           filter->Q_diag, MAX_Q, &filter->Q_len);
            }
        else if (strcmp(field, "tracker_pos") == 0) {
            parse_yaml_sequence_double(&document, value,
                                    filter->tracker_pos, 3, &filter->tracker_len);
            }

        else if (strcmp(field, "IMU_POS") == 0) {
            parse_yaml_sequence_double(&document, value,
                                    filter->IMU_POS, 3, &filter->tracker_len);
            }

        else if (strcmp(field, "IMU_ORI") == 0) {
            parse_yaml_sequence_double(&document, value,
                                    filter->IMU_ORI, 3, &filter->tracker_len);
            }
        else if (strcmp(field, "GNSS_POS") == 0) {
            parse_yaml_sequence_double(&document, value,
                                    filter->GNSS_POS, 3, &filter->tracker_len);
            }
        else if (strcmp(field, "x_init") == 0) {
            parse_yaml_sequence_double(&document, value,
                                    filter->x_init, 3, &filter->tracker_len);
            }
        }
    }
    yaml_document_delete(&document);
    yaml_parser_delete(&parser);
    fclose(file);
    return 0;
}